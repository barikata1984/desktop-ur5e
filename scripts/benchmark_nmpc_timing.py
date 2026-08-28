"""Component-wise timing benchmark for one P4 NMPC step (scipy SLSQP backend).

Measures, at the P4 problem size (joint-acceleration input, horizon 10-20 steps,
10 Hz replanning):

    (a) Woodbury update for one sample          FIMAccumulator.update
    (a') A-optimality read-out for one sample   FIMAccumulator.a_opt_cost_if_added
    (b) horizon regressor stack W_k             MuJoCo kinematics, H / subsample samples
    (c) horizon A-optimality cost               virtual roll of the recursion over the horizon
    (d) one NMPC solve                          single-start SLSQP (cold and warm)

The harness is solver-agnostic: `NMPCProblem` exposes `objective`, `constraints`
and `bounds` as plain callables/dicts, so a CasADi/Ipopt backend can be dropped
in against the same problem definition.

BLAS threading dominates at this problem size (6x6 solves, 6x10 regressors): on a
32-core host the default thread pool spends its time spinning, not computing. The
thread count must therefore be pinned *before* numpy/scipy are imported, which is
why the environment is set at the top of this module. `BENCH_NUM_THREADS=0` leaves
the library defaults alone, for the side-by-side comparison.

Usage:
    BENCH_NUM_THREADS=1 python scripts/benchmark_nmpc_timing.py [--trials 100]
"""

from __future__ import annotations

import os

_N_THREADS = os.environ.get("BENCH_NUM_THREADS", "1")
if _N_THREADS != "0":
    for _var in (
        "OMP_NUM_THREADS",
        "OPENBLAS_NUM_THREADS",
        "MKL_NUM_THREADS",
        "NUMEXPR_NUM_THREADS",
        "VECLIB_MAXIMUM_THREADS",
    ):
        os.environ[_var] = _N_THREADS

import argparse  # noqa: E402
import copy  # noqa: E402
import json  # noqa: E402
import time  # noqa: E402
from dataclasses import dataclass, field  # noqa: E402
from datetime import datetime  # noqa: E402
from pathlib import Path  # noqa: E402
from typing import Any  # noqa: E402

import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from scipy.optimize import minimize  # noqa: E402

from ur5e_sim.core import names  # noqa: E402
from ur5e_sim.core.layout import DofLayout  # noqa: E402
from ur5e_sim.core.model_builder import build_ur5e_model  # noqa: E402
from ur5e_sim.identification.fim import FIMAccumulator, FIMConfig  # noqa: E402
from ur5e_sim.identification.mpc.config import MPCConfig  # noqa: E402
from ur5e_sim.identification.regressor import compute_stacked_body_regressor  # noqa: E402

# Identification scene: the box payload attached to the end effector.
PAYLOAD_XML = "scenes/objects/payload_box.xml"

N_PARAMS = 10
MEAS_DIM = 6


# ----------------------------------------------------------------------
# Problem definition
# ----------------------------------------------------------------------


@dataclass
class ProblemSpec:
    """P4 NMPC problem size and weights."""

    horizon: int  # H steps
    dt: float = 0.1  # 10 Hz replanning -> 0.1 s per step
    num_joints: int = 6
    subsample: int = 1  # evaluate W_k every `subsample` horizon steps
    reg_weight: float = 1e-2  # input regularization, relative to the normalized trace
    noise_std: float = 0.1  # wrench measurement std [N, Nm] -> Sigma = std^2 I

    @property
    def n_vars(self) -> int:
        return self.horizon * self.num_joints


@dataclass
class RobotState:
    q: np.ndarray  # (6,) arm joint positions
    dq: np.ndarray  # (6,) arm joint velocities
    accumulator: FIMAccumulator


def rollout(x: np.ndarray, state: RobotState, spec: ProblemSpec) -> tuple[np.ndarray, np.ndarray]:
    """Double-integrator rollout of the joint-acceleration input sequence.

    Returns the (H, 6) joint positions and velocities at the end of each step.
    """
    ddq = x.reshape(spec.horizon, spec.num_joints)
    q = np.empty((spec.horizon, spec.num_joints))
    dq = np.empty((spec.horizon, spec.num_joints))
    q_k, dq_k = state.q.copy(), state.dq.copy()
    dt = spec.dt
    for k in range(spec.horizon):
        q_k = q_k + dq_k * dt + 0.5 * ddq[k] * dt * dt
        dq_k = dq_k + ddq[k] * dt
        q[k] = q_k
        dq[k] = dq_k
    return q, dq


class NMPCProblem:
    """Cost / constraints / bounds for the P4 excitation NMPC step."""

    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        config: MPCConfig,
        spec: ProblemSpec,
    ) -> None:
        self._model = model
        self._data = data
        self._config = config
        self.spec = spec
        self.n_eval = 0

    # -- pieces (also timed individually) --------------------------------

    def horizon_regressors(self, x: np.ndarray, state: RobotState) -> np.ndarray:
        """(b) Stacked regressor (6*M, 10) over the horizon, M = ceil(H/subsample)."""
        spec = self.spec
        q, dq = rollout(x, state, spec)
        ddq = x.reshape(spec.horizon, spec.num_joints)
        return compute_stacked_body_regressor(
            self._model,
            self._data,
            q,
            dq,
            ddq,
            names.PAYLOAD_BODY,
            subsample_factor=spec.subsample,
            site_name=names.FT_SITE,
        )

    def horizon_a_opt(self, W_stacked: np.ndarray, state: RobotState) -> float:
        """(c) Tr(P) after virtually rolling the Woodbury recursion over the horizon."""
        acc = copy.deepcopy(state.accumulator)
        zero_y = np.zeros(MEAS_DIM)
        for start in range(0, W_stacked.shape[0], MEAS_DIM):
            acc.update(W_stacked[start : start + MEAS_DIM], zero_y)
        return acc.trace_cov()

    # -- solver-facing callables -----------------------------------------

    def objective(self, x: np.ndarray, state: RobotState) -> float:
        """Normalized accumulated A-optimality cost, Tr(P_H)/Tr(P_k) + input regularization.

        The trace is normalized by the current Tr(P_k) (a constant within one solve) so the
        two terms are commensurate; without it the raw trace after ~100 samples is O(1e-4)
        and any input penalty swamps the excitation signal.
        """
        self.n_eval += 1
        spec = self.spec
        try:
            W = self.horizon_regressors(x, state)
            trace = self.horizon_a_opt(W, state)
        except (np.linalg.LinAlgError, ValueError):
            return 1e12
        u = x.reshape(spec.horizon, spec.num_joints) / self._config.joint_limits.ddq_max
        reg = spec.reg_weight * float(np.mean(u * u))
        return trace / state.accumulator.trace_cov() + reg

    def make_constraints(self, state: RobotState) -> list[dict[str, Any]]:
        limits = self._config.joint_limits
        spec = self.spec

        def position_margin(x: np.ndarray) -> float:
            q, _ = rollout(x, state, spec)
            return float(min(np.min(q - limits.q_min), np.min(limits.q_max - q)))

        def velocity_margin(x: np.ndarray) -> float:
            _, dq = rollout(x, state, spec)
            return float(np.min(limits.dq_max - np.abs(dq)))

        return [
            {"type": "ineq", "name": "joint_position", "fun": position_margin},
            {"type": "ineq", "name": "joint_velocity", "fun": velocity_margin},
        ]

    def bounds(self) -> list[tuple[float, float]]:
        ddq_max = self._config.joint_limits.ddq_max
        return [(-float(m), float(m)) for m in ddq_max] * self.spec.horizon


# ----------------------------------------------------------------------
# Timing helpers
# ----------------------------------------------------------------------


@dataclass
class Timing:
    name: str
    samples_ms: list[float] = field(default_factory=list)

    @property
    def median(self) -> float:
        return float(np.median(self.samples_ms))

    @property
    def p95(self) -> float:
        return float(np.percentile(self.samples_ms, 95))

    @property
    def mean(self) -> float:
        return float(np.mean(self.samples_ms))

    def as_dict(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "n": len(self.samples_ms),
            "median_ms": self.median,
            "p95_ms": self.p95,
            "mean_ms": self.mean,
        }


def _random_state(
    rng: np.random.Generator,
    config: MPCConfig,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    spec: ProblemSpec,
    n_prior_samples: int = 100,
) -> RobotState:
    """Random robot state with an informative (pre-accumulated) covariance."""
    q0 = np.asarray(config.q0, dtype=np.float64)
    q = q0 + rng.uniform(-0.3, 0.3, size=6)
    dq = rng.uniform(-0.5, 0.5, size=6)

    acc = FIMAccumulator(
        np.full(MEAS_DIM, spec.noise_std**2), FIMConfig(n_params=N_PARAMS, prior_variance=1e6)
    )
    q_hist = q0 + rng.uniform(-0.8, 0.8, size=(n_prior_samples, 6))
    dq_hist = rng.uniform(-1.0, 1.0, size=(n_prior_samples, 6))
    ddq_hist = rng.uniform(-3.0, 3.0, size=(n_prior_samples, 6))
    W_hist = compute_stacked_body_regressor(
        model, data, q_hist, dq_hist, ddq_hist, names.PAYLOAD_BODY, site_name=names.FT_SITE
    )
    zero_y = np.zeros(MEAS_DIM)
    for start in range(0, W_hist.shape[0], MEAS_DIM):
        acc.update(W_hist[start : start + MEAS_DIM], zero_y)

    return RobotState(q=q, dq=dq, accumulator=acc)


def _random_x(rng: np.random.Generator, spec: ProblemSpec, config: MPCConfig) -> np.ndarray:
    ddq_max = config.joint_limits.ddq_max
    return (rng.uniform(-0.5, 0.5, size=(spec.horizon, 6)) * ddq_max).ravel()


# ----------------------------------------------------------------------
# Component benchmarks
# ----------------------------------------------------------------------


def bench_components(
    problem: NMPCProblem,
    config: MPCConfig,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    rng: np.random.Generator,
    n_trials: int,
) -> dict[str, Timing]:
    spec = problem.spec
    state = _random_state(rng, config, model, data, spec)

    t_update = Timing("(a) Woodbury update, 1 sample")
    t_ifadd = Timing("(a') a_opt_cost_if_added, 1 sample")
    t_W = Timing(f"(b) horizon W_k stack (H={spec.horizon}, sub={spec.subsample})")
    t_cost = Timing(f"(c) horizon A-opt cost (H={spec.horizon}, sub={spec.subsample})")
    t_obj = Timing("(b+c) full objective eval")

    # Warm-up (JIT-free, but touches caches / first-call overheads).
    for _ in range(5):
        problem.objective(_random_x(rng, spec, config), state)

    zero_y = np.zeros(MEAS_DIM)
    for _ in range(n_trials):
        x = _random_x(rng, spec, config)

        W = problem.horizon_regressors(x, state)
        W1 = W[:MEAS_DIM]

        acc = copy.deepcopy(state.accumulator)
        t0 = time.perf_counter()
        acc.update(W1, zero_y)
        t_update.samples_ms.append((time.perf_counter() - t0) * 1e3)

        t0 = time.perf_counter()
        state.accumulator.a_opt_cost_if_added(W1)
        t_ifadd.samples_ms.append((time.perf_counter() - t0) * 1e3)

        t0 = time.perf_counter()
        W = problem.horizon_regressors(x, state)
        t_W.samples_ms.append((time.perf_counter() - t0) * 1e3)

        t0 = time.perf_counter()
        problem.horizon_a_opt(W, state)
        t_cost.samples_ms.append((time.perf_counter() - t0) * 1e3)

        t0 = time.perf_counter()
        problem.objective(x, state)
        t_obj.samples_ms.append((time.perf_counter() - t0) * 1e3)

    return {t.name: t for t in (t_update, t_ifadd, t_W, t_cost, t_obj)}


def solve_once(
    problem: NMPCProblem,
    state: RobotState,
    x0: np.ndarray,
    max_iter: int,
    ftol: float,
) -> tuple[np.ndarray, float, int, int, bool]:
    """Single-start SLSQP solve. Returns (x, wall_ms, nit, nfev, success)."""
    constraints = problem.make_constraints(state)
    problem.n_eval = 0
    t0 = time.perf_counter()
    result = minimize(
        lambda x: problem.objective(x, state),
        x0,
        method="SLSQP",
        bounds=problem.bounds(),
        constraints=constraints,
        options={"maxiter": max_iter, "ftol": ftol},
    )
    wall_ms = (time.perf_counter() - t0) * 1e3
    return result.x, wall_ms, int(result.nit), int(result.nfev), bool(result.success)


def _advance_one_step(
    problem: NMPCProblem,
    state: RobotState,
    x_sol: np.ndarray,
    config: MPCConfig,
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> np.ndarray:
    """Apply the first input, assimilate the executed sample, return the shifted guess."""
    spec = problem.spec
    ddq = x_sol.reshape(spec.horizon, spec.num_joints)
    q_next = state.q + state.dq * spec.dt + 0.5 * ddq[0] * spec.dt**2
    dq_next = state.dq + ddq[0] * spec.dt
    W_exec = compute_stacked_body_regressor(
        model,
        data,
        q_next[None, :],
        dq_next[None, :],
        ddq[0][None, :],
        names.PAYLOAD_BODY,
        site_name=names.FT_SITE,
    )
    state.accumulator.update(W_exec, np.zeros(MEAS_DIM))
    state.q, state.dq = q_next, dq_next
    return np.vstack([ddq[1:], ddq[-1]]).ravel()


def bench_solve(
    problem: NMPCProblem,
    config: MPCConfig,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    rng: np.random.Generator,
    n_trials: int,
    max_iter: int,
    ftol: float,
    cold_start_scale: float = 0.1,
) -> dict[str, Any]:
    """(d) Single-start SLSQP, cold start and warm start (shifted previous solution).

    With `max_iter` small this reports the per-SQP-iteration cost (the number that
    transfers to an RTI-style scheme); with `max_iter` large it reports the cost of
    running the solve to convergence.
    """
    spec = problem.spec
    out: dict[str, Any] = {}
    t_cold = Timing(f"SLSQP cold (H={spec.horizon}, sub={spec.subsample})")
    t_warm = Timing(f"SLSQP warm (H={spec.horizon}, sub={spec.subsample})")
    stats: dict[str, list[float]] = {k: [] for k in ("nit_c", "nfev_c", "nit_w", "nfev_w", "ok_c")}

    for _ in range(n_trials):
        state = _random_state(rng, config, model, data, spec)

        x0 = cold_start_scale * _random_x(rng, spec, config)
        x_sol, ms, nit, nfev, ok = solve_once(problem, state, x0, max_iter, ftol)
        t_cold.samples_ms.append(ms)
        stats["nit_c"].append(nit)
        stats["nfev_c"].append(nfev)
        stats["ok_c"].append(float(ok))

        x_shift = _advance_one_step(problem, state, x_sol, config, model, data)
        _, ms_w, nit_w, nfev_w, _ = solve_once(problem, state, x_shift, max_iter, ftol)
        t_warm.samples_ms.append(ms_w)
        stats["nit_w"].append(nit_w)
        stats["nfev_w"].append(nfev_w)

    out["cold"] = t_cold
    out["warm"] = t_warm
    out["nit_cold_median"] = float(np.median(stats["nit_c"]))
    out["nfev_cold_median"] = float(np.median(stats["nfev_c"]))
    out["nit_warm_median"] = float(np.median(stats["nit_w"]))
    out["nfev_warm_median"] = float(np.median(stats["nfev_w"]))
    out["ms_per_iter_cold"] = float(np.median(np.array(t_cold.samples_ms) / stats["nit_c"]))
    out["ms_per_iter_warm"] = float(np.median(np.array(t_warm.samples_ms) / stats["nit_w"]))
    out["converged_rate_cold"] = float(np.mean(stats["ok_c"]))
    return out


# ----------------------------------------------------------------------
# Report
# ----------------------------------------------------------------------


def _fmt_row(name: str, median: float, p95: float, n: int) -> str:
    return f"| {name} | {median:.3f} | {p95:.3f} | {n} |"


def bench_solver_overhead(
    problem: NMPCProblem,
    config: MPCConfig,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    rng: np.random.Generator,
    n_trials: int,
    n_iter: int = 10,
) -> Timing:
    """SLSQP's own per-iteration cost (QP + constraint finite differences), objective free.

    Replaces the A-optimality objective with a quadratic that supplies its own gradient,
    keeping the same decision-vector size, bounds and constraint callables. This is the
    floor that an analytic-gradient implementation cannot go below: with an exact
    gradient, one SQP iteration costs this overhead plus the objective and gradient
    evaluations themselves.
    """
    spec = problem.spec
    timing = Timing(f"SLSQP overhead only (H={spec.horizon}, n={spec.n_vars})")
    for _ in range(n_trials):
        state = _random_state(rng, config, model, data, spec, n_prior_samples=1)
        center = _random_x(rng, spec, config)
        x0 = 0.1 * _random_x(rng, spec, config)
        constraints = problem.make_constraints(state)

        t0 = time.perf_counter()
        result = minimize(
            lambda x: 0.5 * float((x - center) @ (x - center)),
            x0,
            method="SLSQP",
            jac=lambda x: x - center,
            bounds=problem.bounds(),
            constraints=constraints,
            options={"maxiter": n_iter, "ftol": 1e-12},
        )
        ms = (time.perf_counter() - t0) * 1e3
        timing.samples_ms.append(ms / max(int(result.nit), 1))
    return timing


GRIDS = [(10, 1), (20, 1), (20, 2), (20, 4), (10, 2)]
CONVERGE_GRIDS = [(10, 1), (20, 1), (20, 4)]


def _solve_rows(
    res: dict[str, Any], spec: ProblemSpec, report: dict[str, Any], section: str
) -> list[str]:
    rows: list[str] = []
    for key, nit_key, nfev_key, iter_key in (
        ("cold", "nit_cold_median", "nfev_cold_median", "ms_per_iter_cold"),
        ("warm", "nit_warm_median", "nfev_warm_median", "ms_per_iter_warm"),
    ):
        t: Timing = res[key]
        rows.append(
            f"| {t.name} | {spec.n_vars} | {t.median:.0f} | {t.p95:.0f} | "
            f"{res[nit_key]:.0f} | {res[nfev_key]:.0f} | {res[iter_key]:.0f} | "
            f"{len(t.samples_ms)} |"
        )
        report[section].append(
            {
                "horizon": spec.horizon,
                "subsample": spec.subsample,
                "start": key,
                "n_vars": spec.n_vars,
                "nit_median": res[nit_key],
                "nfev_median": res[nfev_key],
                "ms_per_iter": res[iter_key],
                "converged_rate_cold": res["converged_rate_cold"],
                **t.as_dict(),
            }
        )
    return rows


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--trials", type=int, default=100, help="trials for components (a)-(c)")
    parser.add_argument("--solve-trials", type=int, default=30, help="trials for the (d) solve")
    parser.add_argument("--iter-cap", type=int, default=3, help="SLSQP cap for per-iteration cost")
    parser.add_argument("--converge-trials", type=int, default=5)
    parser.add_argument("--converge-max-iter", type=int, default=100)
    parser.add_argument("--ftol", type=float, default=1e-6)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--skip-converge", action="store_true")
    parser.add_argument("--outdir", type=Path, default=Path("results"))
    args = parser.parse_args()

    model, data = build_ur5e_model(payload_xml=PAYLOAD_XML)
    # build_ur5e_model resets data to the "home" keyframe, which holds the
    # identification start pose.
    config = MPCConfig(q0=DofLayout.from_model(model).arm(data.qpos).copy())
    rng = np.random.default_rng(args.seed)

    threads = "library default" if _N_THREADS == "0" else _N_THREADS
    print(f"BLAS/OpenMP threads: {threads}\n", flush=True)

    report: dict[str, Any] = {
        "timestamp": datetime.now().isoformat(timespec="seconds"),
        "blas_threads": threads,
        "args": vars(args) | {"outdir": str(args.outdir)},
        "components": [],
        "solves_capped": [],
        "solves_converged": [],
    }

    lines: list[str] = [
        "## (a)-(c) Component timing (ms)\n",
        "| component | median | p95 | n |",
        "| --- | --- | --- | --- |",
    ]
    for horizon, subsample in GRIDS:
        spec = ProblemSpec(horizon=horizon, subsample=subsample)
        problem = NMPCProblem(model, data, config, spec)
        timings = bench_components(problem, config, model, data, rng, args.trials)
        for t in timings.values():
            lines.append(_fmt_row(t.name, t.median, t.p95, len(t.samples_ms)))
            report["components"].append({"horizon": horizon, "subsample": subsample, **t.as_dict()})
        lines.append("| | | | |")

    for horizon in (10, 20):
        spec = ProblemSpec(horizon=horizon)
        problem = NMPCProblem(model, data, config, spec)
        t = bench_solver_overhead(problem, config, model, data, rng, args.trials // 5)
        lines.append(_fmt_row(t.name + " [ms/iter]", t.median, t.p95, len(t.samples_ms)))
        report["components"].append({"horizon": horizon, "subsample": 0, **t.as_dict()})
    print("\n".join(lines), flush=True)

    head = [
        f"\n## (d) Cost of {args.iter_cap} SQP iterations, single-start SLSQP (ms)\n",
        "| case | n_vars | median | p95 | nit | nfev | ms/iter | n |",
        "| --- | --- | --- | --- | --- | --- | --- | --- |",
    ]
    lines += head
    print("\n".join(head), flush=True)
    for horizon, subsample in GRIDS:
        spec = ProblemSpec(horizon=horizon, subsample=subsample)
        problem = NMPCProblem(model, data, config, spec)
        res = bench_solve(
            problem,
            config,
            model,
            data,
            rng,
            args.solve_trials,
            args.iter_cap,
            args.ftol,
        )
        rows = _solve_rows(res, spec, report, "solves_capped")
        lines += rows
        print("\n".join(rows), flush=True)

    if not args.skip_converge:
        head = [
            f"\n## (d) Solve to convergence, cap {args.converge_max_iter} iters (ms)\n",
            "| case | n_vars | median | p95 | nit | nfev | ms/iter | n |",
            "| --- | --- | --- | --- | --- | --- | --- | --- |",
        ]
        lines += head
        print("\n".join(head), flush=True)
        for horizon, subsample in CONVERGE_GRIDS:
            spec = ProblemSpec(horizon=horizon, subsample=subsample)
            problem = NMPCProblem(model, data, config, spec)
            res = bench_solve(
                problem,
                config,
                model,
                data,
                rng,
                args.converge_trials,
                args.converge_max_iter,
                args.ftol,
            )
            rows = _solve_rows(res, spec, report, "solves_converged")
            lines += rows
            print("\n".join(rows), flush=True)

    text = "\n".join(lines)
    outdir = args.outdir / f"{datetime.now():%Y%m%d_%H%M%S}_nmpc_timing"
    outdir.mkdir(parents=True, exist_ok=True)
    (outdir / "timing.json").write_text(json.dumps(report, indent=2))
    (outdir / "timing.md").write_text(text + "\n")
    print(f"\nsaved: {outdir}")


if __name__ == "__main__":
    main()
