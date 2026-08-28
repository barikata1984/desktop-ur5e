"""O2 baseline (P4 de-risking T2.3): Swevers-style offline Fourier excitation.

Designs one excitation trajectory per (conservatism level, payload) with the
existing multi-start SLSQP ``ExcitationOptimizer``, replays it on MuJoCo for
``n_seeds`` noise realisations, and reduces every run to the condition-independent
threshold-crossing time of PLAN section 4.4 (sigma_i(t) read from the exact
Woodbury recursion, no estimator in the loop).

Design choices fixed by PLAN_P4_derisking.md:

- Objective: D-optimal (-log det W^T W). Swevers et al. (1997) minimise
  -log det of the Cramer-Rao bound, i.e. D-optimality; condition-number
  minimisation is the earlier Gautier/Otani criterion that the paper supersedes
  and is what B3 uses, so using it here would collide with the B3 condition.
- Constraints: joint position / velocity / acceleration boxes only. Workspace and
  collision constraints stay off because the Stage-1 MPC (B3/P4) only has joint-space
  constraints; adding them to O2 alone would confound the comparison.
- Conservatism: dq_max and ddq_max scaled by 1.0 / 0.7 / 0.4 (mid = 0.7 is the
  primary comparison).
- FT offset co-estimation off (10 parameters).
"""

from __future__ import annotations

import json
import time
from dataclasses import dataclass, replace
from pathlib import Path

import matplotlib

matplotlib.use("Agg")

import matplotlib.pyplot as plt
import numpy as np
import tyro
from scipy.optimize import Bounds

from ur5e_sim.core import names
from ur5e_sim.core.layout import DofLayout
from ur5e_sim.core.model_builder import build_ur5e_model
from ur5e_sim.identification.constraints import JointLimits, _TrajectoryCache
from ur5e_sim.identification.execution import PlaybackConfig, TrajectoryPlayback
from ur5e_sim.identification.io import result_to_trajectory, save_optimization_result
from ur5e_sim.identification.metrics import (
    SENSITIVITY_SCALE_FACTORS,
    ThresholdSpec,
    sigma_time_series,
    time_to_threshold,
)
from ur5e_sim.identification.objective import d_optimal_with_cond
from ur5e_sim.identification.optimizer import (
    ExcitationOptimizer,
    OptimizationResult,
    OptimizerConfig,
    _build_cache_and_constraints_static,
    _compute_fourier_bounds_static,
    _evaluate_margins,
    _execute_restart,
)
from ur5e_sim.identification.regressor import (
    body_inertial_parameters_from_model,
    compute_stacked_body_regressor,
)
from ur5e_sim.trajectories.base import TrajectorySample

_REPO_ROOT = Path(__file__).resolve().parents[1]

# Conservatism levels: scaling applied to the JointLimits velocity/acceleration
# boxes (PLAN section 5-(iii), user-confirmed).
LEVELS: dict[str, float] = {"optimistic": 1.0, "mid": 0.7, "conservative": 0.4}

PAYLOADS: dict[str, str] = {
    "light": "scenes/objects/payload_light.xml",
    "mid": "scenes/objects/payload_mid.xml",
    "heavy": "scenes/objects/payload_heavy.xml",
}

PARAM_NAMES = ("m", "hx", "hy", "hz", "Ixx", "Iyy", "Izz", "Ixy", "Ixz", "Iyz")

# The payload root body is prefixed by MjSpec.attach ("payload_payload_box_mount");
# names.payload_body_name resolves whichever name the compiled model carries. Only
# the ground-truth extraction needs it -- the regressor works off the FT site and
# takes the body name as a label.

# Noise RNG root. The stream depends only on the seed index, never on the payload
# or the conservatism level, so the same seed index means the same noise
# realisation across every condition (paired design, PLAN section 6).
NOISE_ROOT = 20260714


@dataclass
class O2Config:
    """CLI configuration for the O2 baseline sweep."""

    levels: tuple[str, ...] = ("optimistic", "mid", "conservative")
    payloads: tuple[str, ...] = ("light", "mid", "heavy")
    n_seeds: int = 10

    # Trajectory / optimizer (identification_default.yaml values)
    num_harmonics: int = 5
    base_freq: float = 0.2  # one Fourier period = 1 / base_freq = 5 s
    duration: float = 5.0
    fps: float = 100.0
    subsample_factor: int = 5
    n_monte_carlo: int = 20
    max_iter: int = 200
    design_seed: int = 42
    n_workers: int = 10
    # Stage-2 polish: box relaxation factor and iteration budget (see _polish).
    bound_relax: float = 3.0
    polish_max_iter: int = 300

    # Base (100%) limits: the UR5e joint speed limits (pi rad/s for the three
    # proximal joints, 2*pi for the wrists) and 8 rad/s^2, i.e. JointLimits()'s
    # defaults. Levels scale these.
    ddq_max_base: float = 8.0

    # Execution: the periodic trajectory is repeated until max_time so that a run
    # can keep accumulating information past one Fourier period.
    max_time: float = 30.0
    # Measurement noise std per wrench axis, order [tau_x, tau_y, tau_z, f_x, f_y, f_z]
    # (FTSensor returns [torque; force]). Values are the Robotiq FT 300-S signal-noise
    # spec: 0.005 / 0.005 / 0.003 N*m and 0.1 N. Sigma is diag(sigma_wrench^2) and the
    # injected noise uses exactly these std values, so Sigma is known by construction
    # (PLAN section 5-(v)).
    sigma_wrench: tuple[float, ...] = (0.005, 0.005, 0.003, 0.1, 0.1, 0.1)
    # Secondary read-out: a single isotropic std applied to all six axes. Reported
    # alongside the primary result because it inflates the torque-channel noise 20-30x
    # and with it the inertia-parameter uncertainty.
    sigma_isotropic: float = 0.1

    output_dir: str = ""  # default: results/<timestamp>_o2_baseline


def _scaled_limits(scale: float, ddq_max_base: float) -> JointLimits:
    base = JointLimits()
    return JointLimits(
        q_min=base.q_min.copy(),
        q_max=base.q_max.copy(),
        dq_max=base.dq_max * scale,
        ddq_max=np.full(6, ddq_max_base) * scale,
    )


def _repeat_trajectory(traj: TrajectorySample, max_time: float) -> TrajectorySample:
    """Concatenate the periodic trajectory until max_time is covered.

    The windowed Fourier trajectory starts and ends at q0 with zero velocity and
    acceleration, so periods can be chained without a discontinuity. The last
    sample of each period duplicates the first sample of the next one and is
    dropped.
    """
    period = float(traj.time[-1])
    n_rep = max(1, int(round(max_time / period)))
    times, pos, vel, acc = [], [], [], []
    for k in range(n_rep):
        last = None if k == n_rep - 1 else -1
        times.append(traj.time[:last] + k * period)
        pos.append(traj.position[:last])
        vel.append(traj.velocity[:last])
        acc.append(traj.acceleration[:last])
    return TrajectorySample(
        time=np.concatenate(times),
        position=np.concatenate(pos),
        velocity=np.concatenate(vel),
        acceleration=np.concatenate(acc),
    )


def _limit_scale(x: np.ndarray, cache: _TrajectoryCache, limits: JointLimits) -> float:
    """Largest s <= 1 such that s*x satisfies the velocity/acceleration limits.

    The windowed Fourier trajectory is affine in the coefficients (q = q0 + w*osc(x),
    with dq and ddq linear in x), so scaling x by s scales the velocity and
    acceleration profiles by exactly s. The peak-to-limit ratios therefore give the
    exact repair factor.
    """
    sample = cache.get(x)
    dq_peak = np.max(np.abs(sample.velocity), axis=0)
    ddq_peak = np.max(np.abs(sample.acceleration), axis=0)
    ratios = np.concatenate(
        [limits.dq_max / np.maximum(dq_peak, 1e-12), limits.ddq_max / np.maximum(ddq_peak, 1e-12)]
    )
    # A hair below the exact factor: scaling to the limit exactly leaves the
    # constraint margin at +/-1e-16 after the trajectory is rebuilt, which flipped
    # the feasibility test at random across cells.
    return float(min(1.0, np.min(ratios))) * (1.0 - 1e-6)


def _polish(
    cfg: O2Config,
    opt_cfg: OptimizerConfig,
    result: OptimizationResult,
    optimizer: ExcitationOptimizer,
) -> dict:
    """Re-solve from the box-bounded optimum against the exact limits.

    The analytic Fourier bounds are only sufficient, so the stage-1 optimum leaves
    most of the velocity/acceleration envelope unused (46% of ddq_max) and would
    understate what an offline Swevers design achieves -- a weakened baseline that
    would flatter P4. Stage 2 relaxes the box by ``bound_relax`` and restores the
    exact velocity/acceleration constraints, warm-started from the stage-1 optimum,
    which is strictly feasible for them.

    SLSQP nonetheless terminates marginally infeasible on most cells (margins down
    to -0.01 rad/s^2 on a 5.6 rad/s^2 limit), so the polished coefficients are
    rescaled by the exact repair factor of _limit_scale, which restores feasibility
    at a small cost in information. The repaired design replaces the stage-1 one
    only when it still improves the D-optimal objective.
    """
    model, data = optimizer.model, optimizer.data
    polish_cfg = replace(
        opt_cfg,
        enable_velocity_constraint=True,
        enable_acceleration_constraint=True,
        max_iter_per_start=cfg.polish_max_iter,
    )
    cache, constraints = _build_cache_and_constraints_static(polish_cfg, model, data)
    box = _compute_fourier_bounds_static(polish_cfg)
    bounds = Bounds(lb=box.lb * cfg.bound_relax, ub=box.ub * cfg.bound_relax)

    def d_opt(x: np.ndarray) -> float:
        value, _ = d_optimal_with_cond(
            x,
            cache,
            model,
            data,
            names.payload_body_name(model),
            opt_cfg.subsample_factor,
            with_ft_offset=False,
            column_scale=False,
            site_name=names.FT_SITE,
        )
        return float(value)

    d_before = d_opt(result.x_opt)
    rr = _execute_restart(result.x_opt, 0, polish_cfg, cache, constraints, bounds, model, data)

    scale = _limit_scale(rr.x, cache, opt_cfg.joint_limits)
    x_polished = scale * rr.x
    d_after = d_opt(x_polished)
    margins = _evaluate_margins(x_polished, constraints)
    feasible = all(v >= 0 for v in margins.values())
    accepted = bool(feasible and d_after < d_before)

    if accepted:
        n = opt_cfg.num_joints * opt_cfg.num_harmonics
        result.x_opt = x_polished
        result.a_opt = x_polished[:n].reshape(opt_cfg.num_joints, opt_cfg.num_harmonics)
        result.b_opt = x_polished[n:].reshape(opt_cfg.num_joints, opt_cfg.num_harmonics)
        _, result.condition_number = d_optimal_with_cond(
            x_polished,
            cache,
            model,
            data,
            names.payload_body_name(model),
            opt_cfg.subsample_factor,
            with_ft_offset=False,
            column_scale=False,
            site_name=names.FT_SITE,
        )
        result.constraint_margins = margins
        result.feasible = feasible
        result.trajectory_stats = optimizer._compute_trajectory_stats(x_polished, cache)

    return {
        "accepted": accepted,
        "d_opt_before": d_before,
        "d_opt_slsqp": float(rr.fun),
        "d_opt_after_repair": d_after,
        "repair_scale": scale,
        "feasible": feasible,
        "constraint_margin": float(min(margins.values())),
        "bound_relax": cfg.bound_relax,
        "wall_time_s": rr.wall_time,
    }


def design(cfg: O2Config, level: str, payload: str) -> tuple[OptimizationResult, dict]:
    """Optimize one excitation trajectory for a (level, payload) cell."""
    payload_xml = PAYLOADS[payload]
    model, data = build_ur5e_model(payload_xml=payload_xml)
    q0 = DofLayout.from_model(model).arm(data.qpos).copy()

    limits = _scaled_limits(LEVELS[level], cfg.ddq_max_base)
    opt_cfg = OptimizerConfig(
        num_joints=6,
        num_harmonics=cfg.num_harmonics,
        base_freq=cfg.base_freq,
        duration=cfg.duration,
        fps=cfg.fps,
        q0=q0,
        subsample_factor=cfg.subsample_factor,
        n_monte_carlo=cfg.n_monte_carlo,
        max_iter_per_start=cfg.max_iter,
        objective_type="d_optimal",
        seed=cfg.design_seed,
        joint_limits=limits,
        # Joint-space boxes only: no workspace, payload-workspace, collision or
        # EE-velocity constraint (see module docstring).
        workspace_config=None,
        payload_workspace_config=None,
        collision_config=None,
        ee_velocity_config=None,
        # The D-optimal criterion is unbounded in the trajectory amplitude (more
        # motion always means more information), so it drives the coefficients
        # outward until a constraint stops it. With the velocity/acceleration
        # limits expressed as aggregated min-over-samples inequality constraints,
        # SLSQP returned violating iterates on all 20 restarts. The analytic
        # Fourier bounds turn the same limits into hard box bounds on the
        # coefficients, which the solver cannot leave, so every restart is
        # feasible by construction. The bounds are sufficient (triangle
        # inequality) hence conservative, but they scale linearly with the
        # limits, so the 100/70/40% level semantics are preserved.
        # (enable_acceleration_constraint also switches the ddq term of the
        # Fourier bound on; the resulting nonlinear constraint is then redundant
        # but serves as a check that the bound really held.)
        enable_velocity_constraint=False,
        enable_acceleration_constraint=True,
        use_fourier_bounds=True,
        with_ft_offset=False,
        # D-optimality is defined on the physical Fisher information; the
        # trajectory-dependent column normalisation would turn -log det(W^T W)
        # into a scale-free criterion instead.
        column_scale=False,
        n_workers=cfg.n_workers,
        payload_xml=payload_xml,
    )

    t0 = time.perf_counter()
    optimizer = ExcitationOptimizer(config=opt_cfg, model=model, data=data)
    result = optimizer.optimize()
    polish_info = _polish(cfg, opt_cfg, result, optimizer)
    design_time = time.perf_counter() - t0

    # Direct feasibility check against the true (unscaled-by-the-bound) limits:
    # the Fourier box bounds are only sufficient, so the realised peaks are what
    # matters. Utilisation says how much of the allowed envelope is used.
    stats = result.trajectory_stats
    dq_peak = float(np.max(np.abs(np.asarray(stats["dq_per_joint_max"])) / limits.dq_max))
    ddq_peak = float(np.max(np.abs(np.asarray(stats["ddq_per_joint_max"])) / limits.ddq_max))
    limits_ok = dq_peak <= 1.0 and ddq_peak <= 1.0

    info = {
        "polish": polish_info,
        "level": level,
        "level_scale": LEVELS[level],
        "payload": payload,
        "dq_max": limits.dq_max.tolist(),
        "ddq_max": limits.ddq_max.tolist(),
        "condition_number": result.condition_number,
        "feasible": bool(result.feasible) and limits_ok,
        "limits_feasible": limits_ok,
        "dq_utilisation": dq_peak,
        "ddq_utilisation": ddq_peak,
        "constraint_margins": result.constraint_margins,
        "trajectory_stats": stats,
        "design_wall_time_s": design_time,
        "n_restarts": result.n_restarts,
    }
    return result, info


def run_cell(
    cfg: O2Config,
    level: str,
    payload: str,
    result: OptimizationResult,
    feasible: bool,
    out_dir: Path,
) -> tuple[list[dict], dict]:
    """Replay one designed trajectory for n_seeds and reduce it to sigma_i(t)."""
    payload_xml = PAYLOADS[payload]
    model, data = build_ur5e_model(payload_xml=payload_xml)
    payload_body = names.payload_body_name(model)
    phi_true = body_inertial_parameters_from_model(model, payload_body).to_vector()

    traj = _repeat_trajectory(result_to_trajectory(result), cfg.max_time)
    # "analytic" gives the payload's own rigid-body wrench W_k phi, which is the
    # measurement model the regressor assumes. The FT sensor reading cannot be
    # used as y here: it also carries the gripper's inertial wrench and, because
    # the Stage-1 design has no collision constraint, gripper-table contact forces
    # of order 10^3 N (see the report). Noise is added below rather than by the
    # playback so that the injected covariance matches Sigma axis by axis.
    playback = TrajectoryPlayback(
        model,
        data,
        PlaybackConfig(use_pd_control=False, wrench_source="analytic"),
    )
    buf = playback.execute(traj, rng=None).to_arrays()
    timestamps, q, dq, ddq = buf["timestamp"], buf["q"], buf["dq"], buf["ddq"]
    y_clean = buf["wrench"]

    # W_k sequence (T, 6, 10). Open-loop playback imposes the desired states, so
    # W_k carries no noise and does not depend on the seed: the covariance
    # recursion depends on {W_k} and Sigma only, never on the observations, so
    # sigma_i(t) is one curve per cell and the seeds enter only through y (kept
    # for a later RTLS cross-check).
    stacked = compute_stacked_body_regressor(
        model, data, q, dq, ddq, payload_body, subsample_factor=1, site_name=names.FT_SITE
    )
    W_seq = stacked.reshape(len(timestamps), 6, 10)

    sigma_wrench = np.asarray(cfg.sigma_wrench, dtype=np.float64)
    wrenches = np.stack(
        [
            y_clean
            + np.random.default_rng([NOISE_ROOT, seed]).normal(0.0, sigma_wrench, y_clean.shape)
            for seed in range(cfg.n_seeds)
        ]
    )

    sigma_noise = sigma_wrench**2  # Sigma = diag(sigma^2), wrench order [torque; force]
    sigma_series = sigma_time_series(W_seq, timestamps, sigma_noise)
    # Secondary read-out under the isotropic Sigma of PLAN section 5-(v).
    sigma_series_iso = sigma_time_series(W_seq, timestamps, np.full(6, cfg.sigma_isotropic**2))

    rows: list[dict] = []
    for seed in range(cfg.n_seeds):
        row: dict = {
            "condition": "O2",
            "level": level,
            "level_scale": LEVELS[level],
            "payload": payload,
            "seed": seed,
            "condition_number": result.condition_number,
            "feasible": feasible,
        }
        for s in SENSITIVITY_SCALE_FACTORS:
            spec = ThresholdSpec(scale_factor=s)
            crossing = time_to_threshold(sigma_series, timestamps, spec.absolute(phi_true))
            tag = "t_threshold" if s == 1.0 else f"t_threshold_x{s:g}"
            row[tag] = crossing.time
            row[f"censored{'' if s == 1.0 else f'_x{s:g}'}"] = crossing.censored
        iso = time_to_threshold(sigma_series_iso, timestamps, ThresholdSpec().absolute(phi_true))
        row["t_threshold_isotropic"] = iso.time
        row["censored_isotropic"] = iso.censored
        rows.append(row)

    np.savez_compressed(
        out_dir / f"run_{level}_{payload}.npz",
        timestamps=timestamps,
        W_seq=W_seq,
        sigma_series=sigma_series,
        sigma_series_isotropic=sigma_series_iso,
        phi_true=phi_true,
        thresholds=ThresholdSpec().absolute(phi_true),
        sigma_noise=sigma_noise,
        wrench=wrenches,  # (n_seeds, T, 6): noisy measurements, kept for RTLS reference
        wrench_clean=y_clean,
        q=q,
        dq=dq,
        ddq=ddq,
    )

    cell = {
        "phi_true": phi_true.tolist(),
        "thresholds": ThresholdSpec().absolute(phi_true).tolist(),
        "sigma_final": sigma_series[-1].tolist(),
        "sigma_final_isotropic": sigma_series_iso[-1].tolist(),
        "n_samples": int(len(timestamps)),
        "t_end": float(timestamps[-1]),
    }
    return rows, cell


def plot_results(cfg: O2Config, out_dir: Path, rows: list[dict]) -> None:
    colors = {"optimistic": "tab:green", "mid": "tab:blue", "conservative": "tab:red"}

    # (1) Worst-parameter sigma/threshold ratio over time, one panel per payload.
    fig, axes = plt.subplots(1, len(cfg.payloads), figsize=(5 * len(cfg.payloads), 4), sharey=True)
    axes = np.atleast_1d(axes)
    for ax, payload in zip(axes, cfg.payloads, strict=True):
        for level in cfg.levels:
            d = np.load(out_dir / f"run_{level}_{payload}.npz")
            ratio = np.max(d["sigma_series"] / d["thresholds"], axis=1)
            ax.plot(
                d["timestamps"],
                ratio,
                color=colors[level],
                label=f"{level} ({LEVELS[level]:.0%})",
            )
        ax.axhline(1.0, color="k", ls="--", lw=1, label="threshold")
        ax.set_yscale("log")
        ax.set_xlabel("time [s]")
        ax.set_title(f"payload: {payload}")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel(r"$\max_i\ \sigma_i(t)\,/\,\mathrm{threshold}_i$  [-]")
    axes[-1].legend(fontsize=8)
    fig.suptitle("O2 baseline: worst-parameter uncertainty vs threshold")
    fig.tight_layout()
    fig.savefig(out_dir / "sigma_ratio_curves.png", dpi=150)
    plt.close(fig)

    # (2) Per-parameter sigma_i(t) for the mid conservatism level.
    if "mid" in cfg.levels:
        fig, axes = plt.subplots(
            1, len(cfg.payloads), figsize=(5 * len(cfg.payloads), 4), sharey=True
        )
        axes = np.atleast_1d(axes)
        cmap = plt.get_cmap("tab10")
        for ax, payload in zip(axes, cfg.payloads, strict=True):
            d = np.load(out_dir / f"run_mid_{payload}.npz")
            for i, pname in enumerate(PARAM_NAMES):
                ax.plot(
                    d["timestamps"],
                    d["sigma_series"][:, i] / d["thresholds"][i],
                    color=cmap(i % 10),
                    lw=1.2,
                    label=pname,
                )
            ax.axhline(1.0, color="k", ls="--", lw=1)
            ax.set_yscale("log")
            ax.set_xlabel("time [s]")
            ax.set_title(f"payload: {payload}")
            ax.grid(alpha=0.3)
        axes[0].set_ylabel(r"$\sigma_i(t)\,/\,\mathrm{threshold}_i$  [-]")
        axes[-1].legend(fontsize=7, ncol=2)
        fig.suptitle("O2 mid level (70%): per-parameter uncertainty vs threshold")
        fig.tight_layout()
        fig.savefig(out_dir / "sigma_per_parameter_mid.png", dpi=150)
        plt.close(fig)

    # (3) Threshold-crossing times. Censored runs are drawn at the simulation cap.
    fig, ax = plt.subplots(figsize=(7, 4))
    width = 0.25
    x = np.arange(len(cfg.payloads))
    for j, level in enumerate(cfg.levels):
        times, censored = [], []
        for payload in cfg.payloads:
            r = next(r for r in rows if r["level"] == level and r["payload"] == payload)
            times.append(cfg.max_time if r["censored"] else r["t_threshold"])
            censored.append(r["censored"])
        bars = ax.bar(
            x + (j - 1) * width,
            times,
            width,
            color=colors[level],
            label=f"{level} ({LEVELS[level]:.0%})",
        )
        for b, c in zip(bars, censored, strict=True):
            if c:
                ax.text(
                    b.get_x() + b.get_width() / 2,
                    b.get_height(),
                    "censored",
                    ha="center",
                    va="bottom",
                    fontsize=7,
                    rotation=90,
                )
    ax.axhline(cfg.max_time, color="k", ls=":", lw=1, label=f"sim cap ({cfg.max_time:g} s)")
    ax.set_xticks(x, list(cfg.payloads))
    ax.set_xlabel("payload")
    ax.set_ylabel("threshold-crossing time [s]")
    ax.set_title("O2 baseline: time until all 10 parameters meet their thresholds")
    ax.legend(fontsize=8)
    ax.grid(axis="y", alpha=0.3)
    fig.tight_layout()
    fig.savefig(out_dir / "threshold_times.png", dpi=150)
    plt.close(fig)


def main() -> None:
    cfg = tyro.cli(O2Config)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    out_dir = Path(cfg.output_dir or _REPO_ROOT / "results" / f"{stamp}_o2_baseline")
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f"Output: {out_dir}", flush=True)

    rows: list[dict] = []
    cells: dict[str, dict] = {}
    t_start = time.perf_counter()

    for level in cfg.levels:
        for payload in cfg.payloads:
            print(f"\n=== {level} ({LEVELS[level]:.0%}) x {payload} ===", flush=True)
            result, info = design(cfg, level, payload)
            save_optimization_result(result, out_dir / f"opt_{level}_{payload}.json")
            cell_rows, cell = run_cell(cfg, level, payload, result, info["feasible"], out_dir)
            rows.extend(cell_rows)
            cells[f"{level}/{payload}"] = {**info, **cell}
            r0 = cell_rows[0]
            t_str = "censored" if r0["censored"] else f"{r0['t_threshold']:.2f} s"
            print(
                f"  cond={info['condition_number']:.2f}  feasible={info['feasible']}  "
                f"design={info['design_wall_time_s']:.0f}s  t_threshold={t_str}",
                flush=True,
            )

    total = time.perf_counter() - t_start
    (out_dir / "threshold_times.json").write_text(json.dumps(rows, indent=2))
    (out_dir / "cells.json").write_text(json.dumps(cells, indent=2))
    (out_dir / "config.json").write_text(
        json.dumps(
            {
                **{k: list(v) if isinstance(v, tuple) else v for k, v in vars(cfg).items()},
                "objective": "d_optimal (-log det W^T W, no column scaling)",
                "constraints": "joint position/velocity/acceleration boxes only",
                "sigma": (
                    f"Sigma = diag({list(cfg.sigma_wrench)})^2, wrench order [torque; force]; "
                    "injected noise uses the same std per axis"
                ),
                "noise_rng": f"default_rng([{NOISE_ROOT}, seed]); shared across all conditions",
                "total_wall_time_s": total,
            },
            indent=2,
        )
    )

    header = (
        "level,payload,seed,t_threshold,censored,t_threshold_x0.5,t_threshold_x1.5,"
        "t_threshold_isotropic,condition_number,feasible"
    )
    lines = [header] + [
        f"{r['level']},{r['payload']},{r['seed']},{r['t_threshold']},{int(r['censored'])},"
        f"{r['t_threshold_x0.5']},{r['t_threshold_x1.5']},{r['t_threshold_isotropic']},"
        f"{r['condition_number']:.4f},{int(r['feasible'])}"
        for r in rows
    ]
    (out_dir / "threshold_times.csv").write_text("\n".join(lines) + "\n")

    plot_results(cfg, out_dir, rows)
    print(f"\nDone in {total / 60:.1f} min -> {out_dir}", flush=True)


if __name__ == "__main__":
    main()
