"""CasADi + Ipopt prototype for the P4 reduced excitation NMPC (T1.4, timing reference).

Self-contained throwaway prototype, not production code. It answers one question:
is a 100 ms / 10 Hz replan budget in reach for the P4 problem size (joint-acceleration
input, 6 DoF, 10-20 steps) with CasADi + Ipopt?

The regressor W_k (6x10, theta-independent) is built symbolically: the UR5e joint chain
plus the fixed FT-site offset is propagated with Featherstone spatial recursions in
[angular; linear] order, matching ``identification/regressor.py`` /
``identification/sampling.py``. Gravity enters through the base spatial acceleration
a_0 = [0; -g], which reproduces MuJoCo's proper-acceleration convention (cacc[world] = -g).
MuJoCo is used only once, offline, to read the fixed link transforms out of the compiled
model; it is never called inside the NLP.

The cost is the accumulated A-optimality Tr(P_k) over the horizon, propagated with the
exact Woodbury recursion (6x6 solve per step, never an explicit inverse), plus input
regularization. Constraints are joint position / velocity / acceleration boxes only.

Usage:
    pixi run python scripts/prototype_casadi_nmpc.py --verify --bench
"""

from __future__ import annotations

import os

# The NLP is small (60-120 variables); the BLAS/OpenMP pools underneath Ipopt and CasADi
# spin far more than they gain and cost roughly 6x in wall time here. Must precede the
# numpy / casadi imports.
for _var in (
    "OMP_NUM_THREADS",
    "OPENBLAS_NUM_THREADS",
    "MKL_NUM_THREADS",
    "NUMEXPR_NUM_THREADS",
):
    os.environ.setdefault(_var, "1")

import argparse  # noqa: E402
import time  # noqa: E402
from dataclasses import dataclass  # noqa: E402

import casadi as ca  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

from ur5e_sim.core.model_builder import build_ur5e_model  # noqa: E402
from ur5e_sim.identification.fim import FIMAccumulator, FIMConfig  # noqa: E402
from ur5e_sim.identification.regressor import sample_body_regressor  # noqa: E402
from ur5e_sim.identification.sampling import set_model_state  # noqa: E402

FT_SITE = "ft300s_ft_sensor"
PAYLOAD_BODY = "payload_box_mount"
N_ARM_JOINTS = 6
GRAVITY = np.array([0.0, 0.0, -9.81])

# Joint boxes (rad, rad/s, rad/s^2). Elbow is the only one with a tighter range.
Q_MIN = np.array([-2 * np.pi, -2 * np.pi, -np.pi, -2 * np.pi, -2 * np.pi, -2 * np.pi])
Q_MAX = -Q_MIN
DQ_MAX = np.full(N_ARM_JOINTS, 1.5)
DDQ_MAX = np.full(N_ARM_JOINTS, 8.0)


# ----------------------------------------------------------------------------
# Kinematic chain extraction (offline, MuJoCo only here)
# ----------------------------------------------------------------------------


@dataclass
class Link:
    """One fixed parent->child transform, optionally followed by a revolute joint."""

    pos: np.ndarray  # (3,) child origin in parent frame
    rot: np.ndarray  # (3, 3) child axes in parent frame (zero joint angle)
    axis: np.ndarray | None  # (3,) revolute axis in child frame, None if fixed


def _quat_to_rot(q: np.ndarray) -> np.ndarray:
    rot = np.zeros(9)
    mujoco.mju_quat2Mat(rot, np.asarray(q, dtype=np.float64))
    return rot.reshape(3, 3)


def extract_chain(model: mujoco.MjModel) -> list[Link]:
    """Chain of links from world down to the FT sensor site frame."""
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, FT_SITE)
    if site_id < 0:
        raise ValueError(f"site {FT_SITE} not found")

    body_path: list[int] = []
    body = int(model.site_bodyid[site_id])
    while body != 0:
        body_path.append(body)
        body = int(model.body_parentid[body])
    body_path.reverse()

    links: list[Link] = []
    for bid in body_path:
        jnt_ids = [
            j for j in range(model.njnt) if int(model.jnt_bodyid[j]) == bid and j < N_ARM_JOINTS
        ]
        if len(jnt_ids) > 1:
            raise ValueError(f"body {bid} carries multiple arm joints")
        axis = None
        if jnt_ids:
            j = jnt_ids[0]
            if int(model.jnt_type[j]) != int(mujoco.mjtJoint.mjJNT_HINGE):
                raise ValueError("only hinge joints are supported")
            if not np.allclose(model.jnt_pos[j], 0.0):
                raise ValueError("joint anchor offset is not supported")
            axis = np.array(model.jnt_axis[j], dtype=np.float64)
        links.append(
            Link(
                pos=np.array(model.body_pos[bid], dtype=np.float64),
                rot=_quat_to_rot(model.body_quat[bid]),
                axis=axis,
            )
        )

    # Final fixed hop from the FT body frame into the site frame.
    links.append(
        Link(
            pos=np.array(model.site_pos[site_id], dtype=np.float64),
            rot=_quat_to_rot(model.site_quat[site_id]),
            axis=None,
        )
    )
    return links


# ----------------------------------------------------------------------------
# Symbolic regressor
# ----------------------------------------------------------------------------


def _skew(v):
    return ca.vertcat(
        ca.horzcat(0, -v[2], v[1]),
        ca.horzcat(v[2], 0, -v[0]),
        ca.horzcat(-v[1], v[0], 0),
    )


def _axis_rotation(axis: np.ndarray, angle):
    """Rodrigues rotation about a unit axis (constant) by a symbolic angle."""
    k = _skew(ca.DM(axis))
    return ca.DM.eye(3) + ca.sin(angle) * k + (1 - ca.cos(angle)) * (k @ k)


def _motion_transform(rot, pos):
    """Featherstone motion transform parent -> child, [angular; linear] order."""
    rt = rot.T
    return ca.vertcat(
        ca.horzcat(rt, ca.DM.zeros(3, 3)),
        ca.horzcat(-rt @ _skew(pos), rt),
    )


def _motion_cross(v):
    w, u = v[:3], v[3:]
    return ca.vertcat(
        ca.horzcat(_skew(w), ca.DM.zeros(3, 3)),
        ca.horzcat(_skew(u), _skew(w)),
    )


def _force_cross(v):
    w, u = v[:3], v[3:]
    return ca.vertcat(
        ca.horzcat(_skew(w), _skew(u)),
        ca.horzcat(ca.DM.zeros(3, 3), _skew(w)),
    )


def _spatial_inertia(param):
    """6x6 spatial inertia from [m, hx, hy, hz, ixx, iyy, izz, ixy, ixz, iyz]."""
    m = param[0]
    h = param[1:4]
    ixx, iyy, izz, ixy, ixz, iyz = (param[i] for i in range(4, 10))
    inertia = ca.vertcat(
        ca.horzcat(ixx, ixy, ixz),
        ca.horzcat(ixy, iyy, iyz),
        ca.horzcat(ixz, iyz, izz),
    )
    return ca.vertcat(
        ca.horzcat(inertia, _skew(h)),
        ca.horzcat(-_skew(h), m * ca.DM.eye(3)),
    )


def site_spatial_motion(links: list[Link], q, dq, ddq):
    """Spatial velocity and acceleration of the FT site, expressed in the site frame.

    Gravity is folded into a_0 so the result is the proper (gravity-inclusive)
    spatial acceleration, matching what ``sampling.py`` reads out of MuJoCo.
    """
    v = ca.SX.zeros(6)
    a = ca.vertcat(ca.SX.zeros(3), ca.DM(-GRAVITY))

    j = 0
    for link in links:
        if link.axis is None:
            rot = ca.DM(link.rot)
        else:
            rot = ca.DM(link.rot) @ _axis_rotation(link.axis, q[j])
        x = _motion_transform(rot, ca.DM(link.pos))

        v = x @ v
        a = x @ a

        if link.axis is not None:
            s = ca.vertcat(ca.DM(link.axis), ca.DM.zeros(3))
            vj = s * dq[j]
            v = v + vj
            a = a + s * ddq[j] + _motion_cross(v) @ vj
            j += 1

    return v, a


def symbolic_regressor(links: list[Link], q, dq, ddq):
    """6x10 theta-independent wrench regressor at the FT site."""
    v, a = site_spatial_motion(links, q, dq, ddq)
    cross_f = _force_cross(v)
    cols = []
    for i in range(10):
        basis = np.zeros(10)
        basis[i] = 1.0
        inertia = _spatial_inertia(ca.DM(basis))
        cols.append(inertia @ a + cross_f @ (inertia @ v))
    return ca.horzcat(*cols)


# ----------------------------------------------------------------------------
# Verification against the numerical (MuJoCo-based) regressor
# ----------------------------------------------------------------------------


def verify_regressor(links: list[Link], model, data, n_trials: int = 5, seed: int = 0) -> float:
    q_s, dq_s, ddq_s = ca.SX.sym("q", 6), ca.SX.sym("dq", 6), ca.SX.sym("ddq", 6)
    w_fun = ca.Function("W", [q_s, dq_s, ddq_s], [symbolic_regressor(links, q_s, dq_s, ddq_s)])

    rng = np.random.default_rng(seed)
    worst = 0.0
    print("\n=== Symbolic regressor vs MuJoCo numerical regressor ===")
    for t in range(n_trials):
        q = rng.uniform(-1.5, 1.5, N_ARM_JOINTS)
        dq = rng.uniform(-1.0, 1.0, N_ARM_JOINTS)
        ddq = rng.uniform(-3.0, 3.0, N_ARM_JOINTS)

        qpos = np.zeros(model.nq)
        qvel = np.zeros(model.nv)
        qacc = np.zeros(model.nv)
        qpos[:N_ARM_JOINTS] = q
        qvel[:N_ARM_JOINTS] = dq
        qacc[:N_ARM_JOINTS] = ddq
        set_model_state(model, data, qpos, qvel, qacc, compute_kinematics=True)
        w_num = sample_body_regressor(model, data, PAYLOAD_BODY, FT_SITE).regressor

        w_sym = np.array(w_fun(q, dq, ddq))
        rel = np.linalg.norm(w_sym - w_num) / max(np.linalg.norm(w_num), 1e-12)
        worst = max(worst, rel)
        print(f"  trial {t}: ||W_sym - W_num||_F / ||W_num||_F = {rel:.3e}")
    print(f"  worst relative error: {worst:.3e}")
    return worst


# ----------------------------------------------------------------------------
# NMPC
# ----------------------------------------------------------------------------


def make_step_function(links: list[Link], dt: float, sigma: np.ndarray) -> ca.Function:
    """One horizon step as a compact SX Function, called from the MX-level NLP.

    Expanding the full kinematic chain plus the Woodbury update inline for every
    horizon step blows up the SX graph (the NLP then takes minutes to construct).
    Wrapping the step in a Function keeps the NLP graph to N call nodes and lets
    CasADi reuse one derivative routine for all of them.

    Inputs:  q, dq, u (6 each), vec(P) (100).
    Outputs: Tr(P_next), vec(P_next), q_next, dq_next.
    """
    q = ca.SX.sym("q", N_ARM_JOINTS)
    dq = ca.SX.sym("dq", N_ARM_JOINTS)
    u = ca.SX.sym("u", N_ARM_JOINTS)
    p_vec = ca.SX.sym("p", 100)
    p_cov = ca.reshape(p_vec, 10, 10)

    w = symbolic_regressor(links, q, dq, u)
    wp = w @ p_cov  # (6, 10)
    s = ca.DM(sigma) + wp @ w.T  # (6, 6), SPD
    trace_next = ca.trace(p_cov) - ca.trace(ca.solve(s, wp @ wp.T))
    p_next = p_cov - wp.T @ ca.solve(s, wp)
    p_next = 0.5 * (p_next + p_next.T)

    q_next = q + dt * dq + 0.5 * dt**2 * u
    dq_next = dq + dt * u

    return ca.Function(
        "step",
        [q, dq, u, p_vec],
        [trace_next, ca.reshape(p_next, 100, 1), q_next, dq_next],
        ["q", "dq", "u", "p"],
        ["trace_next", "p_next", "q_next", "dq_next"],
    )


def make_info_step_function(links: list[Link], dt: float, sigma: np.ndarray) -> ca.Function:
    """One horizon step in information form: the additive update W^T Sigma^-1 W.

    Equivalent to the Woodbury recursion at the horizon end (Tr(P_N) = Tr(F_N^-1)) but
    the horizon cost becomes a *sum* of terms that each depend only on the local state,
    instead of a deep nonlinear composition. That difference dominates the Hessian cost.
    """
    q = ca.SX.sym("q", N_ARM_JOINTS)
    dq = ca.SX.sym("dq", N_ARM_JOINTS)
    u = ca.SX.sym("u", N_ARM_JOINTS)

    w = symbolic_regressor(links, q, dq, u)
    d_info = w.T @ ca.DM(np.linalg.inv(sigma)) @ w  # (10, 10)

    q_next = q + dt * dq + 0.5 * dt**2 * u
    dq_next = dq + dt * u

    return ca.Function(
        "info_step",
        [q, dq, u],
        [ca.reshape(d_info, 100, 1), q_next, dq_next],
        ["q", "dq", "u"],
        ["d_info", "q_next", "dq_next"],
    )


def build_nmpc(
    links: list[Link],
    horizon: int,
    dt: float,
    sigma: np.ndarray,
    input_weight: float,
    transcription: str,
    cost_form: str = "woodbury",
    hessian: str = "exact",
    expand: bool = False,
    jit: bool = False,
    print_level: int = 0,
) -> tuple[ca.Function, dict]:
    """Single- or multiple-shooting NLP for the accumulated A-optimality cost."""
    step = (
        make_step_function(links, dt, sigma)
        if cost_form == "woodbury"
        else make_info_step_function(links, dt, sigma)
    )

    u = ca.MX.sym("u", N_ARM_JOINTS, horizon)
    q0 = ca.MX.sym("q0", N_ARM_JOINTS)
    dq0 = ca.MX.sym("dq0", N_ARM_JOINTS)
    p0_vec = ca.MX.sym("p0", 100)
    f0_vec = ca.MX.sym("f0", 100)  # F_0 = P_0^{-1}, inverted numerically by the caller
    trace_p0 = ca.MX.sym("trace_p0")
    p_cov = p0_vec
    info = f0_vec

    g: list = []
    lbg: list[np.ndarray] = []
    ubg: list[np.ndarray] = []

    if transcription == "multiple":
        xs = ca.MX.sym("x", 2 * N_ARM_JOINTS, horizon)  # states at k = 1..horizon
        decision = ca.vertcat(ca.vec(u), ca.vec(xs))
        lbx = np.concatenate(
            [
                np.tile(-DDQ_MAX, horizon),
                np.tile(np.concatenate([Q_MIN, -DQ_MAX]), horizon),
            ]
        )
        ubx = np.concatenate(
            [
                np.tile(DDQ_MAX, horizon),
                np.tile(np.concatenate([Q_MAX, DQ_MAX]), horizon),
            ]
        )
    else:
        decision = ca.vec(u)
        lbx = np.tile(-DDQ_MAX, horizon)
        ubx = np.tile(DDQ_MAX, horizon)

    q_k, dq_k = q0, dq0
    cost = 0.0
    for k in range(horizon):
        u_k = u[:, k]
        if cost_form == "woodbury":
            out = step(q=q_k, dq=dq_k, u=u_k, p=p_cov)
            p_cov = out["p_next"]
            cost += out["trace_next"] / trace_p0  # running accumulated A-optimality
        else:
            out = step(q=q_k, dq=dq_k, u=u_k)
            info = info + out["d_info"]

        cost += input_weight * ca.sumsqr(u_k)
        q_next, dq_next = out["q_next"], out["dq_next"]

        if transcription == "multiple":
            x_k = xs[:, k]
            g.append(ca.vertcat(q_next, dq_next) - x_k)
            lbg.append(np.zeros(2 * N_ARM_JOINTS))
            ubg.append(np.zeros(2 * N_ARM_JOINTS))
            q_k, dq_k = x_k[:N_ARM_JOINTS], x_k[N_ARM_JOINTS:]
        else:
            # Boxes on the rolled-out states become (affine) inequality constraints.
            g.append(ca.vertcat(q_next, dq_next))
            lbg.append(np.concatenate([Q_MIN, -DQ_MAX]))
            ubg.append(np.concatenate([Q_MAX, DQ_MAX]))
            q_k, dq_k = q_next, dq_next

    if cost_form == "information":
        # Terminal A-optimality Tr(P_N) = Tr(F_N^{-1}), equivalent to the Woodbury endpoint.
        # Kept as an SX Function so the whole NLP stays SX-expandable.
        f_sx = ca.SX.sym("f", 100)
        trace_inv = ca.Function(
            "trace_inv",
            [f_sx],
            [ca.trace(ca.solve(ca.reshape(f_sx, 10, 10), ca.SX.eye(10)))],
        )
        cost += trace_inv(info) / trace_p0

    params = ca.vertcat(q0, dq0, p0_vec, f0_vec, trace_p0)
    nlp = {"x": decision, "f": cost, "g": ca.vertcat(*g), "p": params}
    opts = {
        "ipopt.print_level": print_level,
        "ipopt.sb": "yes",
        "ipopt.max_iter": 200,
        "ipopt.tol": 1e-6,
        "ipopt.hessian_approximation": hessian,
        "ipopt.warm_start_init_point": "yes",
        "print_time": False,
        "expand": expand,
    }
    if jit:
        opts |= {
            "jit": True,
            "jit_temp_suffix": False,
            "compiler": "shell",
            "jit_options": {"flags": ["-O2"], "verbose": False},
        }
    solver = ca.nlpsol("nmpc", "ipopt", nlp, opts)
    bounds = {
        "lbx": lbx,
        "ubx": ubx,
        "lbg": np.concatenate(lbg),
        "ubg": np.concatenate(ubg),
        "nx": int(decision.shape[0]),
        "ng": int(ca.vertcat(*g).shape[0]),
    }
    return solver, bounds


def make_regressor_function(links: list[Link]) -> ca.Function:
    q_s, dq_s, ddq_s = ca.SX.sym("q", 6), ca.SX.sym("dq", 6), ca.SX.sym("ddq", 6)
    return ca.Function("W", [q_s, dq_s, ddq_s], [symbolic_regressor(links, q_s, dq_s, ddq_s)])


def warm_accumulator(
    links: list[Link], sigma: np.ndarray, n_warmup: int, seed: int
) -> FIMAccumulator:
    """A realistic mid-trajectory P_0: the prior assimilated over some random samples."""
    w_fun = make_regressor_function(links)

    acc = FIMAccumulator(sigma=sigma, config=FIMConfig(n_params=10, prior_variance=1e6))
    rng = np.random.default_rng(seed)
    for _ in range(n_warmup):
        q = rng.uniform(-1.5, 1.5, N_ARM_JOINTS)
        dq = rng.uniform(-1.0, 1.0, N_ARM_JOINTS)
        ddq = rng.uniform(-3.0, 3.0, N_ARM_JOINTS)
        acc.update(np.array(w_fun(q, dq, ddq)), np.zeros(6))
    return acc


def _shift_guess(x_sol: np.ndarray, horizon: int, transcription: str) -> np.ndarray:
    """Shift a solution by one step, repeating the last entry, for the next warm start."""
    n_u = N_ARM_JOINTS * horizon
    u = x_sol[:n_u].reshape(N_ARM_JOINTS, horizon, order="F")
    u_shift = np.concatenate([u[:, 1:], u[:, -1:]], axis=1)
    guess = [u_shift.reshape(-1, order="F")]
    if transcription == "multiple":
        xs = x_sol[n_u:].reshape(2 * N_ARM_JOINTS, horizon, order="F")
        xs_shift = np.concatenate([xs[:, 1:], xs[:, -1:]], axis=1)
        guess.append(xs_shift.reshape(-1, order="F"))
    return np.concatenate(guess)


def benchmark(
    links: list[Link],
    horizon: int,
    dt: float,
    n_solves: int,
    warm_start: bool,
    transcription: str,
    cost_form: str,
    hessian: str,
    expand: bool,
    seed: int,
) -> dict:
    sigma = np.diag(np.full(6, 1e-4))
    acc = warm_accumulator(links, sigma, n_warmup=40, seed=seed)
    p0 = acc.covariance()
    trace_p0 = float(np.trace(p0))

    t_build = time.perf_counter()
    solver, b = build_nmpc(
        links,
        horizon,
        dt,
        sigma,
        input_weight=1e-4,
        transcription=transcription,
        cost_form=cost_form,
        hessian=hessian,
        expand=expand,
    )
    build_s = time.perf_counter() - t_build

    # Warm start is only meaningful along a receding-horizon loop: the state advances
    # by one applied control, P is assimilated for real, and the previous solution is
    # shifted by one step as the guess. Cold start re-solves from independent random
    # states with a zero guess.
    w_fun = make_regressor_function(links)

    rng = np.random.default_rng(seed + 1)
    q_k = rng.uniform(-1.2, 1.2, N_ARM_JOINTS)
    dq_k = rng.uniform(-0.3, 0.3, N_ARM_JOINTS)
    p_k = p0.copy()

    times: list[float] = []
    iters: list[int] = []
    fails = 0
    guess = np.zeros(b["nx"])
    lam_g_prev = np.zeros(b["ng"])
    lam_x_prev = np.zeros(b["nx"])

    # One throwaway solve absorbs the first-call allocation / JIT-like overhead.
    for i in range(n_solves + 1):
        if not warm_start:
            q_k = rng.uniform(-1.2, 1.2, N_ARM_JOINTS)
            dq_k = rng.uniform(-0.3, 0.3, N_ARM_JOINTS)

        f_k = np.linalg.inv(p_k)
        params = np.concatenate(
            [q_k, dq_k, p_k.reshape(-1, order="F"), f_k.reshape(-1, order="F"), [trace_p0]]
        )
        args = {
            "p": params,
            "lbx": b["lbx"],
            "ubx": b["ubx"],
            "lbg": b["lbg"],
            "ubg": b["ubg"],
            "x0": guess if (warm_start and i > 0) else np.zeros(b["nx"]),
        }
        if warm_start and i > 0:
            args["lam_g0"] = lam_g_prev
            args["lam_x0"] = lam_x_prev

        t0 = time.perf_counter()
        sol = solver(**args)
        elapsed = time.perf_counter() - t0

        stats = solver.stats()
        if not stats["success"]:
            fails += 1
        if i > 0:
            times.append(elapsed * 1e3)
            iters.append(int(stats["iter_count"]))

        x_sol = np.array(sol["x"]).ravel()
        if warm_start:
            u_sol = x_sol[: N_ARM_JOINTS * horizon].reshape(N_ARM_JOINTS, horizon, order="F")
            u0 = u_sol[:, 0]

            # Advance the plant and assimilate the executed sample.
            acc.update(np.array(w_fun(q_k, dq_k, u0)), np.zeros(6))
            p_k = acc.covariance()
            q_k = q_k + dt * dq_k + 0.5 * dt**2 * u0
            dq_k = dq_k + dt * u0

            guess = _shift_guess(x_sol, horizon, transcription)
            lam_g_prev = np.array(sol["lam_g"]).ravel()
            lam_x_prev = np.array(sol["lam_x"]).ravel()

    arr = np.array(times)
    return {
        "horizon": horizon,
        "transcription": transcription,
        "cost_form": cost_form,
        "hessian": hessian,
        "expand": expand,
        "warm_start": warm_start,
        "n_vars": b["nx"],
        "n_cons": b["ng"],
        "build_ms": build_s * 1e3,
        "median_ms": float(np.median(arr)),
        "p95_ms": float(np.percentile(arr, 95)),
        "min_ms": float(arr.min()),
        "max_ms": float(arr.max()),
        "median_iter": float(np.median(iters)),
        "fails": fails,
        "n": len(times),
    }


def _row_line(r: dict) -> str:
    return (
        f"{r['transcription']:<9}{r['cost_form']:<13}{r['hessian']:<16}"
        f"{str(r['expand']):>7}"
        f"{r['horizon']:>3}{str(r['warm_start']):>6}"
        f"{r['n_vars']:>5}{r['n_cons']:>5}{r['median_ms']:>12.1f}{r['p95_ms']:>10.1f}"
        f"{r['median_iter']:>7.1f}{r['fails']:>7}{r['build_ms']:>11.0f}"
    )


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--verify", action="store_true", help="cross-check W against MuJoCo")
    parser.add_argument("--bench", action="store_true", help="run the solve-time benchmark")
    parser.add_argument("--horizons", type=int, nargs="+", default=[10, 20])
    parser.add_argument("--dt", type=float, default=0.1)
    parser.add_argument("--n-solves", type=int, default=30)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--transcriptions", type=str, nargs="+", default=["single", "multiple"])
    parser.add_argument("--cost-forms", type=str, nargs="+", default=["woodbury", "information"])
    parser.add_argument("--hessians", type=str, nargs="+", default=["exact", "limited-memory"])
    parser.add_argument("--expand", action="store_true", help="expand the NLP graph to SX")
    args = parser.parse_args()

    model, data = build_ur5e_model(payload_xml="scenes/objects/payload_box.xml")
    links = extract_chain(model)
    n_joints = sum(link.axis is not None for link in links)
    print(f"chain: {len(links)} links, {n_joints} revolute joints")

    if args.verify:
        worst = verify_regressor(links, model, data, seed=args.seed)
        print(f"verification {'PASS' if worst < 1e-9 else 'CHECK'} (worst rel. error {worst:.2e})")

    if args.bench:
        rows = []
        for transcription in args.transcriptions:
            for cost_form in args.cost_forms:
                for hessian in args.hessians:
                    for horizon in args.horizons:
                        for warm in (False, True):
                            rows.append(
                                benchmark(
                                    links,
                                    horizon,
                                    args.dt,
                                    args.n_solves,
                                    warm,
                                    transcription,
                                    cost_form,
                                    hessian,
                                    args.expand,
                                    args.seed,
                                )
                            )
                            r = rows[-1]
                            print(f"  done: {_row_line(r)}", flush=True)

        print("\n=== Ipopt single-solve timing (P4 problem size) ===")
        header = (
            f"{'transcr.':<9}{'cost':<13}{'hessian':<16}{'expand':>7}"
            f"{'N':>3}{'warm':>6}{'nx':>5}{'ng':>5}"
            f"{'median[ms]':>12}{'p95[ms]':>10}{'iters':>7}{'fails':>7}{'build[ms]':>11}"
        )
        print(header)
        print("-" * len(header))
        for r in rows:
            print(_row_line(r))
        best = min(rows, key=lambda r: r["median_ms"])
        print(
            f"\nbest median solve: {best['median_ms']:.1f} ms "
            f"({best['transcription']}/{best['cost_form']}/{best['hessian']}, "
            f"N={best['horizon']}, warm={best['warm_start']})"
            f"  ->  achievable replan rate {1e3 / best['median_ms']:.1f} Hz"
        )


if __name__ == "__main__":
    main()
