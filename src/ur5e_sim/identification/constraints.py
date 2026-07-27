from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
from typing import TYPE_CHECKING

import mujoco
import numpy as np
from scipy.optimize import LinearConstraint

from ur5e_sim.core import names
from ur5e_sim.trajectories.base import TrajectorySample
from ur5e_sim.trajectories.windowed_fourier import (
    WindowedFourierTrajectory,
    WindowedFourierTrajectoryConfig,
)

if TYPE_CHECKING:
    from ur5e_sim.identification.collision import CollisionConfig
    from ur5e_sim.identification.workspace import EeVelocityConfig, WorkspaceConstraintConfig


@dataclass(frozen=True)
class JointLimits:
    """Joint position, velocity and acceleration limits for UR5e."""

    q_min: np.ndarray = field(default_factory=lambda: np.full(6, -2.0 * np.pi))
    q_max: np.ndarray = field(default_factory=lambda: np.full(6, 2.0 * np.pi))
    dq_max: np.ndarray = field(
        default_factory=lambda: np.array(
            [np.pi, np.pi, np.pi, 2.0 * np.pi, 2.0 * np.pi, 2.0 * np.pi]
        )
    )
    ddq_max: np.ndarray = field(default_factory=lambda: np.full(6, 8.0))


class _TrajectoryCache:
    """Caches trajectory samples to avoid recomputation for the same x."""

    def __init__(
        self,
        num_joints: int,
        num_harmonics: int,
        base_freq: float,
        duration: float,
        fps: float,
        q0: np.ndarray,
    ) -> None:
        self.num_joints = num_joints
        self.num_harmonics = num_harmonics
        self.base_freq = base_freq
        self.duration = duration
        self.fps = fps
        self.q0 = np.asarray(q0, dtype=np.float64).copy()
        self._cache_key: bytes | None = None
        self._cache_value: TrajectorySample | None = None

    def get(self, x: np.ndarray) -> TrajectorySample:
        key = x.tobytes()
        if key == self._cache_key and self._cache_value is not None:
            return self._cache_value
        sample = build_trajectory_from_params(
            x,
            self.num_joints,
            self.num_harmonics,
            self.base_freq,
            self.duration,
            self.fps,
            self.q0,
        )
        self._cache_key = key
        self._cache_value = sample
        return sample


def build_trajectory_from_params(
    x: np.ndarray,
    num_joints: int,
    num_harmonics: int,
    base_freq: float,
    duration: float,
    fps: float,
    q0: np.ndarray,
) -> TrajectorySample:
    """Reconstruct trajectory from flat optimisation variable x.

    x layout: first num_joints*num_harmonics values are sine coefficients (a),
    next num_joints*num_harmonics values are cosine coefficients (b).
    """
    n = num_joints * num_harmonics
    a = np.asarray(x[:n], dtype=np.float64).reshape(num_joints, num_harmonics)
    b = np.asarray(x[n : 2 * n], dtype=np.float64).reshape(num_joints, num_harmonics)
    config = WindowedFourierTrajectoryConfig(
        duration=duration,
        fps=fps,
        num_joints=num_joints,
        num_harmonics=num_harmonics,
        base_freq=base_freq,
        coefficients={"a": a.tolist(), "b": b.tolist()},
        q0=q0.tolist(),
    )
    return WindowedFourierTrajectory(config).sample()


def _make_joint_kinematic_constraint(
    cache: _TrajectoryCache,
    limit_lower: np.ndarray,
    limit_upper: np.ndarray,
    attr_name: str,
    label: str,
) -> Callable[[np.ndarray], float]:
    def constraint(x: np.ndarray) -> float:
        sample = cache.get(x)
        values = getattr(sample, attr_name)
        nj = values.shape[1]
        if limit_lower.shape[0] != nj:
            raise ValueError(
                f"{label}: limit has {limit_lower.shape[0]} elements but trajectory has {nj} joints"
            )
        margin_lo = values - limit_lower
        margin_hi = limit_upper - values
        return float(np.min([margin_lo, margin_hi]))

    return constraint


def make_joint_position_constraint(
    cache: _TrajectoryCache,
    joint_limits: JointLimits,
) -> Callable[[np.ndarray], float]:
    """Return f(x)->float >= 0 iff all joint positions within limits."""
    return _make_joint_kinematic_constraint(
        cache, joint_limits.q_min, joint_limits.q_max, "position", "position"
    )


def make_joint_velocity_constraint(
    cache: _TrajectoryCache,
    joint_limits: JointLimits,
) -> Callable[[np.ndarray], float]:
    """Return f(x)->float >= 0 iff all joint velocities within limits."""
    return _make_joint_kinematic_constraint(
        cache, -joint_limits.dq_max, joint_limits.dq_max, "velocity", "velocity"
    )


def make_joint_acceleration_constraint(
    cache: _TrajectoryCache,
    joint_limits: JointLimits,
) -> Callable[[np.ndarray], float]:
    """Return f(x)->float >= 0 iff all joint accelerations within limits."""
    return _make_joint_kinematic_constraint(
        cache, -joint_limits.ddq_max, joint_limits.ddq_max, "acceleration", "acceleration"
    )


def _make_joint_linear_constraint(
    cache: _TrajectoryCache,
    limit_lower: np.ndarray,
    limit_upper: np.ndarray,
    attr_name: str,
    label: str,
) -> LinearConstraint:
    """Build exact per-sample joint bounds for the windowed Fourier coefficients.

    The position, velocity, and acceleration of a windowed Fourier trajectory
    are affine in its sine/cosine coefficients.  This returns all lower and
    upper bounds directly to SciPy instead of reducing them to one non-smooth
    hard minimum.
    """
    num_joints = cache.num_joints
    num_harmonics = cache.num_harmonics
    n_coefficients = num_joints * num_harmonics
    x_size = 2 * n_coefficients
    limit_lower = np.asarray(limit_lower, dtype=np.float64)
    limit_upper = np.asarray(limit_upper, dtype=np.float64)
    if limit_lower.shape != (num_joints,) or limit_upper.shape != (num_joints,):
        raise ValueError(f"{label}: limits must each have {num_joints} elements")

    # The sample time grid is the same grid used by WindowedFourierTrajectory.
    # Getting it from the cache avoids duplicating BaseTrajectory's rounding rule.
    time = cache.get(np.zeros(x_size, dtype=np.float64)).time
    normalized_time = time / cache.duration
    window = 64.0 * (
        normalized_time**3
        - 3.0 * normalized_time**4
        + 3.0 * normalized_time**5
        - normalized_time**6
    )
    d_window_dt = (
        192.0 * normalized_time**2
        - 768.0 * normalized_time**3
        + 960.0 * normalized_time**4
        - 384.0 * normalized_time**5
    ) / cache.duration
    dd_window_dt2 = (
        384.0 * normalized_time
        - 2304.0 * normalized_time**2
        + 3840.0 * normalized_time**3
        - 1920.0 * normalized_time**4
    ) / (cache.duration**2)

    harmonics = np.arange(1, num_harmonics + 1, dtype=np.float64)
    omega = 2.0 * np.pi * cache.base_freq * harmonics
    phase = np.outer(time, omega)
    sin_phase = np.sin(phase)
    cos_phase = np.cos(phase)

    if attr_name == "position":
        a_basis = window[:, None] * sin_phase
        b_basis = window[:, None] * cos_phase
        offset = cache.q0
    elif attr_name == "velocity":
        a_basis = d_window_dt[:, None] * sin_phase + window[:, None] * cos_phase * omega
        b_basis = d_window_dt[:, None] * cos_phase - window[:, None] * sin_phase * omega
        offset = np.zeros(num_joints, dtype=np.float64)
    elif attr_name == "acceleration":
        a_basis = (
            dd_window_dt2[:, None] * sin_phase
            + 2.0 * d_window_dt[:, None] * cos_phase * omega
            - window[:, None] * sin_phase * omega**2
        )
        b_basis = (
            dd_window_dt2[:, None] * cos_phase
            - 2.0 * d_window_dt[:, None] * sin_phase * omega
            - window[:, None] * cos_phase * omega**2
        )
        offset = np.zeros(num_joints, dtype=np.float64)
    else:
        raise ValueError(f"Unsupported joint kinematic attribute: {attr_name}")

    num_samples = time.size
    matrix = np.zeros((num_samples * num_joints, x_size), dtype=np.float64)
    for joint in range(num_joints):
        rows = np.arange(joint, num_samples * num_joints, num_joints)
        start = joint * num_harmonics
        matrix[rows, start : start + num_harmonics] = a_basis
        matrix[rows, n_coefficients + start : n_coefficients + start + num_harmonics] = b_basis

    lower = np.broadcast_to(limit_lower - offset, (num_samples, num_joints)).ravel()
    upper = np.broadcast_to(limit_upper - offset, (num_samples, num_joints)).ravel()
    constraint = LinearConstraint(matrix, lower, upper)
    constraint.name = f"joint_{label}"
    return constraint


def make_joint_position_linear_constraint(
    cache: _TrajectoryCache,
    joint_limits: JointLimits,
) -> LinearConstraint:
    """Return exact per-sample joint-position bounds as a LinearConstraint."""
    return _make_joint_linear_constraint(
        cache, joint_limits.q_min, joint_limits.q_max, "position", "position"
    )


def make_joint_velocity_linear_constraint(
    cache: _TrajectoryCache,
    joint_limits: JointLimits,
) -> LinearConstraint:
    """Return exact per-sample joint-velocity bounds as a LinearConstraint."""
    return _make_joint_linear_constraint(
        cache, -joint_limits.dq_max, joint_limits.dq_max, "velocity", "velocity"
    )


def make_joint_acceleration_linear_constraint(
    cache: _TrajectoryCache,
    joint_limits: JointLimits,
) -> LinearConstraint:
    """Return exact per-sample joint-acceleration bounds as a LinearConstraint."""
    return _make_joint_linear_constraint(
        cache, -joint_limits.ddq_max, joint_limits.ddq_max, "acceleration", "acceleration"
    )


def compute_fourier_bounds(
    num_joints: int,
    num_harmonics: int,
    base_freq: float,
    duration: float,
    dq_max: np.ndarray | None = None,
    ddq_max: np.ndarray | None = None,
) -> np.ndarray:
    """Compute per-coefficient box bounds from velocity/acceleration limits.

    Uses the triangle inequality on the windowed Fourier trajectory to derive
    sufficient conditions for velocity and/or acceleration feasibility.

    For velocity, v_j(t) = w'(t)*osc_j(t) + w(t)*osc_j'(t):

        |a_{j,k}|, |b_{j,k}|  <=  dq_max_j / (2 * N_h * alpha_k^vel)
        alpha_k^vel = max|w'(t)/T| + 2*pi*f0*k

    For acceleration, a_j(t) = w''(t)*osc_j(t) + 2*w'(t)*osc_j'(t) + w(t)*osc_j''(t):

        |a_{j,k}|, |b_{j,k}|  <=  ddq_max_j / (2 * N_h * alpha_k^acc)
        alpha_k^acc = max|w''(t)/T^2| + 2*max|w'(t)/T|*(2*pi*f0*k) + (2*pi*f0*k)^2

    When both limits are provided, the tighter (smaller) bound is used per coefficient.
    """
    if dq_max is None and ddq_max is None:
        raise ValueError("At least one of dq_max or ddq_max must be provided")

    s = np.linspace(0, 1, 10_000)
    harmonics = np.arange(1, num_harmonics + 1, dtype=np.float64)
    omega = 2.0 * np.pi * base_freq * harmonics

    n = num_joints * num_harmonics
    upper = np.full(2 * n, np.inf, dtype=np.float64)

    # Velocity bounds
    if dq_max is not None:
        # w(s) = 64 s^3 (1-s)^3, w'(s) = 192 s^2 - 768 s^3 + 960 s^4 - 384 s^5
        dw_ds = 192.0 * s**2 - 768.0 * s**3 + 960.0 * s**4 - 384.0 * s**5
        dw_dt_max = float(np.max(np.abs(dw_ds))) / duration
        alpha_vel = dw_dt_max + omega

        for j in range(num_joints):
            for k in range(num_harmonics):
                bound = float(dq_max[j]) / (2.0 * num_harmonics * alpha_vel[k])
                idx = j * num_harmonics + k
                upper[idx] = min(upper[idx], bound)
                upper[n + idx] = min(upper[n + idx], bound)

    # Acceleration bounds
    if ddq_max is not None:
        # w''(s) = 384 s - 2304 s^2 + 3840 s^3 - 1920 s^4
        dw_ds = 192.0 * s**2 - 768.0 * s**3 + 960.0 * s**4 - 384.0 * s**5
        d2w_ds2 = 384.0 * s - 2304.0 * s**2 + 3840.0 * s**3 - 1920.0 * s**4
        dw_dt_max = float(np.max(np.abs(dw_ds))) / duration
        d2w_dt2_max = float(np.max(np.abs(d2w_ds2))) / (duration**2)
        alpha_acc = d2w_dt2_max + 2.0 * dw_dt_max * omega + omega**2

        for j in range(num_joints):
            for k in range(num_harmonics):
                bound = float(ddq_max[j]) / (2.0 * num_harmonics * alpha_acc[k])
                idx = j * num_harmonics + k
                upper[idx] = min(upper[idx], bound)
                upper[n + idx] = min(upper[n + idx], bound)

    return upper


def build_scipy_constraints(
    cache: _TrajectoryCache,
    joint_limits: JointLimits,
    workspace_config: WorkspaceConstraintConfig | None = None,
    collision_config: CollisionConfig | None = None,
    model: mujoco.MjModel | None = None,
    data: mujoco.MjData | None = None,
    payload_workspace_config: WorkspaceConstraintConfig | None = None,
    payload_body_name: str = names.PAYLOAD_BODY,
    ee_velocity_config: EeVelocityConfig | None = None,
    site_name: str = names.EE_SITE,
    enable_velocity_constraint: bool = True,
    enable_acceleration_constraint: bool = True,
) -> list[dict | LinearConstraint]:
    """Assemble joint LinearConstraints and nonlinear SciPy constraints."""
    from ur5e_sim.identification.collision import (
        CollisionChecker,
        make_collision_constraint,
    )
    from ur5e_sim.identification.workspace import (
        make_ee_velocity_constraint,
        make_payload_workspace_constraint,
        make_workspace_constraint,
    )

    constraints: list[dict | LinearConstraint] = [
        make_joint_position_linear_constraint(cache, joint_limits),
    ]
    if enable_velocity_constraint:
        constraints.append(make_joint_velocity_linear_constraint(cache, joint_limits))
    if enable_acceleration_constraint:
        constraints.append(make_joint_acceleration_linear_constraint(cache, joint_limits))

    if workspace_config is not None and model is not None and data is not None:
        constraints.append(
            {
                "type": "ineq",
                "name": "workspace",
                "fun": make_workspace_constraint(cache, workspace_config, model, data),
            }
        )

    if payload_workspace_config is not None and model is not None and data is not None:
        constraints.append(
            {
                "type": "ineq",
                "name": "payload_workspace",
                "fun": make_payload_workspace_constraint(
                    cache, payload_workspace_config, model, data, payload_body_name
                ),
            }
        )

    if collision_config is not None and model is not None and data is not None:
        checker = CollisionChecker(model, data, collision_config)
        constraints.append(
            {
                "type": "ineq",
                "name": "collision",
                "fun": make_collision_constraint(cache, checker),
            }
        )

    if ee_velocity_config is not None and model is not None and data is not None:
        constraints.append(
            {
                "type": "ineq",
                "name": "ee_velocity",
                "fun": make_ee_velocity_constraint(
                    cache, ee_velocity_config, model, data, site_name
                ),
            }
        )

    return constraints
