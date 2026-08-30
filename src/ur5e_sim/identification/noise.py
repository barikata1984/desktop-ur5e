"""Measurement-noise profiles for inertial-identification playback.

All wrench vectors in this package use MuJoCo's spatial-force order
``[torque_x, torque_y, torque_z, force_x, force_y, force_z]``.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np

from ur5e_sim.core.layout import DofLayout

# FT300-S data-sheet signal-noise standard deviations in package wrench order:
# torque [Nm] followed by force [N].
FT300S_SPEC_NOISE_STD: tuple[float, ...] = (0.005, 0.005, 0.003, 0.1, 0.1, 0.1)


@dataclass(frozen=True)
class MeasurementNoiseProfile:
    """Parameters of a coupled joint-state and wrench observation model."""

    name: str
    joint_position_std: tuple[float, ...]
    velocity_window_s: float
    acceleration_filter_gain: float
    wrench_std: tuple[float, ...]
    wrench_lag1: tuple[float, ...]
    wrench_correlation: tuple[tuple[float, ...], ...]
    wrench_sample_rate_hz: float
    wrench_quantization: tuple[float, ...]


_FORCE_FIRST_TO_MOMENT_FIRST = (3, 4, 5, 0, 1, 2)


def _to_moment_first(values: tuple[float, ...]) -> tuple[float, ...]:
    return tuple(values[index] for index in _FORCE_FIRST_TO_MOMENT_FIRST)


def _matrix_to_moment_first(
    matrix: tuple[tuple[float, ...], ...],
) -> tuple[tuple[float, ...], ...]:
    order = _FORCE_FIRST_TO_MOMENT_FIRST
    return tuple(tuple(matrix[row][column] for column in order) for row in order)


# These FT statistics were estimated from 18 good FT300-S recording fragments
# (563 samples after 60 Hz resampling) in the 2026-08-04 UR5e recording set. The
# checked-in source analysis stored them force-first, so they are explicitly
# permuted once at this package boundary.
_EMPIRICAL_WRENCH_STD_FORCE_FIRST = (
    0.06683422226806739,
    0.08307149015340570,
    0.06544192698460599,
    0.0033795472576403475,
    0.003021464734417728,
    0.0009894570112356854,
)
_EMPIRICAL_WRENCH_LAG1_FORCE_FIRST = (
    0.2872770496752695,
    0.1564620400551030,
    0.4244461300071886,
    0.07272933628257847,
    0.2351782887624900,
    0.3199505458004590,
)
_EMPIRICAL_WRENCH_CORRELATION_FORCE_FIRST = (
    (
        1.0,
        -0.1243749925814589,
        0.2468252620755953,
        0.0780073129869112,
        -0.2960004638408706,
        0.0055611010236395,
    ),
    (
        -0.1243749925814589,
        1.0,
        -0.2476863180824558,
        0.5433630519250063,
        -0.0981031263453956,
        0.0903804273651691,
    ),
    (
        0.2468252620755953,
        -0.2476863180824558,
        1.0,
        0.2579717751774338,
        0.2588044783669669,
        -0.0951006359634579,
    ),
    (
        0.0780073129869112,
        0.5433630519250063,
        0.2579717751774338,
        1.0,
        0.1427854190040238,
        0.0292830624578525,
    ),
    (
        -0.2960004638408706,
        -0.0981031263453956,
        0.2588044783669669,
        0.1427854190040238,
        1.0,
        0.0263623493863203,
    ),
    (
        0.0055611010236395,
        0.0903804273651691,
        -0.0951006359634579,
        0.0292830624578525,
        0.0263623493863203,
        1.0,
    ),
)


EMPIRICAL_NOISE_PROFILE = MeasurementNoiseProfile(
    name="empirical",
    # All six UR5e joints are revolute. The value is the conservative rounded
    # short-term variation measured across the recorded UR5e joint axes.
    joint_position_std=(1.5e-5,) * 6,
    velocity_window_s=34.0e-3,
    acceleration_filter_gain=10.0,
    wrench_std=_to_moment_first(_EMPIRICAL_WRENCH_STD_FORCE_FIRST),
    wrench_lag1=_to_moment_first(_EMPIRICAL_WRENCH_LAG1_FORCE_FIRST),
    wrench_correlation=_matrix_to_moment_first(_EMPIRICAL_WRENCH_CORRELATION_FORCE_FIRST),
    wrench_sample_rate_hz=60.0,
    wrench_quantization=_to_moment_first((0.01, 0.01, 0.01, 0.001, 0.001, 0.001)),
)


def get_measurement_noise_profile(name: str) -> MeasurementNoiseProfile:
    """Resolve a named calibrated profile."""
    if name == EMPIRICAL_NOISE_PROFILE.name:
        return EMPIRICAL_NOISE_PROFILE
    raise ValueError("Unknown noise profile {!r}; expected 'none' or 'empirical'".format(name))


class EmpiricalMeasurementNoise:
    """Stateful empirical observer for one trajectory playback."""

    def __init__(
        self,
        layout: DofLayout,
        rng: np.random.Generator,
        profile: MeasurementNoiseProfile = EMPIRICAL_NOISE_PROFILE,
    ) -> None:
        self._layout = layout
        self.profile = profile

        seed_values = rng.integers(0, np.iinfo(np.uint64).max, size=2, dtype=np.uint64)
        self._joint_rng = np.random.default_rng(int(seed_values[0]))
        self._wrench_rng = np.random.default_rng(int(seed_values[1]))

        self._q_history: deque[tuple[float, np.ndarray]] = deque()
        self._previous_joint_time: float | None = None
        self._previous_arm_velocity: np.ndarray | None = None
        self._previous_arm_acceleration: np.ndarray | None = None

        wrench_std = np.asarray(profile.wrench_std, dtype=np.float64)
        correlation = np.asarray(profile.wrench_correlation, dtype=np.float64)
        self._wrench_covariance = correlation * np.outer(wrench_std, wrench_std)
        self._wrench_phi = np.asarray(profile.wrench_lag1, dtype=np.float64)
        phi_matrix = np.diag(self._wrench_phi)
        self._wrench_innovation_covariance = (
            self._wrench_covariance - phi_matrix @ self._wrench_covariance @ phi_matrix
        )
        # A future profile fit must fail loudly if it cannot define a valid VAR(1).
        np.linalg.cholesky(self._wrench_innovation_covariance)
        self._wrench_state = np.zeros(6, dtype=np.float64)
        self._wrench_next_sample_time: float | None = None
        self._previous_wrench_time: float | None = None

    def _position_at(self, target_time: float) -> np.ndarray:
        history = list(self._q_history)
        for (time_a, q_a), (time_b, q_b) in zip(history, history[1:], strict=False):
            if time_a <= target_time <= time_b:
                if time_a == time_b:
                    return q_b
                weight = (target_time - time_a) / (time_b - time_a)
                return (1.0 - weight) * q_a + weight * q_b
        return history[0][1]

    def observe_joint_state(
        self,
        time: float,
        q: np.ndarray,
        dq: np.ndarray,
        ddq: np.ndarray,
    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """Observe q, then derive dq and ddq from the same noisy q series."""
        layout = self._layout
        q_observed = np.asarray(q, dtype=np.float64).copy()
        dq_observed = np.asarray(dq, dtype=np.float64).copy()
        ddq_observed = np.asarray(ddq, dtype=np.float64).copy()
        if q_observed.shape != (layout.nq,):
            raise ValueError(f"q must have shape ({layout.nq},)")
        if dq_observed.shape != (layout.nv,) or ddq_observed.shape != (layout.nv,):
            raise ValueError(f"dq and ddq must have shape ({layout.nv},)")
        if self._previous_joint_time is not None and time <= self._previous_joint_time:
            raise ValueError("joint observation times must be strictly increasing")

        profile = self.profile
        position_std = np.asarray(profile.joint_position_std, dtype=np.float64)
        raw_arm_q = q_observed[layout.arm_qpos]
        raw_arm_dq = dq_observed[layout.arm_dof]
        noisy_arm_q = raw_arm_q + self._joint_rng.normal(0.0, position_std)

        if not self._q_history:
            past_q = raw_arm_q - profile.velocity_window_s * raw_arm_dq
            past_q = past_q + self._joint_rng.normal(0.0, position_std)
            self._q_history.append((time - profile.velocity_window_s, past_q))
        self._q_history.append((time, noisy_arm_q.copy()))
        while len(self._q_history) > 2 and self._q_history[1][0] < time - profile.velocity_window_s:
            self._q_history.popleft()

        noisy_arm_dq = (noisy_arm_q - self._position_at(time - profile.velocity_window_s)) / (
            profile.velocity_window_s
        )
        if self._previous_arm_velocity is None or self._previous_joint_time is None:
            noisy_arm_ddq = ddq_observed[layout.arm_dof].copy()
        else:
            dt = time - self._previous_joint_time
            raw_arm_ddq = (noisy_arm_dq - self._previous_arm_velocity) / dt
            gain = profile.acceleration_filter_gain
            alpha = gain * dt / (1.0 + gain * dt)
            noisy_arm_ddq = alpha * raw_arm_ddq + (1.0 - alpha) * self._previous_arm_acceleration

        q_observed[layout.arm_qpos] = noisy_arm_q
        dq_observed[layout.arm_dof] = noisy_arm_dq
        ddq_observed[layout.arm_dof] = noisy_arm_ddq
        self._previous_joint_time = time
        self._previous_arm_velocity = noisy_arm_dq.copy()
        self._previous_arm_acceleration = noisy_arm_ddq.copy()
        return q_observed, dq_observed, ddq_observed

    def _advance_wrench_process(self, time: float) -> None:
        sample_period = 1.0 / self.profile.wrench_sample_rate_hz
        if self._wrench_next_sample_time is None:
            self._wrench_state = self._wrench_rng.multivariate_normal(
                np.zeros(6), self._wrench_covariance
            )
            self._wrench_next_sample_time = time + sample_period
            return
        while self._wrench_next_sample_time <= time + np.finfo(float).eps:
            innovation = self._wrench_rng.multivariate_normal(
                np.zeros(6), self._wrench_innovation_covariance
            )
            self._wrench_state = self._wrench_phi * self._wrench_state + innovation
            self._wrench_next_sample_time += sample_period

    def observe_wrench(self, time: float, wrench: np.ndarray) -> np.ndarray:
        """Add correlated VAR(1) noise and apply FT300-S quantization."""
        observation = np.asarray(wrench, dtype=np.float64).copy()
        if observation.shape != (6,):
            raise ValueError("wrench must have shape (6,)")
        if self._previous_wrench_time is not None and time < self._previous_wrench_time:
            raise ValueError("wrench observation times must be non-decreasing")
        self._advance_wrench_process(time)
        observation += self._wrench_state
        quantization = np.asarray(self.profile.wrench_quantization, dtype=np.float64)
        observation = np.round(observation / quantization) * quantization
        self._previous_wrench_time = time
        return observation
