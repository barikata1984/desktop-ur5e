"""Threshold-time metrics on the estimator standard deviation sigma_i(t).

Condition-independent read-out layer for the P4 de-risking comparison
(notes/PLAN_P4_derisking.md section 4.4). A run's regressor sequence {W_k} is
replayed through the exact Woodbury recursion (fim.FIMAccumulator) to obtain the
posterior standard deviations sigma_i(t) = sqrt([P_k]_ii), and the first time at
which every parameter is jointly below its accuracy threshold is returned. The
same entry point applies to O2, B3, and P4 logs so that any estimator-side
difference is removed as a confounder.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import NamedTuple

import numpy as np

from .fim import FIMAccumulator, FIMConfig


def sigma_time_series(
    W_seq: np.ndarray,
    timestamps: np.ndarray,
    sigma_noise: np.ndarray,
    config: FIMConfig | None = None,
) -> np.ndarray:
    """Post-hoc marginal standard deviations sigma_i(t) for a regressor sequence.

    Each W_k block is assimilated in order through FIMAccumulator and the
    resulting param_std is recorded, giving one row per timestamp. The posterior
    covariance depends only on {W_k} and the noise covariance, not on the
    observations, so a zero placeholder is passed as the measurement vector.

    Args:
        W_seq: Regressor blocks, shape (T, m, n) with m the measurement
            dimension and n = config.n_params.
        timestamps: Sample times, shape (T,). Used only to assert alignment;
            the returned rows correspond to these times.
        sigma_noise: Measurement noise covariance, the (m,) diagonal variances
            or the (m, m) matrix, forwarded to FIMAccumulator.
        config: FIM configuration (n_params, prior variance).

    Returns:
        Array of shape (T, n) whose row k holds sigma_i at timestamps[k].
    """
    W_seq = np.asarray(W_seq, dtype=np.float64)
    if W_seq.ndim != 3:
        raise ValueError(f"W_seq must be (T, m, n), got shape {W_seq.shape}")
    n_steps, m, _ = W_seq.shape
    if np.asarray(timestamps).shape[0] != n_steps:
        raise ValueError(
            f"timestamps length ({np.asarray(timestamps).shape[0]}) != number of blocks ({n_steps})"
        )

    acc = FIMAccumulator(sigma_noise, config)
    y_placeholder = np.zeros(m)
    series = np.empty((n_steps, acc.covariance().shape[0]), dtype=np.float64)
    for k in range(n_steps):
        acc.update(W_seq[k], y_placeholder)
        series[k] = acc.param_std()
    return series


@dataclass(frozen=True)
class ThresholdSpec:
    """Relative accuracy thresholds for the 10 inertial parameters.

    The parameter vector is [m, hx, hy, hz, Ixx, Iyy, Izz, Ixy, Ixz, Iyz].
    Absolute thresholds are derived from the ground-truth vector phi_true by a
    per-group relative fraction:

    - mass: |m| * mass_frac.
    - first moments h = m*c: a single ||h||_2 * first_moment_frac applied to all
      three components. A norm-based scale is used rather than component-wise
      |h_i| * frac because a symmetric payload can have a component near zero,
      which would make a component-wise threshold effectively unreachable and
      dominate the joint crossing time for reasons unrelated to excitation. The
      norm reflects the overall first-moment magnitude that the estimator must
      resolve. (PLAN section 5-(v): h is used directly as a proxy for the 5%
      centre-of-mass criterion.)
    - inertia: max(|Ixx|, |Iyy|, |Izz|) * inertia_frac applied to all six
      components. The principal (diagonal) inertia sets the physical scale; the
      products of inertia can be near zero for a near-diagonal tensor, so a
      shared diagonal scale keeps their thresholds meaningful instead of
      unreachably tight.

    scale_factor multiplies every fraction uniformly and drives the +/-50%
    threshold sensitivity sweep (scale_factor in {0.5, 1.0, 1.5}).
    """

    mass_frac: float = 0.01
    first_moment_frac: float = 0.05
    inertia_frac: float = 0.15
    scale_factor: float = 1.0

    def absolute(self, phi_true: np.ndarray) -> np.ndarray:
        """Absolute per-parameter thresholds (10,) for a ground-truth vector."""
        phi = np.asarray(phi_true, dtype=np.float64)
        if phi.shape != (10,):
            raise ValueError(f"phi_true must have shape (10,), got {phi.shape}")

        s = self.scale_factor
        first_moment_scale = float(np.linalg.norm(phi[1:4]))
        inertia_scale = float(np.max(np.abs(phi[4:7])))

        thresholds = np.empty(10, dtype=np.float64)
        thresholds[0] = abs(phi[0]) * self.mass_frac * s
        thresholds[1:4] = first_moment_scale * self.first_moment_frac * s
        thresholds[4:10] = inertia_scale * self.inertia_frac * s
        return thresholds


class ThresholdCrossing(NamedTuple):
    """First time all parameters fall below threshold.

    time is the crossing time, or np.inf when the joint condition is never met
    within the series (censored is then True, marking a right-censored run).
    """

    time: float
    censored: bool


def time_to_threshold(
    sigma_series: np.ndarray,
    timestamps: np.ndarray,
    thresholds: np.ndarray,
) -> ThresholdCrossing:
    """First timestamp at which every parameter's sigma is at or below threshold.

    The first joint crossing fixes the result; any later excursion back above a
    threshold is ignored. If the joint condition is never satisfied, the run is
    right-censored and time is np.inf.

    Args:
        sigma_series: Standard deviations, shape (T, n).
        timestamps: Sample times, shape (T,).
        thresholds: Per-parameter absolute thresholds, shape (n,).

    Returns:
        ThresholdCrossing(time, censored).
    """
    sigma_series = np.asarray(sigma_series, dtype=np.float64)
    timestamps = np.asarray(timestamps, dtype=np.float64)
    thresholds = np.asarray(thresholds, dtype=np.float64)
    if sigma_series.ndim != 2:
        raise ValueError(f"sigma_series must be (T, n), got {sigma_series.shape}")
    if timestamps.shape[0] != sigma_series.shape[0]:
        raise ValueError("timestamps length must match sigma_series rows")
    if thresholds.shape[0] != sigma_series.shape[1]:
        raise ValueError("thresholds length must match sigma_series columns")

    below = np.all(sigma_series <= thresholds, axis=1)
    if not below.any():
        return ThresholdCrossing(np.inf, True)
    idx = int(np.argmax(below))
    return ThresholdCrossing(float(timestamps[idx]), False)


# Threshold sensitivity sweep for the W4 analysis: the nominal spec plus the
# +/-50% variants (PLAN section 4.4 / T2.4, T4.2).
SENSITIVITY_SCALE_FACTORS: tuple[float, ...] = (0.5, 1.0, 1.5)


def sensitivity_specs(base: ThresholdSpec | None = None) -> tuple[ThresholdSpec, ...]:
    """The base spec rescaled by each of SENSITIVITY_SCALE_FACTORS."""
    base = base or ThresholdSpec()
    return tuple(
        ThresholdSpec(
            mass_frac=base.mass_frac,
            first_moment_frac=base.first_moment_frac,
            inertia_frac=base.inertia_frac,
            scale_factor=base.scale_factor * s,
        )
        for s in SENSITIVITY_SCALE_FACTORS
    )


def threshold_time(
    W_seq: np.ndarray,
    timestamps: np.ndarray,
    sigma_noise: np.ndarray,
    phi_true: np.ndarray,
    spec: ThresholdSpec | None = None,
    config: FIMConfig | None = None,
) -> ThresholdCrossing:
    """Threshold-crossing time of one run, from its regressor sequence alone.

    This is the condition-independent entry point of PLAN section 4.4: an O2, B3,
    or P4 run is reduced to the same {W_k} sequence and replayed through the same
    recursion, so no estimator-side difference can enter the comparison. Only the
    trajectory (through W_k) and the payload ground truth (through the thresholds)
    distinguish the conditions.
    """
    spec = spec or ThresholdSpec()
    series = sigma_time_series(W_seq, timestamps, sigma_noise, config)
    return time_to_threshold(series, timestamps, spec.absolute(phi_true))
