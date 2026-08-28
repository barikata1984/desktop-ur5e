"""Tests for the threshold-time metrics on sigma_i(t)."""

from __future__ import annotations

import numpy as np
import pytest

from ur5e_sim.identification.fim import FIMConfig
from ur5e_sim.identification.metrics import (
    SENSITIVITY_SCALE_FACTORS,
    ThresholdCrossing,
    ThresholdSpec,
    sensitivity_specs,
    sigma_time_series,
    threshold_time,
    time_to_threshold,
)


@pytest.fixture()
def rng() -> np.random.Generator:
    return np.random.default_rng(0)


# ----------------------------------------------------------------------
# sigma_time_series: analytic decay
# ----------------------------------------------------------------------
# With identity regressor blocks W_k = I_n and Sigma = noise_var * I_n, the
# information is F_k = (1/prior + k/noise_var) I_n, so every parameter shares
#     sigma_i(k) = sqrt(1 / (1/prior + k/noise_var)).


def _analytic_sigma(k: int, noise_var: float, prior: float) -> float:
    return float(np.sqrt(1.0 / (1.0 / prior + k / noise_var)))


def _identity_run(n: int, n_steps: int, noise_var: float, prior: float) -> np.ndarray:
    config = FIMConfig(n_params=n, prior_variance=prior)
    W_seq = np.tile(np.eye(n), (n_steps, 1, 1))
    timestamps = np.arange(n_steps, dtype=np.float64)
    return sigma_time_series(W_seq, timestamps, noise_var * np.eye(n), config)


def test_sigma_series_matches_analytic_decay() -> None:
    # The analytic formula already accounts for the finite prior (the 1/prior
    # term), so the only gap to the recursion is floating-point error. The first
    # Woodbury step computes a variance of order noise_var as the difference of
    # two terms of order prior, which cancels down to an absolute error of about
    # prior * eps ~ 2e-10 -- hence a relative error of ~5e-10 at k=1, decaying
    # as 1/k afterwards. rtol is set above that floor, not at machine epsilon.
    n, n_steps, noise_var, prior = 3, 50, 0.25, 1e6
    series = _identity_run(n, n_steps, noise_var, prior)

    assert series.shape == (n_steps, n)
    expected = np.array([_analytic_sigma(k + 1, noise_var, prior) for k in range(n_steps)])
    for i in range(n):
        np.testing.assert_allclose(series[:, i], expected, rtol=1e-8)


def test_sigma_series_error_is_cancellation_not_bias() -> None:
    """The analytic gap must scale with the prior, pinning it to roundoff.

    A systematic error (a wrong expectation formula, or an unmodelled effect of
    the finite P_0) would persist as the prior shrinks. Cancellation error from
    the first update scales as prior * eps, so a 100x smaller prior must give a
    ~100x smaller deviation. This guards the loosened rtol above: it keeps a real
    bias from hiding inside the tolerance.
    """
    n, n_steps, noise_var = 3, 20, 0.25

    def max_rel_err(prior: float) -> float:
        series = _identity_run(n, n_steps, noise_var, prior)
        expected = np.array([_analytic_sigma(k + 1, noise_var, prior) for k in range(n_steps)])
        return float(np.max(np.abs(series[:, 0] - expected) / expected))

    err_big = max_rel_err(1e6)
    err_small = max_rel_err(1e4)

    assert err_big < 1e-8
    assert err_small < err_big / 10.0


def test_sigma_series_is_monotonically_non_increasing(rng: np.random.Generator) -> None:
    n, m, n_steps = 10, 6, 40
    config = FIMConfig(n_params=n)
    W_seq = rng.standard_normal((n_steps, m, n))
    timestamps = np.arange(n_steps, dtype=np.float64)
    series = sigma_time_series(W_seq, timestamps, np.eye(m), config)

    # Tr(P) is non-increasing; individual sigma_i can rise transiently, so check
    # the trace-equivalent sum of variances instead.
    var_sum = np.sum(series**2, axis=1)
    assert np.all(np.diff(var_sum) <= 1e-9)


def test_sigma_series_rejects_wrong_timestamp_length() -> None:
    W_seq = np.tile(np.eye(4), (5, 1, 1))
    with pytest.raises(ValueError):
        sigma_time_series(W_seq, np.arange(4.0), np.eye(4), FIMConfig(n_params=4))


# ----------------------------------------------------------------------
# time_to_threshold: known crossing
# ----------------------------------------------------------------------


def test_time_to_threshold_reproduces_analytic_crossing() -> None:
    n = 3
    n_steps = 200
    noise_var = 0.25
    prior = 1e6
    dt = 0.1
    config = FIMConfig(n_params=n, prior_variance=prior)

    W_seq = np.tile(np.eye(n), (n_steps, 1, 1))
    timestamps = np.arange(n_steps, dtype=np.float64) * dt
    series = sigma_time_series(W_seq, timestamps, noise_var * np.eye(n), config)

    # Pick a threshold and find the smallest k (1-indexed samples) with
    # sigma(k) <= tau analytically, then confirm the metric returns that time.
    tau = 0.2
    thresholds = np.full(n, tau)
    k_star = next(k for k in range(1, n_steps + 1) if _analytic_sigma(k, noise_var, prior) <= tau)
    # series row index (k_star - 1) corresponds to k_star assimilated samples.
    expected_time = timestamps[k_star - 1]

    result = time_to_threshold(series, timestamps, thresholds)
    assert isinstance(result, ThresholdCrossing)
    assert not result.censored
    assert result.time == pytest.approx(expected_time)


def test_time_to_threshold_uses_first_joint_crossing() -> None:
    timestamps = np.array([0.0, 1.0, 2.0, 3.0])
    thresholds = np.array([1.0, 1.0])
    # Param 1 crosses at t=1, param 0 not until t=2; joint crossing is t=2.
    # A later excursion above threshold (t=3) must be ignored.
    sigma = np.array(
        [
            [2.0, 2.0],
            [2.0, 0.5],
            [0.5, 0.5],
            [3.0, 0.5],
        ]
    )
    result = time_to_threshold(sigma, timestamps, thresholds)
    assert result == ThresholdCrossing(2.0, False)


def test_time_to_threshold_censored_when_never_reached() -> None:
    timestamps = np.array([0.0, 1.0, 2.0])
    thresholds = np.array([0.1, 0.1])
    sigma = np.array([[1.0, 1.0], [0.5, 0.5], [0.2, 0.2]])
    result = time_to_threshold(sigma, timestamps, thresholds)
    assert result.censored
    assert np.isinf(result.time)


# ----------------------------------------------------------------------
# ThresholdSpec
# ----------------------------------------------------------------------


def test_threshold_spec_group_scales() -> None:
    # phi = [m, hx, hy, hz, Ixx, Iyy, Izz, Ixy, Ixz, Iyz]
    phi = np.array([2.0, 3.0, 4.0, 0.0, 0.5, 0.3, 0.2, 0.01, 0.02, 0.0])
    spec = ThresholdSpec()
    thr = spec.absolute(phi)

    assert thr.shape == (10,)
    assert thr[0] == pytest.approx(2.0 * 0.01)
    h_norm = np.linalg.norm([3.0, 4.0, 0.0])  # = 5.0
    np.testing.assert_allclose(thr[1:4], h_norm * 0.05)
    inertia_scale = max(0.5, 0.3, 0.2)  # 0.5
    np.testing.assert_allclose(thr[4:10], inertia_scale * 0.15)


def test_threshold_spec_scale_factor_uniform() -> None:
    phi = np.array([2.0, 3.0, 4.0, 0.0, 0.5, 0.3, 0.2, 0.01, 0.02, 0.0])
    base = ThresholdSpec().absolute(phi)
    for s in (0.5, 1.5):
        scaled = ThresholdSpec(scale_factor=s).absolute(phi)
        np.testing.assert_allclose(scaled, base * s)


def test_threshold_spec_rejects_wrong_length() -> None:
    with pytest.raises(ValueError):
        ThresholdSpec().absolute(np.zeros(9))


# ----------------------------------------------------------------------
# Sensitivity sweep and the condition-independent entry point
# ----------------------------------------------------------------------


def test_sensitivity_specs_span_plus_minus_50_percent() -> None:
    phi = np.array([2.0, 3.0, 4.0, 0.0, 0.5, 0.3, 0.2, 0.01, 0.02, 0.0])
    base = ThresholdSpec()
    specs = sensitivity_specs(base)

    assert [s.scale_factor for s in specs] == list(SENSITIVITY_SCALE_FACTORS)
    for spec, s in zip(specs, SENSITIVITY_SCALE_FACTORS, strict=True):
        np.testing.assert_allclose(spec.absolute(phi), base.absolute(phi) * s)


def test_threshold_time_matches_two_step_composition() -> None:
    n_steps, m, n = 60, 6, 10
    rng = np.random.default_rng(3)
    phi = np.array([1.5, 0.1, -0.2, 0.3, 0.02, 0.03, 0.025, 0.001, 0.002, 0.0])
    config = FIMConfig(n_params=n, prior_variance=1e6)

    W_seq = rng.standard_normal((n_steps, m, n))
    timestamps = np.arange(n_steps, dtype=np.float64) * 0.1
    sigma_noise = 0.01 * np.eye(m)
    spec = ThresholdSpec()

    series = sigma_time_series(W_seq, timestamps, sigma_noise, config)
    expected = time_to_threshold(series, timestamps, spec.absolute(phi))
    got = threshold_time(W_seq, timestamps, sigma_noise, phi, spec, config)

    assert got == expected


def test_threshold_time_is_censored_for_a_short_run() -> None:
    # Two samples cannot resolve 10 parameters, so sigma stays at the prior scale
    # and the run must be reported as right-censored rather than crossing.
    n_steps, m, n = 2, 6, 10
    rng = np.random.default_rng(0)
    phi = np.array([1.5, 0.1, -0.2, 0.3, 0.02, 0.03, 0.025, 0.001, 0.002, 0.0])

    result = threshold_time(
        rng.standard_normal((n_steps, m, n)),
        np.arange(n_steps, dtype=np.float64),
        0.01 * np.eye(m),
        phi,
        ThresholdSpec(),
        FIMConfig(n_params=n, prior_variance=1e6),
    )
    assert result.censored
    assert np.isinf(result.time)
