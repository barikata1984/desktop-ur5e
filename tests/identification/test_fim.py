"""Tests for the FIM/Woodbury covariance accumulator."""

from __future__ import annotations

import numpy as np
import pytest

from ur5e_sim.identification.fim import FIMAccumulator, FIMConfig

M = 6  # measurement (wrench) dimension
N = 10  # inertial parameter dimension


@pytest.fixture()
def rng() -> np.random.Generator:
    return np.random.default_rng(0)


def _naive_covariance(
    W_list: list[np.ndarray], sigma: np.ndarray, prior_variance: float
) -> np.ndarray:
    """Brute-force P_k = (P_0^{-1} + sum_i W_i^T Sigma^{-1} W_i)^{-1}."""
    sigma_inv = np.linalg.inv(sigma)
    F = np.eye(N) / prior_variance
    for W in W_list:
        F = F + W.T @ sigma_inv @ W
    return np.linalg.inv(F)


def test_covariance_matches_naive_inverse(rng: np.random.Generator) -> None:
    sigma = np.diag(rng.uniform(0.5, 2.0, size=M))
    prior_variance = 1e6
    acc = FIMAccumulator(sigma, FIMConfig(n_params=N, prior_variance=prior_variance))

    W_list = [rng.standard_normal((M, N)) for _ in range(25)]
    for W in W_list:
        acc.update(W, rng.standard_normal(M))

    P_naive = _naive_covariance(W_list, sigma, prior_variance)
    np.testing.assert_allclose(acc.covariance(), P_naive, rtol=1e-8, atol=1e-12)


def test_trace_is_monotonically_non_increasing(rng: np.random.Generator) -> None:
    sigma = np.diag(rng.uniform(0.5, 2.0, size=M))
    acc = FIMAccumulator(sigma, FIMConfig(n_params=N))

    prev = acc.trace_cov()
    for _ in range(40):
        acc.update(rng.standard_normal((M, N)), rng.standard_normal(M))
        cur = acc.trace_cov()
        assert cur <= prev + 1e-9
        prev = cur


def test_estimate_converges_to_truth(rng: np.random.Generator) -> None:
    theta_true = rng.standard_normal(N)
    theta_true[0] = abs(theta_true[0]) + 0.5  # positive mass
    noise_std = 1e-3
    sigma = (noise_std**2) * np.eye(M)
    acc = FIMAccumulator(sigma, FIMConfig(n_params=N))

    n_steps = 500
    for _ in range(n_steps):
        W = rng.standard_normal((M, N))
        y = W @ theta_true + noise_std * rng.standard_normal(M)
        acc.update(W, y)

    theta_hat = acc.estimate()
    # Estimator standard deviation is reported by param_std; the estimate
    # should sit within a few of those of the truth.
    err = np.abs(theta_hat - theta_true)
    assert np.all(err < 5.0 * acc.param_std())
    np.testing.assert_allclose(theta_hat, theta_true, atol=1e-2)


def test_a_opt_cost_matches_update_and_is_pure(rng: np.random.Generator) -> None:
    sigma = np.diag(rng.uniform(0.5, 2.0, size=M))
    acc = FIMAccumulator(sigma, FIMConfig(n_params=N))
    for _ in range(5):
        acc.update(rng.standard_normal((M, N)), rng.standard_normal(M))

    W_candidate = rng.standard_normal((M, N))

    P_before = acc.covariance()
    predicted = acc.a_opt_cost_if_added(W_candidate)
    # The probe must not mutate internal state.
    np.testing.assert_array_equal(acc.covariance(), P_before)

    acc.update(W_candidate, rng.standard_normal(M))
    np.testing.assert_allclose(acc.trace_cov(), predicted, rtol=1e-10)


def test_sigma_accepts_diagonal_vector(rng: np.random.Generator) -> None:
    diag = rng.uniform(0.5, 2.0, size=M)
    acc_vec = FIMAccumulator(diag, FIMConfig(n_params=N))
    acc_mat = FIMAccumulator(np.diag(diag), FIMConfig(n_params=N))
    W = rng.standard_normal((M, N))
    y = rng.standard_normal(M)
    acc_vec.update(W, y)
    acc_mat.update(W, y)
    np.testing.assert_allclose(acc_vec.covariance(), acc_mat.covariance())


def test_shape_validation() -> None:
    acc = FIMAccumulator(np.eye(M), FIMConfig(n_params=N))
    with pytest.raises(ValueError):
        acc.update(np.zeros((M, N + 1)), np.zeros(M))
    with pytest.raises(ValueError):
        acc.update(np.zeros((M, N)), np.zeros(M + 1))
