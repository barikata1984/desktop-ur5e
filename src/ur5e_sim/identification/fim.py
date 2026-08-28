"""Fisher-information / covariance accumulator via the exact Woodbury recursion.

Implements the closed-form recursion from the inertial-parameter excitation
derivation (notes/themes/inertial_parameter_excitation_session_summary_v6.md, section 4):

    F_k = F_{k-1} + W_k^T Sigma^{-1} W_k
    P_k = F_k^{-1} = P_{k-1} - P_{k-1} W_k^T S_k^{-1} W_k P_{k-1},
        S_k = Sigma + W_k P_{k-1} W_k^T   (m x m, m = measurement dim)

The A-optimality cost is read directly from the trace,

    Tr(P_k) = Tr(P_{k-1}) - Tr(S_k^{-1} W_k P_{k-1}^2 W_k^T),

so every step reduces to an m x m (here 6x6) solve rather than an n x n inverse.
S_k is symmetric positive definite and is solved via a Cholesky factorization
without forming S_k^{-1} explicitly.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.linalg import cho_factor, cho_solve


@dataclass
class FIMConfig:
    """Configuration for FIMAccumulator."""

    n_params: int = 10
    prior_variance: float = 1e6  # P_0 = prior_variance * I (uninformative prior)


class FIMAccumulator:
    """Recursive covariance accumulator using the exact Woodbury update.

    Maintains the posterior covariance P_k = F_k^{-1} of a weighted
    least-squares estimate under the model y = W theta + noise with
    noise ~ N(0, Sigma). Fisher information accumulates additively,
    F_k = F_{k-1} + W_k^T Sigma^{-1} W_k, while P_k is propagated in closed
    form so an m x m solve (m = measurement dim) replaces the n x n inverse.
    """

    def __init__(self, sigma: np.ndarray, config: FIMConfig | None = None) -> None:
        """Initialize the accumulator.

        Args:
            sigma: Measurement noise covariance, either the (m,) diagonal
                variances or the (m, m) diagonal matrix.
            config: n_params and prior variance for P_0.
        """
        self.config = config or FIMConfig()
        n = self.config.n_params

        sigma = np.asarray(sigma, dtype=np.float64)
        if sigma.ndim == 1:
            sigma = np.diag(sigma)
        if sigma.ndim != 2 or sigma.shape[0] != sigma.shape[1]:
            raise ValueError(f"sigma must be square, got {sigma.shape}")
        self._m = sigma.shape[0]
        self._Sigma = sigma
        self._Sigma_inv = np.linalg.inv(sigma)

        self._P = self.config.prior_variance * np.eye(n)
        self._b = np.zeros(n)
        self._n_samples = 0

    # ------------------------------------------------------------------
    # Update
    # ------------------------------------------------------------------

    def update(self, W: np.ndarray, y: np.ndarray) -> None:
        """Assimilate one measurement block (W, y) into the covariance.

        Args:
            W: Regressor block (m, n_params).
            y: Observation vector (m,).
        """
        W, y = self._validate(W, y)

        WP = W @ self._P  # (m, n)
        S = self._Sigma + WP @ W.T  # (m, m), symmetric positive definite
        cho = cho_factor(S)
        K = cho_solve(cho, WP)  # S^{-1} W P_{k-1}   (m, n)
        P = self._P - WP.T @ K  # P_{k-1} - P_{k-1} W^T S^{-1} W P_{k-1}
        self._P = 0.5 * (P + P.T)  # symmetrize against roundoff drift

        self._b = self._b + W.T @ (self._Sigma_inv @ y)
        self._n_samples += 1

    def a_opt_cost_if_added(self, W: np.ndarray) -> float:
        """Return Tr(P) that assimilating W would produce, without mutating state.

        Uses the closed form Tr(P_k) = Tr(P_{k-1}) - Tr(S_k^{-1} W P_{k-1}^2 W^T),
        with W P_{k-1}^2 W^T = (W P_{k-1})(W P_{k-1})^T since P_{k-1} is symmetric.
        """
        W = self._validate_W(W)

        WP = W @ self._P  # (m, n)
        S = self._Sigma + WP @ W.T  # (m, m)
        M = WP @ WP.T  # W P_{k-1}^2 W^T  (m, m)
        cho = cho_factor(S)
        X = cho_solve(cho, M)  # S^{-1} W P_{k-1}^2 W^T
        return float(np.trace(self._P) - np.trace(X))

    # ------------------------------------------------------------------
    # Read-outs
    # ------------------------------------------------------------------

    def trace_cov(self) -> float:
        """A-optimality read-out: Tr(P_k)."""
        return float(np.trace(self._P))

    def param_std(self) -> np.ndarray:
        """Marginal standard deviations sigma_i = sqrt([P_k]_ii)."""
        return np.sqrt(np.diag(self._P))

    def estimate(self) -> np.ndarray:
        """Weighted least-squares estimate theta_hat_k = P_k b_k."""
        return self._P @ self._b

    def covariance(self) -> np.ndarray:
        """Copy of the current covariance P_k."""
        return self._P.copy()

    @property
    def n_samples(self) -> int:
        return self._n_samples

    # ------------------------------------------------------------------
    # Internal helpers
    # ------------------------------------------------------------------

    def _validate_W(self, W: np.ndarray) -> np.ndarray:
        W = np.asarray(W, dtype=np.float64)
        n = self.config.n_params
        if W.ndim != 2 or W.shape != (self._m, n):
            raise ValueError(f"W must be ({self._m}, {n}), got {W.shape}")
        return W

    def _validate(self, W: np.ndarray, y: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        W = self._validate_W(W)
        y = np.asarray(y, dtype=np.float64).ravel()
        if y.shape[0] != self._m:
            raise ValueError(f"y length ({y.shape[0]}) != measurement dim ({self._m})")
        return W, y
