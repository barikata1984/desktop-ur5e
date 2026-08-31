from __future__ import annotations

import mujoco
import numpy as np

from .constraints import _TrajectoryCache, build_trajectory_from_params
from .noise import FT300S_SPEC_NOISE_STD
from .regressor import compute_condition_number, compute_stacked_body_regressor

# Backward-compatible public name. Package wrench order is moment first:
# [tx, ty, tz, fx, fy, fz] (torque Nm, force N).
FT300S_NOISE_STD: tuple[float, ...] = FT300S_SPEC_NOISE_STD

_NUM_WRENCH_AXES = 6
_NUM_INERTIAL_PARAMS = 10
# FT offset columns prepended by compute_stacked_body_regressor(with_ft_offset=True).
_NUM_FT_OFFSET_PARAMS = 6


def _compute_stacked_regressor(
    x: np.ndarray,
    cache: _TrajectoryCache,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_name: str,
    subsample_factor: int,
    with_ft_offset: bool = False,
    site_name: str | None = None,
) -> np.ndarray:
    """Build stacked regressor from coefficient vector (shared by objectives)."""
    sample = cache.get(x)
    return compute_stacked_body_regressor(
        model,
        data,
        sample.position,
        sample.velocity,
        sample.acceleration,
        body_name,
        subsample_factor=subsample_factor,
        with_ft_offset=with_ft_offset,
        site_name=site_name,
    )


def _row_noise_weights(noise_std: np.ndarray | tuple[float, ...]) -> np.ndarray:
    """Per-row 1/sigma weights of one 6-row sample block.

    ``noise_std`` and the regressor both use spatial-force order
    [tx, ty, tz, fx, fy, fz].
    """
    sigma = np.asarray(noise_std, dtype=np.float64)
    if sigma.shape != (_NUM_WRENCH_AXES,):
        raise ValueError(f"noise_std must have shape ({_NUM_WRENCH_AXES},)")
    if np.any(sigma <= 0.0):
        raise ValueError("noise_std entries must be positive")
    return 1.0 / sigma


def apply_noise_weights(
    stacked: np.ndarray,
    noise_std: np.ndarray | tuple[float, ...] = FT300S_NOISE_STD,
) -> np.ndarray:
    """Row-scale a stacked regressor by Sigma^(-1/2) (per-axis noise weighting)."""
    matrix = np.asarray(stacked, dtype=np.float64)
    n_samples, remainder = divmod(matrix.shape[0], _NUM_WRENCH_AXES)
    if remainder != 0:
        raise ValueError("stacked regressor row count must be a multiple of 6")
    weights = np.tile(_row_noise_weights(noise_std), n_samples)
    return matrix * weights[:, None]


def _normalized_weighted_rows(
    stacked: np.ndarray,
    noise_std: np.ndarray | tuple[float, ...],
) -> np.ndarray:
    """Noise-weighted regressor scaled so W^T W is the per-sample information."""
    n_samples = np.asarray(stacked).shape[0] // _NUM_WRENCH_AXES
    return apply_noise_weights(stacked, noise_std) / np.sqrt(n_samples)


def _gram_logdet(matrix: np.ndarray) -> float:
    """log det(matrix^T matrix) via Cholesky. Raises LinAlgError if not positive definite."""
    factor = np.linalg.cholesky(matrix.T @ matrix)
    return 2.0 * float(np.sum(np.log(np.diag(factor))))


def ds_optimal_value(
    stacked: np.ndarray,
    *,
    with_ft_offset: bool,
    noise_std: np.ndarray | tuple[float, ...] = FT300S_NOISE_STD,
) -> float:
    """Ds-optimality objective -log det(I_s) of a stacked regressor.

    The FT offset columns are marginalized through the identity
    ``logdet(I_s) = logdet(I) - logdet(I_nn)``, so the Schur complement is never
    formed. ``I`` is the per-sample information of the noise-weighted regressor;
    the sample-count normalization only shifts the value by a constant. Column
    normalization is deliberately not applied: it would erase the amplitude
    information this objective is meant to reward. Returns inf when a Cholesky
    factorization fails (degenerate trajectory), matching the condition-number
    objective's convention.
    """
    rows = _normalized_weighted_rows(stacked, noise_std)
    try:
        logdet_information = _gram_logdet(rows)
        logdet_nuisance = _gram_logdet(rows[:, :_NUM_FT_OFFSET_PARAMS]) if with_ft_offset else 0.0
    except np.linalg.LinAlgError:
        return float("inf")
    value = -(logdet_information - logdet_nuisance)
    return value if np.isfinite(value) else float("inf")


def raw_d_optimal_value(stacked: np.ndarray) -> float:
    """Return the unweighted ``-log det(F.T @ F)`` criterion.

    This is deliberately distinct from :func:`ds_optimal_value`: it applies no
    sample-count normalization, noise weighting, nuisance columns, or column
    normalization.  The input must therefore be the ten-column clean inertial
    regressor used by the raw D-opt campaign.
    """
    matrix = np.asarray(stacked, dtype=np.float64)
    if matrix.ndim != 2 or matrix.shape[1] != _NUM_INERTIAL_PARAMS:
        raise ValueError(f"raw D-opt requires a 2-D regressor with {_NUM_INERTIAL_PARAMS} columns")
    try:
        value = -_gram_logdet(matrix)
    except np.linalg.LinAlgError:
        return float("inf")
    return value if np.isfinite(value) else float("inf")


def marginalized_information_matrix(
    stacked: np.ndarray,
    *,
    with_ft_offset: bool,
    noise_std: np.ndarray | tuple[float, ...] = FT300S_NOISE_STD,
    parameter_scale: np.ndarray | None = None,
) -> np.ndarray:
    """Information matrix of the inertial parameters after FT offset marginalization.

    Reporting path only (the objective uses the logdet identity instead). The
    Schur complement is formed explicitly here because lambda_min and
    trace(I_s^-1) need the matrix itself. ``parameter_scale`` normalizes the
    parameter columns to a fixed unit scale so that the scale-dependent E/A
    metrics stay comparable across runs; None means the SI unit scale.
    """
    rows = _normalized_weighted_rows(stacked, noise_std)
    n_nuisance = _NUM_FT_OFFSET_PARAMS if with_ft_offset else 0
    if parameter_scale is not None:
        scale = np.asarray(parameter_scale, dtype=np.float64)
        if scale.shape != (rows.shape[1] - n_nuisance,):
            raise ValueError("parameter_scale must match the number of parameter columns")
        rows = rows.copy()
        rows[:, n_nuisance:] *= scale
    information = rows.T @ rows
    if not with_ft_offset:
        return information
    nuisance = information[:n_nuisance, :n_nuisance]
    cross = information[n_nuisance:, :n_nuisance]
    return information[n_nuisance:, n_nuisance:] - cross @ np.linalg.solve(nuisance, cross.T)


def information_metrics(
    stacked: np.ndarray,
    *,
    with_ft_offset: bool,
    noise_std: np.ndarray | tuple[float, ...] = FT300S_NOISE_STD,
    parameter_scale: np.ndarray | None = None,
) -> dict[str, float]:
    """E/A/D metrics (lambda_min, trace(I_s^-1), logdet(I_s)) of the marginalized matrix."""
    try:
        information = marginalized_information_matrix(
            stacked,
            with_ft_offset=with_ft_offset,
            noise_std=noise_std,
            parameter_scale=parameter_scale,
        )
        eigenvalues = np.linalg.eigvalsh(information)
    except np.linalg.LinAlgError:
        return {
            "lambda_min": float("nan"),
            "trace_inverse": float("inf"),
            "logdet": float("-inf"),
        }
    lambda_min = float(eigenvalues[0])
    if lambda_min <= 0.0:
        return {
            "lambda_min": lambda_min,
            "trace_inverse": float("inf"),
            "logdet": float("-inf"),
        }
    return {
        "lambda_min": lambda_min,
        "trace_inverse": float(np.sum(1.0 / eigenvalues)),
        "logdet": float(np.sum(np.log(eigenvalues))),
    }


def condition_number_objective(
    x: np.ndarray,
    cache: _TrajectoryCache,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_name: str,
    subsample_factor: int,
    with_ft_offset: bool = False,
    column_scale: bool = False,
    site_name: str | None = None,
) -> float:
    """Compute condition number of the stacked body regressor.

    Returns inf on numerical failure (degenerate trajectory) to steer
    the optimizer away.
    """
    try:
        stacked = _compute_stacked_regressor(
            x,
            cache,
            model,
            data,
            body_name,
            subsample_factor,
            with_ft_offset,
            site_name=site_name,
        )
        return compute_condition_number(stacked, column_scale=column_scale)
    except np.linalg.LinAlgError:
        return float("inf")


def d_optimal_objective(
    x: np.ndarray,
    cache: _TrajectoryCache,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_name: str,
    subsample_factor: int,
    with_ft_offset: bool = False,
    noise_std: np.ndarray | tuple[float, ...] = FT300S_NOISE_STD,
    site_name: str | None = None,
) -> float:
    """Ds-optimality objective: -log det(I_s) with the FT offsets marginalized out."""
    try:
        stacked = _compute_stacked_regressor(
            x,
            cache,
            model,
            data,
            body_name,
            subsample_factor,
            with_ft_offset,
            site_name=site_name,
        )
    except np.linalg.LinAlgError:
        return float("inf")
    return ds_optimal_value(stacked, with_ft_offset=with_ft_offset, noise_std=noise_std)


def d_optimal_with_cond(
    x: np.ndarray,
    cache: _TrajectoryCache,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_name: str,
    subsample_factor: int,
    with_ft_offset: bool = False,
    column_scale: bool = False,
    noise_std: np.ndarray | tuple[float, ...] = FT300S_NOISE_STD,
    site_name: str | None = None,
) -> tuple[float, float]:
    """Compute the Ds-optimality objective and condition number from one regressor build.

    Returns (ds_optimal_value, condition_number). ``column_scale`` applies to the
    reported condition number only; the Ds objective never normalizes columns.
    """
    try:
        stacked = _compute_stacked_regressor(
            x,
            cache,
            model,
            data,
            body_name,
            subsample_factor,
            with_ft_offset,
            site_name=site_name,
        )
        ds_opt = ds_optimal_value(stacked, with_ft_offset=with_ft_offset, noise_std=noise_std)
        cond = compute_condition_number(stacked, column_scale=column_scale)
        return ds_opt, cond
    except np.linalg.LinAlgError:
        return float("inf"), float("inf")


def raw_d_optimal_with_cond(
    x: np.ndarray,
    cache: _TrajectoryCache,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_name: str,
    subsample_factor: int,
    site_name: str | None = None,
) -> tuple[float, float]:
    """Compute raw D-opt and raw ``cond(F)`` from one clean regressor build."""
    try:
        stacked = _compute_stacked_regressor(
            x,
            cache,
            model,
            data,
            body_name,
            subsample_factor,
            with_ft_offset=False,
            site_name=site_name,
        )
        objective = raw_d_optimal_value(stacked)
        condition_number = compute_condition_number(stacked, column_scale=False)
        return objective, condition_number
    except np.linalg.LinAlgError:
        return float("inf"), float("inf")


def evaluate_information_metrics(
    x: np.ndarray,
    cache: _TrajectoryCache,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_name: str,
    subsample_factor: int,
    with_ft_offset: bool = False,
    noise_std: np.ndarray | tuple[float, ...] = FT300S_NOISE_STD,
    site_name: str | None = None,
) -> dict[str, float]:
    """E/A/D metrics of a trajectory, for reporting alongside any objective type."""
    try:
        stacked = _compute_stacked_regressor(
            x,
            cache,
            model,
            data,
            body_name,
            subsample_factor,
            with_ft_offset,
            site_name=site_name,
        )
    except np.linalg.LinAlgError:
        return {
            "lambda_min": float("nan"),
            "trace_inverse": float("inf"),
            "logdet": float("-inf"),
        }
    return information_metrics(stacked, with_ft_offset=with_ft_offset, noise_std=noise_std)


def evaluate_full_resolution(
    x: np.ndarray,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_name: str,
    num_joints: int,
    num_harmonics: int,
    base_freq: float,
    duration: float,
    fps: float,
    q0: np.ndarray,
    with_ft_offset: bool = False,
    column_scale: bool = False,
    site_name: str | None = None,
) -> tuple[float, np.ndarray]:
    """Evaluate objective at full resolution (no subsampling).

    Returns (condition_number, stacked_regressor).
    """
    sample = build_trajectory_from_params(
        x, num_joints, num_harmonics, base_freq, duration, fps, q0
    )
    stacked = compute_stacked_body_regressor(
        model,
        data,
        sample.position,
        sample.velocity,
        sample.acceleration,
        body_name,
        subsample_factor=1,
        with_ft_offset=with_ft_offset,
        site_name=site_name,
    )
    cond = compute_condition_number(stacked, column_scale=column_scale)
    return cond, stacked
