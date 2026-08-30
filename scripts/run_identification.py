"""CLI: inertial parameter identification pipeline.

Full pipeline: load optimized trajectory -> playback -> estimate -> compare with truth.

Uses tyro for CLI, with YAML defaults loaded from configs/identification_default.yaml.
"""

from __future__ import annotations

import json
import sys
import warnings
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import numpy as np
import tyro
import yaml

from ur5e_sim.core import names
from ur5e_sim.core.model_builder import build_ur5e_model
from ur5e_sim.identification.estimators import (
    BatchLeastSquares,
    BatchLSConfig,
    BatchTLSConfig,
    BatchTotalLeastSquares,
    RecursiveTotalLeastSquares,
    RTLSConfig,
)
from ur5e_sim.identification.estimators.types import EstimationResult
from ur5e_sim.identification.execution import PlaybackConfig, TrajectoryPlayback
from ur5e_sim.identification.io import load_optimization_result, result_to_trajectory
from ur5e_sim.identification.regressor import body_inertial_parameters_from_model

_N_INERTIAL_PARAMS = 10

_REPO_ROOT = Path(__file__).resolve().parents[1]
_DEFAULT_CONFIG = _REPO_ROOT / "configs" / "identification_default.yaml"
_LEGACY_PAYLOAD_XML = "scenes/objects/payload_flat.xml"


def _resolve_payload_xml(opt_result) -> str | None:
    """Return the payload MJCF the optimization result was generated against.

    Older result JSONs predate ``OptimizerConfig.payload_xml`` and have no
    ``payload_xml`` field. The optimizer always attaches a payload at
    ``names.PAYLOAD_BODY``, so a missing field implies the trajectory was
    optimized against the flat payload used before per-payload configuration
    existed; warn and fall back to it.
    """
    payload_xml = opt_result.config.payload_xml
    if payload_xml is not None:
        return payload_xml
    warnings.warn(
        "Optimization result JSON has no 'payload_xml' (legacy result); "
        f"defaulting to {_LEGACY_PAYLOAD_XML!r}.",
        stacklevel=2,
    )
    return _LEGACY_PAYLOAD_XML


@dataclass
class IdentificationConfig:
    """Configuration for the inertial identification demo."""

    result_json: str = "results/excitation/latest/result.json"
    estimator: str = "ls"
    noise_std: float = 0.0
    """Backward-compatible uniform independent noise for q, dq, and wrench."""
    noise_profile: Literal["none", "empirical"] = "none"
    """Coupled calibrated observation model; 'none' uses optional independent noise."""
    noise_std_q: float = 0.0
    """Independent Gaussian joint-position standard deviation."""
    noise_std_dq: float = 0.0
    """Independent Gaussian joint-velocity standard deviation."""
    noise_std_wrench: tuple[float, float, float, float, float, float] = (0.0,) * 6
    """Independent wrench std in [tx, ty, tz, fx, fy, fz] order (Nm, N)."""
    wrench_source: Literal["auto", "sensor", "analytic"] = "analytic"
    """Wrench source; analytic isolates the configured payload for simulation OLS."""
    seed: int = 42
    """Measurement-noise random seed."""
    regularization: float = 0.0
    output: str = "results/identification_result.json"


def _load_yaml_defaults() -> dict:
    if _DEFAULT_CONFIG.exists():
        with open(_DEFAULT_CONFIG) as f:
            data = yaml.safe_load(f) or {}
        return data
    return {}


def _build_config() -> IdentificationConfig:
    yaml_data = _load_yaml_defaults()
    kwargs: dict = {}

    # Map YAML sections to flat dataclass fields
    if "output" in yaml_data and "identification_result" in yaml_data["output"]:
        kwargs["output"] = yaml_data["output"]["identification_result"]
        kwargs["result_json"] = yaml_data["output"].get(
            "optimization_result", IdentificationConfig.result_json
        )

    playback = yaml_data.get("playback", {})
    for field_name in ("noise_profile", "noise_std_q", "noise_std_dq", "wrench_source", "seed"):
        if field_name in playback:
            kwargs[field_name] = playback[field_name]
    if "noise_std_wrench" in playback:
        wrench_noise = playback["noise_std_wrench"]
        if np.isscalar(wrench_noise):
            kwargs["noise_std_wrench"] = (float(wrench_noise),) * 6
        else:
            kwargs["noise_std_wrench"] = tuple(wrench_noise)

    default = IdentificationConfig(**kwargs)
    return tyro.cli(IdentificationConfig, default=default)


def _run_estimator(
    estimator_name: str,
    A: np.ndarray,
    y: np.ndarray,
    regularization: float,
) -> EstimationResult:
    """Run the selected estimator on regressor data."""
    if estimator_name == "ls":
        return BatchLeastSquares(BatchLSConfig(regularization=regularization)).estimate(A, y)
    elif estimator_name == "tls":
        return BatchTotalLeastSquares(BatchTLSConfig(regularization=regularization)).estimate(A, y)
    elif estimator_name == "rtls":
        rtls = RecursiveTotalLeastSquares(RTLSConfig())
        n_rows = A.shape[0]
        n_init = max(n_rows // 2, _N_INERTIAL_PARAMS + 1)
        n_init = min(n_init, n_rows)
        rtls.initialize(A[:n_init], y[:n_init])
        block_size = 6
        for i in range(n_init, n_rows, block_size):
            end = min(i + block_size, n_rows)
            rtls.update(A[i:end], y[i:end])
        return rtls.get_current_estimate()
    else:
        raise ValueError(f"Unknown estimator '{estimator_name}'. Choose 'ls', 'tls', or 'rtls'.")


def _print_comparison(true_params: np.ndarray, result: EstimationResult) -> None:
    """Print true vs estimated parameters with relative errors."""
    true_result = EstimationResult(phi=true_params)

    print("\n" + "=" * 70)
    print("IDENTIFICATION RESULTS")
    print("=" * 70)

    true_m, est_m = true_result.mass, result.mass
    rel_m = abs(est_m - true_m) / max(abs(true_m), 1e-15) * 100
    print("\n  Mass:")
    print(f"    True:      {true_m:.6f} kg")
    print(f"    Estimated: {est_m:.6f} kg")
    print(f"    Rel error: {rel_m:.4f}%")

    true_com, est_com = true_result.center_of_mass, result.center_of_mass
    print("\n  Center of mass [m]:")
    print(f"    True:      [{true_com[0]:.6f}, {true_com[1]:.6f}, {true_com[2]:.6f}]")
    print(f"    Estimated: [{est_com[0]:.6f}, {est_com[1]:.6f}, {est_com[2]:.6f}]")
    com_err = np.linalg.norm(est_com - true_com)
    com_ref = max(np.linalg.norm(true_com), 1e-15)
    print(f"    Abs error: {com_err:.6e} m")
    print(f"    Rel error: {com_err / com_ref * 100:.4f}%")

    true_I, est_I = true_result.inertia_at_com, result.inertia_at_com
    print("\n  Inertia at CoM [kg*m^2]:")
    print(f"    True diag:      [{true_I[0, 0]:.6e}, {true_I[1, 1]:.6e}, {true_I[2, 2]:.6e}]")
    print(f"    Estimated diag: [{est_I[0, 0]:.6e}, {est_I[1, 1]:.6e}, {est_I[2, 2]:.6e}]")
    I_err = np.linalg.norm(est_I - true_I, "fro")
    I_ref = max(np.linalg.norm(true_I, "fro"), 1e-15)
    print(f"    Frobenius error: {I_err:.6e}")
    print(f"    Rel error:       {I_err / I_ref * 100:.4f}%")

    print(f"\n  Condition number: {result.condition_number:.2f}")
    print(f"  Residual norm:    {result.residual_norm:.6e}")
    print(f"  Samples used:     {result.n_samples}")
    print("=" * 70)


def main() -> None:
    config = _build_config()

    if config.noise_std < 0.0:
        raise ValueError("noise_std must be non-negative")
    explicit_noise = (
        config.noise_std_q > 0.0
        or config.noise_std_dq > 0.0
        or any(value > 0.0 for value in config.noise_std_wrench)
    )
    if config.noise_std > 0.0 and (config.noise_profile != "none" or explicit_noise):
        raise ValueError(
            "legacy noise_std cannot be combined with noise_profile or axis-specific noise"
        )

    if config.noise_std > 0.0:
        noise_std_q: float | tuple[float, ...] = config.noise_std
        noise_std_dq: float | tuple[float, ...] = config.noise_std
        noise_std_wrench: float | tuple[float, ...] = config.noise_std
    else:
        noise_std_q = config.noise_std_q
        noise_std_dq = config.noise_std_dq
        noise_std_wrench = config.noise_std_wrench

    result_path = Path(config.result_json)
    if not result_path.exists():
        print(f"Error: optimization result not found: {result_path}")
        print("Run optimize_trajectory first to generate it.")
        sys.exit(1)

    print(f"Loading optimization result from {config.result_json}")
    opt_result = load_optimization_result(config.result_json)
    trajectory = result_to_trajectory(opt_result)
    print(f"Trajectory: {len(trajectory.time)} steps, duration={trajectory.time[-1]:.2f}s")

    payload_xml = _resolve_payload_xml(opt_result)
    model, data = build_ur5e_model(payload_xml=payload_xml)
    print(f"Built identification model via MjSpec (payload_xml={payload_xml!r})")

    true_params_obj = body_inertial_parameters_from_model(model, names.PAYLOAD_BODY)
    true_phi = true_params_obj.to_vector()
    print(f"True parameters for '{names.PAYLOAD_BODY}': mass={true_params_obj.mass:.6f} kg")

    playback_config = PlaybackConfig(
        use_pd_control=False,
        noise_std_q=noise_std_q,
        noise_std_dq=noise_std_dq,
        noise_std_wrench=noise_std_wrench,
        noise_profile=config.noise_profile,
        wrench_source=config.wrench_source,
    )
    has_noise = config.noise_profile != "none" or config.noise_std > 0.0 or explicit_noise
    rng = np.random.default_rng(config.seed) if has_noise else None

    playback = TrajectoryPlayback(model, data, playback_config)
    print("Executing trajectory playback...")
    buffer = playback.execute(trajectory, rng=rng)
    print(f"Collected {len(buffer)} samples")

    print("Building regressor matrices...")
    A, y_vec = buffer.build_regressor_data(model, data, names.PAYLOAD_BODY, names.FT_SITE)
    print(f"Regressor shape: A={A.shape}, y={y_vec.shape}")

    print(f"Running estimator: {config.estimator}")
    result = _run_estimator(config.estimator, A, y_vec, config.regularization)

    _print_comparison(true_phi, result)

    output_path = Path(config.output)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_data = {
        "estimator": config.estimator,
        "noise_std": config.noise_std,
        "noise_profile": config.noise_profile,
        "noise_std_q": config.noise_std_q,
        "noise_std_dq": config.noise_std_dq,
        "noise_std_wrench": list(config.noise_std_wrench),
        "wrench_source": config.wrench_source,
        "seed": config.seed,
        "regularization": config.regularization,
        "true_parameters": {
            "phi": true_phi.tolist(),
            "mass": float(true_phi[0]),
            "center_of_mass": (true_phi[1:4] / max(abs(true_phi[0]), 1e-15)).tolist(),
        },
        "estimated": result.to_dict(),
        "source_trajectory": config.result_json,
    }
    with open(output_path, "w") as f:
        json.dump(output_data, f, indent=2)
    print(f"\nSaved identification result to {output_path}")


if __name__ == "__main__":
    main()
