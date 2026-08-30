"""CLI: re-evaluate saved excitation trajectories with the E/A/D information metrics.

Every trajectory is rebuilt from its stored Fourier coefficients onto a common
duration/sampling grid so that the metrics are comparable across runs that were
optimized under different horizons. Metrics come from
``identification.objective.information_metrics`` (noise-weighted information
matrix with the FT offsets marginalized out); this script never computes them
itself.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import mujoco
import tyro

from ur5e_sim.core import names
from ur5e_sim.core.model_builder import build_ur5e_model
from ur5e_sim.identification.constraints import build_trajectory_from_params
from ur5e_sim.identification.io import load_optimization_result
from ur5e_sim.identification.objective import FT300S_NOISE_STD, information_metrics
from ur5e_sim.identification.regressor import compute_stacked_body_regressor


@dataclass
class EvaluateSavedConfig:
    """Configuration for the saved-trajectory re-evaluation."""

    roots: tuple[str, ...] = ("results/excitation",)
    """Directories holding ``<run>/result.json`` files, or result.json paths."""
    duration: float = 10.0
    """Common horizon [s] all trajectories are resampled onto."""
    fps: float = 100.0
    """Common sampling rate [Hz]."""
    subsample_factor: int = 1
    """Regressor subsampling; 1 uses every sample of the common grid."""
    ft_noise_std: tuple[float, float, float, float, float, float] = FT300S_NOISE_STD
    """Per-axis FT noise std [tx, ty, tz, fx, fy, fz] (Nm, N)."""
    output: str = "results/excitation/information_metrics.json"
    """Where the per-trajectory metrics table is written."""


@dataclass
class _ModelCache:
    """Reuses one MuJoCo model per payload MJCF across trajectories."""

    _models: dict[str | None, tuple[mujoco.MjModel, mujoco.MjData]] = field(default_factory=dict)

    def get(self, payload_xml: str | None) -> tuple[mujoco.MjModel, mujoco.MjData]:
        if payload_xml not in self._models:
            self._models[payload_xml] = build_ur5e_model(payload_xml=payload_xml)
        return self._models[payload_xml]


def _discover_results(roots: tuple[str, ...]) -> list[Path]:
    """Collect result.json paths, deduplicated by target (drops the ``latest`` symlink)."""
    found: dict[Path, Path] = {}
    for root in roots:
        path = Path(root)
        candidates = [path] if path.is_file() else sorted(path.glob("*/result.json"))
        for candidate in candidates:
            found.setdefault(candidate.resolve(), candidate)
    return [found[key] for key in sorted(found)]


def _evaluate_one(
    result_path: Path,
    config: EvaluateSavedConfig,
    models: _ModelCache,
) -> dict:
    result = load_optimization_result(result_path)
    cfg = result.config
    model, data = models.get(cfg.payload_xml)
    sample = build_trajectory_from_params(
        result.x_opt,
        cfg.num_joints,
        cfg.num_harmonics,
        cfg.base_freq,
        config.duration,
        config.fps,
        result.q0,
    )
    stacked = compute_stacked_body_regressor(
        model,
        data,
        sample.position,
        sample.velocity,
        sample.acceleration,
        names.PAYLOAD_BODY,
        subsample_factor=config.subsample_factor,
        with_ft_offset=cfg.with_ft_offset,
        site_name=names.FT_SITE,
    )
    metrics = information_metrics(
        stacked,
        with_ft_offset=cfg.with_ft_offset,
        noise_std=config.ft_noise_std,
        parameter_scale=None,
    )
    return {
        "trajectory_id": result_path.parent.name,
        "result_path": str(result_path),
        "feasible": bool(result.feasible),
        "condition_number": float(result.condition_number),
        "num_harmonics": cfg.num_harmonics,
        "base_freq": cfg.base_freq,
        "source_duration": cfg.duration,
        "with_ft_offset": bool(cfg.with_ft_offset),
        "num_samples": int(sample.position.shape[0]),
        "lambda_min": metrics["lambda_min"],
        "trace_inverse": metrics["trace_inverse"],
        "logdet": metrics["logdet"],
    }


def _assign_ranks(rows: list[dict]) -> None:
    """Rank the feasible subset per criterion (1 = best); infeasible rows get None."""
    feasible = [row for row in rows if row["feasible"]]
    criteria = {
        "rank_e": (lambda row: -row["lambda_min"]),
        "rank_a": (lambda row: row["trace_inverse"]),
        "rank_d": (lambda row: -row["logdet"]),
    }
    for row in rows:
        for key in criteria:
            row[key] = None
    for key, sort_key in criteria.items():
        for rank, row in enumerate(sorted(feasible, key=sort_key), start=1):
            row[key] = rank


def _format_table(rows: list[dict]) -> str:
    header = (
        f"{'trajectory_id':<36} {'feas':>5} {'cond':>9} "
        f"{'lambda_min':>12} {'trace(I^-1)':>12} {'logdet':>10} {'E/A/D rank':>12}"
    )
    lines = [header, "-" * len(header)]
    for row in rows:
        ranks = f"{row['rank_e']}/{row['rank_a']}/{row['rank_d']}" if row["feasible"] else "-"
        lines.append(
            f"{row['trajectory_id']:<36} {str(row['feasible']):>5} "
            f"{row['condition_number']:>9.4f} {row['lambda_min']:>12.6g} "
            f"{row['trace_inverse']:>12.6g} {row['logdet']:>10.4f} {ranks:>12}"
        )
    return "\n".join(lines)


def main() -> None:
    config = tyro.cli(EvaluateSavedConfig)
    result_paths = _discover_results(config.roots)
    if not result_paths:
        raise SystemExit(f"no result.json found under {list(config.roots)}")

    models = _ModelCache()
    rows = [_evaluate_one(path, config, models) for path in result_paths]
    _assign_ranks(rows)
    rows.sort(key=lambda row: -row["logdet"])

    payload = {
        "conditions": {
            "duration": config.duration,
            "fps": config.fps,
            "subsample_factor": config.subsample_factor,
            "ft_noise_std": list(config.ft_noise_std),
            "parameter_scale": None,
            "marginalized": "ft_offset (6 params) when with_ft_offset",
        },
        "trajectories": rows,
    }
    output_path = Path(config.output)
    output_path.parent.mkdir(parents=True, exist_ok=True)
    with open(output_path, "w") as f:
        json.dump(payload, f, indent=2)

    print(f"Evaluated {len(rows)} trajectories at {config.duration}s / {config.fps:.0f} Hz")
    print(f"  FT noise std [tx, ty, tz, fx, fy, fz] (Nm, N): {list(config.ft_noise_std)}")
    print("  parameter scale: identity (SI units)")
    print()
    print(_format_table(rows))
    print()
    print(f"  Output: {output_path}")


if __name__ == "__main__":
    main()
