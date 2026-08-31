"""CLI: optimize an excitation trajectory for inertial parameter identification.

Uses tyro for CLI, with YAML defaults loaded from configs/identification_default.yaml.
"""

from __future__ import annotations

import sys
from collections.abc import Sequence
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path

import numpy as np
import tyro
import yaml

from ur5e_sim.core import names
from ur5e_sim.core.env import get_workspace_bounds
from ur5e_sim.core.layout import DofLayout
from ur5e_sim.core.model_builder import build_ur5e_model
from ur5e_sim.identification.collision import CollisionConfig
from ur5e_sim.identification.io import (
    result_to_trajectory,
    save_optimization_result,
    save_trajectory_json,
)
from ur5e_sim.identification.optimizer import (
    EarlyStopConfig,
    ExcitationOptimizer,
    OptimizerConfig,
    WandbConfig,
)
from ur5e_sim.identification.working_set import WorkingSetConfig
from ur5e_sim.identification.workspace import EeVelocityConfig, WorkspaceConstraintConfig

_REPO_ROOT = Path(__file__).resolve().parents[1]
_DEFAULT_CONFIG = _REPO_ROOT / "configs" / "identification_default.yaml"


@dataclass
class OptimizeExcitationConfig:
    """Configuration for excitation trajectory optimization."""

    model: str = ""  # Unused: model is now built by build_ur5e_model()
    config: str = str(_DEFAULT_CONFIG)  # YAML defaults file; CLI flags still win over it
    num_harmonics: int = 5
    base_freq: float = 0.2
    duration: float = 5.0
    fps: float = 100.0
    q0: tuple[float, ...] = ()  # Trajectory centre pose (6 rad); empty: model home keyframe
    subsample_factor: int = 5
    n_monte_carlo: int = 20
    max_iter: int = 200
    seed: int = 42
    max_displacement: float = 0.0
    enable_collision: bool = True
    collision_safety_margin_m: float = 0.0
    collision_extra_excluded_body_pairs: tuple[tuple[str, str], ...] = ()
    enable_payload_workspace: bool = True
    payload_workspace_half_extent_delta: float = 0.0
    payload_workspace_center_y_offset: float = 0.0
    ee_max_linear_velocity: float = 0.25
    ee_velocity_site: str = names.EE_SITE
    dq_max: float = np.pi / 2
    ddq_max: float = np.pi
    q_abs_max: float = 2.0 * np.pi
    joint_limit_scale: float = 1.0
    decision_scale: tuple[float, ...] = ()
    use_fourier_bounds: bool = False
    with_ft_offset: bool = True
    column_scale: bool = True
    n_workers: int = 1
    objective: str = "condition_number"
    # Per-axis FT noise standard deviations [tx, ty, tz, fx, fy, fz] (Nm, N), FT300-S defaults.
    ft_noise_std: tuple[float, float, float, float, float, float] = (
        0.005,
        0.005,
        0.003,
        0.1,
        0.1,
        0.1,
    )
    output: str = ""  # empty: save to results/excitation/<timestamp>/result.json
    trajectory_output: str = ""  # empty: save to results/excitation/<timestamp>/trajectory.json
    trajectory_fps: float = 0.0
    wandb: bool = True
    wandb_project: str = "ur5e-excitation"
    wandb_run_name: str | None = None
    early_stop: bool = False
    early_stop_patience: int = 5
    early_stop_target_cond: float = 0.0
    continuation_stages: int = 0
    continuation_max_bound_scale: float = 2.0
    continuation_max_iter: int = 300
    continuation_condition_tolerance: float = 1.015
    continuation_interior_scale: float = 0.98
    continuation_rhobeg: float = 0.002
    continuation_feasibility_buffer: float = 1e-6
    use_active_working_set: bool = False
    working_set_inner_iterations: int = 10
    use_feasible_start: bool = False
    feasible_start_margin: float = 0.02
    use_best_feasible_incumbent: bool = False


def _load_yaml_defaults(path: Path) -> dict:
    if path.exists():
        with open(path) as f:
            data = yaml.safe_load(f) or {}
        return data
    return {}


def _config_path_from_argv(argv: Sequence[str]) -> Path:
    """Resolve --config before tyro parses argv, since it selects the defaults themselves."""
    for index, token in enumerate(argv):
        if token == "--config" and index + 1 < len(argv):
            return Path(argv[index + 1])
        if token.startswith("--config="):
            return Path(token.split("=", 1)[1])
    return _DEFAULT_CONFIG


def _build_config() -> OptimizeExcitationConfig:
    config_path = _config_path_from_argv(sys.argv[1:])
    yaml_data = _load_yaml_defaults(config_path)
    kwargs: dict = {"config": str(config_path)}

    # Map YAML sections to flat dataclass fields
    if "model" in yaml_data and "path" in yaml_data["model"]:
        kwargs["model"] = yaml_data["model"]["path"]

    traj = yaml_data.get("trajectory", {})
    for key in ("num_harmonics", "base_freq", "duration", "fps"):
        if key in traj:
            kwargs[key] = traj[key]
    if "q0" in traj:
        kwargs["q0"] = tuple(float(v) for v in traj["q0"])

    opt = yaml_data.get("optimizer", {})
    mapping = {
        "subsample_factor": "subsample_factor",
        "n_monte_carlo": "n_monte_carlo",
        "max_iter_per_start": "max_iter",
        "seed": "seed",
        "objective": "objective",
        "ft_noise_std": "ft_noise_std",
        "continuation_stages": "continuation_stages",
        "continuation_max_bound_scale": "continuation_max_bound_scale",
        "continuation_max_iter": "continuation_max_iter",
        "continuation_condition_tolerance": "continuation_condition_tolerance",
        "continuation_interior_scale": "continuation_interior_scale",
        "continuation_rhobeg": "continuation_rhobeg",
        "continuation_feasibility_buffer": "continuation_feasibility_buffer",
        "use_active_working_set": "use_active_working_set",
        "working_set_inner_iterations": "working_set_inner_iterations",
        "use_feasible_start": "use_feasible_start",
        "feasible_start_margin": "feasible_start_margin",
        "use_best_feasible_incumbent": "use_best_feasible_incumbent",
        "decision_scale": "decision_scale",
    }
    for yaml_key, config_key in mapping.items():
        if yaml_key in opt:
            kwargs[config_key] = opt[yaml_key]
    if "ft_noise_std" in kwargs:
        kwargs["ft_noise_std"] = tuple(kwargs["ft_noise_std"])
    if "decision_scale" in kwargs:
        kwargs["decision_scale"] = tuple(kwargs["decision_scale"])

    jl = yaml_data.get("joint_limits", {})
    if "q_abs_max" in jl:
        kwargs["q_abs_max"] = jl["q_abs_max"]
    elif "q_min" in jl and "q_max" in jl:
        q_min = np.asarray(jl["q_min"], dtype=np.float64)
        q_max = np.asarray(jl["q_max"], dtype=np.float64)
        if q_min.shape != (6,) or q_max.shape != (6,) or not np.allclose(q_min, -q_max):
            raise ValueError("CLI YAML requires symmetric six-axis q_min/q_max")
        if not np.allclose(q_max, q_max[0]):
            raise ValueError("CLI YAML currently requires one absolute position limit")
        kwargs["q_abs_max"] = float(q_max[0])
    if "dq_max" in jl:
        kwargs["dq_max"] = jl["dq_max"]
    if "ddq_max" in jl:
        kwargs["ddq_max"] = jl["ddq_max"]
    if "joint_limit_scale" in jl:
        kwargs["joint_limit_scale"] = jl["joint_limit_scale"]

    ee = yaml_data.get("ee_velocity", {})
    if "max_linear_velocity" in ee:
        kwargs["ee_max_linear_velocity"] = ee["max_linear_velocity"]
    if "site" in ee:
        kwargs["ee_velocity_site"] = ee["site"]

    col = yaml_data.get("collision", {})
    if "safety_margin_m" in col:
        kwargs["collision_safety_margin_m"] = col["safety_margin_m"]
    if "extra_excluded_body_pairs" in col:
        kwargs["collision_extra_excluded_body_pairs"] = tuple(
            (str(pair[0]), str(pair[1])) for pair in col["extra_excluded_body_pairs"]
        )
    # collision.safety_margin belongs to the retired analytic checker and is not
    # read by the mj_geomDistance-based CollisionChecker; only safety_margin_m is.
    # A non-zero value there advertises a clearance buffer that never reaches the
    # constraint, so say so loudly. This warns rather than raises so the archived
    # A/B configs, which all carry the dead key, stay runnable as-is.
    if float(col.get("safety_margin", 0.0)) != 0.0:
        print(
            f"WARNING: {config_path}: collision.safety_margin="
            f"{col['safety_margin']} is DEPRECATED and IGNORED by the current "
            "collision checker; the effective margin is collision.safety_margin_m="
            f"{kwargs.get('collision_safety_margin_m', 0.0)} m.",
            file=sys.stderr,
            flush=True,
        )

    ws = yaml_data.get("workspace", {})
    if "payload_half_extent_delta" in ws:
        kwargs["payload_workspace_half_extent_delta"] = ws["payload_half_extent_delta"]
    if "payload_center_y_offset" in ws:
        kwargs["payload_workspace_center_y_offset"] = ws["payload_center_y_offset"]

    # NOTE: yaml output.optimization_result is intentionally NOT mapped to `output`.
    # It now points at results/excitation/latest/result.json (a read path for downstream
    # scripts); mapping it here would defeat the timestamped-directory mechanism.

    default = OptimizeExcitationConfig(**kwargs)
    return tyro.cli(OptimizeExcitationConfig, default=default)


_PAYLOAD_XML = "scenes/objects/payload_flat.xml"


def _adjust_workspace_bounds(
    box_lower: np.ndarray,
    box_upper: np.ndarray,
    *,
    half_extent_delta: float,
    center_y_offset: float,
) -> tuple[np.ndarray, np.ndarray]:
    """Adjust all box half-extents uniformly and translate its centre along world Y."""
    center = 0.5 * (box_lower + box_upper)
    center[1] += center_y_offset
    half_extents = 0.5 * (box_upper - box_lower) + half_extent_delta
    if np.any(half_extents <= 0.0):
        raise ValueError("payload workspace half-extents must remain positive")
    return center - half_extents, center + half_extents


def _create_run_dir() -> Path:
    """Create results/excitation/<timestamp>/ and point the ``latest`` symlink at it."""
    run_dir = Path("results/excitation") / datetime.now().strftime("%Y%m%d_%H%M%S")
    run_dir.mkdir(parents=True, exist_ok=True)
    latest = run_dir.parent / "latest"
    latest.unlink(missing_ok=True)
    latest.symlink_to(run_dir.name)  # relative link: survives moving results/excitation/
    print(f"  Output directory: {run_dir.resolve()}")
    print(f"  Latest symlink: {latest} -> {run_dir.name}")
    return run_dir


def main() -> None:
    config = _build_config()

    model, data = build_ur5e_model(payload_xml=_PAYLOAD_XML)
    layout = DofLayout.from_model(model)
    if config.q0:
        if len(config.q0) != 6:
            raise ValueError(f"q0 override must have 6 entries, got {len(config.q0)}: {config.q0}")
        q0 = np.asarray(config.q0, dtype=np.float64)
        q0_source = "config override"
    else:
        q0 = layout.arm(data.qpos).copy()
        q0_source = "model home keyframe"

    workspace_config: WorkspaceConstraintConfig | None = None
    if config.max_displacement > 0:
        workspace_config = WorkspaceConstraintConfig(max_displacement=config.max_displacement)

    collision_config: CollisionConfig | None = None
    if config.enable_collision:
        # safety_margin is the retired analytic checker's field and is never read;
        # zeroing it keeps the saved result.json from advertising a second margin
        # next to the live safety_margin_m.
        collision_config = CollisionConfig(
            safety_margin=0.0,
            safety_margin_m=config.collision_safety_margin_m,
            # Append rather than replace: the default gripper<->payload grasp
            # exclusion must survive whatever the config adds on top.
            excluded_body_name_pairs=(
                CollisionConfig.excluded_body_name_pairs
                + tuple(config.collision_extra_excluded_body_pairs)
            ),
        )

    payload_workspace_config: WorkspaceConstraintConfig | None = None
    if config.enable_payload_workspace:
        try:
            box_lower, box_upper = get_workspace_bounds(model, data)
            box_lower, box_upper = _adjust_workspace_bounds(
                box_lower,
                box_upper,
                half_extent_delta=config.payload_workspace_half_extent_delta,
                center_y_offset=config.payload_workspace_center_y_offset,
            )
            print(f"  payload workspace bounds: {box_lower} .. {box_upper}")
            payload_workspace_config = WorkspaceConstraintConfig(
                box_lower=box_lower, box_upper=box_upper
            )
        except RuntimeError:
            print(
                "WARNING: workspace region geom not found — workspace constraint disabled",
                flush=True,
            )

    ee_velocity_config: EeVelocityConfig | None = None
    if config.ee_max_linear_velocity > 0:
        ee_velocity_config = EeVelocityConfig(
            max_linear_velocity=config.ee_max_linear_velocity,
            site_name=config.ee_velocity_site,
        )

    joint_limits: JointLimits | None = None
    has_vel = config.dq_max > 0
    has_acc = config.ddq_max > 0
    if config.q_abs_max > 0 or has_vel or has_acc:
        from ur5e_sim.identification.constraints import JointLimits

        kwargs_jl: dict = {
            "q_min": np.full(6, -config.q_abs_max),
            "q_max": np.full(6, config.q_abs_max),
        }
        if has_vel:
            kwargs_jl["dq_max"] = np.full(6, config.dq_max)
        if has_acc:
            kwargs_jl["ddq_max"] = np.full(6, config.ddq_max)
        joint_limits = JointLimits(**kwargs_jl)

    use_fourier_bounds = config.use_fourier_bounds and (has_vel or has_acc)
    enable_vel_constraint = has_vel and not use_fourier_bounds

    # Resolve output paths up front so the timestamped run_dir (when used) can be
    # wired into OptimizerConfig.iter_log_dir before optimization starts.
    if config.output and config.trajectory_output:
        run_dir: Path | None = None
        output_path = Path(config.output)
        traj_path = Path(config.trajectory_output)
    else:
        run_dir = _create_run_dir()
        output_path = Path(config.output) if config.output else run_dir / "result.json"
        traj_path = (
            Path(config.trajectory_output)
            if config.trajectory_output
            else run_dir / "trajectory.json"
        )

    opt_config = OptimizerConfig(
        num_joints=6,
        num_harmonics=config.num_harmonics,
        base_freq=config.base_freq,
        duration=config.duration,
        fps=config.fps,
        q0=q0,
        subsample_factor=config.subsample_factor,
        n_monte_carlo=config.n_monte_carlo,
        max_iter_per_start=config.max_iter,
        objective_type=config.objective,
        ft_noise_std=tuple(config.ft_noise_std),
        seed=config.seed,
        joint_limits=joint_limits,
        workspace_config=workspace_config,
        collision_config=collision_config,
        payload_workspace_config=payload_workspace_config,
        ee_velocity_config=ee_velocity_config,
        enable_velocity_constraint=enable_vel_constraint,
        enable_acceleration_constraint=has_acc,
        use_fourier_bounds=use_fourier_bounds,
        with_ft_offset=config.with_ft_offset,
        column_scale=config.column_scale,
        n_workers=config.n_workers,
        payload_xml=_PAYLOAD_XML,
        iter_log_dir=run_dir,
        continuation_stages=config.continuation_stages,
        continuation_max_bound_scale=config.continuation_max_bound_scale,
        continuation_max_iter=config.continuation_max_iter,
        continuation_condition_tolerance=config.continuation_condition_tolerance,
        continuation_interior_scale=config.continuation_interior_scale,
        continuation_rhobeg=config.continuation_rhobeg,
        continuation_feasibility_buffer=config.continuation_feasibility_buffer,
        use_active_working_set=config.use_active_working_set,
        working_set_inner_iterations=config.working_set_inner_iterations,
        working_set_config=WorkingSetConfig(),
        use_feasible_start=config.use_feasible_start,
        feasible_start_margin=config.feasible_start_margin,
        use_best_feasible_incumbent=config.use_best_feasible_incumbent,
        decision_scale=tuple(config.decision_scale) or None,
        joint_limit_scale=config.joint_limit_scale,
    )

    optimizer = ExcitationOptimizer(config=opt_config, model=model, data=data)

    wandb_cfg = WandbConfig(
        enabled=config.wandb,
        project=config.wandb_project,
        run_name=config.wandb_run_name,
    )
    early_stop_cfg = EarlyStopConfig(
        enabled=config.early_stop,
        patience=config.early_stop_patience,
        target_cond=config.early_stop_target_cond,
    )

    print("Starting excitation trajectory optimization...", flush=True)
    print(f"  config file: {config.config}", flush=True)
    print(f"  q0 ({q0_source}): {np.array2string(q0, precision=6)}", flush=True)
    print(f"  objective={config.objective}", flush=True)
    print(
        f"  FT noise std [tx, ty, tz, fx, fy, fz] (Nm, N): {list(config.ft_noise_std)}", flush=True
    )
    print(f"  harmonics={config.num_harmonics}, duration={config.duration}s", flush=True)
    print(f"  monte-carlo restarts={config.n_monte_carlo}", flush=True)
    print(f"  max_iter_per_start={config.max_iter}", flush=True)
    if config.n_workers > 1:
        print(f"  parallel workers={config.n_workers}", flush=True)
    if config.wandb:
        print(f"  wandb: project={config.wandb_project}", flush=True)
    if config.ee_max_linear_velocity > 0:
        print(
            f"  EE velocity limit: {config.ee_max_linear_velocity} m/s "
            f"at site '{config.ee_velocity_site}'",
            flush=True,
        )
    if config.enable_collision:
        print(f"  collision safety margin: {config.collision_safety_margin_m} m", flush=True)
        all_excluded = CollisionConfig.excluded_body_name_pairs + tuple(
            config.collision_extra_excluded_body_pairs
        )
        rendered = ", ".join(f"{a}<->{b}" for a, b in all_excluded)
        print(f"  collision excluded body pairs: {rendered}", flush=True)
    if has_vel:
        print(f"  joint velocity limit: {config.dq_max} rad/s (all joints)", flush=True)
    if has_acc:
        print(f"  joint acceleration limit: {config.ddq_max} rad/s^2 (all joints)", flush=True)
    if use_fourier_bounds:
        print(
            "  Fourier coefficient bounds: ENABLED (velocity constraint via box bounds)", flush=True
        )
    if config.continuation_stages > 0:
        print(
            "  continuation: "
            f"stages={config.continuation_stages}, "
            f"max_bound_scale={config.continuation_max_bound_scale}, "
            f"max_evals_per_stage={config.continuation_max_iter}, "
            f"condition_tolerance={config.continuation_condition_tolerance}, "
            f"interior_scale={config.continuation_interior_scale}",
            flush=True,
        )
    if config.use_active_working_set:
        print(
            f"  active working-set: inner_iterations={config.working_set_inner_iterations}",
            flush=True,
        )
    if config.use_feasible_start:
        print(
            f"  feasible start: normalized margin={config.feasible_start_margin}",
            flush=True,
        )
    if config.use_best_feasible_incumbent:
        print("  best-feasible incumbent: enabled", flush=True)
    scale_str = "column-scaled" if config.column_scale else "unscaled"
    if config.with_ft_offset:
        print(f"  FT sensor offset estimation: ENABLED (16 params, {scale_str})", flush=True)
    else:
        print(f"  regressor condition number: {scale_str}", flush=True)
    if config.early_stop:
        msg = f"  early stopping: patience={config.early_stop_patience}"
        if config.early_stop_target_cond > 0:
            msg += f", target_cond={config.early_stop_target_cond}"
        print(msg, flush=True)
    result = optimizer.optimize(wandb_config=wandb_cfg, early_stop_config=early_stop_cfg)

    output_path.parent.mkdir(parents=True, exist_ok=True)
    save_optimization_result(result, output_path)

    print("\nOptimization complete:")
    print(f"  Condition number: {result.condition_number:.4f}")
    print(f"  Objective ({config.objective}): {result.objective_value:.4f}")
    if result.information_metrics:
        metrics = result.information_metrics
        print(
            f"  Information (marginalized): lambda_min={metrics['lambda_min']:.6g}  "
            f"trace(I^-1)={metrics['trace_inverse']:.6g}  logdet={metrics['logdet']:.6g}"
        )
    print(f"  Feasible: {result.feasible}")
    print(f"  Wall time: {result.wall_time:.1f}s")
    print(f"  Total evaluations: {result.n_evaluations}")
    print(f"  Best start index: {result.best_start_index}")
    if result.constraint_margins:
        violated = {k: v for k, v in result.constraint_margins.items() if v < 0}
        satisfied = {k: v for k, v in result.constraint_margins.items() if v >= 0}
        print("  Constraint margins:")
        for name, margin in satisfied.items():
            print(f"    {name}: {margin:.6f}  [OK]")
        if violated:
            print(f"  VIOLATED constraints ({len(violated)}/{len(result.constraint_margins)}):")
            for name, margin in violated.items():
                print(f"    {name}: {margin:.6f}  (violation = {-margin:.6f})")
    if result.trajectory_stats:
        print("  Trajectory stats:")
        for key, val in result.trajectory_stats.items():
            if isinstance(val, list):
                formatted = ", ".join(f"{v:.4f}" for v in val)
                print(f"    {key}: [{formatted}]")
            else:
                print(f"    {key}: {val:.4f}")
    print(f"  Output: {output_path}")

    traj_fps = config.trajectory_fps if config.trajectory_fps > 0 else None
    trajectory = result_to_trajectory(result, fps=traj_fps)
    save_trajectory_json(
        trajectory,
        traj_path,
        condition_number=result.condition_number,
        source=output_path.name,
    )
    effective_fps = traj_fps if traj_fps else config.fps
    print(f"  Trajectory JSON: {traj_path} ({effective_fps:.0f} Hz, {len(trajectory.time)} steps)")


if __name__ == "__main__":
    main()
