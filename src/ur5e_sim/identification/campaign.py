from __future__ import annotations

import dataclasses
import hashlib
import json
import subprocess
import time
from collections.abc import Callable
from concurrent.futures import ProcessPoolExecutor, as_completed
from contextlib import nullcontext
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import mujoco
import numpy as np
from threadpoolctl import threadpool_info, threadpool_limits

from ur5e_sim.core import names
from ur5e_sim.core.env import get_workspace_bounds
from ur5e_sim.core.layout import DofLayout
from ur5e_sim.core.model_builder import build_ur5e_model
from ur5e_sim.identification.collision import CollisionConfig
from ur5e_sim.identification.constraints import JointLimits
from ur5e_sim.identification.io import save_optimization_result
from ur5e_sim.identification.optimizer import (
    EarlyStopConfig,
    ExcitationOptimizer,
    OptimizerConfig,
    _restart_result_from_payload,
    _restart_result_to_payload,
    _RestartAggregator,
    _RestartResult,
    _run_single_restart,
)
from ur5e_sim.identification.persistence import RestartStore, RunManifest, atomic_write_json
from ur5e_sim.identification.workspace import EeVelocityConfig, WorkspaceConstraintConfig

CAMPAIGN_SCHEMA_VERSION = 1
CAMPAIGN_SEEDS = (42, 43, 44, 45)
EE_CONDITIONS = {"ee_0p25": 0.25, "ee_unlimited": None}
DEFAULT_PAYLOAD_XML = "scenes/objects/payload_flat.xml"
STRUCTURAL_COLLISION_EXCLUSIONS = (
    ("shoulder_link", "env_table"),
    ("ft300s_mount", "gripper_base"),
)


@dataclass(frozen=True)
class RawDOptCampaignConfig:
    output_dir: Path
    max_iterations: int
    n_workers: int = 1
    worker_thread_limit: int = 1
    ee_conditions: tuple[tuple[str, float | None], ...] = tuple(EE_CONDITIONS.items())
    q_max: float = np.pi
    dq_max: float = 2.0 * np.pi
    ddq_max: float = 4.0 * np.pi
    num_harmonics: int = 5
    base_freq: float = 0.2
    duration: float = 5.0
    fps: float = 100.0
    payload_xml: str = DEFAULT_PAYLOAD_XML
    payload_workspace_safety_margin: float = 0.01
    allow_dirty: bool = False

    def __post_init__(self) -> None:
        if self.max_iterations < 1:
            raise ValueError("max_iterations must be >= 1")
        if self.n_workers < 1:
            raise ValueError("n_workers must be >= 1")
        if self.worker_thread_limit < 1:
            raise ValueError("worker_thread_limit must be >= 1")
        condition_names = [name for name, _ in self.ee_conditions]
        if not condition_names:
            raise ValueError("ee_conditions must not be empty")
        if any(not name for name in condition_names):
            raise ValueError("EE condition names must not be empty")
        if len(condition_names) != len(set(condition_names)):
            raise ValueError("EE condition names must be unique")
        if any(limit is not None and limit <= 0.0 for _, limit in self.ee_conditions):
            raise ValueError("EE velocity limits must be positive or None")
        for name, limit in (
            ("q_max", self.q_max),
            ("dq_max", self.dq_max),
            ("ddq_max", self.ddq_max),
        ):
            if not np.isfinite(limit) or limit <= 0.0:
                raise ValueError(f"{name} must be finite and positive")
        if (
            not np.isfinite(self.payload_workspace_safety_margin)
            or self.payload_workspace_safety_margin < 0.0
        ):
            raise ValueError("payload_workspace_safety_margin must be finite and non-negative")


@dataclass
class _CampaignRunContext:
    run_dir: Path
    optimizer_config: OptimizerConfig
    initial_points: list[np.ndarray]
    run_entry: dict[str, Any]


def _git_state(repo_root: Path) -> tuple[str | None, bool]:
    commit = subprocess.run(
        ["git", "rev-parse", "HEAD"],
        cwd=repo_root,
        check=False,
        capture_output=True,
        text=True,
    )
    status = subprocess.run(
        ["git", "status", "--porcelain"],
        cwd=repo_root,
        check=False,
        capture_output=True,
        text=True,
    )
    return (commit.stdout.strip() or None, bool(status.stdout.strip()))


def _file_sha256(path: Path) -> str | None:
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.exists() else None


def model_fingerprint(model: mujoco.MjModel) -> str:
    digest = hashlib.sha256()
    digest.update(bytes(model.names))
    for value in (model.nq, model.nv, model.nu, model.nbody, model.ngeom, model.nsite):
        digest.update(str(value).encode())
    for array in (model.body_mass, model.body_inertia, model.geom_size, model.geom_pos):
        digest.update(np.asarray(array, dtype=np.float64).tobytes())
    return digest.hexdigest()


def build_raw_d_opt_optimizer_config(
    campaign: RawDOptCampaignConfig,
    *,
    seed: int,
    ee_max_velocity: float | None,
    run_dir: Path,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q0: np.ndarray,
    resume: bool,
) -> OptimizerConfig:
    lower, upper = get_workspace_bounds(model, data)
    nominal_limits = JointLimits(
        q_min=np.full(6, -campaign.q_max),
        q_max=np.full(6, campaign.q_max),
        dq_max=np.full(6, campaign.dq_max),
        ddq_max=np.full(6, campaign.ddq_max),
    )
    collision = CollisionConfig(
        safety_margin=0.0,
        safety_margin_m=0.005,
        excluded_body_name_pairs=(
            CollisionConfig.excluded_body_name_pairs + STRUCTURAL_COLLISION_EXCLUSIONS
        ),
    )
    ee_velocity = (
        EeVelocityConfig(max_linear_velocity=ee_max_velocity, site_name=names.EE_SITE)
        if ee_max_velocity is not None
        else None
    )
    return OptimizerConfig(
        num_joints=6,
        num_harmonics=campaign.num_harmonics,
        base_freq=campaign.base_freq,
        duration=campaign.duration,
        fps=campaign.fps,
        q0=np.asarray(q0, dtype=np.float64).copy(),
        subsample_factor=1,
        n_monte_carlo=6,
        max_iter_per_start=campaign.max_iterations,
        objective_type="raw_d_optimal",
        ft_noise_std=(1.0,) * 6,
        seed=seed,
        joint_limits=nominal_limits,
        joint_limit_scale=0.99,
        payload_workspace_config=WorkspaceConstraintConfig(
            box_lower=lower,
            box_upper=upper,
            safety_margin=campaign.payload_workspace_safety_margin,
        ),
        collision_config=collision,
        ee_velocity_config=ee_velocity,
        enable_velocity_constraint=True,
        enable_acceleration_constraint=True,
        use_fourier_bounds=False,
        with_ft_offset=False,
        column_scale=False,
        n_workers=campaign.n_workers,
        worker_thread_limit=campaign.worker_thread_limit,
        payload_xml=campaign.payload_xml,
        use_active_working_set=True,
        working_set_inner_iterations=10,
        use_feasible_start=True,
        feasible_start_margin=0.02,
        use_best_feasible_incumbent=True,
        decision_scale=(np.pi,) * 6,
        checkpoint_dir=run_dir / "restarts",
        resume=resume,
    )


def _resolved_semantic_config(config: OptimizerConfig) -> dict[str, Any]:
    assert config.joint_limits is not None
    return {
        "trajectory": {
            "num_joints": config.num_joints,
            "num_harmonics": config.num_harmonics,
            "base_freq": config.base_freq,
            "duration": config.duration,
            "fps": config.fps,
        },
        "objective": {
            "type": config.objective_type,
            "subsample_factor": config.subsample_factor,
            "with_ft_offset": config.with_ft_offset,
            "column_scale": config.column_scale,
            "ft_noise_std": list(config.ft_noise_std),
        },
        "joint_limits": {
            "q_min": config.joint_limits.q_min.tolist(),
            "q_max": config.joint_limits.q_max.tolist(),
            "dq_max": config.joint_limits.dq_max.tolist(),
            "ddq_max": config.joint_limits.ddq_max.tolist(),
            "solver_scale": config.joint_limit_scale,
        },
        "decision_scale": list(config.decision_scale or ()),
        "payload_workspace": {
            "box_lower": config.payload_workspace_config.box_lower.tolist(),
            "box_upper": config.payload_workspace_config.box_upper.tolist(),
            "safety_margin": config.payload_workspace_config.safety_margin,
            "max_displacement": config.payload_workspace_config.max_displacement,
        },
        "collision": dataclasses.asdict(config.collision_config),
        "ee_velocity": (
            dataclasses.asdict(config.ee_velocity_config)
            if config.ee_velocity_config is not None
            else None
        ),
        "solver": {
            "method": config.optimizer_method,
            "ftol": config.ftol,
            "active_working_set": config.use_active_working_set,
            "working_set_inner_iterations": config.working_set_inner_iterations,
            "working_set_config": dataclasses.asdict(config.working_set_config),
            "feasible_start": config.use_feasible_start,
            "feasible_start_margin": config.feasible_start_margin,
            "best_feasible_incumbent": config.use_best_feasible_incumbent,
            "worker_thread_limit": config.worker_thread_limit,
        },
    }


def _initial_points(optimizer: ExcitationOptimizer) -> list[np.ndarray]:
    rng = np.random.default_rng(optimizer.config.seed)
    bounds = optimizer._compute_fourier_bounds()
    return [
        optimizer._generate_random_x0(rng, bounds=bounds)
        for _ in range(optimizer.config.n_monte_carlo)
    ]


def _normalized_threadpool_info() -> list[dict[str, Any]]:
    fields = ("user_api", "internal_api", "prefix", "filepath", "version", "num_threads")
    observations = [
        {field: backend.get(field) for field in fields}
        for backend in threadpool_info()
    ]
    return sorted(
        observations,
        key=lambda item: (
            str(item["user_api"]),
            str(item["internal_api"]),
            str(item["prefix"]),
            str(item["filepath"]),
        ),
    )


def _run_campaign_restart(
    runner: Callable[[OptimizerConfig, np.ndarray, int], _RestartResult],
    config: OptimizerConfig,
    x0: np.ndarray,
    restart_index: int,
) -> _RestartResult:
    limit = config.worker_thread_limit
    context = threadpool_limits(limits=limit) if limit is not None else nullcontext()
    with context:
        result = runner(config, x0, restart_index)
        result.worker_thread_limit = limit
        result.threadpool_info = _normalized_threadpool_info()

    if config.checkpoint_dir is not None:
        store = RestartStore(config.checkpoint_dir, restart_index)
        if store.result_path.exists():
            store.write_result(_restart_result_to_payload(result))
    return result


def _collect_campaign_restart_results(
    contexts: list[_CampaignRunContext],
    *,
    n_workers: int,
    restart_runner: Callable[[OptimizerConfig, np.ndarray, int], _RestartResult]
    | None = None,
) -> list[list[_RestartResult]]:
    """Execute pending restarts in one campaign-wide process pool."""
    runner = restart_runner or _run_single_restart
    grouped: list[dict[int, _RestartResult]] = [dict() for _ in contexts]
    pending: list[tuple[int, int, OptimizerConfig, np.ndarray]] = []

    for run_index, context in enumerate(contexts):
        config = context.optimizer_config
        if config.checkpoint_dir is None:
            raise ValueError("campaign restart persistence requires checkpoint_dir")
        for restart_index, x0 in enumerate(context.initial_points):
            payload = None
            if config.resume:
                payload = RestartStore(config.checkpoint_dir, restart_index).load_result()
            if payload is not None:
                grouped[run_index][restart_index] = _restart_result_from_payload(payload)
            else:
                pending.append((run_index, restart_index, config, x0))

    completed_count = sum(len(results) for results in grouped)
    print(
        f"Campaign restarts: {completed_count} completed, {len(pending)} pending; "
        f"global worker limit={n_workers}",
        flush=True,
    )
    if pending:
        worker_count = min(n_workers, len(pending))
        futures = {}
        with ProcessPoolExecutor(max_workers=worker_count) as executor:
            for run_index, restart_index, config, x0 in pending:
                future = executor.submit(
                    _run_campaign_restart, runner, config, x0, restart_index
                )
                futures[future] = (run_index, restart_index)
            for future in as_completed(futures):
                run_index, restart_index = futures[future]
                result = future.result()
                if result.restart_index != restart_index:
                    raise RuntimeError(
                        "restart worker returned an unexpected index: "
                        f"expected {restart_index}, got {result.restart_index}"
                    )
                grouped[run_index][restart_index] = result

    ordered: list[list[_RestartResult]] = []
    for context, results in zip(contexts, grouped, strict=True):
        expected = len(context.initial_points)
        if len(results) != expected:
            raise RuntimeError(f"collected {len(results)} of {expected} restart results")
        ordered.append([results[index] for index in range(expected)])
    return ordered


def _finalize_campaign_run(
    context: _CampaignRunContext,
    restart_results: list[_RestartResult],
) -> None:
    """Aggregate one run deterministically after campaign-wide execution."""
    config = context.optimizer_config
    aggregator = _RestartAggregator(config, EarlyStopConfig(), None, "", False)
    for result in sorted(restart_results, key=lambda item: item.restart_index):
        aggregator.process(result)

    model, data = build_ur5e_model(payload_xml=config.payload_xml)
    optimizer = ExcitationOptimizer(config, model, data)
    cache, constraints = optimizer._build_cache_and_constraints()
    result = optimizer._build_final_result(
        best_x=aggregator.best_x,
        best_cond=aggregator.best_cond,
        best_objective=aggregator.best_objective,
        best_idx=aggregator.best_idx,
        total_evals=aggregator.total_evals,
        actual_restarts=aggregator.actual_restarts,
        # This is total solver effort for the run; campaign wall time is saved
        # separately because its restarts overlap with work from other runs.
        wall_time=sum(item.wall_time for item in restart_results),
        cache=cache,
        constraints=constraints,
    )
    result.restart_history = aggregator.restart_summaries
    save_optimization_result(result, context.run_dir / "result.json")


def _execute_campaign(
    contexts: list[_CampaignRunContext],
    *,
    n_workers: int,
) -> list[list[_RestartResult]]:
    restart_results = _collect_campaign_restart_results(contexts, n_workers=n_workers)
    for context, results in zip(contexts, restart_results, strict=True):
        _finalize_campaign_run(context, results)
    return restart_results


def _aggregate_threadpool_info(
    restart_results: list[list[_RestartResult]],
) -> list[dict[str, Any]]:
    unique: dict[str, dict[str, Any]] = {}
    for results in restart_results:
        for result in results:
            for observation in result.threadpool_info:
                key = json.dumps(observation, sort_keys=True)
                unique[key] = observation
    return [unique[key] for key in sorted(unique)]


def prepare_campaign(
    campaign: RawDOptCampaignConfig,
    *,
    dry_run: bool,
) -> list[dict[str, Any]]:
    """Create deterministic manifests for all requested runs and optionally execute them."""
    repo_root = Path(__file__).resolve().parents[3]
    git_commit, git_dirty = _git_state(repo_root)
    if git_dirty and not campaign.allow_dirty and not dry_run:
        raise RuntimeError("full campaign requires a clean Git worktree")

    model, data = build_ur5e_model(payload_xml=campaign.payload_xml)
    q0 = DofLayout.from_model(model).arm(data.qpos).copy()
    model_sha = model_fingerprint(model)
    payload_sha = _file_sha256(repo_root / campaign.payload_xml)
    campaign.output_dir.mkdir(parents=True, exist_ok=True)
    campaign_manifest_path = campaign.output_dir / "campaign_manifest.json"
    previous_campaign_manifest = (
        json.loads(campaign_manifest_path.read_text())
        if campaign_manifest_path.exists()
        else {}
    )
    execution_history = list(previous_campaign_manifest.get("execution_history", []))
    if not execution_history and "execution_wall_time_seconds" in previous_campaign_manifest:
        execution_history.append(
            {
                "wall_time_seconds": previous_campaign_manifest[
                    "execution_wall_time_seconds"
                ],
                "n_workers": previous_campaign_manifest.get("n_workers"),
                "imported_from_legacy_manifest": True,
            }
        )
    runs: list[dict[str, Any]] = []
    contexts: list[_CampaignRunContext] = []

    for condition_name, ee_limit in campaign.ee_conditions:
        for seed in CAMPAIGN_SEEDS:
            run_dir = campaign.output_dir / condition_name / f"seed_{seed}"
            run_dir.mkdir(parents=True, exist_ok=True)
            manifest_path = run_dir / "run_manifest.json"
            saved_manifest: RunManifest | None = None
            if manifest_path.exists():
                saved_manifest = RunManifest.from_dict(json.loads(manifest_path.read_text()))
            optimizer_config = build_raw_d_opt_optimizer_config(
                campaign,
                seed=seed,
                ee_max_velocity=ee_limit,
                run_dir=run_dir,
                model=model,
                data=data,
                q0=q0,
                resume=saved_manifest is not None,
            )
            optimizer = ExcitationOptimizer(optimizer_config, model, data)
            points = _initial_points(optimizer)
            manifest = RunManifest(
                resolved_config=_resolved_semantic_config(optimizer_config),
                q0=np.asarray(optimizer_config.q0).tolist(),
                initial_points=[point.tolist() for point in points],
                seed=seed,
                model_fingerprint=model_sha,
                payload_sha256=payload_sha,
                git_commit=git_commit,
                git_dirty=git_dirty,
                max_total_iterations=campaign.max_iterations,
                n_workers=campaign.n_workers,
            ).finalize()
            if saved_manifest is not None:
                saved_manifest.assert_resume_compatible(manifest)
            atomic_write_json(manifest_path, manifest.to_dict())
            run_entry = {
                "condition": condition_name,
                "ee_max_linear_velocity": ee_limit,
                "seed": seed,
                "restart_count": len(points),
                "max_iterations": campaign.max_iterations,
                "run_dir": str(run_dir),
                "initial_points": [point.tolist() for point in points],
                "semantic_sha256": manifest.semantic_sha256,
            }
            runs.append(run_entry)
            contexts.append(
                _CampaignRunContext(
                    run_dir=run_dir,
                    optimizer_config=optimizer_config,
                    initial_points=points,
                    run_entry=run_entry,
                )
            )

    campaign_manifest = {
        "schema_version": CAMPAIGN_SCHEMA_VERSION,
        "warm_restart": True,
        "exact_solver_state_restored": False,
        "worker_scope": "campaign",
        "n_workers": campaign.n_workers,
        "worker_thread_limit": campaign.worker_thread_limit,
        "total_solves": sum(run["restart_count"] for run in runs),
        "execution_status": (
            "running"
            if not dry_run
            else previous_campaign_manifest.get("execution_status", "prepared")
        ),
        "execution_history": execution_history,
        "runs": runs,
    }
    atomic_write_json(campaign_manifest_path, campaign_manifest)

    if not dry_run:
        started_at = time.perf_counter()
        restart_results = _execute_campaign(contexts, n_workers=campaign.n_workers)
        wall_time = time.perf_counter() - started_at
        observed_threadpools = _aggregate_threadpool_info(restart_results or [])
        execution_history.append(
            {
                "wall_time_seconds": wall_time,
                "n_workers": campaign.n_workers,
                "worker_thread_limit": campaign.worker_thread_limit,
                "observed_threadpools": observed_threadpools,
            }
        )
        campaign_manifest["execution_status"] = "complete"
        campaign_manifest["execution_wall_time_seconds"] = wall_time
        campaign_manifest["observed_threadpools"] = observed_threadpools
        campaign_manifest["cumulative_execution_wall_time_seconds"] = sum(
            float(attempt["wall_time_seconds"]) for attempt in execution_history
        )
        atomic_write_json(campaign_manifest_path, campaign_manifest)
    return runs
