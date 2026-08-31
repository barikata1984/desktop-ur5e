from __future__ import annotations

import json
import logging
import time
from collections.abc import Callable
from dataclasses import dataclass, field, replace
from pathlib import Path

import mujoco
import numpy as np
from scipy.optimize import Bounds, LinearConstraint, minimize

from ur5e_sim.core import names
from ur5e_sim.core.layout import DofLayout
from ur5e_sim.identification.collision import CollisionConfig
from ur5e_sim.identification.constraints import (
    JointLimits,
    _TrajectoryCache,
    build_scipy_constraints,
    compute_fourier_bounds,
)
from ur5e_sim.identification.decision_transform import DecisionTransform
from ur5e_sim.identification.objective import (
    FT300S_NOISE_STD,
    condition_number_objective,
    d_optimal_with_cond,
    evaluate_full_resolution,
    evaluate_information_metrics,
    raw_d_optimal_with_cond,
)
from ur5e_sim.identification.persistence import RestartCheckpoint, RestartStore, SegmentRecord
from ur5e_sim.identification.working_set import ActiveWorkingSet, WorkingSetConfig
from ur5e_sim.identification.workspace import EeVelocityConfig, WorkspaceConstraintConfig

log = logging.getLogger(__name__)


@dataclass
class OptimizerConfig:
    num_joints: int = 6
    num_harmonics: int = 5
    base_freq: float = 0.1
    duration: float = 10.0
    fps: float = 100.0
    q0: np.ndarray | None = None
    subsample_factor: int = 10
    n_monte_carlo: int = 20
    max_iter_per_start: int = 200
    objective_type: str = "condition_number"  # condition_number, d_optimal, raw_d_optimal
    ft_noise_std: tuple[float, ...] = FT300S_NOISE_STD  # [tx, ty, tz, fx, fy, fz], Nm and N
    optimizer_method: str = "SLSQP"
    ftol: float = 1e-6
    seed: int = 42
    joint_limits: JointLimits | None = None
    workspace_config: WorkspaceConstraintConfig | None = None
    payload_workspace_config: WorkspaceConstraintConfig | None = None
    collision_config: CollisionConfig | None = None
    ee_velocity_config: EeVelocityConfig | None = None
    enable_velocity_constraint: bool = True
    enable_acceleration_constraint: bool = True
    use_fourier_bounds: bool = False
    with_ft_offset: bool = False
    column_scale: bool = True
    n_workers: int = 1  # Number of parallel worker processes (1 = sequential)
    worker_thread_limit: int | None = None  # Native math-library threads per worker
    payload_xml: str | None = None  # Payload MJCF for worker model construction (mirrors CLI)
    iter_log_dir: Path | None = None  # Dir for per-iteration JSONL logs (None = disabled)
    continuation_stages: int = 0
    continuation_max_bound_scale: float = 2.0
    continuation_max_iter: int = 300
    continuation_condition_tolerance: float = 1.015
    continuation_interior_scale: float = 0.98
    continuation_rhobeg: float = 0.002
    continuation_feasibility_buffer: float = 1e-6
    use_active_working_set: bool = False
    working_set_inner_iterations: int = 10
    working_set_config: WorkingSetConfig = field(default_factory=WorkingSetConfig)
    use_feasible_start: bool = False
    feasible_start_margin: float = 0.02
    feasible_start_backtrack: float = 0.8
    feasible_start_bisection_steps: int = 24
    use_best_feasible_incumbent: bool = False
    decision_scale: tuple[float, ...] | None = None
    joint_limit_scale: float = 1.0
    checkpoint_dir: Path | None = None
    resume: bool = False

    def __post_init__(self) -> None:
        if self.joint_limits is None:
            self.joint_limits = JointLimits()
        allowed_objectives = {"condition_number", "d_optimal", "raw_d_optimal"}
        if self.objective_type not in allowed_objectives:
            raise ValueError(
                f"objective_type must be one of {sorted(allowed_objectives)}, "
                f"got {self.objective_type!r}"
            )
        if self.objective_type == "raw_d_optimal":
            if self.with_ft_offset:
                raise ValueError("raw_d_optimal requires with_ft_offset=False")
            if self.subsample_factor != 1:
                raise ValueError("raw_d_optimal requires subsample_factor=1")
            if self.column_scale:
                raise ValueError("raw_d_optimal requires column_scale=False")
            if not np.array_equal(np.asarray(self.ft_noise_std), np.ones(6)):
                raise ValueError(
                    "raw_d_optimal requires identity noise weights ft_noise_std=[1, 1, 1, 1, 1, 1]"
                )
        if self.worker_thread_limit is not None and self.worker_thread_limit < 1:
            raise ValueError("worker_thread_limit must be >= 1")
        if self.continuation_stages < 0:
            raise ValueError("continuation_stages must be >= 0")
        if self.continuation_max_bound_scale < 1.0:
            raise ValueError("continuation_max_bound_scale must be >= 1.0")
        if self.continuation_max_iter < 1:
            raise ValueError("continuation_max_iter must be >= 1")
        if self.continuation_condition_tolerance < 1.0:
            raise ValueError("continuation_condition_tolerance must be >= 1.0")
        if not 0.0 < self.continuation_interior_scale <= 1.0:
            raise ValueError("continuation_interior_scale must be in (0, 1]")
        if self.continuation_rhobeg <= 0.0:
            raise ValueError("continuation_rhobeg must be > 0")
        if self.continuation_feasibility_buffer < 0.0:
            raise ValueError("continuation_feasibility_buffer must be >= 0")
        if self.continuation_stages > 0 and not self.use_fourier_bounds:
            raise ValueError("continuation requires use_fourier_bounds=True")
        if self.continuation_stages > 0 and not self.enable_acceleration_constraint:
            raise ValueError("continuation requires the acceleration constraint")
        min_continuation_evals = 2 * self.num_joints * self.num_harmonics + 2
        if self.continuation_stages > 0 and self.continuation_max_iter < min_continuation_evals:
            raise ValueError(
                "continuation_max_iter must be at least the number of decision variables + 2 "
                f"({min_continuation_evals}) for COBYLA"
            )
        if self.working_set_inner_iterations < 1:
            raise ValueError("working_set_inner_iterations must be >= 1")
        if self.feasible_start_margin < 0.0:
            raise ValueError("feasible_start_margin must be >= 0")
        if not 0.0 < self.feasible_start_backtrack < 1.0:
            raise ValueError("feasible_start_backtrack must be in (0, 1)")
        if self.feasible_start_bisection_steps < 1:
            raise ValueError("feasible_start_bisection_steps must be >= 1")
        if self.decision_scale is not None:
            scale = np.asarray(self.decision_scale, dtype=np.float64)
            if scale.shape != (self.num_joints,):
                raise ValueError(f"decision_scale must have {self.num_joints} entries")
            if not np.all(np.isfinite(scale)) or np.any(scale <= 0.0):
                raise ValueError("decision_scale entries must be finite and > 0")
        if not 0.0 < self.joint_limit_scale <= 1.0:
            raise ValueError("joint_limit_scale must be in (0, 1]")

    def solver_joint_limits(self) -> JointLimits:
        """Return joint limits used by the solver, including its safety scale."""
        assert self.joint_limits is not None
        scale = self.joint_limit_scale
        return JointLimits(
            q_min=np.asarray(self.joint_limits.q_min, dtype=np.float64) * scale,
            q_max=np.asarray(self.joint_limits.q_max, dtype=np.float64) * scale,
            dq_max=np.asarray(self.joint_limits.dq_max, dtype=np.float64) * scale,
            ddq_max=np.asarray(self.joint_limits.ddq_max, dtype=np.float64) * scale,
        )

    def decision_transform(self) -> DecisionTransform:
        scales = self.decision_scale or tuple(np.ones(self.num_joints, dtype=np.float64))
        return DecisionTransform.from_joint_scales(scales, self.num_harmonics)


@dataclass
class EarlyStopConfig:
    """Early stopping configuration for multi-start optimization."""

    enabled: bool = False
    patience: int = 5
    min_improvement: float = 1e-3
    target_cond: float = 0.0  # Stop when condition number <= this (0 = disabled)


@dataclass
class WandbConfig:
    """Weights & Biases logging configuration."""

    enabled: bool = False
    project: str = "ur5e-excitation"
    run_name: str | None = None
    tags: list[str] = field(default_factory=list)


@dataclass
class OptimizationResult:
    x_opt: np.ndarray
    condition_number: float
    a_opt: np.ndarray
    b_opt: np.ndarray
    q0: np.ndarray
    config: OptimizerConfig
    n_evaluations: int
    wall_time: float
    n_restarts: int
    best_start_index: int
    # Diagnostics (populated after optimization)
    objective_value: float = float("nan")  # value of the configured objective at x_opt
    information_metrics: dict[str, float] = field(default_factory=dict)
    constraint_margins: dict[str, float] = field(default_factory=dict)
    feasible: bool = False
    trajectory_stats: dict[str, float] = field(default_factory=dict)
    restart_history: list[dict] = field(default_factory=list)
    continuation_history: list[dict] = field(default_factory=list)


@dataclass
class _RestartResult:
    """Result from a single restart, returned by worker processes."""

    restart_index: int
    x: np.ndarray
    fun: float
    condition_number: float
    n_func_evals: int
    n_iters: int
    wall_time: float
    named_margins: dict[str, float]
    iter_logs: list[dict[str, float]]
    solver_success: bool = False
    solver_status: int = -1
    solver_message: str = ""
    working_set_history: list[dict] = field(default_factory=list)
    feasible_start_alpha: float = 1.0
    feasible_start_normalized_margin: float = float("nan")
    feasible_start_condition_number: float = float("nan")
    solver_x: np.ndarray | None = None
    solver_condition_number: float = float("nan")
    solver_named_margins: dict[str, float] = field(default_factory=dict)
    returned_from_incumbent: bool = False
    incumbent_iteration: int | None = None
    incumbent_updates: int = 0
    incumbent_objective_evals: int = 0
    segments: list[dict] = field(default_factory=list)
    worker_thread_limit: int | None = None
    threadpool_info: list[dict] = field(default_factory=list)

    @property
    def constraint_margin(self) -> float:
        return min(self.named_margins.values())

    @property
    def feasible(self) -> bool:
        return self.constraint_margin >= 0


@dataclass
class _BestFeasibleIncumbent:
    """Best fully feasible point observed within one solver restart."""

    x: np.ndarray | None = None
    objective: float = float("inf")
    condition_number: float = float("inf")
    named_margins: dict[str, float] = field(default_factory=dict)
    iteration: int | None = None
    updates: int = 0

    def consider(
        self,
        x: np.ndarray,
        objective: float,
        condition_number: float,
        named_margins: dict[str, float],
        iteration: int,
    ) -> bool:
        """Keep candidate iff it is feasible and improves the configured objective."""
        if not named_margins or min(named_margins.values()) < 0.0:
            return False
        objective = float(objective)
        if np.isnan(objective):
            return False
        improved = self.x is None or objective < self.objective
        if not improved:
            return False
        self.x = np.asarray(x, dtype=np.float64).copy()
        self.objective = objective
        self.condition_number = float(condition_number)
        self.named_margins = dict(named_margins)
        self.iteration = int(iteration)
        self.updates += 1
        return True


def _restart_result_to_payload(result: _RestartResult) -> dict:
    """Serialize one completed restart independently of the campaign aggregator."""
    return {
        "restart_index": result.restart_index,
        "x": result.x.tolist(),
        "fun": _json_safe_float(result.fun),
        "condition_number": _json_safe_float(result.condition_number),
        "n_func_evals": result.n_func_evals,
        "n_iters": result.n_iters,
        "wall_time": result.wall_time,
        "named_margins": _margins_to_json_safe(result.named_margins),
        "iter_logs": result.iter_logs,
        "solver_success": result.solver_success,
        "solver_status": result.solver_status,
        "solver_message": result.solver_message,
        "working_set_history": result.working_set_history,
        "feasible_start_alpha": result.feasible_start_alpha,
        "feasible_start_normalized_margin": _json_safe_float(
            result.feasible_start_normalized_margin
        ),
        "feasible_start_condition_number": _json_safe_float(result.feasible_start_condition_number),
        "solver_x": result.solver_x.tolist() if result.solver_x is not None else None,
        "solver_condition_number": _json_safe_float(result.solver_condition_number),
        "solver_named_margins": _margins_to_json_safe(result.solver_named_margins),
        "returned_from_incumbent": result.returned_from_incumbent,
        "incumbent_iteration": result.incumbent_iteration,
        "incumbent_updates": result.incumbent_updates,
        "incumbent_objective_evals": result.incumbent_objective_evals,
        "segments": result.segments,
        "worker_thread_limit": result.worker_thread_limit,
        "threadpool_info": result.threadpool_info,
    }


def _restart_result_from_payload(payload: dict) -> _RestartResult:
    def number(value: float | None, fallback: float = float("nan")) -> float:
        return fallback if value is None else float(value)

    return _RestartResult(
        restart_index=int(payload["restart_index"]),
        x=np.asarray(payload["x"], dtype=np.float64),
        fun=number(payload["fun"], float("inf")),
        condition_number=number(payload["condition_number"], float("inf")),
        n_func_evals=int(payload["n_func_evals"]),
        n_iters=int(payload["n_iters"]),
        wall_time=float(payload["wall_time"]),
        named_margins={
            key: number(value, float("-inf")) for key, value in payload["named_margins"].items()
        },
        iter_logs=payload.get("iter_logs", []),
        solver_success=bool(payload.get("solver_success", False)),
        solver_status=int(payload.get("solver_status", -1)),
        solver_message=str(payload.get("solver_message", "")),
        working_set_history=payload.get("working_set_history", []),
        feasible_start_alpha=float(payload.get("feasible_start_alpha", 1.0)),
        feasible_start_normalized_margin=number(payload.get("feasible_start_normalized_margin")),
        feasible_start_condition_number=number(payload.get("feasible_start_condition_number")),
        solver_x=(
            np.asarray(payload["solver_x"], dtype=np.float64)
            if payload.get("solver_x") is not None
            else None
        ),
        solver_condition_number=number(payload.get("solver_condition_number")),
        solver_named_margins={
            key: number(value, float("-inf"))
            for key, value in payload.get("solver_named_margins", {}).items()
        },
        returned_from_incumbent=bool(payload.get("returned_from_incumbent", False)),
        incumbent_iteration=payload.get("incumbent_iteration"),
        incumbent_updates=int(payload.get("incumbent_updates", 0)),
        incumbent_objective_evals=int(payload.get("incumbent_objective_evals", 0)),
        segments=payload.get("segments", []),
        worker_thread_limit=payload.get("worker_thread_limit"),
        threadpool_info=payload.get("threadpool_info", []),
    )


def _constraint_name(constraint: dict | LinearConstraint, index: int) -> str:
    """Return the diagnostic name assigned to a SciPy constraint."""
    if isinstance(constraint, LinearConstraint):
        return str(getattr(constraint, "name", f"constraint_{index}"))
    return str(constraint.get("name", f"constraint_{index}"))


def _constraint_margin(constraint: dict | LinearConstraint, x: np.ndarray) -> float:
    """Return the minimum signed margin of one scalar or vector constraint."""
    if isinstance(constraint, LinearConstraint):
        values = constraint.A @ x
        return float(np.min(np.minimum(values - constraint.lb, constraint.ub - values)))
    values = np.asarray(constraint["fun"](x), dtype=np.float64)
    return float(np.min(values))


def _evaluate_margins(
    x: np.ndarray, constraints: list[dict | LinearConstraint]
) -> dict[str, float]:
    """Evaluate every constraint once, keyed by its diagnostic name."""
    return {
        _constraint_name(constraint, index): _constraint_margin(constraint, x)
        for index, constraint in enumerate(constraints)
    }


def _margins_are_feasible(margins: dict[str, float]) -> bool:
    """Return whether all evaluated constraints are finite and nonnegative."""
    return all(np.isfinite(margin) and margin >= 0.0 for margin in margins.values())


def _json_safe_float(value: float) -> float | None:
    """Convert a margin value to a JSON-compliant form (+-inf -> null)."""
    return float(value) if np.isfinite(value) else None


def _margins_to_json_safe(margins: dict[str, float]) -> dict[str, float | None]:
    return {name: _json_safe_float(v) for name, v in margins.items()}


def _scale_bounds(bounds: Bounds, scale: float) -> Bounds:
    """Expand symmetric Fourier coefficient bounds by ``scale``."""
    if scale < 1.0:
        raise ValueError("bound scale must be >= 1.0")
    return Bounds(lb=np.asarray(bounds.lb) * scale, ub=np.asarray(bounds.ub) * scale)


def _continuation_bound_scales(cfg: OptimizerConfig) -> list[float]:
    """Return linearly spaced relaxed-bound stages, excluding the base scale 1."""
    if cfg.continuation_stages == 0:
        return []
    return np.linspace(
        1.0,
        cfg.continuation_max_bound_scale,
        cfg.continuation_stages + 1,
        dtype=np.float64,
    )[1:].tolist()


def _normalized_acceleration_rms(
    x: np.ndarray,
    cache: _TrajectoryCache,
    acceleration_limits: np.ndarray,
) -> float:
    """Return joint-acceleration RMS normalized by each joint's hard limit."""
    normalized = cache.get(x).acceleration / acceleration_limits[None, :]
    return float(np.sqrt(np.mean(normalized**2)))


def _project_to_feasible_segment(
    start: np.ndarray,
    candidate: np.ndarray,
    constraints: list[dict | LinearConstraint],
    *,
    margin_buffer: float,
    bisection_steps: int = 24,
) -> tuple[np.ndarray, float]:
    """Project a candidate to the last feasible point on a segment from ``start``."""

    def feasible(alpha: float) -> bool:
        x = start + alpha * (candidate - start)
        return min(_evaluate_margins(x, constraints).values()) >= margin_buffer

    if not feasible(0.0):
        return start.copy(), 0.0
    if feasible(1.0):
        return candidate.copy(), 1.0

    lo = 0.0
    hi = 1.0
    for _ in range(bisection_steps):
        mid = 0.5 * (lo + hi)
        if feasible(mid):
            lo = mid
        else:
            hi = mid
    return start + lo * (candidate - start), lo


def _normalize_joint_constraints(
    constraints: list[dict | LinearConstraint], cfg: OptimizerConfig
) -> list[LinearConstraint]:
    """Return dimensionless copies of the joint LinearConstraints."""
    if cfg.joint_limits is None:
        return [c for c in constraints if isinstance(c, LinearConstraint)]
    limits = cfg.solver_joint_limits()
    per_joint_scales = {
        "joint_position": 0.5
        * (np.asarray(limits.q_max, dtype=np.float64) - np.asarray(limits.q_min)),
        "joint_velocity": np.asarray(limits.dq_max, dtype=np.float64),
        "joint_acceleration": np.asarray(limits.ddq_max, dtype=np.float64),
    }
    normalized: list[LinearConstraint] = []
    for constraint in constraints:
        if not isinstance(constraint, LinearConstraint):
            continue
        name = _constraint_name(constraint, len(normalized))
        joint_scales = per_joint_scales.get(name)
        if joint_scales is None:
            normalized.append(constraint)
            continue
        row_scales = np.resize(joint_scales, np.asarray(constraint.lb).size)
        matrix = np.asarray(constraint.A, dtype=np.float64) / row_scales[:, None]
        scaled = LinearConstraint(
            matrix,
            np.asarray(constraint.lb, dtype=np.float64) / row_scales,
            np.asarray(constraint.ub, dtype=np.float64) / row_scales,
            keep_feasible=constraint.keep_feasible,
        )
        scaled.name = name
        normalized.append(scaled)
    return normalized


def _find_feasible_start(
    candidate: np.ndarray,
    margin_fn: Callable[[np.ndarray], float],
    *,
    margin_buffer: float,
    backtrack: float,
    bisection_steps: int,
) -> tuple[np.ndarray, float]:
    """Find a checked feasible point on the ray from home (x=0) to candidate."""
    candidate = np.asarray(candidate, dtype=np.float64)
    home = np.zeros_like(candidate)
    home_margin = margin_fn(home)
    if not np.isfinite(home_margin) or home_margin < 0.0:
        raise ValueError(f"home trajectory is infeasible (normalized margin={home_margin})")

    def search(target: float) -> tuple[np.ndarray, float] | None:
        candidate_margin = margin_fn(candidate)
        if np.isfinite(candidate_margin) and candidate_margin >= target:
            return candidate.copy(), 1.0

        infeasible_alpha = 1.0
        alpha = backtrack
        feasible_alpha: float | None = None
        while alpha > np.finfo(np.float64).eps:
            point = alpha * candidate
            point_margin = margin_fn(point)
            if np.isfinite(point_margin) and point_margin >= target:
                feasible_alpha = alpha
                break
            infeasible_alpha = alpha
            alpha *= backtrack
        if feasible_alpha is None:
            return None

        lo = feasible_alpha
        hi = infeasible_alpha
        for _ in range(bisection_steps):
            mid = 0.5 * (lo + hi)
            point = mid * candidate
            point_margin = margin_fn(point)
            if np.isfinite(point_margin) and point_margin >= target:
                lo = mid
            else:
                hi = mid
        return lo * candidate, lo

    target = margin_buffer if home_margin >= margin_buffer else 0.0
    result = search(target)
    if result is None and target > 0.0:
        # Some valid constraints can be exactly active along the whole ray
        # (for example a structural collision pair with zero clearance). Such
        # a ray has no strict interior even though it contains feasible points.
        result = search(0.0)
    return result if result is not None else (home, 0.0)


def _is_better_restart(
    candidate: _RestartResult,
    best_feasible: bool,
    best_value: float,
    best_margin: float,
    *,
    use_objective: bool = False,
) -> bool:
    """Feasibility-aware restart comparison.

    A feasible candidate always beats an infeasible best. Among two feasible
    (or two infeasible) results, the lower objective value wins for feasible pairs;
    among infeasible pairs, the smaller constraint violation (higher margin) wins.
    Comparing raw condition number alone (ignoring feasibility) let a badly
    infeasible restart with a slightly lower condition number beat several
    near-feasible restarts with only marginally higher condition numbers.
    ``use_objective`` selects the configured objective value instead of the
    condition number, so D-opt runs rank restarts by the value they minimized.
    """
    if candidate.feasible != best_feasible:
        return candidate.feasible
    if candidate.feasible:
        value = candidate.fun if use_objective else candidate.condition_number
        return value < best_value
    return candidate.constraint_margin > best_margin


def _config_to_wandb_dict(cfg: OptimizerConfig) -> dict:
    """Convert OptimizerConfig to a flat dict suitable for wandb.config."""
    d: dict = {
        "num_joints": cfg.num_joints,
        "num_harmonics": cfg.num_harmonics,
        "base_freq": cfg.base_freq,
        "duration": cfg.duration,
        "fps": cfg.fps,
        "subsample_factor": cfg.subsample_factor,
        "n_monte_carlo": cfg.n_monte_carlo,
        "max_iter_per_start": cfg.max_iter_per_start,
        "objective_type": cfg.objective_type,
        "optimizer_method": cfg.optimizer_method,
        "ftol": cfg.ftol,
        "seed": cfg.seed,
        "n_decision_vars": 2 * cfg.num_joints * cfg.num_harmonics,
        "continuation_stages": cfg.continuation_stages,
        "continuation_max_bound_scale": cfg.continuation_max_bound_scale,
        "continuation_max_iter": cfg.continuation_max_iter,
        "continuation_condition_tolerance": cfg.continuation_condition_tolerance,
        "continuation_interior_scale": cfg.continuation_interior_scale,
        "continuation_rhobeg": cfg.continuation_rhobeg,
        "continuation_feasibility_buffer": cfg.continuation_feasibility_buffer,
        "use_active_working_set": cfg.use_active_working_set,
        "working_set_inner_iterations": cfg.working_set_inner_iterations,
        "use_feasible_start": cfg.use_feasible_start,
        "feasible_start_margin": cfg.feasible_start_margin,
        "feasible_start_backtrack": cfg.feasible_start_backtrack,
        "feasible_start_bisection_steps": cfg.feasible_start_bisection_steps,
        "use_best_feasible_incumbent": cfg.use_best_feasible_incumbent,
    }
    if cfg.q0 is not None:
        d["q0"] = cfg.q0.tolist()
    if cfg.joint_limits is not None:
        d["q_min"] = cfg.joint_limits.q_min.tolist()
        d["q_max"] = cfg.joint_limits.q_max.tolist()
        d["dq_max"] = cfg.joint_limits.dq_max.tolist()
        d["ddq_max"] = cfg.joint_limits.ddq_max.tolist()
    if cfg.workspace_config is not None:
        d["max_displacement"] = cfg.workspace_config.max_displacement
    d["collision_enabled"] = cfg.collision_config is not None
    d["payload_workspace_enabled"] = cfg.payload_workspace_config is not None
    d["use_fourier_bounds"] = cfg.use_fourier_bounds
    d["enable_velocity_constraint"] = cfg.enable_velocity_constraint
    d["enable_acceleration_constraint"] = cfg.enable_acceleration_constraint
    d["with_ft_offset"] = cfg.with_ft_offset
    d["column_scale"] = cfg.column_scale
    d["ft_noise_std"] = list(cfg.ft_noise_std)
    if cfg.ee_velocity_config is not None:
        d["ee_max_linear_velocity"] = cfg.ee_velocity_config.max_linear_velocity
        d["ee_velocity_site_name"] = cfg.ee_velocity_config.site_name
    if cfg.collision_config is not None:
        d["collision_safety_margin_m"] = cfg.collision_config.safety_margin_m
    return d


def _build_cache_and_constraints_static(
    cfg: OptimizerConfig,
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> tuple[_TrajectoryCache, list[dict | LinearConstraint]]:
    """Build trajectory cache and scipy constraints from config (no instance needed)."""
    q0 = np.asarray(cfg.q0, dtype=np.float64)
    cache = _TrajectoryCache(
        num_joints=cfg.num_joints,
        num_harmonics=cfg.num_harmonics,
        base_freq=cfg.base_freq,
        duration=cfg.duration,
        fps=cfg.fps,
        q0=q0,
    )
    constraints = build_scipy_constraints(
        cache,
        cfg.solver_joint_limits(),
        workspace_config=cfg.workspace_config,
        collision_config=cfg.collision_config,
        model=model,
        data=data,
        payload_workspace_config=cfg.payload_workspace_config,
        payload_body_name=names.PAYLOAD_BODY,
        ee_velocity_config=cfg.ee_velocity_config,
        enable_velocity_constraint=cfg.enable_velocity_constraint,
        enable_acceleration_constraint=cfg.enable_acceleration_constraint,
    )
    return cache, constraints


def _compute_fourier_bounds_static(cfg: OptimizerConfig) -> Bounds | None:
    """Compute scipy Bounds from analytical Fourier velocity/acceleration bounds."""
    if not cfg.use_fourier_bounds or cfg.joint_limits is None:
        return None
    limits = cfg.solver_joint_limits()
    # Pass dq_max/ddq_max only if the corresponding constraint is active
    dq = limits.dq_max if cfg.enable_velocity_constraint or cfg.use_fourier_bounds else None
    ddq = limits.ddq_max if cfg.enable_acceleration_constraint else None
    if dq is None and ddq is None:
        return None
    upper = compute_fourier_bounds(
        num_joints=cfg.num_joints,
        num_harmonics=cfg.num_harmonics,
        base_freq=cfg.base_freq,
        duration=cfg.duration,
        dq_max=dq,
        ddq_max=ddq,
    )
    return Bounds(lb=-upper, ub=upper)


def _make_objective(
    cfg: OptimizerConfig,
    cache: _TrajectoryCache,
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> tuple[Callable[[np.ndarray], float], list[float], list[float]]:
    """Build the scipy objective and its latest obj/cond telemetry boxes."""
    use_d_optimal = cfg.objective_type == "d_optimal"
    use_raw_d_optimal = cfg.objective_type == "raw_d_optimal"
    column_scale = cfg.column_scale
    latest_obj: list[float] = [float("inf")]
    latest_cond: list[float] = [float("inf")]

    def objective(x: np.ndarray) -> float:
        if use_raw_d_optimal:
            obj_val, cond_val = raw_d_optimal_with_cond(
                x,
                cache,
                model,
                data,
                names.PAYLOAD_BODY,
                cfg.subsample_factor,
                site_name=names.FT_SITE,
            )
        elif use_d_optimal:
            obj_val, cond_val = d_optimal_with_cond(
                x,
                cache,
                model,
                data,
                names.PAYLOAD_BODY,
                cfg.subsample_factor,
                with_ft_offset=cfg.with_ft_offset,
                column_scale=column_scale,
                noise_std=cfg.ft_noise_std,
                site_name=names.FT_SITE,
            )
        else:
            obj_val = condition_number_objective(
                x,
                cache,
                model,
                data,
                names.PAYLOAD_BODY,
                cfg.subsample_factor,
                with_ft_offset=cfg.with_ft_offset,
                column_scale=column_scale,
                site_name=names.FT_SITE,
            )
            cond_val = obj_val
        latest_obj[0] = obj_val
        latest_cond[0] = cond_val
        return obj_val

    return objective, latest_obj, latest_cond


def _final_condition_number(
    x: np.ndarray,
    result_fun: float,
    cfg: OptimizerConfig,
    cache: _TrajectoryCache,
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> float:
    """Re-evaluate the condition number for reporting after minimize."""
    if cfg.objective_type == "raw_d_optimal":
        _, cond = raw_d_optimal_with_cond(
            x,
            cache,
            model,
            data,
            names.PAYLOAD_BODY,
            cfg.subsample_factor,
            site_name=names.FT_SITE,
        )
        return cond
    if cfg.objective_type == "d_optimal":
        _, cond = d_optimal_with_cond(
            x,
            cache,
            model,
            data,
            names.PAYLOAD_BODY,
            cfg.subsample_factor,
            with_ft_offset=cfg.with_ft_offset,
            column_scale=cfg.column_scale,
            noise_std=cfg.ft_noise_std,
            site_name=names.FT_SITE,
        )
        return cond
    return float(result_fun)


def _execute_restart(
    x0: np.ndarray,
    restart_index: int,
    cfg: OptimizerConfig,
    cache: _TrajectoryCache,
    constraints: list[dict | LinearConstraint],
    fourier_bounds: Bounds | None,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    iter_callback: Callable[[dict], None] | None = None,
) -> _RestartResult:
    """Run one restart (minimize + diagnostics), shared by sequential and parallel paths.

    ``iter_callback`` is invoked with each per-iteration log entry (sequential uses it for
    live wandb logging; the parallel worker passes None and replays logs after completion).
    """
    store = RestartStore(cfg.checkpoint_dir, restart_index) if cfg.checkpoint_dir else None
    if store is not None and cfg.resume:
        completed_payload = store.load_result()
        if completed_payload is not None:
            return _restart_result_from_payload(completed_payload)
    objective, latest_obj, latest_cond = _make_objective(cfg, cache, model, data)
    transform = (
        cfg.decision_transform()
        if cfg.decision_scale is not None
        else DecisionTransform.identity(np.asarray(x0).size)
    )

    def solver_objective(z: np.ndarray) -> float:
        return objective(transform.to_physical(z))

    solver_bounds = transform.bounds_to_solver(fourier_bounds)
    checkpoint = store.load_checkpoint() if store is not None and cfg.resume else None
    cumulative_start_iteration = checkpoint.cumulative_iteration if checkpoint is not None else 0
    cumulative_start_evals = checkpoint.cumulative_function_evals if checkpoint is not None else 0
    if cumulative_start_iteration >= cfg.max_iter_per_start:
        raise ValueError(
            f"restart {restart_index} has no remaining iteration budget "
            f"({cumulative_start_iteration}/{cfg.max_iter_per_start})"
        )
    normalized_joint_constraints = _normalize_joint_constraints(constraints, cfg)
    working_set = ActiveWorkingSet(
        cache,
        model,
        data,
        cfg.working_set_config,
        payload_workspace_config=cfg.payload_workspace_config,
        collision_config=cfg.collision_config,
        ee_velocity_config=cfg.ee_velocity_config,
    )

    covered_names = {"payload_workspace", "collision", "ee_velocity"}
    passthrough_constraints = [
        constraint
        for index, constraint in enumerate(constraints)
        if not isinstance(constraint, LinearConstraint)
        and _constraint_name(constraint, index) not in covered_names
    ]

    def minimum_normalized_margin(x: np.ndarray) -> float:
        margins = [_constraint_margin(constraint, x) for constraint in normalized_joint_constraints]
        nonlinear_margin = working_set.minimum_normalized_margin(x)
        if np.isfinite(nonlinear_margin):
            margins.append(nonlinear_margin)
        for constraint in passthrough_constraints:
            margin = _constraint_margin(constraint, x)
            if _constraint_name(constraint, 0) == "workspace":
                margin /= cfg.working_set_config.workspace_scale_m
            margins.append(margin)
        return min(margins, default=float("inf"))

    if checkpoint is not None and checkpoint.accepted_x is not None:
        start_x = np.asarray(checkpoint.accepted_x, dtype=np.float64)
    else:
        start_x = np.asarray(x0, dtype=np.float64).copy()
    feasible_start_alpha = 1.0
    if cfg.use_feasible_start:
        start_x, feasible_start_alpha = _find_feasible_start(
            start_x,
            minimum_normalized_margin,
            margin_buffer=cfg.feasible_start_margin,
            backtrack=cfg.feasible_start_backtrack,
            bisection_steps=cfg.feasible_start_bisection_steps,
        )
    feasible_start_normalized_margin = minimum_normalized_margin(start_x)
    feasible_start_condition_number = float("nan")
    incumbent = _BestFeasibleIncumbent()
    if checkpoint is not None and checkpoint.incumbent_x is not None:
        incumbent.x = np.asarray(checkpoint.incumbent_x, dtype=np.float64)
        incumbent.objective = (
            float(checkpoint.incumbent_objective)
            if checkpoint.incumbent_objective is not None
            else float("inf")
        )
        incumbent.condition_number = (
            float(checkpoint.incumbent_condition_number)
            if checkpoint.incumbent_condition_number is not None
            else float("inf")
        )
        incumbent.named_margins = {
            key: float(value) if value is not None else float("-inf")
            for key, value in checkpoint.incumbent_named_margins.items()
        }
        incumbent.iteration = checkpoint.incumbent_iteration
        incumbent.updates = checkpoint.incumbent_updates
    incumbent_objective_evals = [0]
    if cfg.use_best_feasible_incumbent:
        start_margins = _evaluate_margins(start_x, constraints)
        if min(start_margins.values()) >= 0.0:
            start_objective = objective(start_x)
            feasible_start_condition_number = latest_cond[0]
            incumbent_objective_evals[0] += 1
            incumbent.consider(
                start_x,
                start_objective,
                latest_cond[0],
                start_margins,
                iteration=0,
            )

    iter_logs: list[dict[str, float]] = []
    iter_count = [cumulative_start_iteration]
    t0 = time.perf_counter()
    working_set_history: list[dict] = []

    if cfg.use_active_working_set:
        if checkpoint is not None and checkpoint.working_set:
            working_set.restore_keys(checkpoint.working_set)
        else:
            working_set.update(start_x)
        if feasible_start_alpha < 1.0:
            # Seed the set with hazards seen at the original random proposal too.
            working_set.update(np.asarray(x0, dtype=np.float64))
            working_set.update(start_x)
        initial_sizes = {
            "workspace": len(working_set.workspace_keys),
            "collision": len(working_set.collision_keys),
            "ee_velocity": len(working_set.ee_velocity_keys),
        }
        working_set_history.append(
            {
                "epoch": 0,
                "iteration": cumulative_start_iteration,
                "added": initial_sizes,
                "removed": {"workspace": 0, "collision": 0, "ee_velocity": 0},
                "sizes": initial_sizes,
                "active": working_set.describe(),
            }
        )

    accepted_x: list[np.ndarray | None] = [
        start_x.copy() if _margins_are_feasible(_evaluate_margins(start_x, constraints)) else None
    ]
    segments = list(checkpoint.segments) if checkpoint is not None else []
    segment = SegmentRecord(
        segment_index=len(segments),
        reason="resume" if checkpoint is not None else "initial",
        start_iteration=cumulative_start_iteration,
        start_x=start_x.tolist(),
        iteration_budget=cfg.max_iter_per_start - cumulative_start_iteration,
    )
    segments.append(segment.__dict__.copy())

    # Per-iteration JSONL log (one file per restart, so parallel workers never
    # contend for the same file). Truncated up front, then appended to per iteration.
    iter_log_path: Path | None = None
    if cfg.iter_log_dir is not None:
        cfg.iter_log_dir.mkdir(parents=True, exist_ok=True)
        iter_log_path = cfg.iter_log_dir / f"iter_logs_restart{restart_index}.jsonl"
        if not cfg.resume or not iter_log_path.exists():
            iter_log_path.write_text("")

    def _callback_physical(xk: np.ndarray) -> None:
        iter_count[0] += 1
        wall_time = time.perf_counter() - t0
        named_margins: dict[str, float] | None = None
        incumbent_updated = False
        candidate_objective: float | None = None
        if cfg.use_best_feasible_incumbent or iter_log_path is not None or store is not None:
            named_margins = _evaluate_margins(xk, constraints)
        if store is not None:
            candidate_objective = objective(xk)
        if named_margins is not None and _margins_are_feasible(named_margins):
            accepted_x[0] = xk.copy()
        if (
            cfg.use_best_feasible_incumbent
            and named_margins is not None
            and min(named_margins.values()) >= 0.0
        ):
            if candidate_objective is None:
                candidate_objective = objective(xk)
            incumbent_objective_evals[0] += 1
            incumbent_updated = incumbent.consider(
                xk,
                candidate_objective,
                latest_cond[0],
                named_margins,
                iteration=iter_count[0],
            )
        entry = {
            "iter/condition_number": latest_cond[0],
            "iter/objective": latest_obj[0],
            "iter/restart_index": restart_index,
            "iter/iter_in_restart": iter_count[0],
            "iter/wall_time": wall_time,
        }
        if cfg.use_active_working_set:
            entry["iter/working_set_size"] = sum(
                len(values) for values in working_set.describe().values()
            )
        if cfg.use_best_feasible_incumbent:
            entry["iter/feasible"] = int(
                named_margins is not None and min(named_margins.values()) >= 0.0
            )
            entry["iter/incumbent_updated"] = int(incumbent_updated)
        iter_logs.append({**entry, "iter/x": xk.tolist()})
        if iter_log_path is not None:
            assert named_margins is not None
            jsonl_entry = {
                "restart_index": restart_index,
                "iter_in_restart": iter_count[0],
                "wall_time": wall_time,
                "objective": latest_obj[0],
                "condition_number": latest_cond[0],
                "constraint_margin": _json_safe_float(min(named_margins.values())),
                "named_margins": _margins_to_json_safe(named_margins),
                "x": xk.tolist(),
            }
            if cfg.use_active_working_set:
                jsonl_entry["working_set"] = working_set.describe()
            if cfg.use_best_feasible_incumbent:
                jsonl_entry["incumbent_updated"] = incumbent_updated
                jsonl_entry["incumbent_iteration"] = incumbent.iteration
            with open(iter_log_path, "a") as f:
                f.write(json.dumps(jsonl_entry) + "\n")
        if store is not None:
            assert named_margins is not None
            checkpoint_state = RestartCheckpoint(
                restart_index=restart_index,
                cumulative_iteration=iter_count[0],
                cumulative_function_evals=cumulative_start_evals,
                solver_candidate_x=xk.tolist(),
                solver_candidate_z=transform.to_solver(xk).tolist(),
                accepted_x=accepted_x[0].tolist() if accepted_x[0] is not None else None,
                incumbent_x=incumbent.x.tolist() if incumbent.x is not None else None,
                incumbent_objective=_json_safe_float(incumbent.objective),
                incumbent_condition_number=_json_safe_float(incumbent.condition_number),
                incumbent_named_margins=_margins_to_json_safe(incumbent.named_margins),
                incumbent_iteration=incumbent.iteration,
                incumbent_updates=incumbent.updates,
                working_set=working_set.export_keys() if cfg.use_active_working_set else {},
                segments=segments,
            )
            store.append_iteration(
                {
                    "restart_index": restart_index,
                    "segment_index": segment.segment_index,
                    "cumulative_iteration": iter_count[0],
                    "wall_time": wall_time,
                    "objective": _json_safe_float(latest_obj[0]),
                    "raw_condition_number": _json_safe_float(latest_cond[0]),
                    "solver_candidate_x": xk.tolist(),
                    "solver_candidate_z": transform.to_solver(xk).tolist(),
                    "accepted_x": (accepted_x[0].tolist() if accepted_x[0] is not None else None),
                    "incumbent_x": incumbent.x.tolist() if incumbent.x is not None else None,
                    "constraint_margins": _margins_to_json_safe(named_margins),
                    "working_set": (
                        working_set.export_keys() if cfg.use_active_working_set else {}
                    ),
                    "checkpoint": checkpoint_state.to_dict(),
                }
            )
            store.write_checkpoint(checkpoint_state)
        if iter_callback is not None:
            iter_callback(entry)

    def _callback(z: np.ndarray) -> None:
        _callback_physical(transform.to_physical(z))

    if cfg.use_active_working_set:
        current_x = start_x
        current_margins = _evaluate_margins(current_x, constraints)
        last_feasible_x = current_x.copy() if _margins_are_feasible(current_margins) else None
        total_func_evals = 0
        result = None
        epoch = 0
        while iter_count[0] < cfg.max_iter_per_start:
            epoch += 1
            remaining = cfg.max_iter_per_start - iter_count[0]
            inner_iterations = min(cfg.working_set_inner_iterations, remaining)
            solve_constraints: list[dict | LinearConstraint] = [
                *normalized_joint_constraints,
                *passthrough_constraints,
                *working_set.scipy_constraints(),
            ]
            solver_constraints = transform.constraints_to_solver(solve_constraints)
            iterations_before = iter_count[0]
            result = minimize(
                solver_objective,
                transform.to_solver(current_x),
                method=cfg.optimizer_method,
                bounds=solver_bounds,
                constraints=solver_constraints,
                options={"maxiter": inner_iterations, "ftol": cfg.ftol},
                callback=_callback,
            )
            total_func_evals += int(result.nfev)
            proposal_x = transform.to_physical(result.x)
            proposal_margins = _evaluate_margins(proposal_x, constraints)
            endpoint_alpha = 1.0
            endpoint_recovered = False
            if _margins_are_feasible(proposal_margins):
                current_x = proposal_x
                current_margins = proposal_margins
                last_feasible_x = current_x.copy()
            elif last_feasible_x is not None:
                current_x, endpoint_alpha = _project_to_feasible_segment(
                    last_feasible_x,
                    proposal_x,
                    constraints,
                    margin_buffer=0.0,
                    bisection_steps=cfg.feasible_start_bisection_steps,
                )
                current_margins = _evaluate_margins(current_x, constraints)
                endpoint_recovered = True
                if _margins_are_feasible(current_margins):
                    last_feasible_x = current_x.copy()
                else:
                    current_x = last_feasible_x.copy()
                    endpoint_alpha = 0.0
                    current_margins = _evaluate_margins(current_x, constraints)
            else:
                # Active-working-set mode can be used without feasible-start.
                # Until a feasible point exists there is no safe endpoint to
                # project from, so preserve the previous behavior.
                current_x = proposal_x
                current_margins = proposal_margins

            if _margins_are_feasible(current_margins):
                accepted_x[0] = current_x.copy()

            if not np.array_equal(current_x, proposal_x):
                result.fun = float(objective(current_x))
                total_func_evals += 1
                if cfg.use_best_feasible_incumbent and _margins_are_feasible(current_margins):
                    incumbent_objective_evals[0] += 1
                    incumbent.consider(
                        current_x,
                        float(result.fun),
                        latest_cond[0],
                        current_margins,
                        iteration=iter_count[0],
                    )
            result.x = current_x.copy()
            update = working_set.update(current_x)
            working_set_history.append(
                {
                    "epoch": epoch,
                    "iteration": iter_count[0],
                    "added": update.added,
                    "removed": update.removed,
                    "sizes": update.sizes,
                    "active": working_set.describe(),
                    "solver_success": bool(result.success),
                    "solver_status": int(result.status),
                    "proposal_margin": _json_safe_float(min(proposal_margins.values())),
                    "accepted_margin": _json_safe_float(min(current_margins.values())),
                    "endpoint_alpha": endpoint_alpha,
                    "endpoint_recovered": endpoint_recovered,
                }
            )
            if iter_count[0] == iterations_before:
                break
            if result.success and not endpoint_recovered and not update.changed:
                break
        assert result is not None
        result.nfev = total_func_evals
    else:
        result = minimize(
            solver_objective,
            transform.to_solver(start_x),
            method=cfg.optimizer_method,
            bounds=solver_bounds,
            constraints=transform.constraints_to_solver(constraints),
            options={
                "maxiter": cfg.max_iter_per_start - cumulative_start_iteration,
                "ftol": cfg.ftol,
            },
            callback=_callback,
        )
        result.x = transform.to_physical(result.x)
    wall_time = time.perf_counter() - t0

    solver_x = np.asarray(result.x, dtype=np.float64).copy()
    solver_cond = _final_condition_number(solver_x, result.fun, cfg, cache, model, data)
    solver_named_margins = _evaluate_margins(solver_x, constraints)
    if cfg.use_best_feasible_incumbent:
        incumbent.consider(
            solver_x,
            float(result.fun),
            solver_cond,
            solver_named_margins,
            iteration=iter_count[0],
        )

    if cfg.use_best_feasible_incumbent and incumbent.x is not None:
        returned_x = incumbent.x.copy()
        returned_fun = incumbent.objective
        cond = incumbent.condition_number
        named_margins = dict(incumbent.named_margins)
        returned_from_incumbent = not np.array_equal(returned_x, solver_x)
    else:
        returned_x = solver_x
        returned_fun = float(result.fun)
        cond = solver_cond
        named_margins = solver_named_margins
        returned_from_incumbent = False

    segments[-1].update(
        {
            "end_iteration": iter_count[0],
            "solver_success": bool(result.success),
            "solver_status": int(result.status),
            "solver_message": str(result.message),
        }
    )
    restart_result = _RestartResult(
        restart_index=restart_index,
        x=returned_x,
        fun=returned_fun,
        condition_number=cond,
        n_func_evals=cumulative_start_evals + int(result.nfev),
        n_iters=iter_count[0],
        wall_time=wall_time,
        named_margins=named_margins,
        iter_logs=iter_logs,
        solver_success=bool(result.success),
        solver_status=int(result.status),
        solver_message=str(result.message),
        working_set_history=working_set_history,
        feasible_start_alpha=feasible_start_alpha,
        feasible_start_normalized_margin=feasible_start_normalized_margin,
        feasible_start_condition_number=feasible_start_condition_number,
        solver_x=solver_x,
        solver_condition_number=solver_cond,
        solver_named_margins=solver_named_margins,
        returned_from_incumbent=returned_from_incumbent,
        incumbent_iteration=incumbent.iteration,
        incumbent_updates=incumbent.updates,
        incumbent_objective_evals=incumbent_objective_evals[0],
        segments=segments,
    )
    if store is not None:
        final_checkpoint = RestartCheckpoint(
            restart_index=restart_index,
            cumulative_iteration=iter_count[0],
            cumulative_function_evals=restart_result.n_func_evals,
            solver_candidate_x=solver_x.tolist(),
            solver_candidate_z=transform.to_solver(solver_x).tolist(),
            accepted_x=accepted_x[0].tolist() if accepted_x[0] is not None else None,
            incumbent_x=incumbent.x.tolist() if incumbent.x is not None else None,
            incumbent_objective=_json_safe_float(incumbent.objective),
            incumbent_condition_number=_json_safe_float(incumbent.condition_number),
            incumbent_named_margins=_margins_to_json_safe(incumbent.named_margins),
            incumbent_iteration=incumbent.iteration,
            incumbent_updates=incumbent.updates,
            working_set=working_set.export_keys() if cfg.use_active_working_set else {},
            segments=segments,
            restart_complete=True,
        )
        store.write_checkpoint(final_checkpoint)
        store.write_result(_restart_result_to_payload(restart_result))
    return restart_result


def _run_single_restart(
    config: OptimizerConfig,
    x0: np.ndarray,
    restart_index: int,
) -> _RestartResult:
    """Run a single restart in a worker process.

    Builds its own MjModel/MjData via MjSpec.attach() to ensure process safety.
    Mirrors the CLI's model construction (payload_xml) so that body/site names
    referenced by ``config`` (e.g. ``payload_workspace_config``) resolve correctly.
    """
    from ur5e_sim.core.model_builder import build_ur5e_model

    model, data = build_ur5e_model(payload_xml=config.payload_xml)

    cache, constraints = _build_cache_and_constraints_static(config, model, data)
    fourier_bounds = _compute_fourier_bounds_static(config)

    return _execute_restart(
        x0, restart_index, config, cache, constraints, fourier_bounds, model, data
    )


class _RestartAggregator:
    """Shared bookkeeping for sequential and parallel restart loops."""

    def __init__(
        self,
        cfg: OptimizerConfig,
        early_stop: EarlyStopConfig,
        wandb_config: WandbConfig | None,
        wb_group: str,
        wb_enabled: bool,
    ) -> None:
        self.cfg = cfg
        self.early_stop = early_stop
        self.wandb_config = wandb_config
        self.wb_group = wb_group
        self.wb_enabled = wb_enabled
        self.use_information_objective = cfg.objective_type in {
            "d_optimal",
            "raw_d_optimal",
        }

        self.best_x: np.ndarray | None = None
        self.best_cond = float("inf")
        self.best_objective = float("inf")
        self.best_margin = float("-inf")
        self.best_feasible = False
        self.best_idx = 0
        self.total_evals = 0
        self.actual_restarts = 0
        self.restart_summaries: list[dict] = []
        self.patience_counter = 0
        self._improved = False

    def process(self, rr: _RestartResult, wb_run: object | None = None) -> None:
        """Record one restart result: print, update best, append summary, log wandb."""
        cfg = self.cfg
        self.actual_restarts += 1
        self.total_evals += rr.n_func_evals

        if self.use_information_objective:
            label = "raw D-opt" if cfg.objective_type == "raw_d_optimal" else "D-opt"
            print(
                f"  start {rr.restart_index + 1}/{cfg.n_monte_carlo}: "
                f"cond={rr.condition_number:.4f}  {label}={rr.fun:.4f}  "
                f"margin={rr.constraint_margin:.4f}  "
                f"feasible={rr.feasible}  ({rr.wall_time:.1f}s)",
                flush=True,
            )
        else:
            print(
                f"  start {rr.restart_index + 1}/{cfg.n_monte_carlo}: "
                f"cond={rr.condition_number:.4f}  margin={rr.constraint_margin:.4f}  "
                f"feasible={rr.feasible}  ({rr.wall_time:.1f}s)",
                flush=True,
            )

        # Restart selection ranks by the value the solver minimized, so D-opt runs
        # compare -logdet(I_s) instead of the condition number reported for diagnostics.
        best_value = self.best_objective if self.use_information_objective else self.best_cond
        improved = self.best_x is None or _is_better_restart(
            rr,
            self.best_feasible,
            best_value,
            self.best_margin,
            use_objective=self.use_information_objective,
        )
        if improved:
            self.best_cond = rr.condition_number
            self.best_objective = rr.fun
            self.best_margin = rr.constraint_margin
            self.best_feasible = rr.feasible
            self.best_x = rr.x.copy()
            self.best_idx = rr.restart_index
        self._improved = improved

        self.restart_summaries.append(
            {
                "restart_index": rr.restart_index,
                "condition_number": rr.condition_number,
                "objective": rr.fun,
                "feasible": rr.feasible,
                "constraint_margin": rr.constraint_margin,
                "named_margins": rr.named_margins,
                "wall_time": rr.wall_time,
                "n_func_evals": rr.n_func_evals,
                "solver_success": rr.solver_success,
                "solver_status": rr.solver_status,
                "solver_message": rr.solver_message,
                "feasible_start_alpha": rr.feasible_start_alpha,
                "feasible_start_normalized_margin": rr.feasible_start_normalized_margin,
                "feasible_start_condition_number": rr.feasible_start_condition_number,
                "working_set_history": rr.working_set_history,
                "returned_from_incumbent": rr.returned_from_incumbent,
                "incumbent_iteration": rr.incumbent_iteration,
                "incumbent_updates": rr.incumbent_updates,
                "incumbent_objective_evals": rr.incumbent_objective_evals,
                "solver_condition_number": rr.solver_condition_number,
                "solver_named_margins": rr.solver_named_margins,
                "solver_x": rr.solver_x.tolist() if rr.solver_x is not None else None,
                "worker_thread_limit": rr.worker_thread_limit,
                "threadpool_info": rr.threadpool_info,
                "iter_logs": rr.iter_logs,
                "x": rr.x.tolist(),
            }
        )

        if not self.wb_enabled:
            return

        # Sequential passes a live run (already logged per-iteration); parallel creates
        # the run here and batch-replays the collected iteration logs.
        if wb_run is None:
            wb_run = ExcitationOptimizer._init_wandb_restart_run(
                self.wandb_config, cfg, rr.restart_index, self.wb_group
            )
            if wb_run is None:
                return
            for step, iter_log in enumerate(rr.iter_logs, 1):
                wb_run.log(
                    {
                        "condition_number": iter_log["iter/condition_number"],
                        "objective": iter_log["iter/objective"],
                        "wall_time": iter_log["iter/wall_time"],
                    },
                    step=step,
                )

        restart_summary: dict = {
            "condition_number": rr.condition_number,
            "objective": rr.fun,
            "constraint_margin_min": rr.constraint_margin,
            "feasible": int(rr.feasible),
            "n_func_evals": rr.n_func_evals,
            "n_iters": rr.n_iters,
            "wall_time_s": rr.wall_time,
        }
        for name, mval in rr.named_margins.items():
            restart_summary[f"margin/{name}"] = mval
        wb_run.summary.update(restart_summary)
        wb_run.finish()

    def should_stop(self, rr: _RestartResult) -> str | None:
        """Return an early-stop reason (and print it) or None. Call after ``process``."""
        es = self.early_stop
        if not es.enabled:
            return None
        if es.target_cond > 0 and rr.feasible and rr.condition_number <= es.target_cond:
            print(
                f"  Early stop: target cond {es.target_cond} reached "
                f"(cond={rr.condition_number:.4f}, feasible=True)",
                flush=True,
            )
            return "target_cond"
        if self._improved and (self.best_cond < float("inf")):
            self.patience_counter = 0
        else:
            self.patience_counter += 1
        if self.patience_counter >= es.patience:
            print(
                f"  Early stop: no improvement for {es.patience} restarts "
                f"(best={self.best_cond:.4f})",
                flush=True,
            )
            return "patience"
        return None


class ExcitationOptimizer:
    """Multi-start SLSQP optimizer for excitation trajectory design."""

    def __init__(
        self,
        config: OptimizerConfig,
        model: mujoco.MjModel,
        data: mujoco.MjData,
    ) -> None:
        self.config = config
        self.model = model
        self.data = data
        if config.q0 is None:
            config.q0 = DofLayout.from_model(model).arm(data.qpos).copy()
        else:
            q0 = np.asarray(config.q0, dtype=np.float64)
            if q0.shape != (config.num_joints,):
                raise ValueError(f"q0 must have shape ({config.num_joints},), got {q0.shape}")
            config.q0 = q0.copy()

    def _get_x_size(self) -> int:
        return 2 * self.config.num_joints * self.config.num_harmonics

    def _generate_random_x0(
        self, rng: np.random.Generator, bounds: Bounds | None = None
    ) -> np.ndarray:
        nj = self.config.num_joints
        nh = self.config.num_harmonics
        a = np.zeros((nj, nh), dtype=np.float64)
        b = np.zeros((nj, nh), dtype=np.float64)
        for k in range(nh):
            scale = 0.3 / (k + 1)
            a[:, k] = rng.uniform(-scale, scale, size=nj)
            b[:, k] = rng.uniform(-scale, scale, size=nj)
        x = np.concatenate([a.ravel(), b.ravel()])
        if bounds is not None:
            x = np.clip(x, bounds.lb, bounds.ub)
        return x

    def _build_cache_and_constraints(
        self,
    ) -> tuple[_TrajectoryCache, list[dict | LinearConstraint]]:
        """Build trajectory cache and all scipy constraints from config."""
        return _build_cache_and_constraints_static(self.config, self.model, self.data)

    def _compute_fourier_bounds(self) -> Bounds | None:
        """Compute scipy Bounds from analytical Fourier velocity bounds."""
        return _compute_fourier_bounds_static(self.config)

    def _compute_trajectory_stats(self, x: np.ndarray, cache: _TrajectoryCache) -> dict[str, float]:
        """Compute trajectory-level statistics for diagnostics."""
        sample = cache.get(x)
        acceleration_limits = np.asarray(self.config.joint_limits.ddq_max, dtype=np.float64)
        return {
            "q_max": float(np.max(np.abs(sample.position))),
            "dq_max": float(np.max(np.abs(sample.velocity))),
            "ddq_max": float(np.max(np.abs(sample.acceleration))),
            "dq_rms": float(np.sqrt(np.mean(sample.velocity**2))),
            "ddq_rms": float(np.sqrt(np.mean(sample.acceleration**2))),
            "ddq_normalized_rms": float(
                np.sqrt(np.mean((sample.acceleration / acceleration_limits[None, :]) ** 2))
            ),
            "dq_per_joint_max": np.max(np.abs(sample.velocity), axis=0).tolist(),
            "ddq_per_joint_max": np.max(np.abs(sample.acceleration), axis=0).tolist(),
        }

    def optimize(
        self,
        wandb_config: WandbConfig | None = None,
        early_stop_config: EarlyStopConfig | None = None,
        initial_points: list[np.ndarray] | None = None,
    ) -> OptimizationResult:
        """Run multi-start optimisation and return the best result.

        Args:
            wandb_config: If provided with enabled=True, log metrics to W&B.
            early_stop_config: If provided with enabled=True, stop early when
                the global best condition number stops improving.
        """
        cfg = self.config
        fourier_bounds = self._compute_fourier_bounds()

        # Pre-generate ALL x0 vectors (deterministic regardless of n_workers)
        if initial_points is None:
            rng = np.random.default_rng(cfg.seed)
            all_x0 = [
                self._generate_random_x0(rng, bounds=fourier_bounds)
                for _ in range(cfg.n_monte_carlo)
            ]
        else:
            if len(initial_points) != cfg.n_monte_carlo:
                raise ValueError(
                    f"expected {cfg.n_monte_carlo} initial points, got {len(initial_points)}"
                )
            all_x0 = [np.asarray(point, dtype=np.float64).copy() for point in initial_points]
            expected_shape = (self._get_x_size(),)
            if any(point.shape != expected_shape for point in all_x0):
                raise ValueError(f"each initial point must have shape {expected_shape}")
        wb_enabled = wandb_config is not None and wandb_config.enabled
        wb_group = wandb_config.run_name or f"opt-{int(time.time())}" if wb_enabled else ""

        if cfg.n_workers > 1:
            result = self._optimize_parallel(
                all_x0, wandb_config, early_stop_config, wb_group=wb_group
            )
        else:
            result = self._optimize_sequential(
                all_x0, wandb_config, early_stop_config, wb_group=wb_group
            )

        if cfg.continuation_stages > 0:
            result = self._continue_with_relaxed_bounds(result)
        if wb_enabled:
            self._log_wandb_summary(wandb_config, cfg, wb_group, result)
        return result

    def _continue_with_relaxed_bounds(self, base_result: OptimizationResult) -> OptimizationResult:
        """Increase dynamic excitation under a condition-number quality cap.

        The conservative multi-start result is moved slightly into the feasible interior.
        COBYLA then maximizes normalized acceleration RMS with relaxed Fourier bounds,
        exact physical constraints, and a cap on condition-number degradation. A final
        segment projection makes feasibility independent of the solver's exit status.
        """
        cfg = self.config
        base_bounds = self._compute_fourier_bounds()
        if base_bounds is None:
            raise RuntimeError("continuation requires finite Fourier bounds")

        exact_cfg = replace(
            cfg,
            enable_velocity_constraint=True,
            continuation_stages=0,
        )
        cache, constraints = _build_cache_and_constraints_static(exact_cfg, self.model, self.data)
        condition_cfg = replace(exact_cfg, objective_type="condition_number")
        condition_objective, _, _ = _make_objective(condition_cfg, cache, self.model, self.data)
        # The stage objective is always the dynamic RMS; the configured objective is
        # only re-evaluated once at the end so the reported value keeps its definition.
        configured_objective = (
            condition_objective
            if exact_cfg.objective_type == "condition_number"
            else _make_objective(exact_cfg, cache, self.model, self.data)[0]
        )
        acceleration_limits = np.asarray(exact_cfg.joint_limits.ddq_max, dtype=np.float64)
        condition_cap = base_result.condition_number * cfg.continuation_condition_tolerance

        def dynamic_objective(x: np.ndarray) -> float:
            return -_normalized_acceleration_rms(x, cache, acceleration_limits)

        condition_constraint = {
            "type": "ineq",
            "name": "condition_cap",
            "fun": lambda x: condition_cap - condition_objective(x),
        }
        stage_constraints = [*constraints, condition_constraint]

        current_x = base_result.x_opt.copy()
        current_cond = base_result.condition_number
        current_dynamic = _normalized_acceleration_rms(current_x, cache, acceleration_limits)
        total_evals = base_result.n_evaluations
        continuation_wall_time = 0.0
        history: list[dict] = []

        for stage_index, bound_scale in enumerate(_continuation_bound_scales(cfg), 1):
            stage_dynamic_before = current_dynamic
            interior_x = cfg.continuation_interior_scale * current_x
            interior_margins = _evaluate_margins(interior_x, constraints)
            if min(interior_margins.values()) < cfg.continuation_feasibility_buffer:
                interior_x = current_x.copy()

            t0 = time.perf_counter()
            solver_result = minimize(
                dynamic_objective,
                interior_x,
                method="COBYLA",
                bounds=_scale_bounds(base_bounds, bound_scale),
                constraints=stage_constraints,
                options={
                    "maxiter": cfg.continuation_max_iter,
                    "rhobeg": cfg.continuation_rhobeg,
                    "tol": cfg.ftol,
                    "catol": cfg.continuation_feasibility_buffer,
                },
            )
            wall_time = time.perf_counter() - t0
            total_evals += int(solver_result.nfev)
            continuation_wall_time += wall_time

            projected_x, projection_alpha = _project_to_feasible_segment(
                interior_x,
                np.asarray(solver_result.x, dtype=np.float64),
                constraints,
                margin_buffer=cfg.continuation_feasibility_buffer,
            )
            named_margins = _evaluate_margins(projected_x, constraints)
            candidate_cond = condition_objective(projected_x)
            candidate_dynamic = _normalized_acceleration_rms(
                projected_x, cache, acceleration_limits
            )
            accepted = (
                min(named_margins.values()) >= cfg.continuation_feasibility_buffer
                and candidate_cond <= condition_cap
                and candidate_dynamic > current_dynamic
            )
            if accepted:
                current_x = projected_x
                current_cond = candidate_cond
                current_dynamic = candidate_dynamic

            stats = self._compute_trajectory_stats(projected_x, cache)
            raw_margins = _evaluate_margins(
                np.asarray(solver_result.x, dtype=np.float64), constraints
            )

            history.append(
                {
                    "stage_index": stage_index,
                    "bound_scale": bound_scale,
                    "condition_cap": condition_cap,
                    "condition_number": candidate_cond,
                    "dynamic_rms_before": stage_dynamic_before,
                    "dynamic_rms_after": candidate_dynamic,
                    "feasible": min(named_margins.values()) >= 0,
                    "constraint_margin": min(named_margins.values()),
                    "named_margins": named_margins,
                    "raw_candidate_margin": min(raw_margins.values()),
                    "projection_alpha": projection_alpha,
                    "trajectory_stats": stats,
                    "accepted": accepted,
                    "solver_success": bool(solver_result.success),
                    "solver_status": int(solver_result.status),
                    "solver_message": str(solver_result.message),
                    "n_func_evals": int(solver_result.nfev),
                    "wall_time": wall_time,
                }
            )
            print(
                f"  continuation {stage_index}/{cfg.continuation_stages}: "
                f"bounds={bound_scale:.3f}x  cond={candidate_cond:.4f}  "
                f"dynamic_rms={candidate_dynamic:.4f}  "
                f"margin={min(named_margins.values()):.4f}  "
                f"dq={stats['dq_max']:.3f}  ddq={stats['ddq_max']:.3f}  "
                f"projected={projection_alpha:.3f}  accepted={accepted}  "
                f"({wall_time:.1f}s)",
                flush=True,
            )

        result = self._build_final_result(
            best_x=current_x,
            best_cond=current_cond,
            best_objective=configured_objective(current_x),
            best_idx=base_result.best_start_index,
            total_evals=total_evals,
            actual_restarts=base_result.n_restarts,
            wall_time=base_result.wall_time + continuation_wall_time,
            cache=cache,
            constraints=constraints,
        )
        result.restart_history = base_result.restart_history
        result.continuation_history = history
        return result

    @staticmethod
    def _init_wandb_restart_run(
        wandb_config: WandbConfig,
        cfg: OptimizerConfig,
        restart_index: int,
        group: str,
    ) -> object | None:
        """Create a wandb run for a single restart."""
        try:
            import wandb

            return wandb.init(
                project=wandb_config.project,
                name=f"restart-{restart_index}",
                group=group,
                tags=wandb_config.tags or None,
                config={**_config_to_wandb_dict(cfg), "restart_index": restart_index},
                reinit="finish_previous",
            )
        except Exception:
            log.warning("wandb init failed for restart %d", restart_index, exc_info=True)
            return None

    @staticmethod
    def _log_wandb_summary(
        wandb_config: WandbConfig,
        cfg: OptimizerConfig,
        group: str,
        opt_result: OptimizationResult,
    ) -> None:
        """Create a summary wandb run with final metrics."""
        try:
            import wandb

            run = wandb.init(
                project=wandb_config.project,
                name="summary",
                group=group,
                tags=wandb_config.tags or None,
                config=_config_to_wandb_dict(cfg),
                reinit="finish_previous",
            )
        except Exception:
            log.warning("wandb init failed for summary run", exc_info=True)
            return

        summary: dict = {
            "final/condition_number": opt_result.condition_number,
            "final/objective": opt_result.objective_value,
            "final/best_restart_index": opt_result.best_start_index,
            "final/total_restarts": opt_result.n_restarts,
            "final/total_func_evals": opt_result.n_evaluations,
            "final/wall_time_s": opt_result.wall_time,
            "final/feasible": int(opt_result.feasible),
        }
        for name, margin in opt_result.constraint_margins.items():
            summary[f"final/margin/{name}"] = margin
        for name, value in opt_result.information_metrics.items():
            summary[f"final/information/{name}"] = value
        for key, val in opt_result.trajectory_stats.items():
            if isinstance(val, list):
                for j, v in enumerate(val):
                    summary[f"final/traj/{key}_j{j}"] = v
            else:
                summary[f"final/traj/{key}"] = val
        run.summary.update(summary)
        run.finish()

    def _optimize_sequential(
        self,
        all_x0: list[np.ndarray],
        wandb_config: WandbConfig | None = None,
        early_stop_config: EarlyStopConfig | None = None,
        *,
        wb_group: str = "",
    ) -> OptimizationResult:
        """Sequential restart loop (original behavior)."""
        cfg = self.config
        cache, constraints = self._build_cache_and_constraints()
        fourier_bounds = self._compute_fourier_bounds()

        wb_enabled = wandb_config is not None and wandb_config.enabled
        es = early_stop_config or EarlyStopConfig()
        agg = _RestartAggregator(cfg, es, wandb_config, wb_group, wb_enabled)

        t0 = time.perf_counter()

        for i in range(cfg.n_monte_carlo):
            # Per-restart wandb run: created before minimize so metrics log LIVE.
            wb_run = None
            iter_callback: Callable[[dict], None] | None = None
            if wb_enabled:
                wb_run = self._init_wandb_restart_run(wandb_config, cfg, i, wb_group)
                if wb_run is not None:

                    def iter_callback(entry: dict, _run: object = wb_run) -> None:
                        _run.log(
                            {
                                "condition_number": entry["iter/condition_number"],
                                "objective": entry["iter/objective"],
                                "wall_time": entry["iter/wall_time"],
                            },
                            step=entry["iter/iter_in_restart"],
                        )

            rr = _execute_restart(
                all_x0[i],
                i,
                cfg,
                cache,
                constraints,
                fourier_bounds,
                self.model,
                self.data,
                iter_callback=iter_callback,
            )
            agg.process(rr, wb_run=wb_run)
            if agg.should_stop(rr):
                break

        wall_time = time.perf_counter() - t0
        opt_result = self._build_final_result(
            best_x=agg.best_x,
            best_cond=agg.best_cond,
            best_objective=agg.best_objective,
            best_idx=agg.best_idx,
            total_evals=agg.total_evals,
            actual_restarts=agg.actual_restarts,
            wall_time=wall_time,
            cache=cache,
            constraints=constraints,
        )
        opt_result.restart_history = agg.restart_summaries
        return opt_result

    def _optimize_parallel(
        self,
        all_x0: list[np.ndarray],
        wandb_config: WandbConfig | None = None,
        early_stop_config: EarlyStopConfig | None = None,
        *,
        wb_group: str = "",
    ) -> OptimizationResult:
        """Parallel restart loop using ProcessPoolExecutor."""
        from concurrent.futures import ProcessPoolExecutor, as_completed

        cfg = self.config
        wb_enabled = wandb_config is not None and wandb_config.enabled
        es = early_stop_config or EarlyStopConfig()
        agg = _RestartAggregator(cfg, es, wandb_config, wb_group, wb_enabled)

        t0 = time.perf_counter()
        print(f"  Parallel mode: {cfg.n_workers} workers", flush=True)

        # Submit one future per restart for fine-grained early stopping
        futures = {}
        with ProcessPoolExecutor(max_workers=cfg.n_workers) as executor:
            for i in range(cfg.n_monte_carlo):
                future = executor.submit(_run_single_restart, cfg, all_x0[i], i)
                futures[future] = i

            for future in as_completed(futures):
                rr = future.result()
                agg.process(rr)
                if agg.should_stop(rr):
                    # Cancel remaining futures (best-effort); break avoids CancelledError.
                    for f in futures:
                        f.cancel()
                    break

        wall_time = time.perf_counter() - t0

        # Build final result using local cache/constraints for diagnostics
        cache, constraints = self._build_cache_and_constraints()
        opt_result = self._build_final_result(
            best_x=agg.best_x,
            best_cond=agg.best_cond,
            best_objective=agg.best_objective,
            best_idx=agg.best_idx,
            total_evals=agg.total_evals,
            actual_restarts=agg.actual_restarts,
            wall_time=wall_time,
            cache=cache,
            constraints=constraints,
        )
        opt_result.restart_history = agg.restart_summaries
        return opt_result

    def _build_final_result(
        self,
        *,
        best_x: np.ndarray | None,
        best_cond: float,
        best_objective: float,
        best_idx: int,
        total_evals: int,
        actual_restarts: int,
        wall_time: float,
        cache: _TrajectoryCache,
        constraints: list[dict | LinearConstraint],
    ) -> OptimizationResult:
        """Build OptimizationResult from optimization state."""
        cfg = self.config
        q0 = np.asarray(cfg.q0, dtype=np.float64)

        n = cfg.num_joints * cfg.num_harmonics
        a_opt = best_x[:n].reshape(cfg.num_joints, cfg.num_harmonics)
        b_opt = best_x[n:].reshape(cfg.num_joints, cfg.num_harmonics)

        named_margins = _evaluate_margins(best_x, constraints)
        best_feasible = all(v >= 0 for v in named_margins.values())
        traj_stats = self._compute_trajectory_stats(best_x, cache)
        # Recorded for both objective types so runs stay directly comparable.
        metrics = evaluate_information_metrics(
            best_x,
            cache,
            self.model,
            self.data,
            names.PAYLOAD_BODY,
            cfg.subsample_factor,
            with_ft_offset=cfg.with_ft_offset,
            noise_std=cfg.ft_noise_std,
            site_name=names.FT_SITE,
        )

        return OptimizationResult(
            x_opt=best_x,
            condition_number=best_cond,
            a_opt=a_opt,
            b_opt=b_opt,
            q0=q0,
            config=cfg,
            n_evaluations=total_evals,
            wall_time=wall_time,
            n_restarts=actual_restarts,
            best_start_index=best_idx,
            objective_value=float(best_objective),
            information_metrics=metrics,
            constraint_margins=named_margins,
            feasible=best_feasible,
            trajectory_stats=traj_stats,
        )

    def validate_trajectory(self, result: OptimizationResult) -> dict:
        """Full-resolution validation of an optimisation result."""
        cfg = self.config
        q0 = np.asarray(cfg.q0, dtype=np.float64)

        cond, _ = evaluate_full_resolution(
            result.x_opt,
            self.model,
            self.data,
            names.PAYLOAD_BODY,
            cfg.num_joints,
            cfg.num_harmonics,
            cfg.base_freq,
            cfg.duration,
            cfg.fps,
            q0,
            with_ft_offset=cfg.with_ft_offset,
            column_scale=cfg.column_scale,
            site_name=names.FT_SITE,
        )

        _, full_constraints = self._build_cache_and_constraints()

        margins = _evaluate_margins(result.x_opt, full_constraints)

        return {
            "condition_number": cond,
            "all_constraints_satisfied": all(val >= 0 for val in margins.values()),
            "constraint_margins": list(margins.values()),
        }
