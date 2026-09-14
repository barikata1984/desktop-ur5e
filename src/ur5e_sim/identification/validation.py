from __future__ import annotations

import json
import warnings
from dataclasses import replace
from pathlib import Path
from typing import Any

import mujoco
import numpy as np

from ur5e_sim.core import names
from ur5e_sim.core.layout import DofLayout
from ur5e_sim.core.model_builder import build_ur5e_model
from ur5e_sim.identification.collision import CollisionChecker
from ur5e_sim.identification.constraints import _TrajectoryCache, build_trajectory_from_params
from ur5e_sim.identification.execution import PlaybackConfig, TrajectoryPlayback
from ur5e_sim.identification.io import load_optimization_result
from ur5e_sim.identification.objective import raw_d_optimal_with_cond
from ur5e_sim.identification.optimizer import ExcitationOptimizer, _evaluate_margins
from ur5e_sim.identification.persistence import atomic_write_json
from ur5e_sim.identification.workspace import (
    EeVelocityConfig,
    evaluate_ee_velocity_margins,
    evaluate_payload_workspace_margins,
)

SERVO_COMMAND_PERIOD_S = 0.002
SERVO_PHYSICS_TIMESTEP_S = 0.0002


def _interval_acceleration(velocity: np.ndarray, timestamp: np.ndarray) -> np.ndarray:
    """Return the realized average acceleration over each recorded interval."""
    velocity = np.asarray(velocity, dtype=np.float64)
    timestamp = np.asarray(timestamp, dtype=np.float64)
    if velocity.ndim != 2 or timestamp.shape != (velocity.shape[0],):
        raise ValueError("velocity and timestamp shapes are inconsistent")
    dt = np.diff(timestamp)
    if velocity.shape[0] < 2 or np.any(dt <= 0.0):
        raise ValueError("at least two strictly increasing timestamps are required")
    return np.diff(velocity, axis=0) / dt[:, None]


def _warning_counts(data: mujoco.MjData) -> dict[str, int]:
    counts: dict[str, int] = {}
    for index in range(int(mujoco.mjtWarning.mjNWARNING)):
        warning_type = mujoco.mjtWarning(index)
        count = int(data.warning[index].number)
        if count:
            counts[warning_type.name] = count
    return counts


def _payload_workspace_report(
    constraint_residual_m: float,
    required_safety_margin_m: float,
) -> dict[str, float]:
    """Separate physical clearance from the safety-margin constraint residual."""
    return {
        "geometric_clearance_m": constraint_residual_m + required_safety_margin_m,
        "required_safety_margin_m": required_safety_margin_m,
        "constraint_residual_m": constraint_residual_m,
    }


def evaluate_campaign_candidate(
    result_path: str | Path,
    *,
    x_override: list[float] | np.ndarray | None = None,
    candidate_id: str | None = None,
) -> dict[str, Any]:
    """Apply the independent 100 Hz raw condition and 500 Hz nominal gates."""
    result_path = Path(result_path)
    result = load_optimization_result(result_path)
    cfg = result.config
    candidate_x = (
        np.asarray(x_override, dtype=np.float64) if x_override is not None else result.x_opt
    )
    model, data = build_ur5e_model(payload_xml=cfg.payload_xml)

    raw_cache = _TrajectoryCache(
        cfg.num_joints,
        cfg.num_harmonics,
        cfg.base_freq,
        cfg.duration,
        100.0,
        result.q0,
    )
    raw_objective, raw_condition = raw_d_optimal_with_cond(
        candidate_x,
        raw_cache,
        model,
        data,
        names.PAYLOAD_BODY,
        1,
        site_name=names.FT_SITE,
    )

    nominal_cfg = replace(
        cfg,
        fps=500.0,
        joint_limit_scale=1.0,
        checkpoint_dir=None,
        resume=False,
        n_workers=1,
    )
    nominal_optimizer = ExcitationOptimizer(nominal_cfg, model, data)
    dense_cache, constraints = nominal_optimizer._build_cache_and_constraints()
    named_margins = _evaluate_margins(candidate_x, constraints)
    workspace_config = cfg.payload_workspace_config
    assert workspace_config is not None
    workspace_report = _payload_workspace_report(
        named_margins["payload_workspace"], workspace_config.safety_margin
    )
    sample = dense_cache.get(candidate_x)
    ee_probe = EeVelocityConfig(max_linear_velocity=0.0, site_name=names.EE_SITE)
    ee_margins = evaluate_ee_velocity_margins(
        model, data, sample.position, sample.velocity, ee_probe
    )
    ee_max_speed = float(-np.min(ee_margins))
    endpoint_ok = bool(
        np.allclose(sample.position[[0, -1]], np.stack([result.q0, result.q0]), atol=1e-10)
        and np.allclose(sample.velocity[[0, -1]], 0.0, atol=1e-10)
        and np.allclose(sample.acceleration[[0, -1]], 0.0, atol=1e-10)
    )
    finite = bool(
        np.all(np.isfinite(sample.position))
        and np.all(np.isfinite(sample.velocity))
        and np.all(np.isfinite(sample.acceleration))
        and np.isfinite(raw_objective)
        and np.isfinite(raw_condition)
    )
    feasible = finite and endpoint_ok and all(margin >= 0.0 for margin in named_margins.values())
    return {
        "result_path": str(result_path),
        "candidate_id": candidate_id or "best",
        "candidate_x": candidate_x.tolist(),
        "raw_objective_100hz": raw_objective,
        "raw_condition_number_100hz": raw_condition,
        "raw_condition_gate": raw_condition < 10.0,
        "nominal_constraint_residuals_500hz": named_margins,
        "nominal_payload_workspace_500hz": workspace_report,
        "nominal_constraints_feasible": feasible,
        "endpoint_ok": endpoint_ok,
        "finite": finite,
        "ee_max_linear_velocity_500hz": ee_max_speed,
        "ee_velocity_limit": (
            cfg.ee_velocity_config.max_linear_velocity
            if cfg.ee_velocity_config is not None
            else None
        ),
        "q_abs_max": float(np.max(np.abs(sample.position))),
        "dq_abs_max": float(np.max(np.abs(sample.velocity))),
        "ddq_abs_max": float(np.max(np.abs(sample.acceleration))),
        "gate_passed": bool(raw_condition < 10.0 and feasible),
    }


def rank_campaign_candidates(reports: list[dict[str, Any]]) -> dict[str, Any] | None:
    passed = [report for report in reports if report["gate_passed"]]
    return min(passed, key=lambda report: report["raw_objective_100hz"]) if passed else None


def _load_candidate_histories(result_path: Path) -> list[dict[str, Any]]:
    """Load the latest per-restart candidates, with legacy result fallback."""
    restart_histories = []
    restart_paths = (result_path.parent / "restarts").glob("restart_*/restart_result.json")
    for restart_path in sorted(restart_paths):
        payload = json.loads(restart_path.read_text())
        if payload.get("x") is None:
            continue
        restart_histories.append(
            {
                "restart_index": int(payload["restart_index"]),
                "x": payload["x"],
            }
        )
    if restart_histories:
        return sorted(restart_histories, key=lambda item: item["restart_index"])

    payload = json.loads(result_path.read_text())
    histories = payload.get("restart_history") or []
    if histories:
        return histories
    return [{"restart_index": payload.get("best_start_index", 0), "x": None}]


def _replay_mode(
    result_path: Path,
    *,
    servo: bool,
    x_override: list[float] | np.ndarray | None = None,
) -> dict[str, Any]:
    result = load_optimization_result(result_path)
    cfg = result.config
    candidate_x = (
        np.asarray(x_override, dtype=np.float64) if x_override is not None else result.x_opt
    )
    trajectory = build_trajectory_from_params(
        candidate_x,
        cfg.num_joints,
        cfg.num_harmonics,
        cfg.base_freq,
        cfg.duration,
        500.0,
        result.q0,
    )
    model, data = build_ur5e_model(payload_xml=cfg.payload_xml)
    if servo:
        model.opt.timestep = SERVO_PHYSICS_TIMESTEP_S
    playback = TrajectoryPlayback(
        model,
        data,
        PlaybackConfig(
            dt=SERVO_COMMAND_PERIOD_S,
            use_pd_control=servo,
            settle_time=1.0 if servo else 0.0,
            wrench_source="analytic",
        ),
    )
    with warnings.catch_warnings(record=True) as captured:
        warnings.simplefilter("always")
        buffer = playback.execute(trajectory)
    arrays = buffer.to_arrays()
    layout = DofLayout.from_model(model)
    q = arrays["q"][:, layout.arm_qpos]
    dq = arrays["dq"][:, layout.arm_dof]
    instantaneous_ddq = arrays["ddq"][:, layout.arm_dof]
    ddq = (
        _interval_acceleration(dq, arrays["timestamp"])
        if servo
        else instantaneous_ddq
    )
    q_error = np.abs(trajectory.position - q)
    dq_error = np.abs(trajectory.velocity - dq)
    tracking = {
        "max_position_error": float(np.max(q_error)),
        "max_velocity_error": float(np.max(dq_error)),
        "rms_position_error": float(np.sqrt(np.mean(q_error**2))),
        "rms_velocity_error": float(np.sqrt(np.mean(dq_error**2))),
    }

    nominal = cfg.joint_limits
    assert nominal is not None
    joint_margins = {
        "joint_position": float(min(np.min(q - nominal.q_min), np.min(nominal.q_max - q))),
        "joint_velocity": float(np.min(nominal.dq_max - np.abs(dq))),
        "joint_acceleration": float(np.min(nominal.ddq_max - np.abs(ddq))),
    }
    workspace_config = cfg.payload_workspace_config
    assert workspace_config is not None
    workspace_margins = evaluate_payload_workspace_margins(
        model,
        data,
        q,
        workspace_config,
        names.PAYLOAD_BODY,
    )
    collision_checker = CollisionChecker(model, data, cfg.collision_config)
    collision_margin = collision_checker.compute_min_clearance(q)
    ee_probe = EeVelocityConfig(max_linear_velocity=0.0, site_name=names.EE_SITE)
    ee_max_speed = float(-np.min(evaluate_ee_velocity_margins(model, data, q, dq, ee_probe)))
    ee_limit = (
        cfg.ee_velocity_config.max_linear_velocity if cfg.ee_velocity_config is not None else None
    )
    constraint_residuals = {
        **joint_margins,
        "payload_workspace": float(np.min(workspace_margins)),
        "collision": float(collision_margin),
    }
    if ee_limit is not None:
        constraint_residuals["ee_velocity"] = ee_limit - ee_max_speed
    workspace_report = _payload_workspace_report(
        constraint_residuals["payload_workspace"], workspace_config.safety_margin
    )
    finite = all(np.all(np.isfinite(value)) for value in arrays.values()) and np.all(
        np.isfinite(ddq)
    )
    physics_timestep = float(model.opt.timestep)
    return {
        "mode": "servo" if servo else "state_specified",
        "validation_scope": "simulation_diagnostic" if servo else "nominal_trajectory",
        "hardware_gate": False,
        "finite": bool(finite),
        "q_abs_max": float(np.max(np.abs(q))),
        "dq_abs_max": float(np.max(np.abs(dq))),
        "ddq_abs_max": float(np.max(np.abs(ddq))),
        "acceleration_source": "velocity_interval" if servo else "trajectory",
        "instantaneous_ddq_abs_max": float(np.max(np.abs(instantaneous_ddq))),
        "command_period_s": SERVO_COMMAND_PERIOD_S,
        "physics_timestep_s": physics_timestep,
        "physics_substeps_per_command": round(SERVO_COMMAND_PERIOD_S / physics_timestep),
        "constraint_residuals": constraint_residuals,
        "payload_workspace": workspace_report,
        "ee_max_linear_velocity": ee_max_speed,
        "ee_velocity_limit": ee_limit,
        "tracking_error": tracking,
        "python_warnings": [str(item.message) for item in captured],
        "mujoco_warnings": _warning_counts(data),
        "passed": bool(
            finite and all(residual >= 0.0 for residual in constraint_residuals.values())
        ),
    }


def replay_campaign_candidate(
    result_path: str | Path,
    *,
    x_override: list[float] | np.ndarray | None = None,
) -> dict[str, Any]:
    result_path = Path(result_path)
    return {
        "result_path": str(result_path),
        "state_specified": _replay_mode(result_path, servo=False, x_override=x_override),
        "servo": _replay_mode(result_path, servo=True, x_override=x_override),
    }


def validate_campaign(campaign_dir: str | Path, *, publish: bool = False) -> dict[str, Any]:
    campaign_dir = Path(campaign_dir)
    campaign = json.loads((campaign_dir / "campaign_manifest.json").read_text())
    grouped: dict[str, list[dict[str, Any]]] = {run["condition"]: [] for run in campaign["runs"]}
    for run in campaign["runs"]:
        result_path = Path(run["run_dir"]) / "result.json"
        if result_path.exists():
            for history in _load_candidate_histories(result_path):
                grouped[run["condition"]].append(
                    evaluate_campaign_candidate(
                        result_path,
                        x_override=history.get("x"),
                        candidate_id=f"seed_{run['seed']}_restart_{history['restart_index']}",
                    )
                )

    conditions: dict[str, Any] = {}
    for condition, reports in grouped.items():
        selected = rank_campaign_candidates(reports)
        conditions[condition] = {
            "candidate_count": len(reports),
            "gate_pass_count": sum(report["gate_passed"] for report in reports),
            "selected": selected,
            "replay": (
                replay_campaign_candidate(
                    selected["result_path"], x_override=selected["candidate_x"]
                )
                if selected is not None
                else None
            ),
        }
    summary = {"conditions": conditions, "automatic_relaxation": False}
    summary_path = campaign_dir / "campaign_summary.json"
    atomic_write_json(summary_path, summary)
    if publish:
        atomic_write_json(campaign_dir / "latest_candidates.json", summary)
    return summary
