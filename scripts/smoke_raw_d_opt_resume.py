"""Run a two-restart, one-iteration interruption/resume smoke campaign."""

from __future__ import annotations

import argparse
import time
from dataclasses import replace
from pathlib import Path

import numpy as np

from ur5e_sim.core.layout import DofLayout
from ur5e_sim.core.model_builder import build_ur5e_model
from ur5e_sim.identification.campaign import (
    RawDOptCampaignConfig,
    _initial_points,
    build_raw_d_opt_optimizer_config,
)
from ur5e_sim.identification.io import save_optimization_result
from ur5e_sim.identification.optimizer import (
    ExcitationOptimizer,
    _execute_restart,
    _restart_result_from_payload,
    _restart_result_to_payload,
)
from ur5e_sim.identification.persistence import (
    RestartStore,
    atomic_write_json,
    load_jsonl_recover_tail,
)
from ur5e_sim.identification.validation import (
    evaluate_campaign_candidate,
    replay_campaign_candidate,
)


class _PlannedInterruption(RuntimeError):
    pass


def run_smoke(output_dir: Path) -> dict:
    campaign = RawDOptCampaignConfig(
        output_dir=output_dir,
        max_iterations=1,
        n_workers=1,
        allow_dirty=True,
    )
    model, data = build_ur5e_model(payload_xml=campaign.payload_xml)
    q0 = DofLayout.from_model(model).arm(data.qpos).copy()
    run_dir = output_dir / "ee_0p25" / "seed_42"
    config = build_raw_d_opt_optimizer_config(
        campaign,
        seed=42,
        ee_max_velocity=0.25,
        run_dir=run_dir,
        model=model,
        data=data,
        q0=q0,
        resume=False,
    )
    config = replace(config, n_monte_carlo=2)
    optimizer = ExcitationOptimizer(config, model, data)
    initial_points = _initial_points(optimizer)
    cache, constraints = optimizer._build_cache_and_constraints()
    bounds = optimizer._compute_fourier_bounds()

    started = time.perf_counter()
    completed = _execute_restart(
        initial_points[0], 0, config, cache, constraints, bounds, model, data
    )

    def interrupt_after_persisted_iteration(_entry: dict) -> None:
        raise _PlannedInterruption("planned after durable iteration")

    interrupted = False
    try:
        _execute_restart(
            initial_points[1],
            1,
            config,
            cache,
            constraints,
            bounds,
            model,
            data,
            iter_callback=interrupt_after_persisted_iteration,
        )
    except _PlannedInterruption:
        interrupted = True

    interrupted_store = RestartStore(config.checkpoint_dir, 1)
    interrupted_checkpoint = interrupted_store.load_checkpoint()
    if interrupted_checkpoint is None:
        raise RuntimeError("planned interruption occurred before a checkpoint was durable")

    resumed_config = replace(config, max_iter_per_start=2, resume=True)
    skipped = _execute_restart(
        initial_points[0], 0, resumed_config, cache, constraints, bounds, model, data
    )
    resumed = _execute_restart(
        initial_points[1], 1, resumed_config, cache, constraints, bounds, model, data
    )
    elapsed = time.perf_counter() - started
    records = load_jsonl_recover_tail(interrupted_store.journal_path)
    total_iterations = completed.n_iters + resumed.n_iters
    report = {
        "interrupted": interrupted,
        "completed_restart_skipped": np.array_equal(skipped.x, completed.x),
        "accepted_point_restored": np.allclose(
            resumed.segments[-1]["start_x"], interrupted_checkpoint.accepted_x
        ),
        "restart_0_iterations": completed.n_iters,
        "restart_1_iterations": resumed.n_iters,
        "restart_1_segments": resumed.segments,
        "restart_1_journal_records": len(records),
        "wall_time_seconds": elapsed,
        "seconds_per_persisted_iteration": elapsed / max(total_iterations, 1),
        "restart_0_raw_condition_number": completed.condition_number,
        "restart_1_raw_condition_number": resumed.condition_number,
        "warm_restart": True,
        "exact_solver_state_restored": False,
    }
    atomic_write_json(output_dir / "smoke_report.json", report)
    finalize_smoke(output_dir)
    return report


def finalize_smoke(output_dir: Path) -> dict:
    """Build, gate, and replay the best result from an existing smoke run."""
    campaign = RawDOptCampaignConfig(
        output_dir=output_dir,
        max_iterations=2,
        n_workers=1,
        allow_dirty=True,
    )
    model, data = build_ur5e_model(payload_xml=campaign.payload_xml)
    q0 = DofLayout.from_model(model).arm(data.qpos).copy()
    run_dir = output_dir / "ee_0p25" / "seed_42"
    config = build_raw_d_opt_optimizer_config(
        campaign,
        seed=42,
        ee_max_velocity=0.25,
        run_dir=run_dir,
        model=model,
        data=data,
        q0=q0,
        resume=True,
    )
    config = replace(config, n_monte_carlo=2)
    optimizer = ExcitationOptimizer(config, model, data)
    cache, constraints = optimizer._build_cache_and_constraints()
    restart_results = []
    for restart_index in range(2):
        payload = RestartStore(config.checkpoint_dir, restart_index).load_result()
        if payload is None:
            raise FileNotFoundError(f"restart {restart_index} is not complete")
        restart_results.append(_restart_result_from_payload(payload))
    feasible = [result for result in restart_results if result.feasible]
    candidates = feasible or restart_results
    selected = min(candidates, key=lambda result: result.fun)
    result = optimizer._build_final_result(
        best_x=selected.x,
        best_cond=selected.condition_number,
        best_objective=selected.fun,
        best_idx=selected.restart_index,
        total_evals=sum(item.n_func_evals for item in restart_results),
        actual_restarts=len(restart_results),
        wall_time=sum(item.wall_time for item in restart_results),
        cache=cache,
        constraints=constraints,
    )
    result.restart_history = [_restart_result_to_payload(item) for item in restart_results]
    result_path = output_dir / "smoke_result.json"
    save_optimization_result(result, result_path)
    gate = evaluate_campaign_candidate(result_path, candidate_id="smoke_best")
    replay = replay_campaign_candidate(result_path)
    validation = {"gate": gate, "replay": replay}
    atomic_write_json(output_dir / "smoke_validation.json", validation)
    return validation


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output-dir", type=Path, required=True)
    parser.add_argument("--finalize-existing", action="store_true")
    args = parser.parse_args()
    report = (
        finalize_smoke(args.output_dir) if args.finalize_existing else run_smoke(args.output_dir)
    )
    for key, value in report.items():
        print(f"{key}: {value}")


if __name__ == "__main__":
    main()
