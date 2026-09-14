from __future__ import annotations

import json
import threading
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from ur5e_sim.identification.campaign import (
    RawDOptCampaignConfig,
    _CampaignRunContext,
    _collect_campaign_restart_results,
    prepare_campaign,
)
from ur5e_sim.identification.optimizer import (
    OptimizerConfig,
    _restart_result_to_payload,
    _RestartResult,
)
from ur5e_sim.identification.persistence import RestartCheckpoint, RestartStore
from ur5e_sim.identification.validation import (
    _load_candidate_histories,
    rank_campaign_candidates,
)


def _restart_result(restart_index: int) -> _RestartResult:
    return _RestartResult(
        restart_index=restart_index,
        x=np.array([float(restart_index)]),
        fun=-float(restart_index),
        condition_number=10.0 + restart_index,
        n_func_evals=restart_index + 1,
        n_iters=1,
        wall_time=0.01,
        named_margins={"test": 0.1},
        iter_logs=[],
    )


def _process_smoke_restart_worker(
    config: OptimizerConfig, x0: np.ndarray, restart_index: int
) -> _RestartResult:
    result = _restart_result(restart_index)
    result.x = np.asarray(x0, dtype=np.float64)
    return result


def _process_persisting_smoke_restart_worker(
    config: OptimizerConfig, x0: np.ndarray, restart_index: int
) -> _RestartResult:
    result = _process_smoke_restart_worker(config, x0, restart_index)
    assert config.checkpoint_dir is not None
    RestartStore(config.checkpoint_dir, restart_index).write_result(
        _restart_result_to_payload(result)
    )
    return result


def _context(
    root: Path,
    run_index: int,
    *,
    restart_count: int = 6,
    resume: bool = False,
) -> _CampaignRunContext:
    run_dir = root / f"run_{run_index}"
    config = OptimizerConfig(
        n_monte_carlo=restart_count,
        checkpoint_dir=run_dir / "restarts",
        resume=resume,
    )
    return _CampaignRunContext(
        run_dir=run_dir,
        optimizer_config=config,
        initial_points=[np.array([float(index)]) for index in range(restart_count)],
        run_entry={"run_index": run_index},
    )


def test_campaign_dry_run_materializes_48_deterministic_solves(tmp_path) -> None:
    runs = prepare_campaign(
        RawDOptCampaignConfig(output_dir=tmp_path, max_iterations=3, allow_dirty=True),
        dry_run=True,
    )
    assert len(runs) == 8
    assert sum(run["restart_count"] for run in runs) == 48
    assert {run["seed"] for run in runs} == {42, 43, 44, 45}
    assert {run["ee_max_linear_velocity"] for run in runs} == {0.25, None}

    constrained = next(run for run in runs if run["condition"] == "ee_0p25" and run["seed"] == 42)
    unlimited = next(
        run for run in runs if run["condition"] == "ee_unlimited" and run["seed"] == 42
    )
    np.testing.assert_allclose(constrained["initial_points"], unlimited["initial_points"])
    assert len(constrained["initial_points"]) == 6
    assert all(len(point) == 60 for point in constrained["initial_points"])

    campaign = json.loads((tmp_path / "campaign_manifest.json").read_text())
    assert campaign["total_solves"] == 48
    assert campaign["warm_restart"]
    assert not campaign["exact_solver_state_restored"]
    assert campaign["worker_scope"] == "campaign"
    assert campaign["worker_thread_limit"] == 1
    assert campaign["execution_status"] == "prepared"

    manifests = [
        json.loads((tmp_path / name / "seed_42" / "run_manifest.json").read_text())
        for name in ("ee_0p25", "ee_unlimited")
    ]
    configs = [manifest["resolved_config"] for manifest in manifests]
    ee_values = [config.pop("ee_velocity") for config in configs]
    assert configs[0] == configs[1]
    assert ee_values[0]["max_linear_velocity"] == 0.25
    assert ee_values[1] is None
    exclusions = {tuple(pair) for pair in configs[0]["collision"]["excluded_body_name_pairs"]}
    assert ("shoulder_link", "env_table") in exclusions
    assert ("ft300s_mount", "gripper_base") in exclusions
    assert configs[0]["solver"]["worker_thread_limit"] == 1


def test_campaign_rejects_invalid_worker_thread_limit(tmp_path) -> None:
    with pytest.raises(ValueError, match="worker_thread_limit"):
        RawDOptCampaignConfig(
            output_dir=tmp_path,
            max_iterations=1,
            worker_thread_limit=0,
        )


def test_campaign_accepts_a_single_custom_ee_condition(tmp_path) -> None:
    runs = prepare_campaign(
        RawDOptCampaignConfig(
            output_dir=tmp_path,
            max_iterations=3,
            ee_conditions=(("ee_0p5", 0.5),),
            allow_dirty=True,
        ),
        dry_run=True,
    )

    assert len(runs) == 4
    assert sum(run["restart_count"] for run in runs) == 24
    assert {run["condition"] for run in runs} == {"ee_0p5"}
    assert {run["ee_max_linear_velocity"] for run in runs} == {0.5}


def test_campaign_applies_custom_joint_limits(tmp_path) -> None:
    prepare_campaign(
        RawDOptCampaignConfig(
            output_dir=tmp_path,
            max_iterations=3,
            ee_conditions=(("ee_1p0", 1.0),),
            q_max=np.pi,
            dq_max=np.pi,
            ddq_max=2.0 * np.pi,
            allow_dirty=True,
        ),
        dry_run=True,
    )

    manifest = json.loads((tmp_path / "ee_1p0" / "seed_42" / "run_manifest.json").read_text())
    limits = manifest["resolved_config"]["joint_limits"]
    np.testing.assert_allclose(limits["q_min"], -np.pi)
    np.testing.assert_allclose(limits["q_max"], np.pi)
    np.testing.assert_allclose(limits["dq_max"], np.pi)
    np.testing.assert_allclose(limits["ddq_max"], 2.0 * np.pi)


def test_campaign_applies_custom_payload_workspace_safety_margin(tmp_path) -> None:
    prepare_campaign(
        RawDOptCampaignConfig(
            output_dir=tmp_path,
            max_iterations=3,
            ee_conditions=(("ee_1p0", 1.0),),
            payload_workspace_safety_margin=0.015,
            allow_dirty=True,
        ),
        dry_run=True,
    )

    manifest = json.loads((tmp_path / "ee_1p0" / "seed_42" / "run_manifest.json").read_text())
    assert manifest["resolved_config"]["payload_workspace"]["safety_margin"] == 0.015


def test_campaign_applies_custom_trajectory_duration_and_base_frequency(tmp_path) -> None:
    prepare_campaign(
        RawDOptCampaignConfig(
            output_dir=tmp_path,
            max_iterations=3,
            ee_conditions=(("ee_1p0", 1.0),),
            duration=10.0,
            base_freq=0.1,
            allow_dirty=True,
        ),
        dry_run=True,
    )

    manifest = json.loads((tmp_path / "ee_1p0" / "seed_42" / "run_manifest.json").read_text())
    trajectory = manifest["resolved_config"]["trajectory"]
    assert trajectory["duration"] == 10.0
    assert trajectory["base_freq"] == 0.1


@pytest.mark.parametrize("field", ["q_max", "dq_max", "ddq_max"])
def test_campaign_rejects_invalid_joint_limits(tmp_path, field) -> None:
    with pytest.raises(ValueError, match=field):
        RawDOptCampaignConfig(
            output_dir=tmp_path,
            max_iterations=1,
            **{field: 0.0},
        )


@pytest.mark.parametrize("margin", [-0.001, np.inf, np.nan])
def test_campaign_rejects_invalid_payload_workspace_safety_margin(tmp_path, margin) -> None:
    with pytest.raises(ValueError, match="payload_workspace_safety_margin"):
        RawDOptCampaignConfig(
            output_dir=tmp_path,
            max_iterations=1,
            payload_workspace_safety_margin=margin,
        )


def test_campaign_rejects_duplicate_ee_condition_names(tmp_path) -> None:
    with pytest.raises(ValueError, match="unique"):
        RawDOptCampaignConfig(
            output_dir=tmp_path,
            max_iterations=1,
            ee_conditions=(("same", 0.25), ("same", 0.5)),
        )


def test_campaign_resume_rejects_worker_thread_limit_change(tmp_path) -> None:
    prepare_campaign(
        RawDOptCampaignConfig(
            output_dir=tmp_path,
            max_iterations=1,
            worker_thread_limit=1,
            allow_dirty=True,
        ),
        dry_run=True,
    )
    with pytest.raises(ValueError, match="resume settings differ"):
        prepare_campaign(
            RawDOptCampaignConfig(
                output_dir=tmp_path,
                max_iterations=1,
                worker_thread_limit=2,
                allow_dirty=True,
            ),
            dry_run=True,
        )


def test_full_campaign_rejects_dirty_worktree(tmp_path, monkeypatch) -> None:
    monkeypatch.setattr(
        "ur5e_sim.identification.campaign._git_state", lambda _root: ("commit", True)
    )
    with pytest.raises(RuntimeError, match="clean Git"):
        prepare_campaign(
            RawDOptCampaignConfig(output_dir=tmp_path, max_iterations=1), dry_run=False
        )


def test_campaign_writes_all_manifests_before_starting_workers(tmp_path, monkeypatch) -> None:
    observed = []

    def fake_execute(contexts, *, n_workers):
        campaign = json.loads((tmp_path / "campaign_manifest.json").read_text())
        observed.append((len(contexts), n_workers, campaign["execution_status"]))
        assert all((context.run_dir / "run_manifest.json").exists() for context in contexts)

    monkeypatch.setattr("ur5e_sim.identification.campaign._execute_campaign", fake_execute)
    prepare_campaign(
        RawDOptCampaignConfig(
            output_dir=tmp_path,
            max_iterations=1,
            n_workers=16,
            allow_dirty=True,
        ),
        dry_run=False,
    )

    assert observed == [(8, 16, "running")]
    campaign = json.loads((tmp_path / "campaign_manifest.json").read_text())
    assert campaign["execution_status"] == "complete"
    assert len(campaign["execution_history"]) == 1


def test_campaign_resume_preserves_execution_history(tmp_path, monkeypatch) -> None:
    monkeypatch.setattr(
        "ur5e_sim.identification.campaign._execute_campaign", lambda *_args, **_kwargs: None
    )
    config = RawDOptCampaignConfig(
        output_dir=tmp_path,
        max_iterations=1,
        n_workers=2,
        allow_dirty=True,
    )
    prepare_campaign(config, dry_run=False)
    prepare_campaign(config, dry_run=False)

    campaign = json.loads((tmp_path / "campaign_manifest.json").read_text())
    assert campaign["execution_status"] == "complete"
    assert len(campaign["execution_history"]) == 2
    assert campaign["cumulative_execution_wall_time_seconds"] == pytest.approx(
        sum(attempt["wall_time_seconds"] for attempt in campaign["execution_history"])
    )


def test_campaign_uses_one_global_16_worker_pool_for_all_48_restarts(
    tmp_path, monkeypatch
) -> None:
    contexts = [_context(tmp_path, run_index) for run_index in range(8)]
    executors = []
    active = 0
    peak_active = 0
    lock = threading.Lock()
    barrier = threading.Barrier(16)

    def executor_factory(*, max_workers):
        executors.append(max_workers)
        return ThreadPoolExecutor(max_workers=max_workers)

    def fake_restart(config, x0, restart_index):
        nonlocal active, peak_active
        with lock:
            active += 1
            peak_active = max(peak_active, active)
        barrier.wait(timeout=5.0)
        with lock:
            active -= 1
        return _restart_result(restart_index)

    monkeypatch.setattr(
        "ur5e_sim.identification.campaign.ProcessPoolExecutor", executor_factory
    )
    grouped = _collect_campaign_restart_results(
        contexts, n_workers=16, restart_runner=fake_restart
    )

    assert executors == [16]
    assert peak_active == 16
    assert [[result.restart_index for result in run] for run in grouped] == [
        list(range(6)) for _ in range(8)
    ]


def test_campaign_resume_loads_completed_results_and_submits_only_pending(
    tmp_path, monkeypatch
) -> None:
    contexts = [
        _context(tmp_path, 0, restart_count=3, resume=True),
        _context(tmp_path, 1, restart_count=3, resume=True),
    ]
    for run_index, restart_index in ((0, 0), (1, 2)):
        config = contexts[run_index].optimizer_config
        RestartStore(config.checkpoint_dir, restart_index).write_result(
            _restart_result_to_payload(_restart_result(restart_index))
        )

    interrupted = RestartCheckpoint(
        restart_index=1,
        cumulative_iteration=1,
        cumulative_function_evals=4,
        solver_candidate_x=[1.0],
        solver_candidate_z=[1.0],
        accepted_x=[0.5],
        incumbent_x=[0.5],
        incumbent_objective=-1.0,
        incumbent_condition_number=12.0,
        incumbent_named_margins={"test": 0.1},
    )
    RestartStore(contexts[0].optimizer_config.checkpoint_dir, 1).write_checkpoint(interrupted)

    submitted = []
    executors = []

    def executor_factory(*, max_workers):
        executors.append(max_workers)
        return ThreadPoolExecutor(max_workers=max_workers)

    def fake_restart(config, x0, restart_index):
        run_name = Path(config.checkpoint_dir).parent.name
        checkpoint = RestartStore(config.checkpoint_dir, restart_index).load_checkpoint()
        submitted.append((run_name, restart_index, checkpoint is not None))
        return _restart_result(restart_index)

    monkeypatch.setattr(
        "ur5e_sim.identification.campaign.ProcessPoolExecutor", executor_factory
    )
    grouped = _collect_campaign_restart_results(
        contexts, n_workers=16, restart_runner=fake_restart
    )

    assert executors == [4]
    assert sorted(submitted) == [
        ("run_0", 1, True),
        ("run_0", 2, False),
        ("run_1", 0, False),
        ("run_1", 1, False),
    ]
    assert [[result.restart_index for result in run] for run in grouped] == [
        [0, 1, 2],
        [0, 1, 2],
    ]


def test_campaign_process_pool_resume_smoke(tmp_path) -> None:
    contexts = [
        _context(tmp_path, 0, restart_count=2, resume=True),
        _context(tmp_path, 1, restart_count=2, resume=True),
    ]
    completed_store = RestartStore(contexts[0].optimizer_config.checkpoint_dir, 0)
    completed_store.write_result(_restart_result_to_payload(_restart_result(0)))

    grouped = _collect_campaign_restart_results(
        contexts,
        n_workers=2,
        restart_runner=_process_smoke_restart_worker,
    )

    assert [[result.restart_index for result in run] for run in grouped] == [
        [0, 1],
        [0, 1],
    ]
    assert grouped[0][0].x.tolist() == [0.0]
    assert grouped[1][1].x.tolist() == [1.0]


def test_campaign_worker_limits_and_persists_native_threadpools(tmp_path) -> None:
    context = _context(tmp_path, 0, restart_count=1)
    context.optimizer_config = replace(
        context.optimizer_config,
        worker_thread_limit=1,
    )

    grouped = _collect_campaign_restart_results(
        [context],
        n_workers=1,
        restart_runner=_process_persisting_smoke_restart_worker,
    )

    result = grouped[0][0]
    assert result.worker_thread_limit == 1
    observed_counts = [
        backend["num_threads"]
        for backend in result.threadpool_info
        if backend["num_threads"] is not None
    ]
    assert observed_counts
    assert set(observed_counts) == {1}

    persisted = RestartStore(context.optimizer_config.checkpoint_dir, 0).load_result()
    assert persisted is not None
    assert persisted["worker_thread_limit"] == 1
    assert persisted["threadpool_info"] == result.threadpool_info


def test_candidate_ranking_does_not_relax_gate() -> None:
    reports = [
        {"gate_passed": False, "raw_objective_100hz": -20.0},
        {"gate_passed": True, "raw_objective_100hz": -10.0},
        {"gate_passed": True, "raw_objective_100hz": -12.0},
    ]
    assert rank_campaign_candidates(reports) is reports[2]
    assert rank_campaign_candidates(reports[:1]) is None


def test_validation_prefers_latest_restart_results_over_aggregate_history(tmp_path) -> None:
    result_path = tmp_path / "result.json"
    result_path.write_text(
        json.dumps(
            {
                "best_start_index": 0,
                "restart_history": [{"restart_index": 0, "x": [1.0]}],
            }
        )
    )
    restart_dir = tmp_path / "restarts" / "restart_00"
    restart_dir.mkdir(parents=True)
    (restart_dir / "restart_result.json").write_text(
        json.dumps({"restart_index": 0, "x": [2.0]})
    )

    assert _load_candidate_histories(result_path) == [{"restart_index": 0, "x": [2.0]}]
