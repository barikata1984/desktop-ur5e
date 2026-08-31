from __future__ import annotations

import json
from types import SimpleNamespace

import numpy as np
import pytest

from ur5e_sim.identification.optimizer import OptimizerConfig, _execute_restart
from ur5e_sim.identification.persistence import (
    RestartCheckpoint,
    RestartStore,
    RunManifest,
    load_jsonl_recover_tail,
)


def _checkpoint(iteration: int = 1) -> RestartCheckpoint:
    return RestartCheckpoint(
        restart_index=0,
        cumulative_iteration=iteration,
        cumulative_function_evals=7,
        solver_candidate_x=[1.0, 2.0],
        solver_candidate_z=[0.1, 0.2],
        accepted_x=[0.5, 1.0],
        incumbent_x=[0.5, 1.0],
        incumbent_objective=-3.0,
        incumbent_condition_number=8.0,
        incumbent_named_margins={"joint_position": 0.1},
        incumbent_iteration=iteration,
        incumbent_updates=1,
        working_set={"workspace": [[1, 2, 3]], "collision": [[4, 5]], "ee_velocity": [6]},
        segments=[],
    )


def test_restart_store_recovers_checkpoint_and_ignores_incomplete_tail(tmp_path) -> None:
    store = RestartStore(tmp_path, 0)
    checkpoint = _checkpoint()
    store.append_iteration({"checkpoint": checkpoint.to_dict()})
    with open(store.journal_path, "ab") as stream:
        stream.write(b'{"broken":')

    records = load_jsonl_recover_tail(store.journal_path)
    assert len(records) == 1
    restored = store.load_checkpoint()
    assert restored is not None
    assert restored.accepted_x == [0.5, 1.0]
    assert restored.incumbent_x == [0.5, 1.0]


def test_restart_store_prefers_newer_durable_journal_over_atomic_snapshot(tmp_path) -> None:
    store = RestartStore(tmp_path, 0)
    store.write_checkpoint(_checkpoint(1))
    store.append_iteration({"checkpoint": _checkpoint(2).to_dict()})
    assert store.load_checkpoint().cumulative_iteration == 2


def test_atomic_checkpoint_keeps_previous_file_when_replace_fails(tmp_path, monkeypatch) -> None:
    store = RestartStore(tmp_path, 0)
    store.write_checkpoint(_checkpoint(1))
    monkeypatch.setattr(
        "ur5e_sim.identification.persistence.os.replace",
        lambda *_: (_ for _ in ()).throw(OSError("stop")),
    )
    with pytest.raises(OSError, match="stop"):
        store.write_checkpoint(_checkpoint(2))
    assert store.load_checkpoint().cumulative_iteration == 1


def test_jsonl_rejects_corruption_before_final_record(tmp_path) -> None:
    path = tmp_path / "journal.jsonl"
    path.write_text('{"ok": 1}\nnot-json\n{"ok": 2}\n')
    with pytest.raises(ValueError, match="record 2"):
        load_jsonl_recover_tail(path)


def _manifest(*, iterations: int = 2, workers: int = 1, objective: str = "raw") -> RunManifest:
    return RunManifest(
        resolved_config={"objective": objective},
        q0=[0.0] * 6,
        initial_points=[[0.0, 1.0]],
        seed=42,
        model_fingerprint="model",
        payload_sha256="payload",
        git_commit="commit",
        git_dirty=False,
        max_total_iterations=iterations,
        n_workers=workers,
    ).finalize()


def test_manifest_allows_only_iteration_increase_and_worker_change() -> None:
    saved = _manifest(iterations=2, workers=1)
    saved.assert_resume_compatible(_manifest(iterations=3, workers=4))
    with pytest.raises(ValueError, match="cannot be reduced"):
        saved.assert_resume_compatible(_manifest(iterations=1))
    with pytest.raises(ValueError, match="settings differ"):
        saved.assert_resume_compatible(_manifest(iterations=3, objective="condition"))


def test_restart_result_is_atomic_json(tmp_path) -> None:
    store = RestartStore(tmp_path, 0)
    store.write_result({"restart_index": 0, "objective": None})
    assert store.load_result() == {"restart_index": 0, "objective": None}
    assert json.loads(store.result_path.read_text())["schema_version"] == 1


def test_interrupted_restart_warm_resumes_from_accepted_point_and_then_skips(
    tmp_path, monkeypatch
) -> None:
    def fake_make_objective(*_args):
        latest_objective = [float("inf")]
        latest_condition = [float("inf")]

        def objective(x):
            value = float(np.sum(np.asarray(x) ** 2))
            latest_objective[0] = value
            latest_condition[0] = 2.0 + value
            return value

        return objective, latest_objective, latest_condition

    calls = []

    def interrupted_minimize(fun, x0, *, callback, **_kwargs):
        calls.append(np.asarray(x0).copy())
        candidate = np.array([0.5])
        fun(candidate)
        callback(candidate)
        raise RuntimeError("simulated stop")

    monkeypatch.setattr("ur5e_sim.identification.optimizer._make_objective", fake_make_objective)
    monkeypatch.setattr("ur5e_sim.identification.optimizer.minimize", interrupted_minimize)
    cfg = OptimizerConfig(
        max_iter_per_start=1,
        checkpoint_dir=tmp_path,
        use_best_feasible_incumbent=True,
    )
    constraint = {"type": "ineq", "name": "nonnegative", "fun": lambda x: x[0]}
    with pytest.raises(RuntimeError, match="simulated stop"):
        _execute_restart(np.array([1.0]), 0, cfg, object(), [constraint], None, None, None)

    checkpoint = RestartStore(tmp_path, 0).load_checkpoint()
    assert checkpoint is not None
    assert checkpoint.cumulative_iteration == 1
    assert checkpoint.accepted_x == [0.5]

    def resumed_minimize(fun, x0, *, callback, **_kwargs):
        calls.append(np.asarray(x0).copy())
        candidate = np.array([0.25])
        value = fun(candidate)
        callback(candidate)
        return SimpleNamespace(
            x=candidate,
            fun=value,
            nfev=1,
            success=True,
            status=0,
            message="resumed",
        )

    monkeypatch.setattr("ur5e_sim.identification.optimizer.minimize", resumed_minimize)
    monkeypatch.setattr(
        "ur5e_sim.identification.optimizer._final_condition_number",
        lambda x, *_args: 2.0 + float(np.sum(x**2)),
    )
    resumed_cfg = OptimizerConfig(
        max_iter_per_start=2,
        checkpoint_dir=tmp_path,
        resume=True,
        use_best_feasible_incumbent=True,
    )
    result = _execute_restart(
        np.array([9.0]), 0, resumed_cfg, object(), [constraint], None, None, None
    )
    np.testing.assert_allclose(calls[-1], [0.5])
    assert result.n_iters == 2
    assert len(result.segments) == 2
    assert result.segments[1]["reason"] == "resume"
    journal = load_jsonl_recover_tail(RestartStore(tmp_path, 0).journal_path)
    assert len(journal) == 2
    assert {
        "solver_candidate_x",
        "solver_candidate_z",
        "accepted_x",
        "incumbent_x",
        "constraint_margins",
        "raw_condition_number",
        "working_set",
    } <= journal[-1].keys()

    monkeypatch.setattr(
        "ur5e_sim.identification.optimizer.minimize",
        lambda *_args, **_kwargs: (_ for _ in ()).throw(AssertionError("must skip")),
    )
    skipped = _execute_restart(
        np.array([9.0]), 0, resumed_cfg, object(), [constraint], None, None, None
    )
    np.testing.assert_allclose(skipped.x, result.x)
