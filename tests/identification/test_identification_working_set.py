from types import SimpleNamespace

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from ur5e_sim.core.env import get_workspace_bounds  # noqa: E402
from ur5e_sim.core.layout import DofLayout  # noqa: E402
from ur5e_sim.core.model_builder import build_ur5e_model  # noqa: E402
from ur5e_sim.identification.collision import CollisionChecker, CollisionConfig  # noqa: E402
from ur5e_sim.identification.constraints import JointLimits, _TrajectoryCache  # noqa: E402
from ur5e_sim.identification.optimizer import (  # noqa: E402
    ExcitationOptimizer,
    OptimizerConfig,
    _find_feasible_start,
)
from ur5e_sim.identification.working_set import (  # noqa: E402
    ActiveWorkingSet,
    CollisionKey,
    WorkingSetConfig,
    WorkspaceKey,
)
from ur5e_sim.identification.workspace import (  # noqa: E402
    EeVelocityConfig,
    WorkspaceConstraintConfig,
    evaluate_ee_velocity_margins,
    evaluate_payload_workspace_margins,
    evaluate_selected_ee_velocity_margins,
    evaluate_selected_payload_workspace_margins,
    make_ee_velocity_constraint,
    make_payload_workspace_constraint,
)

from .conftest import load_identification_scene  # noqa: E402


def _setup(fps: float = 10.0, payload_xml: str | None = None):
    if payload_xml is None:
        loaded = load_identification_scene()
    else:
        model, data = build_ur5e_model(payload_xml=payload_xml)
        loaded = SimpleNamespace(model=model, data=data)
    layout = DofLayout.from_model(loaded.model)
    q0 = layout.arm(loaded.data.qpos).copy()
    cache = _TrajectoryCache(6, 2, 0.1, 10.0, fps, q0)
    lower, upper = get_workspace_bounds(loaded.model, loaded.data)
    workspace = WorkspaceConstraintConfig(box_lower=lower, box_upper=upper)
    return loaded, cache, q0, workspace


def test_full_candidate_minima_match_legacy_scalar_constraints() -> None:
    loaded, cache, _, workspace = _setup()
    rng = np.random.default_rng(7)
    x = rng.uniform(-0.02, 0.02, size=24)
    sample = cache.get(x)

    workspace_values = evaluate_payload_workspace_margins(
        loaded.model, loaded.data, sample.position, workspace
    )
    workspace_scalar = make_payload_workspace_constraint(
        cache, workspace, loaded.model, loaded.data
    )
    assert float(np.min(workspace_values)) == pytest.approx(workspace_scalar(x), abs=1e-12)

    checker = CollisionChecker(loaded.model, loaded.data, CollisionConfig())
    collision_values = checker.evaluate_trajectory_pair_clearances(sample.position)
    assert float(np.min(collision_values)) == pytest.approx(
        checker.compute_min_clearance(sample.position), abs=1e-12
    )

    velocity = EeVelocityConfig(0.25)
    velocity_values = evaluate_ee_velocity_margins(
        loaded.model,
        loaded.data,
        sample.position,
        sample.velocity,
        velocity,
    )
    velocity_scalar = make_ee_velocity_constraint(cache, velocity, loaded.model, loaded.data)
    assert float(np.min(velocity_values)) == pytest.approx(velocity_scalar(x), abs=1e-12)


def test_working_set_initial_sizes_and_vector_constraint_shapes() -> None:
    loaded, cache, _, workspace = _setup()
    config = WorkingSetConfig()
    working_set = ActiveWorkingSet(
        cache,
        loaded.model,
        loaded.data,
        config,
        payload_workspace_config=workspace,
        collision_config=CollisionConfig(),
        ee_velocity_config=EeVelocityConfig(0.25),
    )
    x = np.zeros(24)

    snapshot = working_set.scan(x)
    assert snapshot.workspace.shape == (101, 26, 6)
    assert snapshot.collision.shape[0] == 101
    assert snapshot.ee_velocity.shape == (101,)

    update = working_set.update(x)
    assert update.sizes == {"workspace": 18, "collision": 24, "ee_velocity": 12}
    assert {key.face_index for key in working_set.workspace_keys} == set(range(6))
    values = [np.asarray(c["fun"](x)) for c in working_set.scipy_constraints()]
    assert [value.shape for value in values] == [(18,), (24,), (12,)]

    restored = ActiveWorkingSet(
        cache,
        loaded.model,
        loaded.data,
        config,
        payload_workspace_config=workspace,
        collision_config=CollisionConfig(),
        ee_velocity_config=EeVelocityConfig(0.25),
    )
    restored.restore_keys(working_set.export_keys())
    assert restored.export_keys() == working_set.export_keys()
    restored_values = [np.asarray(c["fun"](x)) for c in restored.scipy_constraints()]
    assert [value.shape for value in restored_values] == [(18,), (24,), (12,)]


def test_selected_constraint_evaluators_match_full_values_and_key_order(
    monkeypatch,
) -> None:
    loaded, cache, _, workspace = _setup()
    rng = np.random.default_rng(11)
    x = rng.uniform(-0.02, 0.02, size=24)
    sample = cache.get(x)

    workspace_full = evaluate_payload_workspace_margins(
        loaded.model, loaded.data, sample.position, workspace
    )
    workspace_keys = [(7, 4, 5), (2, 9, 0), (7, 1, 3)]
    workspace_selected = evaluate_selected_payload_workspace_margins(
        loaded.model,
        loaded.data,
        sample.position,
        workspace,
        workspace_keys,
    )
    np.testing.assert_allclose(
        workspace_selected,
        [workspace_full[key] for key in workspace_keys],
        atol=1e-12,
        rtol=0.0,
    )
    assert evaluate_selected_payload_workspace_margins(
        loaded.model, loaded.data, sample.position, workspace, []
    ).shape == (0,)

    checker = CollisionChecker(loaded.model, loaded.data, CollisionConfig())
    collision_full = checker.evaluate_trajectory_pair_clearances(sample.position)
    collision_keys = [(7, 2), (2, 0), (7, 1), (2, 0)]
    calls = []
    original_run_kinematics = checker._run_kinematics

    def counted_run_kinematics(q):
        calls.append(q.copy())
        original_run_kinematics(q)

    monkeypatch.setattr(checker, "_run_kinematics", counted_run_kinematics)
    collision_selected = checker.evaluate_selected_trajectory_pair_clearances(
        sample.position, collision_keys
    )
    np.testing.assert_allclose(
        collision_selected,
        [collision_full[key] for key in collision_keys],
        atol=1e-12,
        rtol=0.0,
    )
    assert len(calls) == 2
    assert checker.evaluate_selected_trajectory_pair_clearances(
        sample.position, []
    ).shape == (0,)

    velocity = EeVelocityConfig(0.25)
    velocity_full = evaluate_ee_velocity_margins(
        loaded.model,
        loaded.data,
        sample.position,
        sample.velocity,
        velocity,
    )
    velocity_keys = [7, 2, 7]
    velocity_selected = evaluate_selected_ee_velocity_margins(
        loaded.model,
        loaded.data,
        sample.position,
        sample.velocity,
        velocity,
        velocity_keys,
    )
    np.testing.assert_allclose(
        velocity_selected,
        velocity_full[velocity_keys],
        atol=1e-12,
        rtol=0.0,
    )
    assert evaluate_selected_ee_velocity_margins(
        loaded.model,
        loaded.data,
        sample.position,
        sample.velocity,
        velocity,
        [],
    ).shape == (0,)


def test_scipy_active_constraints_use_selected_evaluation_without_full_scan(
    monkeypatch,
) -> None:
    loaded, cache, _, workspace = _setup()
    working_set = ActiveWorkingSet(
        cache,
        loaded.model,
        loaded.data,
        WorkingSetConfig(),
        payload_workspace_config=workspace,
        collision_config=CollisionConfig(),
        ee_velocity_config=EeVelocityConfig(0.25),
    )
    x = np.zeros(24)
    snapshot = working_set.scan(x)
    working_set.workspace_keys = [WorkspaceKey(7, 4, 5), WorkspaceKey(2, 9, 0)]
    working_set.collision_keys = [CollisionKey(7, 2), CollisionKey(2, 0)]
    working_set.ee_velocity_keys = [7, 2]
    expected = [
        np.asarray([snapshot.workspace[key] for key in working_set.workspace_keys]),
        np.asarray([snapshot.collision[key] for key in working_set.collision_keys]),
        np.asarray([snapshot.ee_velocity[key] for key in working_set.ee_velocity_keys]),
    ]

    def reject_full_scan(_x):
        raise AssertionError("SciPy active constraint called full scan")

    monkeypatch.setattr(working_set, "scan", reject_full_scan)
    actual = [constraint["fun"](x) for constraint in working_set.scipy_constraints()]
    for selected, reference in zip(actual, expected, strict=True):
        np.testing.assert_allclose(selected, reference, atol=1e-12, rtol=0.0)


def test_feasible_start_falls_back_to_non_strict_boundary() -> None:
    def margin(x: np.ndarray) -> float:
        structural_contact = 0.3 if x[0] == 0.0 else 0.0
        upper_bound = 1.0 - x[0]
        return min(structural_contact, upper_bound)

    start, alpha = _find_feasible_start(
        np.array([2.0]),
        margin,
        margin_buffer=0.02,
        backtrack=0.8,
        bisection_steps=24,
    )

    assert alpha == pytest.approx(0.5, abs=1e-6)
    assert margin(start) >= 0.0


def test_active_working_set_and_feasible_start_smoke() -> None:
    loaded, _, q0, workspace = _setup(fps=10.0, payload_xml="scenes/objects/payload_flat.xml")
    cfg = OptimizerConfig(
        num_joints=6,
        num_harmonics=3,
        base_freq=0.1,
        duration=10.0,
        fps=10.0,
        q0=q0,
        subsample_factor=5,
        n_monte_carlo=1,
        max_iter_per_start=6,
        objective_type="condition_number",
        seed=42,
        joint_limits=JointLimits(
            dq_max=np.full(6, np.pi / 2),
            ddq_max=np.full(6, np.pi),
        ),
        payload_workspace_config=workspace,
        collision_config=CollisionConfig(),
        ee_velocity_config=EeVelocityConfig(0.25),
        use_active_working_set=True,
        working_set_inner_iterations=3,
        use_feasible_start=True,
        use_best_feasible_incumbent=True,
    )

    result = ExcitationOptimizer(cfg, loaded.model, loaded.data).optimize()
    history = result.restart_history[0]
    assert 0.0 < history["feasible_start_alpha"] <= 1.0
    assert history["feasible_start_normalized_margin"] >= 0.0
    assert history["incumbent_updates"] >= 1
    assert result.feasible
    assert len(history["working_set_history"]) >= 3
    epochs = history["working_set_history"][1:]
    assert all(epoch["accepted_margin"] >= -1e-9 for epoch in epochs)
    assert any(
        epoch["proposal_margin"] < 0.0
        and epoch["endpoint_recovered"]
        and epoch["accepted_margin"] >= -1e-9
        for epoch in epochs
    )
    assert len(history["iter_logs"]) == 6
    assert np.isfinite(result.condition_number)
    assert result.condition_number < history["feasible_start_condition_number"]
