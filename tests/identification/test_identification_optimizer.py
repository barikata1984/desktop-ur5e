import tempfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
from scipy.optimize import Bounds

mujoco = pytest.importorskip("mujoco")

from ur5e_sim.core.model_builder import build_ur5e_model  # noqa: E402
from ur5e_sim.identification.constraints import (  # noqa: E402
    _TrajectoryCache,
)
from ur5e_sim.identification.io import (  # noqa: E402
    load_optimization_result,
    result_to_trajectory,
    save_optimization_result,
)
from ur5e_sim.identification.objective import (  # noqa: E402
    condition_number_objective,
    d_optimal_objective,
)
from ur5e_sim.identification.optimizer import (  # noqa: E402
    EarlyStopConfig,
    ExcitationOptimizer,
    OptimizationResult,
    OptimizerConfig,
    _BestFeasibleIncumbent,
    _continuation_bound_scales,
    _execute_restart,
    _is_better_restart,
    _project_to_feasible_segment,
    _RestartAggregator,
    _RestartResult,
    _scale_bounds,
)
from ur5e_sim.identification.workspace import WorkspaceConstraintConfig  # noqa: E402

from .conftest import load_identification_scene  # noqa: E402

NUM_JOINTS = 6
NUM_HARMONICS = 2
BASE_FREQ = 0.2
DURATION = 4.0
FPS = 50.0
Q0 = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
BODY_NAME = "payload_box_mount"
FT_SITE_NAME = "ft300s_ft_sensor"


def _load_scene():
    return load_identification_scene()


def _make_cache() -> _TrajectoryCache:
    return _TrajectoryCache(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=DURATION,
        fps=FPS,
        q0=Q0,
    )


def _make_x(scale: float, seed: int = 42) -> np.ndarray:
    rng = np.random.default_rng(seed)
    n = NUM_JOINTS * NUM_HARMONICS
    return rng.uniform(-scale, scale, size=2 * n)


# --- Objective tests ---


def test_objective_returns_finite_for_random_coefficients() -> None:
    loaded = _load_scene()
    cache = _make_cache()
    x = _make_x(scale=0.05)

    cond = condition_number_objective(
        x,
        cache,
        loaded.model,
        loaded.data,
        body_name=BODY_NAME,
        subsample_factor=5,
        site_name=FT_SITE_NAME,
    )
    assert np.isfinite(cond)
    assert cond > 0


def test_objective_returns_large_value_for_zero_coefficients() -> None:
    loaded = _load_scene()
    cache = _make_cache()
    x = np.zeros(2 * NUM_JOINTS * NUM_HARMONICS)

    cond = condition_number_objective(
        x,
        cache,
        loaded.model,
        loaded.data,
        body_name=BODY_NAME,
        subsample_factor=5,
        site_name=FT_SITE_NAME,
    )
    # Zero coefficients produce a degenerate (static) trajectory:
    # condition number should be inf or very large
    assert cond == float("inf") or cond > 1e6


# --- D-optimal objective tests ---


def test_d_optimal_returns_finite_for_random_coefficients() -> None:
    loaded = _load_scene()
    cache = _make_cache()
    x = _make_x(scale=0.05)

    val = d_optimal_objective(
        x,
        cache,
        loaded.model,
        loaded.data,
        body_name=BODY_NAME,
        subsample_factor=5,
        site_name=FT_SITE_NAME,
    )
    assert np.isfinite(val)


def test_d_optimal_returns_large_value_for_zero_coefficients() -> None:
    loaded = _load_scene()
    cache = _make_cache()
    x = np.zeros(2 * NUM_JOINTS * NUM_HARMONICS)

    val = d_optimal_objective(
        x,
        cache,
        loaded.model,
        loaded.data,
        body_name=BODY_NAME,
        subsample_factor=5,
        site_name=FT_SITE_NAME,
    )
    # Degenerate trajectory -> near-zero singular values -> large positive D-optimal value
    assert val > 100


def test_d_optimal_decreases_with_better_trajectory() -> None:
    """A trajectory with better excitation should have a lower (more negative) D-optimal value."""
    loaded = _load_scene()
    cache = _make_cache()

    x_small = _make_x(scale=0.01, seed=0)
    x_larger = _make_x(scale=0.05, seed=0)

    val_small = d_optimal_objective(
        x_small,
        cache,
        loaded.model,
        loaded.data,
        BODY_NAME,
        5,
        site_name=FT_SITE_NAME,
    )
    val_larger = d_optimal_objective(
        x_larger,
        cache,
        loaded.model,
        loaded.data,
        BODY_NAME,
        5,
        site_name=FT_SITE_NAME,
    )
    # Larger amplitude -> better excitation -> larger singular values -> more negative D-optimal
    assert val_larger < val_small


# --- OptimizerConfig tests ---


def test_optimizer_config_defaults() -> None:
    cfg = OptimizerConfig()
    assert cfg.num_joints == 6
    assert cfg.num_harmonics == 5
    assert cfg.base_freq == 0.1
    assert cfg.duration == 10.0
    assert cfg.fps == 100.0
    assert cfg.q0 is None  # callers derive q0 from the model's home keyframe
    assert cfg.subsample_factor == 10
    assert cfg.n_monte_carlo == 20
    assert cfg.max_iter_per_start == 200
    assert cfg.objective_type == "condition_number"
    assert cfg.optimizer_method == "SLSQP"
    assert cfg.ftol == 1e-6
    assert cfg.seed == 42
    assert cfg.joint_limits is not None
    assert cfg.continuation_stages == 0
    assert not cfg.use_best_feasible_incumbent


def test_continuation_config_requires_fourier_bounds() -> None:
    with pytest.raises(ValueError, match="requires use_fourier_bounds"):
        OptimizerConfig(continuation_stages=1)


def test_continuation_bound_scales_and_bounds() -> None:
    cfg = OptimizerConfig(
        use_fourier_bounds=True,
        continuation_stages=2,
        continuation_max_bound_scale=2.0,
    )
    assert _continuation_bound_scales(cfg) == pytest.approx([1.5, 2.0])

    original = Bounds([-1.0, -2.0], [1.0, 2.0])
    bounds = _scale_bounds(original, 1.5)
    np.testing.assert_allclose(bounds.lb, original.lb * 1.5)
    np.testing.assert_allclose(bounds.ub, original.ub * 1.5)


def test_project_to_feasible_segment_keeps_margin_buffer() -> None:
    constraints = [{"type": "ineq", "name": "upper", "fun": lambda x: 1.0 - x[0]}]
    projected, alpha = _project_to_feasible_segment(
        np.array([0.0]),
        np.array([2.0]),
        constraints,
        margin_buffer=0.1,
    )

    assert alpha == pytest.approx(0.45, abs=1e-6)
    assert projected[0] == pytest.approx(0.9, abs=1e-6)
    assert constraints[0]["fun"](projected) >= 0.1 - 1e-6


def test_best_feasible_incumbent_rejects_infeasible_and_worse_candidates() -> None:
    incumbent = _BestFeasibleIncumbent()

    assert not incumbent.consider(np.array([0.0]), 0.5, 0.5, {"constraint": -0.1}, iteration=1)
    assert incumbent.consider(np.array([1.0]), 2.0, 2.0, {"constraint": 0.1}, iteration=2)
    assert not incumbent.consider(np.array([2.0]), 3.0, 3.0, {"constraint": 0.2}, iteration=3)
    assert incumbent.consider(np.array([3.0]), 1.0, 1.0, {"constraint": 0.05}, iteration=4)
    np.testing.assert_allclose(incumbent.x, [3.0])
    assert incumbent.iteration == 4
    assert incumbent.updates == 2


def test_execute_restart_returns_feasible_callback_instead_of_infeasible_endpoint(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def fake_make_objective(*_args):
        latest_objective = [float("inf")]
        latest_condition = [float("inf")]

        def objective(x: np.ndarray) -> float:
            value = float(x[0] ** 2)
            latest_objective[0] = value
            latest_condition[0] = value
            return value

        return objective, latest_objective, latest_condition

    def fake_minimize(fun, _x0, *, callback, **_kwargs):
        feasible = np.array([0.5])
        fun(feasible)
        callback(feasible)
        infeasible = np.array([2.0])
        value = fun(infeasible)
        return SimpleNamespace(
            x=infeasible,
            fun=value,
            nfev=2,
            success=False,
            status=9,
            message="synthetic endpoint regression",
        )

    monkeypatch.setattr("ur5e_sim.identification.optimizer._make_objective", fake_make_objective)
    monkeypatch.setattr("ur5e_sim.identification.optimizer.minimize", fake_minimize)
    monkeypatch.setattr(
        "ur5e_sim.identification.optimizer._final_condition_number",
        lambda x, *_args: float(x[0] ** 2),
    )

    class DummyCache:
        fps = 10.0

        @staticmethod
        def get(_x):
            return None

    cfg = OptimizerConfig(
        max_iter_per_start=1,
        use_best_feasible_incumbent=True,
    )
    constraint = {"type": "ineq", "name": "upper", "fun": lambda x: 1.0 - x[0]}
    result = _execute_restart(
        np.array([2.0]),
        0,
        cfg,
        DummyCache(),
        [constraint],
        None,
        None,
        None,
    )

    np.testing.assert_allclose(result.x, [0.5])
    np.testing.assert_allclose(result.solver_x, [2.0])
    assert result.feasible
    assert result.returned_from_incumbent
    assert result.incumbent_iteration == 1
    assert result.named_margins["upper"] == pytest.approx(0.5)
    assert result.solver_named_margins["upper"] == pytest.approx(-1.0)


def test_execute_restart_uses_dimensionless_solver_coordinates_but_returns_physical(
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    def fake_make_objective(*_args):
        latest_objective = [float("inf")]
        latest_condition = [float("inf")]

        def objective(x: np.ndarray) -> float:
            value = float(np.sum(x**2))
            latest_objective[0] = value
            latest_condition[0] = value + 1.0
            return value

        return objective, latest_objective, latest_condition

    expected_physical = np.array([0.5 * np.pi, -0.25 * np.pi])

    def fake_minimize(fun, x0, *, callback, constraints, **_kwargs):
        np.testing.assert_allclose(x0, [0.0, 0.0])
        np.testing.assert_allclose(constraints[0]["fun"](expected_physical / np.pi), 1.0)
        z = expected_physical / np.pi
        value = fun(z)
        callback(z)
        return SimpleNamespace(x=z, fun=value, nfev=1, success=True, status=0, message="scaled")

    monkeypatch.setattr("ur5e_sim.identification.optimizer._make_objective", fake_make_objective)
    monkeypatch.setattr("ur5e_sim.identification.optimizer.minimize", fake_minimize)
    monkeypatch.setattr(
        "ur5e_sim.identification.optimizer._final_condition_number",
        lambda x, *_args: float(np.sum(x**2)) + 1.0,
    )
    cfg = OptimizerConfig(
        num_joints=1,
        num_harmonics=1,
        max_iter_per_start=1,
        decision_scale=(np.pi,),
    )
    constraint = {
        "type": "ineq",
        "name": "physical",
        "fun": lambda x: 1.0 - float(np.max(np.abs(x - expected_physical))),
    }
    result = _execute_restart(np.zeros(2), 0, cfg, object(), [constraint], None, None, None)
    np.testing.assert_allclose(result.x, expected_physical)
    np.testing.assert_allclose(result.iter_logs[0]["iter/x"], expected_physical)


@pytest.mark.parametrize(
    ("proposal", "expected_x", "expected_alpha"),
    [
        (2.0, 1.0, 0.5),
        (0.5, 0.5, 1.0),
    ],
)
def test_active_working_set_accepts_feasible_endpoint_and_projects_infeasible_endpoint(
    monkeypatch: pytest.MonkeyPatch,
    proposal: float,
    expected_x: float,
    expected_alpha: float,
) -> None:
    def fake_make_objective(*_args):
        latest_objective = [float("inf")]
        latest_condition = [float("inf")]

        def objective(x: np.ndarray) -> float:
            value = float(x[0] ** 2)
            latest_objective[0] = value
            latest_condition[0] = value
            return value

        return objective, latest_objective, latest_condition

    def fake_minimize(fun, _x0, *, callback, **_kwargs):
        endpoint = np.array([proposal])
        value = fun(endpoint)
        callback(endpoint)
        return SimpleNamespace(
            x=endpoint,
            fun=value,
            nfev=1,
            success=False,
            status=9,
            message="synthetic iteration limit",
        )

    monkeypatch.setattr("ur5e_sim.identification.optimizer._make_objective", fake_make_objective)
    monkeypatch.setattr("ur5e_sim.identification.optimizer.minimize", fake_minimize)
    monkeypatch.setattr(
        "ur5e_sim.identification.optimizer._final_condition_number",
        lambda x, *_args: float(x[0] ** 2),
    )

    class DummyCache:
        fps = 10.0

        @staticmethod
        def get(_x):
            return None

    cfg = OptimizerConfig(
        max_iter_per_start=1,
        use_active_working_set=True,
        working_set_inner_iterations=1,
    )
    constraint = {"type": "ineq", "name": "upper", "fun": lambda x: 1.0 - x[0]}
    result = _execute_restart(
        np.array([0.0]),
        0,
        cfg,
        DummyCache(),
        [constraint],
        None,
        None,
        None,
    )

    np.testing.assert_allclose(result.solver_x, [expected_x], atol=1e-6)
    assert result.solver_named_margins["upper"] >= -1e-6
    epoch = result.working_set_history[-1]
    assert epoch["endpoint_alpha"] == pytest.approx(expected_alpha, abs=1e-6)
    assert epoch["endpoint_recovered"] is (proposal > 1.0)
    assert not result.solver_success


# --- _generate_random_x0 tests ---


def test_generate_random_x0_shape_and_scaling() -> None:
    loaded = _load_scene()
    cfg = OptimizerConfig(num_joints=6, num_harmonics=3)
    opt = ExcitationOptimizer(cfg, loaded.model, loaded.data)

    rng = np.random.default_rng(0)
    x0 = opt._generate_random_x0(rng)

    assert x0.shape == (opt._get_x_size(),)
    assert x0.shape == (2 * 6 * 3,)

    # Higher harmonics should have smaller amplitude on average
    nj = cfg.num_joints
    nh = cfg.num_harmonics
    a = x0[: nj * nh].reshape(nj, nh)
    b = x0[nj * nh :].reshape(nj, nh)
    for k in range(nh):
        expected_scale = 0.3 / (k + 1)
        assert np.all(np.abs(a[:, k]) <= expected_scale + 1e-15)
        assert np.all(np.abs(b[:, k]) <= expected_scale + 1e-15)


# --- Smoke test for optimize() ---


def test_optimize_smoke() -> None:
    loaded = _load_scene()
    cfg = OptimizerConfig(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=DURATION,
        fps=FPS,
        q0=Q0,
        subsample_factor=10,
        n_monte_carlo=2,
        max_iter_per_start=5,
        seed=123,
    )
    opt = ExcitationOptimizer(cfg, loaded.model, loaded.data)
    result = opt.optimize()

    assert isinstance(result, OptimizationResult)
    assert result.x_opt.shape == (2 * NUM_JOINTS * NUM_HARMONICS,)
    assert np.isfinite(result.condition_number)
    assert result.condition_number > 0
    assert result.a_opt.shape == (NUM_JOINTS, NUM_HARMONICS)
    assert result.b_opt.shape == (NUM_JOINTS, NUM_HARMONICS)
    assert result.q0.shape == (NUM_JOINTS,)
    assert result.n_evaluations > 0
    assert result.wall_time > 0
    assert result.n_restarts == 2
    assert 0 <= result.best_start_index < 2


def test_optimize_smoke_d_optimal() -> None:
    loaded = _load_scene()
    cfg = OptimizerConfig(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=DURATION,
        fps=FPS,
        q0=Q0,
        subsample_factor=10,
        n_monte_carlo=2,
        max_iter_per_start=5,
        objective_type="d_optimal",
        seed=123,
    )
    opt = ExcitationOptimizer(cfg, loaded.model, loaded.data)
    result = opt.optimize()

    assert isinstance(result, OptimizationResult)
    assert result.x_opt.shape == (2 * NUM_JOINTS * NUM_HARMONICS,)
    # condition_number is always reported regardless of objective_type
    assert np.isfinite(result.condition_number)
    assert result.condition_number > 0
    assert result.n_restarts == 2


def test_optimize_smoke_raw_d_optimal() -> None:
    loaded = _load_scene()
    cfg = OptimizerConfig(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=DURATION,
        fps=FPS,
        q0=Q0,
        subsample_factor=1,
        n_monte_carlo=1,
        max_iter_per_start=2,
        objective_type="raw_d_optimal",
        with_ft_offset=False,
        column_scale=False,
        ft_noise_std=(1.0,) * 6,
        seed=123,
    )
    result = ExcitationOptimizer(cfg, loaded.model, loaded.data).optimize()

    assert result.config.objective_type == "raw_d_optimal"
    assert np.isfinite(result.objective_value)
    assert np.isfinite(result.condition_number)
    assert result.condition_number > 0.0

    with tempfile.TemporaryDirectory() as tmpdir:
        path = Path(tmpdir) / "raw_d_opt_result.json"
        save_optimization_result(result, path)
        loaded_result = load_optimization_result(path)
    assert loaded_result.config.objective_type == "raw_d_optimal"
    assert loaded_result.config.ft_noise_std == (1.0,) * 6
    assert loaded_result.config.subsample_factor == 1
    assert loaded_result.config.column_scale is False
    assert loaded_result.objective_value == pytest.approx(result.objective_value)
    assert loaded_result.condition_number == pytest.approx(result.condition_number)


def test_optimize_continuation_records_stage_and_preserves_feasible_candidate() -> None:
    loaded = _load_scene()
    cfg = OptimizerConfig(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=DURATION,
        fps=FPS,
        q0=Q0,
        subsample_factor=10,
        n_monte_carlo=1,
        max_iter_per_start=1,
        objective_type="condition_number",
        seed=123,
        use_fourier_bounds=True,
        continuation_stages=1,
        continuation_max_bound_scale=1.2,
        continuation_max_iter=26,
    )
    opt = ExcitationOptimizer(cfg, loaded.model, loaded.data)
    result = opt.optimize()

    assert len(result.continuation_history) == 1
    stage = result.continuation_history[0]
    assert stage["bound_scale"] == pytest.approx(1.2)
    assert stage["feasible"]
    assert result.feasible
    assert "joint_velocity" in result.constraint_margins


# --- JSON round-trip tests ---


def test_save_load_json_roundtrip() -> None:
    cfg = OptimizerConfig(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=DURATION,
        fps=FPS,
        q0=Q0,
        use_fourier_bounds=True,
        continuation_stages=1,
        continuation_max_bound_scale=1.5,
        continuation_max_iter=26,
        continuation_condition_tolerance=1.02,
        use_active_working_set=True,
        working_set_inner_iterations=7,
        use_feasible_start=True,
        feasible_start_margin=0.01,
        use_best_feasible_incumbent=True,
        decision_scale=(np.pi,) * NUM_JOINTS,
        joint_limit_scale=0.99,
    )
    rng = np.random.default_rng(99)
    n = NUM_JOINTS * NUM_HARMONICS
    x_opt = rng.uniform(-0.1, 0.1, size=2 * n)
    a_opt = x_opt[:n].reshape(NUM_JOINTS, NUM_HARMONICS)
    b_opt = x_opt[n:].reshape(NUM_JOINTS, NUM_HARMONICS)

    original = OptimizationResult(
        x_opt=x_opt,
        condition_number=42.5,
        a_opt=a_opt,
        b_opt=b_opt,
        q0=Q0.copy(),
        config=cfg,
        n_evaluations=100,
        wall_time=3.14,
        n_restarts=10,
        best_start_index=3,
        objective_value=-47.25,
        information_metrics={"lambda_min": 5.5, "trace_inverse": 0.44, "logdet": 47.25},
        continuation_history=[{"stage_index": 1, "bound_scale": 1.5}],
    )

    with tempfile.TemporaryDirectory() as tmpdir:
        path = Path(tmpdir) / "result.json"
        save_optimization_result(original, path)
        loaded = load_optimization_result(path)

    np.testing.assert_allclose(loaded.x_opt, original.x_opt)
    assert loaded.condition_number == pytest.approx(original.condition_number)
    np.testing.assert_allclose(loaded.a_opt, original.a_opt)
    np.testing.assert_allclose(loaded.b_opt, original.b_opt)
    np.testing.assert_allclose(loaded.q0, original.q0)
    assert loaded.n_evaluations == original.n_evaluations
    assert loaded.wall_time == pytest.approx(original.wall_time)
    assert loaded.n_restarts == original.n_restarts
    assert loaded.best_start_index == original.best_start_index
    assert loaded.objective_value == pytest.approx(original.objective_value)
    assert loaded.information_metrics == pytest.approx(original.information_metrics)
    assert loaded.config.ft_noise_std == original.config.ft_noise_std
    assert loaded.continuation_history == original.continuation_history
    assert loaded.config.num_joints == original.config.num_joints
    assert loaded.config.num_harmonics == original.config.num_harmonics
    assert loaded.config.base_freq == original.config.base_freq
    assert loaded.config.continuation_stages == original.config.continuation_stages
    assert loaded.config.continuation_max_bound_scale == pytest.approx(
        original.config.continuation_max_bound_scale
    )
    assert loaded.config.continuation_condition_tolerance == pytest.approx(
        original.config.continuation_condition_tolerance
    )
    assert loaded.config.use_active_working_set
    assert loaded.config.working_set_inner_iterations == 7
    assert loaded.config.use_feasible_start
    assert loaded.config.feasible_start_margin == pytest.approx(0.01)
    assert loaded.config.use_best_feasible_incumbent
    assert loaded.config.decision_scale == pytest.approx((np.pi,) * NUM_JOINTS)
    assert loaded.config.joint_limit_scale == pytest.approx(0.99)


# --- result_to_trajectory tests ---


def test_result_to_trajectory_reconstructs_valid_trajectory() -> None:
    cfg = OptimizerConfig(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=DURATION,
        fps=FPS,
        q0=Q0,
    )
    rng = np.random.default_rng(7)
    n = NUM_JOINTS * NUM_HARMONICS
    x_opt = rng.uniform(-0.05, 0.05, size=2 * n)

    result = OptimizationResult(
        x_opt=x_opt,
        condition_number=10.0,
        a_opt=x_opt[:n].reshape(NUM_JOINTS, NUM_HARMONICS),
        b_opt=x_opt[n:].reshape(NUM_JOINTS, NUM_HARMONICS),
        q0=Q0.copy(),
        config=cfg,
        n_evaluations=50,
        wall_time=1.0,
        n_restarts=5,
        best_start_index=0,
    )

    sample = result_to_trajectory(result)
    expected_steps = int(DURATION * FPS) + 1
    assert sample.position.shape == (expected_steps, NUM_JOINTS)
    assert sample.velocity.shape == (expected_steps, NUM_JOINTS)
    assert sample.acceleration.shape == (expected_steps, NUM_JOINTS)
    # Boundary conditions: windowed trajectory returns to q0
    np.testing.assert_allclose(sample.position[0], Q0, atol=1e-10)
    np.testing.assert_allclose(sample.position[-1], Q0, atol=1e-10)


# --- validate_trajectory tests ---


def test_validate_trajectory_returns_expected_keys() -> None:
    loaded = _load_scene()
    cfg = OptimizerConfig(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=DURATION,
        fps=FPS,
        q0=Q0,
        subsample_factor=10,
        n_monte_carlo=1,
        max_iter_per_start=2,
        seed=0,
    )
    opt = ExcitationOptimizer(cfg, loaded.model, loaded.data)

    # Create a small-amplitude result for validation
    rng = np.random.default_rng(42)
    n = NUM_JOINTS * NUM_HARMONICS
    x_opt = rng.uniform(-0.02, 0.02, size=2 * n)

    result = OptimizationResult(
        x_opt=x_opt,
        condition_number=50.0,
        a_opt=x_opt[:n].reshape(NUM_JOINTS, NUM_HARMONICS),
        b_opt=x_opt[n:].reshape(NUM_JOINTS, NUM_HARMONICS),
        q0=Q0.copy(),
        config=cfg,
        n_evaluations=10,
        wall_time=0.5,
        n_restarts=1,
        best_start_index=0,
    )

    validation = opt.validate_trajectory(result)
    assert "condition_number" in validation
    assert "all_constraints_satisfied" in validation
    assert "constraint_margins" in validation
    assert isinstance(validation["condition_number"], float)
    assert isinstance(validation["all_constraints_satisfied"], bool)
    assert isinstance(validation["constraint_margins"], list)
    assert len(validation["constraint_margins"]) >= 3


# --- Characterization tests (pin behavior across optimizer refactor) ---


def _snapshot_config(**overrides) -> OptimizerConfig:
    kwargs = dict(
        num_joints=6,
        num_harmonics=2,
        base_freq=0.2,
        duration=2.0,
        fps=50.0,
        q0=Q0,
        subsample_factor=10,
        n_monte_carlo=2,
        max_iter_per_start=3,
        seed=777,
    )
    kwargs.update(overrides)
    return OptimizerConfig(**kwargs)


def test_optimize_deterministic_snapshot() -> None:
    """Pin the deterministic numeric path for the current constraint formulation.

    Re-recorded when the default objective became the condition number (the previous
    pin ran the D-optimal path). The tolerance is loose because the SLSQP finite
    differences drift at the 1e-6 level across BLAS builds.
    """
    loaded = _load_scene()
    cfg = _snapshot_config()
    opt = ExcitationOptimizer(cfg, loaded.model, loaded.data)
    result = opt.optimize()

    expected_x = [
        0.40567398094054036,
        -0.05857506268033903,
        -0.11459613636509591,
        0.03871777219928532,
        0.02161848273905915,
        0.035014652559033174,
        0.22590268679537645,
        -0.10834589093615689,
        0.0687749405107222,
        -0.17435884321975115,
        -0.40789703261287313,
        0.22441582776022626,
        0.08871053732754666,
        0.15061083999811747,
        0.004467021696983315,
        -0.22239816832515547,
        0.10081641117890694,
        -0.21623441811635877,
        -0.07371630839504682,
        -0.12829051850306997,
        -0.29134153455109885,
        0.07299739632035235,
        -0.13140259006515584,
        -0.2826772852491948,
    ]
    np.testing.assert_allclose(result.x_opt, expected_x, rtol=1e-5)
    np.testing.assert_allclose(result.condition_number, 1.7001693941111802, rtol=1e-6)
    # The condition-number objective reports the same value it minimized.
    assert result.objective_value == pytest.approx(result.condition_number)


def test_optimize_parallel_smoke() -> None:
    """Parallel workers build their own prefixed model; only check completion."""
    loaded = _load_scene()
    # DEFAULT (prefixed) body/site names: the worker builds its own prefixed model.
    cfg = OptimizerConfig(
        num_joints=6,
        num_harmonics=2,
        base_freq=0.2,
        duration=2.0,
        fps=50.0,
        q0=Q0,
        subsample_factor=10,
        n_monte_carlo=2,
        max_iter_per_start=3,
        seed=777,
        n_workers=2,
    )
    opt = ExcitationOptimizer(cfg, loaded.model, loaded.data)
    result = opt.optimize()

    assert isinstance(result, OptimizationResult)
    assert len(result.restart_history) == 2
    assert result.condition_number > 0
    assert np.isfinite(result.condition_number)


def test_optimize_early_stop_patience() -> None:
    """Sequential early stop terminates before exhausting all restarts."""
    loaded = _load_scene()
    cfg = _snapshot_config(n_monte_carlo=5)
    opt = ExcitationOptimizer(cfg, loaded.model, loaded.data)
    result = opt.optimize(early_stop_config=EarlyStopConfig(enabled=True, patience=1))
    assert result.n_restarts < 5


def test_optimize_early_stop_patience_parallel() -> None:
    """Parallel early stop terminates and returns a valid result (order nondeterministic)."""
    loaded = _load_scene()
    cfg = OptimizerConfig(
        num_joints=6,
        num_harmonics=2,
        base_freq=0.2,
        duration=2.0,
        fps=50.0,
        q0=Q0,
        subsample_factor=10,
        n_monte_carlo=5,
        max_iter_per_start=3,
        seed=777,
        n_workers=2,
    )
    opt = ExcitationOptimizer(cfg, loaded.model, loaded.data)
    result = opt.optimize(early_stop_config=EarlyStopConfig(enabled=True, patience=1))
    assert isinstance(result, OptimizationResult)
    assert np.isfinite(result.condition_number)
    assert result.condition_number > 0


def test_optimize_parallel_with_payload_workspace_config() -> None:
    """Regression: workers must mirror the CLI's payload model.

    ``_run_single_restart`` used to build a payload-less model, so any
    ``payload_workspace_config`` crashed the worker with
    ``ValueError: Unknown body: payload_box_mount``. The model passed to
    ``ExcitationOptimizer`` here is built the same way (with a payload), so its
    prefixed names match what the worker reconstructs, and the final-result
    diagnostics (run in this process on this model) also resolve correctly.
    """
    model, data = build_ur5e_model(payload_xml="scenes/objects/payload_flat.xml")
    ws_cfg = WorkspaceConstraintConfig(
        box_lower=np.array([-10.0, -10.0, -10.0]),
        box_upper=np.array([10.0, 10.0, 10.0]),
    )
    cfg = OptimizerConfig(
        num_joints=6,
        num_harmonics=2,
        base_freq=0.2,
        duration=2.0,
        fps=50.0,
        q0=Q0,
        subsample_factor=10,
        n_monte_carlo=2,
        max_iter_per_start=3,
        seed=777,
        n_workers=2,
        payload_workspace_config=ws_cfg,
        payload_xml="scenes/objects/payload_flat.xml",
    )
    opt = ExcitationOptimizer(cfg, model, data)
    result = opt.optimize()

    assert isinstance(result, OptimizationResult)
    assert len(result.restart_history) == 2
    assert np.isfinite(result.condition_number)


def test_iter_logs_key_structure() -> None:
    """Pin the per-iteration diagnostic key set emitted by ``_execute_restart``.

    Locks the sequential path's ``restart_history[*]["iter_logs"]`` schema so that
    downstream diagnostics consumers notice if the key set changes.
    """
    loaded = _load_scene()
    cfg = _snapshot_config()
    opt = ExcitationOptimizer(cfg, loaded.model, loaded.data)
    result = opt.optimize()

    assert len(result.restart_history) > 0
    iter_logs = result.restart_history[0]["iter_logs"]
    assert len(iter_logs) > 0
    expected_keys = {
        "iter/condition_number",
        "iter/objective",
        "iter/restart_index",
        "iter/iter_in_restart",
        "iter/wall_time",
        "iter/x",
    }
    assert set(iter_logs[0].keys()) == expected_keys


def _make_restart_result(
    restart_index: int, cond: float, margin: float, fun: float | None = None
) -> _RestartResult:
    return _RestartResult(
        restart_index=restart_index,
        x=np.full(4, float(restart_index)),
        fun=cond if fun is None else fun,
        condition_number=cond,
        n_func_evals=1,
        n_iters=1,
        wall_time=0.0,
        named_margins={"c": margin},
        iter_logs=[],
    )


def test_is_better_restart_prefers_feasible_over_lower_condition_number() -> None:
    """A badly infeasible restart with a lower raw condition number must not beat
    a near-feasible restart with only a slightly higher condition number."""
    infeasible_low_cond = _make_restart_result(0, cond=1.8, margin=-4.3)
    feasible_higher_cond = _make_restart_result(1, cond=2.2, margin=0.001)

    assert not _is_better_restart(
        infeasible_low_cond, best_feasible=True, best_value=2.2, best_margin=0.001
    )
    assert _is_better_restart(
        feasible_higher_cond, best_feasible=False, best_value=1.8, best_margin=-4.3
    )


def test_restart_aggregator_selection_prefers_feasible() -> None:
    """Regression test: the aggregator must not let a badly infeasible restart with
    a lower raw condition number win over a later near-feasible restart."""
    cfg = OptimizerConfig(
        num_joints=6,
        num_harmonics=2,
        base_freq=0.2,
        duration=2.0,
        fps=50.0,
        q0=np.zeros(6),
        n_monte_carlo=2,
    )
    agg = _RestartAggregator(cfg, EarlyStopConfig(), None, "", False)

    agg.process(_make_restart_result(0, cond=1.8, margin=-4.3))
    assert agg.best_cond == 1.8
    assert agg.best_feasible is False

    agg.process(_make_restart_result(1, cond=2.2, margin=0.001))
    assert agg.best_feasible is True
    assert agg.best_cond == 2.2
    assert agg.best_idx == 1


def test_restart_aggregator_ranks_d_optimal_restarts_by_objective() -> None:
    """D-opt restarts are ranked by -logdet(I_s), not by the reported condition number."""
    cfg = OptimizerConfig(
        num_joints=6,
        num_harmonics=2,
        base_freq=0.2,
        duration=2.0,
        fps=50.0,
        q0=np.zeros(6),
        n_monte_carlo=2,
        objective_type="d_optimal",
    )
    agg = _RestartAggregator(cfg, EarlyStopConfig(), None, "", False)

    agg.process(_make_restart_result(0, cond=1.5, margin=0.1, fun=-10.0))
    assert agg.best_objective == -10.0

    # Higher condition number but more information: the D-opt run must prefer it.
    agg.process(_make_restart_result(1, cond=3.0, margin=0.1, fun=-20.0))
    assert agg.best_idx == 1
    assert agg.best_objective == -20.0
    assert agg.best_cond == 3.0


def test_restart_aggregator_ranks_raw_d_optimal_restarts_by_objective() -> None:
    cfg = OptimizerConfig(
        num_joints=6,
        num_harmonics=2,
        base_freq=0.2,
        duration=2.0,
        fps=50.0,
        q0=np.zeros(6),
        subsample_factor=1,
        n_monte_carlo=2,
        objective_type="raw_d_optimal",
        with_ft_offset=False,
        column_scale=False,
        ft_noise_std=(1.0,) * 6,
    )
    agg = _RestartAggregator(cfg, EarlyStopConfig(), None, "", False)

    agg.process(_make_restart_result(0, cond=1.5, margin=0.1, fun=-10.0))
    agg.process(_make_restart_result(1, cond=3.0, margin=0.1, fun=-20.0))

    assert agg.best_idx == 1
    assert agg.best_objective == -20.0
    assert agg.best_cond == 3.0
