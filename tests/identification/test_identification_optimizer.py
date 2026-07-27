import tempfile
from pathlib import Path

import numpy as np
import pytest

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
    _is_better_restart,
    _RestartAggregator,
    _RestartResult,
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
    assert cfg.objective_type == "d_optimal"
    assert cfg.optimizer_method == "SLSQP"
    assert cfg.ftol == 1e-6
    assert cfg.seed == 42
    assert cfg.joint_limits is not None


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
    for k in range(nh):
        expected_scale = 0.3 / (k + 1)
        a_block = x0[k * nj : (k + 1) * nj]
        b_block = x0[nj * nh + k * nj : nj * nh + (k + 1) * nj]
        assert np.all(np.abs(a_block) <= expected_scale + 1e-15)
        assert np.all(np.abs(b_block) <= expected_scale + 1e-15)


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


# --- JSON round-trip tests ---


def test_save_load_json_roundtrip() -> None:
    cfg = OptimizerConfig(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=DURATION,
        fps=FPS,
        q0=Q0,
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
    assert loaded.config.num_joints == original.config.num_joints
    assert loaded.config.num_harmonics == original.config.num_harmonics
    assert loaded.config.base_freq == original.config.base_freq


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
    """Pin the deterministic numeric path for the current constraint formulation."""
    loaded = _load_scene()
    cfg = _snapshot_config()
    opt = ExcitationOptimizer(cfg, loaded.model, loaded.data)
    result = opt.optimize()

    expected_x = [
        0.1983602136540855,
        -0.07410483797538676,
        0.08897004754264036,
        0.2325750528634335,
        -0.14414868094365366,
        -0.10074189197886609,
        0.11157283142839422,
        0.03329260743606633,
        -0.08474892067163903,
        -0.08388207315979088,
        -0.28312103875487454,
        0.1386993728131478,
        0.060736620019452105,
        0.09647354273746736,
        0.11802587649955322,
        -0.033605368903287525,
        -0.2731905957534494,
        -0.19744058774618173,
        -0.03988285471938413,
        -0.13943230472971735,
        -0.10964523632084487,
        -0.06659128704788543,
        -0.08842232931216296,
        -0.18497385281022127,
    ]
    np.testing.assert_allclose(result.x_opt, expected_x, rtol=1e-10)
    np.testing.assert_allclose(result.condition_number, 1.7664167710494632, rtol=1e-10)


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
    }
    assert set(iter_logs[0].keys()) == expected_keys


def _make_restart_result(restart_index: int, cond: float, margin: float) -> _RestartResult:
    return _RestartResult(
        restart_index=restart_index,
        x=np.full(4, float(restart_index)),
        fun=cond,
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
        infeasible_low_cond, best_feasible=True, best_cond=2.2, best_margin=0.001
    )
    assert _is_better_restart(
        feasible_higher_cond, best_feasible=False, best_cond=1.8, best_margin=-4.3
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
