"""Behaviour contract of the excitation objectives (openspec: excitation-objective).

Each test below names the delta-spec scenario it pins; the scenario names are the
headings of ``openspec/changes/align-d-opt-objective/specs/excitation-objective/spec.md``.
"""

from __future__ import annotations

import numpy as np
import pytest
import yaml

mujoco = pytest.importorskip("mujoco")

from ur5e_sim.identification.constraints import _TrajectoryCache  # noqa: E402
from ur5e_sim.identification.mpc.metrics import gravity_direction_spread  # noqa: E402
from ur5e_sim.identification.objective import (  # noqa: E402
    FT300S_NOISE_STD,
    apply_noise_weights,
    condition_number_objective,
    d_optimal_objective,
    evaluate_information_metrics,
    marginalized_information_matrix,
    raw_d_optimal_value,
)
from ur5e_sim.identification.optimizer import (  # noqa: E402
    ExcitationOptimizer,
    OptimizerConfig,
    _execute_restart,
    _make_objective,
)
from ur5e_sim.identification.regressor import compute_stacked_body_regressor  # noqa: E402

from .conftest import load_identification_scene  # noqa: E402

NUM_JOINTS = 6
NUM_HARMONICS = 2
BASE_FREQ = 0.2
DURATION = 4.0
FPS = 50.0
SUBSAMPLE = 5
Q0 = np.array([np.pi / 2, -np.pi / 2, np.pi / 2, -np.pi / 2, -np.pi / 2, 0.0])
BODY_NAME = "payload_box_mount"
FT_SITE_NAME = "ft300s_ft_sensor"
UNIFORM_NOISE_STD = (1.0, 1.0, 1.0, 1.0, 1.0, 1.0)


def _make_cache(duration: float = DURATION) -> _TrajectoryCache:
    return _TrajectoryCache(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=duration,
        fps=FPS,
        q0=Q0,
    )


def _make_x(scale: float = 0.05, seed: int = 42) -> np.ndarray:
    rng = np.random.default_rng(seed)
    return rng.uniform(-scale, scale, size=2 * NUM_JOINTS * NUM_HARMONICS)


def _single_joint_x(joint: int, amplitude: float, seed: int = 3, base: float = 0.02) -> np.ndarray:
    """Small generic excitation with one dominant joint (drives payload posture change)."""
    rng = np.random.default_rng(seed)
    a = rng.uniform(-base, base, size=(NUM_JOINTS, NUM_HARMONICS))
    b = rng.uniform(-base, base, size=(NUM_JOINTS, NUM_HARMONICS))
    a[joint, 0] += amplitude
    b[joint, 1] += amplitude
    return np.concatenate([a.ravel(), b.ravel()])


def _stacked(loaded, cache: _TrajectoryCache, x: np.ndarray, with_ft_offset: bool) -> np.ndarray:
    sample = cache.get(x)
    return compute_stacked_body_regressor(
        loaded.model,
        loaded.data,
        sample.position,
        sample.velocity,
        sample.acceleration,
        BODY_NAME,
        subsample_factor=SUBSAMPLE,
        with_ft_offset=with_ft_offset,
        site_name=FT_SITE_NAME,
    )


def _ds_objective(
    loaded,
    cache: _TrajectoryCache,
    x: np.ndarray,
    *,
    with_ft_offset: bool = True,
    noise_std: tuple[float, ...] = FT300S_NOISE_STD,
) -> float:
    return d_optimal_objective(
        x,
        cache,
        loaded.model,
        loaded.data,
        BODY_NAME,
        SUBSAMPLE,
        with_ft_offset=with_ft_offset,
        noise_std=noise_std,
        site_name=FT_SITE_NAME,
    )


def _reference_condition_number(stacked: np.ndarray, column_scale: bool) -> float:
    """Replica of the pre-change condition-number path (SVD on the column-scaled matrix)."""
    matrix = np.asarray(stacked, dtype=np.float64)
    if column_scale:
        norms = np.maximum(np.linalg.norm(matrix, axis=0), 1e-30)
        matrix = matrix / norms
    singular_values = np.linalg.svd(matrix, compute_uv=False)
    if singular_values[-1] < 1e-12:
        return float("inf")
    return float(singular_values[0] / singular_values[-1])


def _raw_config(**overrides) -> OptimizerConfig:
    values = {
        "num_joints": NUM_JOINTS,
        "num_harmonics": NUM_HARMONICS,
        "base_freq": BASE_FREQ,
        "duration": DURATION,
        "fps": FPS,
        "q0": Q0,
        "subsample_factor": 1,
        "objective_type": "raw_d_optimal",
        "with_ft_offset": False,
        "column_scale": False,
        "ft_noise_std": UNIFORM_NOISE_STD,
    }
    values.update(overrides)
    return OptimizerConfig(**values)


# --- Requirement: raw D-optimality 目的の定義 ---


def test_scenario_raw_d_opt_matches_direct_logdet() -> None:
    """Scenario: 直接計算との一致."""
    rng = np.random.default_rng(20260830)
    stacked = rng.normal(size=(120, 10))
    sign, direct_logdet = np.linalg.slogdet(stacked.T @ stacked)
    assert sign > 0
    assert raw_d_optimal_value(stacked) == pytest.approx(-direct_logdet, rel=1e-12)


def test_scenario_raw_d_opt_degenerate_regressor_returns_inf() -> None:
    """Scenario: 縮退 regressor."""
    assert raw_d_optimal_value(np.zeros((60, 10))) == float("inf")


def test_scenario_raw_d_opt_uses_same_clean_regressor_for_objective_and_condition() -> None:
    loaded = load_identification_scene()
    cache = _make_cache()
    cfg = _raw_config()
    objective, latest_obj, latest_cond = _make_objective(cfg, cache, loaded.model, loaded.data)
    x = _make_x()

    value = objective(x)
    sample = cache.get(x)
    stacked = compute_stacked_body_regressor(
        loaded.model,
        loaded.data,
        sample.position,
        sample.velocity,
        sample.acceleration,
        BODY_NAME,
        subsample_factor=1,
        with_ft_offset=False,
        site_name=FT_SITE_NAME,
    )
    assert value == pytest.approx(raw_d_optimal_value(stacked), rel=1e-12)
    assert latest_obj[0] == value
    assert latest_cond[0] == pytest.approx(_reference_condition_number(stacked, False))


@pytest.mark.parametrize(
    ("overrides", "message"),
    [
        ({"with_ft_offset": True}, "with_ft_offset=False"),
        ({"subsample_factor": 2}, "subsample_factor=1"),
        ({"column_scale": True}, "column_scale=False"),
        ({"ft_noise_std": FT300S_NOISE_STD}, "identity noise weights"),
    ],
)
def test_scenario_raw_d_opt_rejects_incompatible_settings(overrides, message) -> None:
    """Scenario: 非互換設定の拒否."""
    with pytest.raises(ValueError, match=message):
        _raw_config(**overrides)


# Condition numbers of the fixed case below, recorded from the pre-change
# implementation (git HEAD of feat/align-d-opt-objective before this change),
# keyed by (with_ft_offset, column_scale).
_PRE_CHANGE_CONDITION_NUMBERS = {
    (False, False): 216.4999093603717,
    (False, True): 4.6088475247114875,
    (True, False): 271.0788824366849,
    (True, True): 61.408755312274515,
}


# --- Requirement: Ds-optimality 目的の定義 ---


def test_scenario_weighted_and_unweighted_objectives_differ() -> None:
    """Scenario: 重み付きと重みなしの区別."""
    loaded = load_identification_scene()
    cache = _make_cache()
    x = _make_x()

    weighted = _ds_objective(loaded, cache, x)
    uniform = _ds_objective(loaded, cache, x, noise_std=UNIFORM_NOISE_STD)
    assert np.isfinite(weighted) and np.isfinite(uniform)
    assert weighted != uniform

    # Per-axis weighting is 1/sigma on the matching rows: the regressor stacks the
    # moment rows first, so the torque sigmas must hit rows 0..2 of each block.
    block = np.eye(6)
    np.testing.assert_allclose(
        np.diag(apply_noise_weights(block, FT300S_NOISE_STD)),
        [1 / 0.005, 1 / 0.005, 1 / 0.003, 1 / 0.1, 1 / 0.1, 1 / 0.1],
    )

    # Torque rows carry the smaller noise, so their share of the information grows.
    stacked = _stacked(loaded, cache, x, with_ft_offset=True)
    torque_mask = np.tile(np.array([True] * 3 + [False] * 3), stacked.shape[0] // 6)

    def torque_share(noise_std: tuple[float, ...]) -> float:
        rows = apply_noise_weights(stacked, noise_std)
        return float(np.sum(rows[torque_mask] ** 2) / np.sum(rows**2))

    assert torque_share(FT300S_NOISE_STD) > torque_share(UNIFORM_NOISE_STD)


def test_scenario_marginalization_favors_posture_varying_trajectory() -> None:
    """Scenario: オフセット周辺化の効果."""
    loaded = load_identification_scene()
    cache = _make_cache()
    # Joint 0 rotates about the world vertical, so gravity stays fixed in the payload
    # frame; joint 1 sweeps it. Both trajectories share amplitude and base excitation.
    x_poor_posture = _single_joint_x(joint=0, amplitude=0.6)
    x_rich_posture = _single_joint_x(joint=1, amplitude=0.6)

    poor_spread = gravity_direction_spread(
        loaded.model, loaded.data, cache.get(x_poor_posture).position, BODY_NAME, SUBSAMPLE
    )
    rich_spread = gravity_direction_spread(
        loaded.model, loaded.data, cache.get(x_rich_posture).position, BODY_NAME, SUBSAMPLE
    )
    assert poor_spread < 0.1 < rich_spread

    poor_marginalized = _ds_objective(loaded, cache, x_poor_posture)
    rich_marginalized = _ds_objective(loaded, cache, x_rich_posture)
    assert rich_marginalized < poor_marginalized

    # The preference is stronger than without offset columns, i.e. it comes from the
    # marginalization rather than from the raw excitation level.
    poor_plain = _ds_objective(loaded, cache, x_poor_posture, with_ft_offset=False)
    rich_plain = _ds_objective(loaded, cache, x_rich_posture, with_ft_offset=False)
    assert poor_marginalized - rich_marginalized > poor_plain - rich_plain


def test_logdet_identity_matches_explicit_schur_complement() -> None:
    """Requirement: 周辺化は logdet(I) - logdet(I_nn) で評価する (task 3.2)."""
    loaded = load_identification_scene()
    cache = _make_cache()
    x = _make_x()
    stacked = _stacked(loaded, cache, x, with_ft_offset=True)

    schur = marginalized_information_matrix(stacked, with_ft_offset=True)
    sign, schur_logdet = np.linalg.slogdet(schur)
    assert sign > 0

    identity_logdet = -_ds_objective(loaded, cache, x)
    np.testing.assert_allclose(identity_logdet, schur_logdet, rtol=1e-9)


# --- Requirement: D-opt 目的での振幅情報の保持 ---


def test_scenario_objective_decreases_monotonically_with_amplitude() -> None:
    """Scenario: 振幅への単調性."""
    loaded = load_identification_scene()
    cache = _make_cache()
    x = _make_x()

    values = [_ds_objective(loaded, cache, scale * x) for scale in (0.25, 0.5, 1.0, 2.0, 4.0)]
    assert all(np.isfinite(values))
    assert np.all(np.diff(values) < 0.0)


def test_scenario_condition_number_objective_matches_pre_change_implementation() -> None:
    """Scenario: 条件数目的の後方互換."""
    loaded = load_identification_scene()
    cache = _make_cache()
    x = _make_x()

    for (with_ft_offset, column_scale), expected in _PRE_CHANGE_CONDITION_NUMBERS.items():
        value = condition_number_objective(
            x,
            cache,
            loaded.model,
            loaded.data,
            BODY_NAME,
            SUBSAMPLE,
            with_ft_offset=with_ft_offset,
            column_scale=column_scale,
            site_name=FT_SITE_NAME,
        )
        reference = _reference_condition_number(
            _stacked(loaded, cache, x, with_ft_offset=with_ft_offset), column_scale
        )
        assert value == pytest.approx(reference, rel=1e-12)
        assert value == pytest.approx(expected, rel=1e-12)


# --- Requirement: ほぼ特異な情報行列の扱い ---


def test_scenario_degenerate_trajectory_returns_non_finite_objective() -> None:
    """Scenario: 縮退軌道の評価."""
    loaded = load_identification_scene()
    cache = _make_cache()

    degenerate = _ds_objective(loaded, cache, np.zeros(2 * NUM_JOINTS * NUM_HARMONICS))
    excited = _ds_objective(loaded, cache, _make_x())

    assert degenerate == float("inf")
    assert excited < degenerate


# --- Requirement: 目的値の一貫性 ---


def test_scenario_d_optimal_incumbent_uses_marginalized_logdet() -> None:
    """Scenario: D-opt での incumbent 更新."""
    loaded = load_identification_scene()
    cfg = OptimizerConfig(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=2.0,
        fps=FPS,
        q0=Q0,
        subsample_factor=10,
        max_iter_per_start=2,
        objective_type="d_optimal",
        with_ft_offset=True,
        use_best_feasible_incumbent=True,
    )
    optimizer = ExcitationOptimizer(cfg, loaded.model, loaded.data)
    cache, constraints = optimizer._build_cache_and_constraints()
    x0 = optimizer._generate_random_x0(np.random.default_rng(7))

    restart = _execute_restart(x0, 0, cfg, cache, constraints, None, loaded.model, loaded.data)

    assert restart.feasible
    assert restart.incumbent_updates >= 1
    expected = d_optimal_objective(
        restart.x,
        cache,
        loaded.model,
        loaded.data,
        BODY_NAME,
        cfg.subsample_factor,
        with_ft_offset=True,
        noise_std=cfg.ft_noise_std,
        site_name=FT_SITE_NAME,
    )
    assert restart.fun == pytest.approx(expected, rel=1e-12)
    assert restart.fun < 0.0  # -logdet(I_s), not a condition number
    assert restart.condition_number != restart.fun


# --- Requirement: 条件数目的との A/B 比較可能性 ---


def _ab_config(objective_type: str) -> OptimizerConfig:
    return OptimizerConfig(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=2.0,
        fps=FPS,
        q0=Q0,
        subsample_factor=10,
        n_monte_carlo=1,
        max_iter_per_start=2,
        objective_type=objective_type,
        with_ft_offset=True,
        seed=5,
    )


def test_scenario_both_objectives_record_comparable_information_metrics() -> None:
    """Scenario: 同一条件での比較."""
    loaded = load_identification_scene()
    results = {}
    for objective_type in ("condition_number", "d_optimal"):
        cfg = _ab_config(objective_type)
        results[objective_type] = ExcitationOptimizer(cfg, loaded.model, loaded.data).optimize()

    expected_keys = {"lambda_min", "trace_inverse", "logdet"}
    for objective_type, result in results.items():
        cfg = _ab_config(objective_type)
        cache = _TrajectoryCache(
            num_joints=cfg.num_joints,
            num_harmonics=cfg.num_harmonics,
            base_freq=cfg.base_freq,
            duration=cfg.duration,
            fps=cfg.fps,
            q0=Q0,
        )
        metrics = result.information_metrics
        assert set(metrics) == expected_keys
        assert all(np.isfinite(value) for value in metrics.values())
        recomputed = evaluate_information_metrics(
            result.x_opt,
            cache,
            loaded.model,
            loaded.data,
            BODY_NAME,
            cfg.subsample_factor,
            with_ft_offset=True,
            noise_std=cfg.ft_noise_std,
            site_name=FT_SITE_NAME,
        )
        for key in expected_keys:
            assert metrics[key] == pytest.approx(recomputed[key], rel=1e-12)

    # Same definition on both sides, so the metrics are directly comparable, and the
    # D-opt run's objective is exactly the negated logdet it reports.
    d_result = results["d_optimal"]
    assert d_result.objective_value == pytest.approx(-d_result.information_metrics["logdet"])
    assert results["condition_number"].objective_value == pytest.approx(
        results["condition_number"].condition_number
    )


def test_scenario_default_settings_keep_condition_number_objective() -> None:
    """Scenario: 既定設定の不変."""
    assert OptimizerConfig().objective_type == "condition_number"

    with open("configs/identification_default.yaml") as f:
        yaml_defaults = yaml.safe_load(f)
    assert yaml_defaults["optimizer"]["objective"] == "condition_number"
    assert yaml_defaults["optimizer"]["ft_noise_std"] == list(FT300S_NOISE_STD)

    loaded = load_identification_scene()
    cache = _make_cache()
    cfg = OptimizerConfig(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=DURATION,
        fps=FPS,
        q0=Q0,
        subsample_factor=SUBSAMPLE,
    )
    objective, _, _ = _make_objective(cfg, cache, loaded.model, loaded.data)
    # Default config: column-scaled condition number without FT offset columns.
    assert objective(_make_x()) == pytest.approx(
        _PRE_CHANGE_CONDITION_NUMBERS[(False, True)], rel=1e-12
    )
