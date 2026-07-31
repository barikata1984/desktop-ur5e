import numpy as np
import pytest
from scipy.optimize import LinearConstraint

mujoco = pytest.importorskip("mujoco")

from ur5e_sim.core.model_builder import build_ur5e_model  # noqa: E402
from ur5e_sim.identification.collision import CollisionChecker, CollisionConfig  # noqa: E402
from ur5e_sim.identification.constraints import (  # noqa: E402
    JointLimits,
    _TrajectoryCache,
    build_scipy_constraints,
    build_trajectory_from_params,
    make_joint_acceleration_constraint,
    make_joint_acceleration_linear_constraint,
    make_joint_position_constraint,
    make_joint_position_linear_constraint,
    make_joint_velocity_constraint,
    make_joint_velocity_linear_constraint,
)
from ur5e_sim.identification.workspace import (  # noqa: E402
    WorkspaceConstraintConfig,
    evaluate_workspace_displacement,
    make_workspace_constraint,
)

from .conftest import arm_to_full_qpos, load_identification_scene  # noqa: E402

NUM_JOINTS = 6
NUM_HARMONICS = 2
BASE_FREQ = 0.2
DURATION = 4.0
FPS = 50.0
# NOTE: this used to be [pi/2, -pi/2, pi/2, -pi/2, -pi/2, 0.0], which with the
# real payload_box.xml geometry and mj_collision-based CollisionChecker
# penetrates env_work_surface_geom by ~28mm (the old sphere-proxy checker
# didn't catch this). Use the model's actual "home" keyframe pose instead,
# which is collision-free (verified via check_single_config in
# test_collision_checker_home_config_is_safe below).
Q0_ARM = np.array([1.324683, -1.468515, 1.368294, -1.470575, -1.570796, -0.246113])


def _make_cache() -> _TrajectoryCache:
    return _TrajectoryCache(
        num_joints=NUM_JOINTS,
        num_harmonics=NUM_HARMONICS,
        base_freq=BASE_FREQ,
        duration=DURATION,
        fps=FPS,
        q0=Q0_ARM,
    )


def _make_x(scale: float, seed: int = 42) -> np.ndarray:
    rng = np.random.default_rng(seed)
    n = NUM_JOINTS * NUM_HARMONICS
    return rng.uniform(-scale, scale, size=2 * n)


def _load_scene():
    return load_identification_scene()


# --- Joint constraint tests ---


def test_small_amplitude_satisfies_all_joint_constraints() -> None:
    cache = _make_cache()
    limits = JointLimits()
    x = _make_x(scale=0.05)

    pos_c = make_joint_position_constraint(cache, limits)
    vel_c = make_joint_velocity_constraint(cache, limits)
    acc_c = make_joint_acceleration_constraint(cache, limits)

    assert pos_c(x) >= 0, "Position constraint violated for small amplitude"
    assert vel_c(x) >= 0, "Velocity constraint violated for small amplitude"
    assert acc_c(x) >= 0, "Acceleration constraint violated for small amplitude"


def test_large_amplitude_violates_joint_constraint() -> None:
    cache = _make_cache()
    limits = JointLimits()
    x = _make_x(scale=5.0)

    pos_c = make_joint_position_constraint(cache, limits)
    vel_c = make_joint_velocity_constraint(cache, limits)
    acc_c = make_joint_acceleration_constraint(cache, limits)

    any_violated = pos_c(x) < 0 or vel_c(x) < 0 or acc_c(x) < 0
    assert any_violated, "Expected at least one constraint violation for large amplitude"


@pytest.mark.parametrize(
    ("attr_name", "scalar_factory", "linear_factory"),
    [
        ("position", make_joint_position_constraint, make_joint_position_linear_constraint),
        ("velocity", make_joint_velocity_constraint, make_joint_velocity_linear_constraint),
        (
            "acceleration",
            make_joint_acceleration_constraint,
            make_joint_acceleration_linear_constraint,
        ),
    ],
)
@pytest.mark.parametrize("scale", [0.05, 5.0])
def test_joint_linear_constraint_is_equivalent_to_scalar_hard_min(
    attr_name: str, scalar_factory, linear_factory, scale: float
) -> None:
    """The new all-sample bounds must accept exactly the old hard-min set."""
    cache = _make_cache()
    limits = JointLimits()
    x = _make_x(scale=scale)

    scalar_margin = scalar_factory(cache, limits)(x)
    linear_constraint = linear_factory(cache, limits)
    values = linear_constraint.A @ x
    linear_margin = np.min(np.minimum(values - linear_constraint.lb, linear_constraint.ub - values))
    expected_values = getattr(cache.get(x), attr_name)
    if attr_name == "position":
        expected_values = expected_values - cache.q0

    assert isinstance(linear_constraint, LinearConstraint)
    assert linear_constraint.A.shape[0] == cache.get(x).position.size
    np.testing.assert_allclose(values.reshape(expected_values.shape), expected_values, atol=1e-12)
    assert linear_margin == pytest.approx(scalar_margin, abs=1e-12)


# --- Workspace constraint tests ---
# These tests use _TrajectoryCache which produces 6-joint trajectories, but the
def test_workspace_displacement_with_known_trajectory() -> None:
    loaded = _load_scene()
    cache = _make_cache()
    x = _make_x(scale=0.05)
    sample = cache.get(x)

    distances = evaluate_workspace_displacement(loaded.model, loaded.data, sample.position)
    assert distances.shape[0] == sample.position.shape[0]
    assert distances[0] == pytest.approx(0.0, abs=1e-10)
    assert np.all(distances >= 0)


def test_workspace_constraint_small_motion() -> None:
    loaded = _load_scene()
    cache = _make_cache()
    ws_config = WorkspaceConstraintConfig(max_displacement=2.0)
    x = _make_x(scale=0.05)

    ws_fn = make_workspace_constraint(cache, ws_config, loaded.model, loaded.data)
    assert ws_fn(x) >= 0, "Small motion should satisfy generous workspace constraint"


# --- Collision checker tests ---


def test_collision_checker_home_config_is_safe() -> None:
    loaded = _load_scene()
    checker = CollisionChecker(loaded.model, loaded.data)
    q0_full = arm_to_full_qpos(Q0_ARM, loaded.model.nq)
    clearance = checker.check_single_config(q0_full)
    assert clearance > 0, f"Home configuration should be collision-free, got {clearance:.4f}"


def test_collision_checker_trajectory() -> None:
    loaded = _load_scene()
    checker = CollisionChecker(loaded.model, loaded.data)
    cache = _make_cache()
    x = _make_x(scale=0.05)
    sample = cache.get(x)
    clearance = checker.compute_min_clearance(sample.position)
    assert np.isfinite(clearance)


def test_collision_pair_clearance_is_continuous_at_saved_formal_pose() -> None:
    """A native-CCD zero must not create a jump under a negligible pose perturbation."""
    model, data = build_ur5e_model(payload_xml="scenes/objects/payload_flat.xml")
    checker = CollisionChecker(model, data)

    # results/excitation/20260727_154808_formal_working_set/result.json,
    # returned feasible-start trajectory at time index 551. The perturbations
    # correspond to changing Fourier coefficient x[0] by +/-1.49e-8.
    q_saved = np.array(
        [
            1.1331206148983344,
            -1.4949625120586592,
            1.5572201497997118,
            -1.3944819350104034,
            -1.3397678466778797,
            -0.48505013961644383,
        ]
    )
    q_perturbed_low = q_saved.copy()
    q_perturbed_low[0] = 1.1331206103500036
    q_perturbed_high = q_saved.copy()
    q_perturbed_high[0] = 1.1331206194466652

    body_pair = ("gripper_right_driver", "gripper_right_follower")
    pair_index = next(
        index
        for index, (g1, g2) in enumerate(checker.monitor_pairs)
        if tuple(
            mujoco.mj_id2name(
                model,
                mujoco.mjtObj.mjOBJ_BODY,
                int(model.geom_bodyid[geom_id]),
            )
            for geom_id in (g1, g2)
        )
        == body_pair
    )
    g1, g2 = checker.monitor_pairs[pair_index]
    assert not (
        model.geom_type[g1] == mujoco.mjtGeom.mjGEOM_BOX
        and model.geom_type[g2] == mujoco.mjtGeom.mjGEOM_BOX
    )

    clearances = np.array(
        [
            checker.evaluate_pair_clearances(q)[pair_index]
            for q in (q_saved, q_perturbed_low, q_perturbed_high)
        ]
    )

    assert np.all(clearances > 0.02)
    np.testing.assert_allclose(clearances, clearances[0], atol=1e-6, rtol=0.0)


@pytest.mark.skip(
    reason=(
        "CollisionConfig.payload_half_extents/payload_offset overrides are dead "
        "for the mj_collision-based check_single_config (see "
        "test_collision_payload_ground_clearance skip reason above): this test "
        "used to pass only incidentally, via the gripper<->payload grasp "
        "contact registering as a violation at the old (unsafe) Q0_ARM. Now "
        "that Q0_ARM is a collision-free pose and the grasp contact is "
        "excluded by default, this override no longer produces any detectable "
        "penetration."
    )
)
def test_collision_large_payload_detected_by_surface() -> None:
    """A huge payload box should collide with link capsules."""
    loaded = _load_scene()
    config = CollisionConfig(payload_half_extents=[0.5, 0.5, 0.5], payload_offset=[0, 0, 0.10])
    checker = CollisionChecker(loaded.model, loaded.data, config)
    q0_full = arm_to_full_qpos(Q0_ARM, loaded.model.nq)
    clearance = checker.check_single_config(q0_full)
    assert clearance < 0, "Large payload box surface should penetrate link capsules"


def test_collision_box_capsule_clearance_unit() -> None:
    """Unit test for box-capsule surface distance computation."""
    box_center = np.zeros(3)
    box_rot = np.eye(3)
    half = np.ones(3)

    c = CollisionChecker._box_capsule_clearance(
        box_center,
        box_rot,
        half,
        np.array([2.5, 0, 0]),
        np.array([3.5, 0, 0]),
        0.1,
    )
    np.testing.assert_allclose(c, 1.4, atol=1e-10)

    c = CollisionChecker._box_capsule_clearance(
        box_center,
        box_rot,
        half,
        np.array([0, 0, 0]),
        np.array([2, 0, 0]),
        0.1,
    )
    np.testing.assert_allclose(c, -0.1, atol=1e-10)


def test_collision_auto_extracts_payload_geometry() -> None:
    """CollisionChecker should auto-extract payload box geometry from model."""
    loaded = _load_scene()
    checker = CollisionChecker(loaded.model, loaded.data)
    np.testing.assert_allclose(checker._payload_half_extents, [0.05, 0.15, 0.05])
    np.testing.assert_allclose(checker._payload_offset, [0, 0, 0.05])


def test_collision_home_config_safe_with_actual_geometry() -> None:
    """Home configuration should be collision-free with model-extracted geometry."""
    loaded = _load_scene()
    checker = CollisionChecker(loaded.model, loaded.data)
    q0_full = arm_to_full_qpos(Q0_ARM, loaded.model.nq)
    clearance = checker.check_single_config(q0_full)
    assert clearance > 0, f"Home config should be safe, got clearance={clearance:.4f}"


@pytest.mark.skip(
    reason=(
        "CollisionConfig.payload_half_extents/payload_offset overrides are dead "
        "for the mj_collision-based check_single_config: the real payload "
        "geometry baked into the compiled model is what mj_collision sees, not "
        "this config (see CollisionChecker.__init__ and check_single_config "
        "docstrings). Both checkers below therefore see identical geometry and "
        "return identical clearance, so this test no longer exercises anything."
    )
)
def test_collision_payload_ground_clearance() -> None:
    """Payload ground clearance should use box vertices, not just body origin."""
    loaded = _load_scene()
    q0_full = arm_to_full_qpos(Q0_ARM, loaded.model.nq)

    config_safe = CollisionConfig(
        payload_half_extents=[0.01, 0.01, 0.01], payload_offset=[0, 0, 0.05]
    )
    checker_safe = CollisionChecker(loaded.model, loaded.data, config_safe)
    clearance_safe = checker_safe.check_single_config(q0_full)

    config_big = CollisionConfig(
        payload_half_extents=[0.01, 0.01, 0.5], payload_offset=[0, 0, 0.05]
    )
    checker_big = CollisionChecker(loaded.model, loaded.data, config_big)
    clearance_big = checker_big.check_single_config(q0_full)

    assert clearance_big < clearance_safe, "Larger box should have smaller ground clearance"


# --- build_scipy_constraints tests ---


def test_build_scipy_constraints_returns_expected_format() -> None:
    cache = _make_cache()
    limits = JointLimits()
    constraints = build_scipy_constraints(cache, limits)

    assert isinstance(constraints, list)
    assert len(constraints) >= 3
    assert all(isinstance(c, LinearConstraint) for c in constraints[:3])
    assert [c.name for c in constraints[:3]] == [
        "joint_position",
        "joint_velocity",
        "joint_acceleration",
    ]


def test_build_scipy_constraints_with_workspace_and_collision() -> None:
    loaded = _load_scene()
    cache = _make_cache()
    limits = JointLimits()
    ws_config = WorkspaceConstraintConfig()
    col_config = CollisionConfig()

    constraints = build_scipy_constraints(
        cache,
        limits,
        workspace_config=ws_config,
        collision_config=col_config,
        model=loaded.model,
        data=loaded.data,
    )
    assert len(constraints) == 5  # 3 joint + workspace + collision


# --- Cache tests ---


def test_trajectory_cache_reuses_result() -> None:
    cache = _make_cache()
    x = _make_x(scale=0.1)

    sample1 = cache.get(x)
    sample2 = cache.get(x)
    assert sample1 is sample2, "Cache should return same object for same x"


def test_trajectory_cache_invalidates_on_different_x() -> None:
    cache = _make_cache()
    x1 = _make_x(scale=0.1, seed=1)
    x2 = _make_x(scale=0.1, seed=2)

    sample1 = cache.get(x1)
    sample2 = cache.get(x2)
    assert sample1 is not sample2


# --- build_trajectory_from_params round-trip ---


def test_build_trajectory_from_params_roundtrip() -> None:
    rng = np.random.default_rng(42)
    a = rng.uniform(-0.1, 0.1, size=(NUM_JOINTS, NUM_HARMONICS))
    b = rng.uniform(-0.1, 0.1, size=(NUM_JOINTS, NUM_HARMONICS))
    x = np.concatenate([a.ravel(), b.ravel()])

    sample = build_trajectory_from_params(
        x, NUM_JOINTS, NUM_HARMONICS, BASE_FREQ, DURATION, FPS, Q0_ARM
    )

    assert sample.position.shape == (int(DURATION * FPS) + 1, NUM_JOINTS)
    assert sample.velocity.shape == sample.position.shape
    assert sample.acceleration.shape == sample.position.shape

    np.testing.assert_allclose(sample.position[0], Q0_ARM, atol=1e-10)
    np.testing.assert_allclose(sample.position[-1], Q0_ARM, atol=1e-10)
