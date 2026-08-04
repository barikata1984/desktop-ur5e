"""Regression tests for the EE linear-velocity evaluation used by the velocity constraint."""

import numpy as np
import pytest

mujoco = pytest.importorskip("mujoco")

from ur5e_sim.core import names  # noqa: E402
from ur5e_sim.core.env import get_named_object_id  # noqa: E402
from ur5e_sim.identification.workspace import (  # noqa: E402
    _evaluate_ee_linear_velocity,
    _material_speed_probe_points,
    check_material_point_speed_limit,
    evaluate_material_point_speeds,
)

from .conftest import (  # noqa: E402
    arm_to_full_qpos,
    arm_to_full_qvel,
    load_identification_scene,
)

NUM_JOINTS = 6
# Home keyframe pose of the identification scene (same pose used in the
# constraint tests); the sine trajectory below swings well away from it.
Q0_ARM = np.array([1.324683, -1.468515, 1.368294, -1.470575, -1.570796, -0.246113])
AMPLITUDE = np.array([0.8, 0.5, 0.9, 0.7, 0.6, 1.0])
OMEGA = np.array([1.1, 0.7, 1.3, 0.9, 1.5, 0.5])
PHASE = np.array([0.0, 0.3, 0.7, 1.1, 1.9, 2.4])


def _sine_trajectory(times: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Smooth analytic joint trajectory (q, dq) sweeping far from the home pose."""
    phase = OMEGA[None, :] * times[:, None] + PHASE[None, :]
    q = Q0_ARM[None, :] + AMPLITUDE[None, :] * np.sin(phase)
    dq = AMPLITUDE[None, :] * OMEGA[None, :] * np.cos(phase)
    return q, dq


@pytest.mark.parametrize("site_name", [names.EE_SITE, names.FT_SITE])
def test_ee_linear_velocity_matches_mj_object_velocity(site_name: str) -> None:
    loaded = load_identification_scene()
    model, data = loaded.model, loaded.data
    site_id = get_named_object_id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
    assert site_id is not None

    times = np.linspace(0.0, 4.0, 41)
    q, dq = _sine_trajectory(times)
    speeds = _evaluate_ee_linear_velocity(model, data, q, dq, site_name)

    reference = np.zeros(times.size)
    velocity = np.zeros(6, dtype=np.float64)
    for i in range(times.size):
        data.qpos[:] = arm_to_full_qpos(q[i])
        data.qvel[:] = arm_to_full_qvel(dq[i])
        mujoco.mj_kinematics(model, data)
        mujoco.mj_comPos(model, data)
        mujoco.mj_comVel(model, data)
        mujoco.mj_objectVelocity(model, data, mujoco.mjtObj.mjOBJ_SITE, site_id, velocity, 0)
        reference[i] = np.linalg.norm(velocity[3:])

    assert np.max(np.abs(speeds - reference)) < 1e-10


def test_ee_linear_velocity_matches_finite_difference() -> None:
    loaded = load_identification_scene()
    model, data = loaded.model, loaded.data
    site_id = get_named_object_id(model, mujoco.mjtObj.mjOBJ_SITE, names.FT_SITE)
    assert site_id is not None

    times = np.linspace(0.0, 4.0, 41)
    q, dq = _sine_trajectory(times)
    speeds = _evaluate_ee_linear_velocity(model, data, q, dq, names.FT_SITE)

    # Central difference of the site position around each sample time.
    h = 1e-5
    q_minus, _ = _sine_trajectory(times - h)
    q_plus, _ = _sine_trajectory(times + h)

    def site_positions(q_traj: np.ndarray) -> np.ndarray:
        out = np.zeros((q_traj.shape[0], 3))
        for i in range(q_traj.shape[0]):
            data.qpos[:] = arm_to_full_qpos(q_traj[i])
            mujoco.mj_kinematics(model, data)
            out[i] = data.site_xpos[site_id]
        return out

    numeric = np.linalg.norm((site_positions(q_plus) - site_positions(q_minus)) / (2.0 * h), axis=1)

    assert np.max(np.abs(speeds - numeric)) < 1e-3


def test_missing_com_pos_underestimates_speed_away_from_home() -> None:
    """The pre-fix code path (no mj_comPos in the loop) is measurably wrong."""
    loaded = load_identification_scene()
    model, data = loaded.model, loaded.data
    site_id = get_named_object_id(model, mujoco.mjtObj.mjOBJ_SITE, names.FT_SITE)
    assert site_id is not None

    times = np.linspace(0.0, 4.0, 41)
    q, dq = _sine_trajectory(times)
    correct = _evaluate_ee_linear_velocity(model, data, q, dq, names.FT_SITE)

    # Reproduce the old behaviour: subtree COMs frozen at the home pose.
    mujoco.mj_resetDataKeyframe(model, data, 0)
    mujoco.mj_forward(model, data)
    jacp = np.zeros((3, model.nv), dtype=np.float64)
    stale = np.zeros(times.size)
    for i in range(times.size):
        data.qpos[:] = arm_to_full_qpos(q[i])
        mujoco.mj_kinematics(model, data)
        jacp[:] = 0.0
        mujoco.mj_jacSite(model, data, jacp, None, site_id)
        stale[i] = np.linalg.norm(jacp @ arm_to_full_qvel(dq[i]))

    relative_error = np.abs(stale - correct) / correct
    assert np.max(relative_error) > 0.1


# --- Material-point speed gate ---


def test_material_point_speeds_match_rigid_rotation_about_base_axis() -> None:
    """Pure shoulder-pan rotation: every probed point must move at omega * radius."""
    loaded = load_identification_scene()
    model, data = loaded.model, loaded.data
    omega = 1.7

    q = Q0_ARM[None, :].copy()
    dq = np.zeros((1, NUM_JOINTS))
    dq[0, 0] = omega

    speeds, labels = evaluate_material_point_speeds(model, data, q, dq)
    assert speeds.shape == (1, 9)
    assert labels[-1] == names.EE_SITE

    # Hand computation: the only moving joint is a revolute joint, so a material
    # point at x moves at |omega| * ||axis x (x - anchor)||.
    joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, names.ARM_JOINTS[0])
    data.qpos[:] = arm_to_full_qpos(Q0_ARM)
    mujoco.mj_kinematics(model, data)
    anchor = data.xanchor[joint_id].copy()
    axis = data.xaxis[joint_id].copy()

    expected = np.zeros(len(labels))
    for j, (_, body_id, local) in enumerate(_material_speed_probe_points(model)):
        world = data.xpos[body_id] + data.xmat[body_id].reshape(3, 3) @ local
        expected[j] = abs(omega) * np.linalg.norm(np.cross(axis, world - anchor))

    assert np.max(np.abs(speeds[0] - expected)) < 1e-12
    assert np.min(expected) > 0.1, "probe points should be well off the rotation axis"


def test_material_point_speeds_agree_with_ee_site_evaluation() -> None:
    loaded = load_identification_scene()
    model, data = loaded.model, loaded.data

    times = np.linspace(0.0, 4.0, 41)
    q, dq = _sine_trajectory(times)

    speeds, labels = evaluate_material_point_speeds(model, data, q, dq)
    site_column = speeds[:, labels.index(names.EE_SITE)]
    reference = _evaluate_ee_linear_velocity(model, data, q, dq, names.EE_SITE)

    assert np.max(np.abs(site_column - reference)) < 1e-12


def test_material_point_speed_limit_report_pass_and_fail() -> None:
    loaded = load_identification_scene()
    model, data = loaded.model, loaded.data

    times = np.linspace(0.0, 4.0, 41)
    q, dq = _sine_trajectory(times)

    generous = check_material_point_speed_limit(model, data, q, dq, limit=1.0e3)
    assert generous.passed
    assert generous.max_speed == pytest.approx(float(np.max(generous.speeds)))
    worst_column = generous.labels.index(generous.worst_label)
    assert generous.speeds[generous.worst_time_index, worst_column] == pytest.approx(
        generous.max_speed
    )

    tight = check_material_point_speed_limit(model, data, q, dq, limit=generous.max_speed * 0.5)
    assert not tight.passed
    assert tight.max_speed == pytest.approx(generous.max_speed)
    assert tight.to_dict()["max_speed_per_point"][tight.worst_label] == pytest.approx(
        tight.max_speed
    )
