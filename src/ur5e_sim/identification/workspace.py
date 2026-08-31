from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass

import mujoco
import numpy as np

from ur5e_sim.core import names
from ur5e_sim.core.env import get_named_object_id
from ur5e_sim.core.layout import DofLayout
from ur5e_sim.identification.constraints import _TrajectoryCache


@dataclass(frozen=True)
class WorkspaceConstraintConfig:
    max_displacement: float = 0.5
    box_lower: np.ndarray | None = None
    box_upper: np.ndarray | None = None
    safety_margin: float = 0.01


@dataclass(frozen=True)
class EeVelocityConfig:
    """End-effector linear velocity limit.

    ``site_name`` is the site whose linear speed is limited, and is deliberately
    separate from the site the regressor/FT-offset estimation is expressed about
    (``names.FT_SITE``, the force-sensor measurement frame). The speed limit
    stands in for the controller's Tool Speed safety function, which watches the
    tool flange -- ``names.EE_SITE`` -- so that is the default here. Replay of
    hardware logs showed ``names.FT_SITE`` understates the flange speed by ~3.3%.
    """

    max_linear_velocity: float = 0.25  # m/s
    site_name: str = names.EE_SITE


def _evaluate_workspace_positions(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_trajectory: np.ndarray,
    site_name: str = names.EE_SITE,
) -> np.ndarray:
    """Return EE positions (n_steps, 3) for each timestep."""
    site_id = get_named_object_id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
    if site_id is None:
        raise ValueError(f"Unknown site: {site_name}")

    layout = DofLayout.from_model(model)
    q_full = (
        layout.to_full_qpos(q_trajectory) if q_trajectory.shape[-1] < model.nq else q_trajectory
    )

    n_steps = q_trajectory.shape[0]
    positions = np.zeros((n_steps, 3), dtype=np.float64)

    for i in range(n_steps):
        data.qpos[:] = q_full[i]
        mujoco.mj_kinematics(model, data)
        positions[i] = data.site_xpos[site_id].copy()

    return positions


def evaluate_workspace_displacement(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_trajectory: np.ndarray,
    site_name: str = names.EE_SITE,
) -> np.ndarray:
    """Compute EE displacement from initial position for each timestep."""
    positions = _evaluate_workspace_positions(model, data, q_trajectory, site_name)
    initial_pos = positions[0]
    return np.linalg.norm(positions - initial_pos, axis=1)


def make_workspace_constraint(
    cache: _TrajectoryCache,
    workspace_config: WorkspaceConstraintConfig,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    site_name: str = names.EE_SITE,
) -> Callable[[np.ndarray], float]:
    """Return f(x)->float >= 0 iff EE stays within max displacement."""

    def constraint(x: np.ndarray) -> float:
        sample = cache.get(x)
        distances = evaluate_workspace_displacement(model, data, sample.position, site_name)
        return float(
            workspace_config.max_displacement - np.max(distances) - workspace_config.safety_margin
        )

    return constraint


def make_box_workspace_constraint(
    cache: _TrajectoryCache,
    workspace_config: WorkspaceConstraintConfig,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    site_name: str = names.EE_SITE,
) -> Callable[[np.ndarray], float]:
    """Return f(x)->float >= 0 iff EE stays within box bounds."""
    # Hoist static array conversions out of the hot loop
    lower = (
        np.asarray(workspace_config.box_lower, dtype=np.float64)
        if workspace_config.box_lower is not None
        else None
    )
    upper = (
        np.asarray(workspace_config.box_upper, dtype=np.float64)
        if workspace_config.box_upper is not None
        else None
    )
    margin = workspace_config.safety_margin

    def constraint(x: np.ndarray) -> float:
        sample = cache.get(x)
        positions = _evaluate_workspace_positions(model, data, sample.position, site_name)
        return _compute_box_margin(positions, lower, upper, margin)

    return constraint


def _box_vertices(half_extents: np.ndarray, offset: np.ndarray) -> np.ndarray:
    """Return 8 vertices of an axis-aligned box in local frame (8, 3)."""
    signs = np.array(
        [
            [-1, -1, -1],
            [-1, -1, 1],
            [-1, 1, -1],
            [-1, 1, 1],
            [1, -1, -1],
            [1, -1, 1],
            [1, 1, -1],
            [1, 1, 1],
        ],
        dtype=np.float64,
    )
    return signs * half_extents + offset


def _box_surface_points(half_extents: np.ndarray, offset: np.ndarray) -> np.ndarray:
    """Return 26 surface sample points of a box: 8 vertices + 12 edge midpoints + 6 face centers."""
    coords = np.array([-1.0, 0.0, 1.0])
    grid = np.array(np.meshgrid(coords, coords, coords)).T.reshape(-1, 3)
    # Remove the interior point (0, 0, 0)
    mask = np.any(grid != 0.0, axis=1)
    surface = grid[mask]  # (26, 3)
    return surface * half_extents + offset


def find_payload_constraint_geom(
    model: mujoco.MjModel,
    body_name: str,
    preferred_geom: str = names.PAYLOAD_GEOM,
) -> int:
    """Return the geom id of the box used for payload workspace/collision constraints.

    Searches the subtree rooted at `body_name` (the body and all its descendants),
    so the geom may live on a nested child body. If a geom named `preferred_geom`
    exists in the subtree it is chosen; otherwise the first box geom is used.
    """
    root_id = get_named_object_id(model, mujoco.mjtObj.mjOBJ_BODY, body_name)
    if root_id is None:
        raise ValueError(f"Unknown body: {body_name}")

    def in_subtree(bid: int) -> bool:
        while bid != 0:
            if bid == root_id:
                return True
            bid = int(model.body_parentid[bid])
        return root_id == 0

    first_box: int | None = None
    for gi in range(model.ngeom):
        if model.geom_type[gi] != mujoco.mjtGeom.mjGEOM_BOX:
            continue
        if not in_subtree(int(model.geom_bodyid[gi])):
            continue
        if mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gi) == preferred_geom:
            return gi
        if first_box is None:
            first_box = gi

    if first_box is None:
        raise ValueError(f"No box geom found in subtree of body: {body_name}")
    return first_box


def _evaluate_payload_surface_points(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_trajectory: np.ndarray,
    body_name: str,
) -> np.ndarray:
    """Return payload geom surface sample positions (n_steps, 26, 3) in world frame.

    Samples 26 points on the box surface: 8 vertices, 12 edge midpoints, 6 face centers.
    The box geom is resolved from the subtree of `body_name` (preferring the red
    payload block).  Points are sampled in the geom's own frame and transformed by
    ``data.geom_xpos``/``geom_xmat``, so a geom whose frame is rotated relative to
    its parent body (as in scenes/objects/payload_flat.xml) is handled correctly.
    """
    geom_id = find_payload_constraint_geom(model, body_name)

    half_extents = model.geom_size[geom_id].copy()
    local_points = _box_surface_points(half_extents, np.zeros(3))  # (26, 3), geom frame
    n_points = local_points.shape[0]

    layout = DofLayout.from_model(model)
    q_full = (
        layout.to_full_qpos(q_trajectory) if q_trajectory.shape[-1] < model.nq else q_trajectory
    )

    n_steps = q_trajectory.shape[0]
    world_points = np.zeros((n_steps, n_points, 3), dtype=np.float64)

    for i in range(n_steps):
        data.qpos[:] = q_full[i]
        mujoco.mj_kinematics(model, data)
        geom_pos = data.geom_xpos[geom_id]
        geom_rot = data.geom_xmat[geom_id].reshape(3, 3)
        world_points[i] = (geom_rot @ local_points.T).T + geom_pos

    return world_points


def _compute_box_margin(
    points: np.ndarray,
    lower: np.ndarray | None,
    upper: np.ndarray | None,
    safety_margin: float,
) -> float:
    """Compute minimum margin of points (N, 3) against optional box bounds."""
    margins: list[float] = []
    if lower is not None:
        margins.append(float(np.min(points - lower)) - safety_margin)
    if upper is not None:
        margins.append(float(np.min(upper - points)) - safety_margin)
    if not margins:
        return 0.0
    return float(np.min(margins))


def evaluate_payload_workspace_margins(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_trajectory: np.ndarray,
    workspace_config: WorkspaceConstraintConfig,
    body_name: str = names.PAYLOAD_BODY,
) -> np.ndarray:
    """Return signed margins for every time, surface point, and active box face.

    The last axis is ordered as lower-x/y/z followed by upper-x/y/z. Missing
    lower or upper bounds simply omit those three faces. Every returned value
    is in metres and is feasible when non-negative.
    """
    points = _evaluate_payload_surface_points(model, data, q_trajectory, body_name)
    return _payload_workspace_margins_from_points(points, workspace_config)


def _payload_workspace_margins_from_points(
    points: np.ndarray,
    workspace_config: WorkspaceConstraintConfig,
) -> np.ndarray:
    """Return all active box-face margins for world points ending in XYZ."""
    margins: list[np.ndarray] = []
    safety_margin = workspace_config.safety_margin
    if workspace_config.box_lower is not None:
        lower = np.asarray(workspace_config.box_lower, dtype=np.float64)
        margins.append(points - lower - safety_margin)
    if workspace_config.box_upper is not None:
        upper = np.asarray(workspace_config.box_upper, dtype=np.float64)
        margins.append(upper - points - safety_margin)
    if not margins:
        return np.empty((*points.shape[:-1], 0), dtype=np.float64)
    return np.concatenate(margins, axis=-1)


def evaluate_selected_payload_workspace_margins(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_trajectory: np.ndarray,
    workspace_config: WorkspaceConstraintConfig,
    keys: Sequence[tuple[int, int, int]],
    body_name: str = names.PAYLOAD_BODY,
) -> np.ndarray:
    """Return payload margins for selected ``(time, point, face)`` keys in order."""
    selected = [tuple(map(int, key)) for key in keys]
    if not selected:
        return np.empty(0, dtype=np.float64)

    geom_id = find_payload_constraint_geom(model, body_name)
    local_points = _box_surface_points(model.geom_size[geom_id], np.zeros(3))
    layout = DofLayout.from_model(model)
    q_full = (
        layout.to_full_qpos(q_trajectory)
        if q_trajectory.shape[-1] < model.nq
        else q_trajectory
    )

    by_time: dict[int, list[tuple[int, int]]] = {}
    for output_index, (time_index, point_index, _face_index) in enumerate(selected):
        by_time.setdefault(time_index, []).append((output_index, point_index))

    world_points = np.empty((len(selected), 3), dtype=np.float64)
    for time_index, requests in by_time.items():
        data.qpos[:] = q_full[time_index]
        mujoco.mj_kinematics(model, data)
        geom_pos = data.geom_xpos[geom_id]
        geom_rot = data.geom_xmat[geom_id].reshape(3, 3)
        point_indices = np.asarray([point_index for _, point_index in requests], dtype=int)
        transformed = (geom_rot @ local_points[point_indices].T).T + geom_pos
        for (output_index, _), point in zip(requests, transformed, strict=True):
            world_points[output_index] = point

    all_face_margins = _payload_workspace_margins_from_points(
        world_points, workspace_config
    )
    face_indices = np.asarray([face_index for _, _, face_index in selected], dtype=int)
    return all_face_margins[np.arange(len(selected)), face_indices]


def make_payload_workspace_constraint(
    cache: _TrajectoryCache,
    workspace_config: WorkspaceConstraintConfig,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    body_name: str = names.PAYLOAD_BODY,
) -> Callable[[np.ndarray], float]:
    """Return f(x)->float >= 0 iff all payload surface sample points stay within box bounds."""

    def constraint(x: np.ndarray) -> float:
        sample = cache.get(x)
        margins = evaluate_payload_workspace_margins(
            model, data, sample.position, workspace_config, body_name
        )
        return float(np.min(margins)) if margins.size else 0.0

    return constraint


def _evaluate_ee_linear_velocity_at_indices(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_trajectory: np.ndarray,
    dq_trajectory: np.ndarray,
    time_indices: Sequence[int],
    site_name: str = names.EE_SITE,
) -> np.ndarray:
    """Return EE linear speeds for selected trajectory indices in input order."""
    selected = [int(index) for index in time_indices]
    if not selected:
        return np.empty(0, dtype=np.float64)
    site_id = get_named_object_id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
    if site_id is None:
        raise ValueError(f"Unknown site: {site_name}")

    nv = model.nv
    layout = DofLayout.from_model(model)
    q_full = (
        layout.to_full_qpos(q_trajectory) if q_trajectory.shape[-1] < model.nq else q_trajectory
    )
    dq_full = layout.to_full_qvel(dq_trajectory) if dq_trajectory.shape[-1] < nv else dq_trajectory

    speeds = np.empty(len(selected), dtype=np.float64)
    jacp = np.zeros((3, nv), dtype=np.float64)

    by_time: dict[int, list[int]] = {}
    for output_index, time_index in enumerate(selected):
        by_time.setdefault(time_index, []).append(output_index)

    for time_index, output_indices in by_time.items():
        data.qpos[:] = q_full[time_index]
        mujoco.mj_kinematics(model, data)
        # mj_jacSite builds the point Jacobian relative to data.subtree_com, which
        # mj_kinematics does not update. Without mj_comPos the subtree COMs stay
        # frozen at whatever pose was evaluated last and the speed is wrong.
        mujoco.mj_comPos(model, data)
        jacp[:] = 0.0
        mujoco.mj_jacSite(model, data, jacp, None, site_id)
        linear_vel = jacp @ dq_full[time_index]
        speeds[output_indices] = np.linalg.norm(linear_vel)

    return speeds


def _evaluate_ee_linear_velocity(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_trajectory: np.ndarray,
    dq_trajectory: np.ndarray,
    site_name: str = names.EE_SITE,
) -> np.ndarray:
    """Return EE linear speed (n_steps,) for each timestep."""
    return _evaluate_ee_linear_velocity_at_indices(
        model,
        data,
        q_trajectory,
        dq_trajectory,
        range(q_trajectory.shape[0]),
        site_name,
    )


def evaluate_ee_velocity_margins(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_trajectory: np.ndarray,
    dq_trajectory: np.ndarray,
    ee_velocity_config: EeVelocityConfig,
) -> np.ndarray:
    """Return the physical EE-speed margin at every trajectory sample."""
    speeds = _evaluate_ee_linear_velocity(
        model, data, q_trajectory, dq_trajectory, ee_velocity_config.site_name
    )
    return ee_velocity_config.max_linear_velocity - speeds


def evaluate_selected_ee_velocity_margins(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_trajectory: np.ndarray,
    dq_trajectory: np.ndarray,
    ee_velocity_config: EeVelocityConfig,
    time_indices: Sequence[int],
) -> np.ndarray:
    """Return physical EE-speed margins for selected times in input order."""
    speeds = _evaluate_ee_linear_velocity_at_indices(
        model,
        data,
        q_trajectory,
        dq_trajectory,
        time_indices,
        ee_velocity_config.site_name,
    )
    return ee_velocity_config.max_linear_velocity - speeds


def make_ee_velocity_constraint(
    cache: _TrajectoryCache,
    ee_velocity_config: EeVelocityConfig,
    model: mujoco.MjModel,
    data: mujoco.MjData,
) -> Callable[[np.ndarray], float]:
    """Return f(x)->float >= 0 iff EE linear speed stays within limit."""

    def constraint(x: np.ndarray) -> float:
        sample = cache.get(x)
        margins = evaluate_ee_velocity_margins(
            model,
            data,
            sample.position,
            sample.velocity,
            ee_velocity_config,
        )
        return float(np.min(margins))

    return constraint


# Hardware speed ceiling for any material point of the moving assembly (m/s).
# Deliberately looser than EeVelocityConfig.max_linear_velocity, which guards the
# controller's Tool Speed function at the flange only: the payload corners orbit
# further out and can move faster than the flange without tripping that function.
MATERIAL_POINT_SPEED_LIMIT = 1.0


@dataclass(frozen=True)
class MaterialPointSpeedReport:
    """Outcome of the post-hoc material-point speed gate.

    ``speeds`` has shape (n_steps, n_points) and its columns are labelled by
    ``labels``; ``worst_label``/``worst_time_index`` locate ``max_speed`` in it.
    """

    limit: float
    max_speed: float
    passed: bool
    worst_label: str
    worst_time_index: int
    labels: tuple[str, ...]
    speeds: np.ndarray

    def to_dict(self) -> dict[str, object]:
        """Summary without the full per-sample array, for JSON/log output."""
        return {
            "limit": self.limit,
            "max_speed": self.max_speed,
            "passed": self.passed,
            "worst_label": self.worst_label,
            "worst_time_index": self.worst_time_index,
            "max_speed_per_point": dict(
                zip(self.labels, np.max(self.speeds, axis=0).tolist(), strict=True)
            ),
        }


def _material_speed_probe_points(
    model: mujoco.MjModel,
    body_name: str = names.PAYLOAD_BODY,
    site_name: str = names.EE_SITE,
) -> list[tuple[str, int, np.ndarray]]:
    """Return (label, body id, point in that body's frame) for the probed material points.

    The 8 corners of the payload box plus the EE site. The payload geom is the
    same one the workspace constraint samples, and its corners are mapped through
    the geom's own frame so a geom rotated relative to its parent body is handled.
    """
    geom_id = find_payload_constraint_geom(model, body_name)
    geom_rot = np.zeros(9, dtype=np.float64)
    mujoco.mju_quat2Mat(geom_rot, model.geom_quat[geom_id])
    corners = _box_vertices(model.geom_size[geom_id], np.zeros(3))  # (8, 3), geom frame
    geom_body_id = int(model.geom_bodyid[geom_id])
    geom_pos = model.geom_pos[geom_id]

    points: list[tuple[str, int, np.ndarray]] = [
        (f"payload_corner_{i}", geom_body_id, geom_pos + geom_rot.reshape(3, 3) @ corner)
        for i, corner in enumerate(corners)
    ]

    site_id = get_named_object_id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
    if site_id is None:
        raise ValueError(f"Unknown site: {site_name}")
    points.append((site_name, int(model.site_bodyid[site_id]), model.site_pos[site_id].copy()))
    return points


def evaluate_material_point_speeds(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_trajectory: np.ndarray,
    dq_trajectory: np.ndarray,
    body_name: str = names.PAYLOAD_BODY,
    site_name: str = names.EE_SITE,
) -> tuple[np.ndarray, tuple[str, ...]]:
    """Return translational speeds (n_steps, n_points) of the probed material points."""
    points = _material_speed_probe_points(model, body_name, site_name)

    nv = model.nv
    layout = DofLayout.from_model(model)
    q_full = (
        layout.to_full_qpos(q_trajectory) if q_trajectory.shape[-1] < model.nq else q_trajectory
    )
    dq_full = layout.to_full_qvel(dq_trajectory) if dq_trajectory.shape[-1] < nv else dq_trajectory

    n_steps = q_trajectory.shape[0]
    speeds = np.zeros((n_steps, len(points)), dtype=np.float64)
    jacp = np.zeros((3, nv), dtype=np.float64)

    for i in range(n_steps):
        data.qpos[:] = q_full[i]
        mujoco.mj_kinematics(model, data)
        # mj_jac is expressed relative to data.subtree_com, which mj_kinematics
        # does not refresh; see _evaluate_ee_linear_velocity for the same trap.
        mujoco.mj_comPos(model, data)
        for j, (_, body_id, local) in enumerate(points):
            world = data.xpos[body_id] + data.xmat[body_id].reshape(3, 3) @ local
            jacp[:] = 0.0
            mujoco.mj_jac(model, data, jacp, None, world, body_id)
            speeds[i, j] = np.linalg.norm(jacp @ dq_full[i])

    return speeds, tuple(label for label, _, _ in points)


def check_material_point_speed_limit(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    q_trajectory: np.ndarray,
    dq_trajectory: np.ndarray,
    limit: float = MATERIAL_POINT_SPEED_LIMIT,
    body_name: str = names.PAYLOAD_BODY,
    site_name: str = names.EE_SITE,
) -> MaterialPointSpeedReport:
    """Check the fastest material point of a saved trajectory against ``limit``.

    Post-hoc gate only. The maximum over points is non-smooth, so feeding it to
    SLSQP as a constraint destabilises the solve; the optimizer keeps the smooth
    per-sample EE-site constraint and this runs on the saved result instead.
    """
    speeds, labels = evaluate_material_point_speeds(
        model, data, q_trajectory, dq_trajectory, body_name, site_name
    )
    flat_index = int(np.argmax(speeds))
    time_index, point_index = np.unravel_index(flat_index, speeds.shape)
    max_speed = float(speeds[time_index, point_index])
    return MaterialPointSpeedReport(
        limit=limit,
        max_speed=max_speed,
        passed=max_speed <= limit,
        worst_label=labels[int(point_index)],
        worst_time_index=int(time_index),
        labels=labels,
        speeds=speeds,
    )
