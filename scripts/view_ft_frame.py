"""Visualize the FT300s measurement frame (site ``ft300s_ft_sensor``) as RGB axis arrows.

The robot is posed at the identification home configuration.  Axes follow the
standard convention: x=red, y=green, z=blue.  Nothing in the scene XML is
modified; the arrows are pushed into the visualization scene at runtime
(``viewer.user_scn`` for the GUI, ``renderer.scene`` for offscreen rendering).
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from pathlib import Path
from typing import Literal

import imageio.v3 as iio
import mujoco
import mujoco.viewer
import numpy as np
import tyro

from ur5e_sim.core import names
from ur5e_sim.core.layout import DofLayout

# Identification start pose (matches the ``home`` keyframe of build_ur5e_model).
IDENT_HOME_QPOS = (1.324683, -1.468515, 1.368294, -1.470575, -1.570796, -0.246113)

# Workspace region box lives in geom group 4; keep it hidden.
WORKSPACE_GEOM_GROUP = 4

AXIS_RGBA = (
    (1.0, 0.0, 0.0, 1.0),  # x
    (0.0, 1.0, 0.0, 1.0),  # y
    (0.0, 0.0, 1.0, 1.0),  # z
)
AXIS_LABELS = ("x", "y", "z")
AXIS_COLOR_NAMES = ("red", "green", "blue")
COMPOSITE_RGBA = (1.0, 0.85, 0.1, 1.0)

# Payload grasped during excitation-trajectory optimization.
# Mirrors ``_PAYLOAD_XML`` in scripts/optimize_trajectory.py.
OPTIMIZER_PAYLOAD_XML = "scenes/objects/payload_flat.xml"

# Pastel variants (same hue order) so the inertia frame reads as secondary.
INERTIA_RGBA = (
    (1.0, 0.45, 0.45, 1.0),
    (0.45, 1.0, 0.45, 1.0),
    (0.45, 0.65, 1.0, 1.0),
)
INERTIA_LABELS = ("I1", "I2", "I3")

# Payload body frame: same hue order as the FT frame so a match reads at a glance.
BODY_FRAME_LABELS = ("obj_x", "obj_y", "obj_z")

# Payload workspace box used by the A/B excitation runs (world frame, metres).
PAYLOAD_WORKSPACE_LOWER = (-0.35, 0.35, 0.30)
PAYLOAD_WORKSPACE_UPPER = (0.35, 1.05, 1.30)


@dataclass
class ViewFtFrameConfig:
    """Options for the FT frame viewer."""

    site: str = names.FT_SITE
    payload: str | None = OPTIMIZER_PAYLOAD_XML
    """Payload MJCF to grasp. Defaults to the one the excitation optimizer uses."""
    show_body_frame: bool = True
    """Draw the payload body's own frame (data.xmat) at the body origin."""
    body_axis_length: float = 0.32
    """Length of the payload body-frame arrows; longer than the FT arrows so both stay readable."""
    show_inertia_frame: bool = False
    """Draw the payload's principal-axis frame (from body_ipos/body_iquat) at its COM.

    Off by default: the principal axes are ordered by eigenvalue, so they generally do
    not coincide with the body frame and are easily misread as the object's own axes.
    """
    inertia_axis_length: float = 0.24
    qpos: tuple[float, float, float, float, float, float] | None = None
    """Arm joint angles in rad. Defaults to the identification home pose."""
    align_composite: bool = False
    """Solve for a nearby pose where the frame's (1,1,1) direction points along --align-target."""
    align_target: tuple[float, float, float] = (0.0, 0.0, -1.0)
    align_reg: float = 1e-3
    """Weight pulling the solution toward the start pose; smaller = looser, better alignment."""
    align_frame: Literal["payload", "ft"] = "payload"
    """Reference frame the alignment constraints act on: the payload body or the FT site."""
    align_position: bool = False
    """Also drive the reference frame's origin onto --align-position-target."""
    align_position_target: tuple[float, float, float] | None = None
    """World point for the reference frame origin. Defaults to the payload workspace centre."""
    axis_length: float = 0.22
    axis_width: float = 0.008
    labels: bool = True
    transparent: bool = True
    """Render model geoms semi-transparent so axes inside the housing stay visible."""
    show_composite: bool = True
    """Draw the (1,1,1) composite direction as a fourth (yellow) arrow."""
    screenshot: str | None = None
    width: int = 1280
    height: int = 960
    camera_distance: float = 1.0
    camera_azimuth: float = 120.0
    camera_elevation: float = -20.0
    gui_seconds: float | None = None


def _make_camera(lookat: np.ndarray, config: ViewFtFrameConfig) -> mujoco.MjvCamera:
    camera = mujoco.MjvCamera()
    camera.lookat[:] = lookat
    camera.distance = config.camera_distance
    camera.azimuth = config.camera_azimuth
    camera.elevation = config.camera_elevation
    return camera


def add_frame_arrows(
    scene: mujoco.MjvScene,
    origin: np.ndarray,
    rotation: np.ndarray,
    axis_length: float,
    axis_width: float,
    labels: bool,
    colors: tuple[tuple[float, float, float, float], ...] = AXIS_RGBA,
    label_names: tuple[str, str, str] = AXIS_LABELS,
) -> None:
    """Append three arrows for the columns of ``rotation`` starting at ``origin``."""
    for axis in range(3):
        if scene.ngeom >= scene.maxgeom:
            raise RuntimeError(f"Scene geom buffer full (maxgeom={scene.maxgeom})")
        geom = scene.geoms[scene.ngeom]
        mujoco.mjv_initGeom(
            geom,
            type=mujoco.mjtGeom.mjGEOM_ARROW,
            size=np.zeros(3),
            pos=np.zeros(3),
            mat=np.eye(3).flatten(),
            rgba=np.array(colors[axis], dtype=np.float32),
        )
        tip = origin + rotation[:, axis] * axis_length
        mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW, axis_width, origin, tip)
        if labels:
            geom.label = label_names[axis]
        scene.ngeom += 1


def add_composite_arrow(
    scene: mujoco.MjvScene,
    origin: np.ndarray,
    rotation: np.ndarray,
    axis_length: float,
    axis_width: float,
    labels: bool,
) -> None:
    """Append one yellow arrow along the frame's (1,1,1)/sqrt(3) direction."""
    if scene.ngeom >= scene.maxgeom:
        raise RuntimeError(f"Scene geom buffer full (maxgeom={scene.maxgeom})")
    geom = scene.geoms[scene.ngeom]
    mujoco.mjv_initGeom(
        geom,
        type=mujoco.mjtGeom.mjGEOM_ARROW,
        size=np.zeros(3),
        pos=np.zeros(3),
        mat=np.eye(3).flatten(),
        rgba=np.array(COMPOSITE_RGBA, dtype=np.float32),
    )
    tip = origin + composite_direction(rotation) * axis_length
    mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_ARROW, axis_width * 0.8, origin, tip)
    if labels:
        geom.label = "x+y+z"
    scene.ngeom += 1


def composite_direction(rotation: np.ndarray) -> np.ndarray:
    """Unit world vector along the frame's (1,1,1) direction."""
    return rotation @ (np.ones(3) / np.sqrt(3.0))


def site_frame(
    model: mujoco.MjModel, data: mujoco.MjData, site: str
) -> tuple[np.ndarray, np.ndarray]:
    """Return the world position and 3x3 world rotation of a named site."""
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site)
    if site_id < 0:
        available = [
            mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_SITE, i) for i in range(model.nsite)
        ]
        raise ValueError(f"Site {site!r} not found. Available sites: {available}")
    return data.site_xpos[site_id].copy(), data.site_xmat[site_id].reshape(3, 3).copy()


def body_frame(
    model: mujoco.MjModel, data: mujoco.MjData, body: str
) -> tuple[np.ndarray, np.ndarray]:
    """Return the world origin and 3x3 world rotation of a named body's own frame."""
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)
    if body_id < 0:
        raise ValueError(f"Body {body!r} not found")
    return data.xpos[body_id].copy(), data.xmat[body_id].reshape(3, 3).copy()


def body_inertia_frame(
    model: mujoco.MjModel, data: mujoco.MjData, body: str
) -> tuple[np.ndarray, np.ndarray]:
    """World COM and principal-axis rotation of a body.

    ``data.xipos``/``data.ximat`` are the world-frame expansion of the compiled
    ``model.body_ipos``/``model.body_iquat``, i.e. the inertia principal axes,
    regardless of whether the source XML declared an explicit inertial frame.
    """
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)
    if body_id < 0:
        raise ValueError(f"Body {body!r} not found")
    return data.xipos[body_id].copy(), data.ximat[body_id].reshape(3, 3).copy()


def _report_inertia_frame(model: mujoco.MjModel, data: mujoco.MjData, body: str) -> None:
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)
    com, rot = body_inertia_frame(model, data, body)
    inertia = model.body_inertia[body_id]
    print(f"Payload inertia frame: body {body} (source: compiled body_ipos/body_iquat)")
    print(f"  mass            : {model.body_mass[body_id]:.6f} kg")
    print(f"  body_ipos (local): {np.round(model.body_ipos[body_id], 9).tolist()}")
    print(f"  body_iquat(local): {np.round(model.body_iquat[body_id], 9).tolist()}")
    print(f"  principal moments: {np.round(inertia, 9).tolist()} kg m^2")
    print(f"  world COM       : [{com[0]: .6f}, {com[1]: .6f}, {com[2]: .6f}]")
    for axis in range(3):
        col = rot[:, axis]
        print(
            f"  {INERTIA_LABELS[axis]} axis (world): "
            f"[{col[0]: .6f}, {col[1]: .6f}, {col[2]: .6f}]  I={inertia[axis]:.6f}"
        )
    degenerate = [
        (i, j)
        for i in range(3)
        for j in range(i + 1, 3)
        if abs(inertia[i] - inertia[j]) <= 1e-9 * max(abs(inertia[i]), 1e-12)
    ]
    for i, j in degenerate:
        print(
            f"  NOTE: I{i + 1} == I{j + 1}; the inertia ellipsoid is a spheroid, so the "
            f"principal axes in that plane are not unique (any rotation about the third "
            f"axis is equally valid)."
        )


def _report_payload_body_frame(
    model: mujoco.MjModel, data: mujoco.MjData, body: str, ft_rotation: np.ndarray
) -> None:
    """Print the payload body frame and its long geom axis relative to the FT frame."""
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, body)
    relative = ft_rotation.T @ data.xmat[body_id].reshape(3, 3)
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, relative.flatten())
    angle = 2.0 * np.arccos(np.clip(quat[0], -1.0, 1.0))
    print(f"Payload body frame: {body} (relative to FT frame)")
    for axis in range(3):
        col = relative[:, axis]
        print(
            f"  body {AXIS_LABELS[axis]} in FT coords: "
            f"[{col[0]: .6f}, {col[1]: .6f}, {col[2]: .6f}]"
        )
    if np.sin(angle / 2.0) > 1e-12:
        rel_axis = quat[1:] / np.sin(angle / 2.0)
        print(
            f"  offset: {np.rad2deg(angle):.3f} deg about "
            f"[{rel_axis[0]: .3f}, {rel_axis[1]: .3f}, {rel_axis[2]: .3f}] (FT coords)"
        )
    else:
        print("  offset: none (body axes coincide with the FT axes)")

    geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, names.PAYLOAD_GEOM)
    if geom_id < 0 or model.geom_type[geom_id] != mujoco.mjtGeom.mjGEOM_BOX:
        return
    size = model.geom_size[geom_id]
    long_world = data.geom_xmat[geom_id].reshape(3, 3)[:, int(np.argmax(size))]
    in_body = data.xmat[body_id].reshape(3, 3).T @ long_world
    in_ft = ft_rotation.T @ long_world
    print(f"  long axis of {names.PAYLOAD_GEOM} (half-extent {np.max(size):.3f} m):")
    print(f"    in body coords: [{in_body[0]: .6f}, {in_body[1]: .6f}, {in_body[2]: .6f}]")
    print(f"    in FT coords  : [{in_ft[0]: .6f}, {in_ft[1]: .6f}, {in_ft[2]: .6f}]")


def set_arm_pose(model: mujoco.MjModel, data: mujoco.MjData, qpos: np.ndarray) -> None:
    layout = DofLayout.from_model(model)
    data.qpos[layout.arm_qpos] = qpos
    layout.set_arm_ctrl(data, qpos)
    mujoco.mj_forward(model, data)


def build_posed_model(
    qpos: np.ndarray, payload_xml: str | None
) -> tuple[mujoco.MjModel, mujoco.MjData]:
    from ur5e_sim.core.model_builder import build_ur5e_model

    model, data = build_ur5e_model(payload_xml=payload_xml)
    set_arm_pose(model, data, qpos)
    return model, data


def arm_joint_limits(model: mujoco.MjModel) -> tuple[np.ndarray, np.ndarray]:
    """Return (lower, upper) limits for the arm joints, +/-inf where unlimited."""
    lower, upper = [], []
    for joint in names.ARM_JOINTS:
        jid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, joint)
        if model.jnt_limited[jid]:
            lower.append(float(model.jnt_range[jid, 0]))
            upper.append(float(model.jnt_range[jid, 1]))
        else:
            lower.append(-np.inf)
            upper.append(np.inf)
    return np.array(lower), np.array(upper)


def payload_center_id(model: mujoco.MjModel) -> int:
    """Return the geom id of the payload box whose centre the IK can target."""
    geom_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, names.PAYLOAD_GEOM)
    if geom_id < 0:
        raise ValueError(f"Geom {names.PAYLOAD_GEOM!r} not found; cannot target the payload centre")
    return geom_id


def reference_frame(
    model: mujoco.MjModel, data: mujoco.MjData, site: str, frame: str
) -> tuple[np.ndarray, np.ndarray]:
    """World origin and rotation of the frame the alignment constraints act on.

    ``"ft"`` uses the FT measurement site, ``"payload"`` the payload body frame
    (the object's own coordinate system).
    """
    if frame == "ft":
        return site_frame(model, data, site)
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, names.PAYLOAD_BODY)
    if body_id < 0:
        raise ValueError(f"Body {names.PAYLOAD_BODY!r} not found; is a payload attached?")
    return data.xpos[body_id].copy(), data.xmat[body_id].reshape(3, 3).copy()


def solve_composite_alignment(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    site: str,
    q_init: np.ndarray,
    target: np.ndarray,
    reg: float,
    position_target: np.ndarray | None = None,
    frame: str = "ft",
) -> tuple[np.ndarray, float, float]:
    """Find arm joints whose reference-frame (1,1,1) direction points along ``target``.

    ``frame`` selects the reference frame (``"ft"`` = FT measurement site,
    ``"payload"`` = payload body frame).  Orientation about ``target`` is left
    free.  The frame origin is free too unless ``position_target`` is given, in
    which case it is additionally driven onto that world point (3 more
    residuals, so 5 of the 6 joints are consumed).  A ridge term of weight
    ``reg`` keeps the solution close to ``q_init``.

    Returns:
        ``(q, angle_deg, position_error)`` where ``angle_deg`` is the residual
        angle between the composite direction and ``target`` and
        ``position_error`` is the frame-origin offset norm in metres (``nan``
        when ``position_target`` is None).
    """
    from scipy.optimize import least_squares

    layout = DofLayout.from_model(model)
    target = np.asarray(target, dtype=float)
    target = target / np.linalg.norm(target)
    lower, upper = arm_joint_limits(model)
    # least_squares needs the start strictly inside the bounds.
    q_init = np.clip(q_init, lower + 1e-9, upper - 1e-9)

    def kinematics(q: np.ndarray) -> None:
        data.qpos[layout.arm_qpos] = q
        mujoco.mj_kinematics(model, data)

    def direction(q: np.ndarray) -> np.ndarray:
        kinematics(q)
        return composite_direction(reference_frame(model, data, site, frame)[1])

    def position_offset(q: np.ndarray) -> np.ndarray:
        kinematics(q)
        return reference_frame(model, data, site, frame)[0] - position_target

    def residual(q: np.ndarray) -> np.ndarray:
        terms = [direction(q) - target]
        if position_target is not None:
            terms.append(position_offset(q))
        terms.append(reg * (q - q_init))
        return np.concatenate(terms)

    result = least_squares(residual, q_init, bounds=(lower, upper), xtol=1e-15, ftol=1e-15)
    q = np.asarray(result.x)
    angle = np.rad2deg(np.arccos(np.clip(float(direction(q) @ target), -1.0, 1.0)))
    error = (
        float(np.linalg.norm(position_offset(q))) if position_target is not None else float("nan")
    )
    set_arm_pose(model, data, q)
    return q, angle, error


def _report_alignment(
    model: mujoco.MjModel,
    q0: np.ndarray,
    q: np.ndarray,
    angle_deg: float,
    position_error: float = float("nan"),
) -> None:
    lower, upper = arm_joint_limits(model)
    print("Composite-axis alignment solved:")
    print(f"  residual angle to target: {angle_deg:.3e} deg")
    if not np.isnan(position_error):
        print(f"  frame-origin position error: {position_error:.3e} m")
    print(f"  max |dq| from start pose: {np.abs(q - q0).max():.6f} rad")
    print("  joint            q [rad]      dq [rad]   limits [rad]        within")
    for idx, joint in enumerate(names.ARM_JOINTS):
        ok = lower[idx] <= q[idx] <= upper[idx]
        print(
            f"  {joint:<16} {q[idx]: .6f}  {q[idx] - q0[idx]: .6f}   "
            f"[{lower[idx]: .3f}, {upper[idx]: .3f}]   {'yes' if ok else 'NO'}"
        )
    print(f"  qpos = [{', '.join(f'{v:.6f}' for v in q)}]")


def _report_payload_workspace(model: mujoco.MjModel, data: mujoco.MjData) -> None:
    """Print where the payload box sits inside the A/B payload workspace box."""
    geom_id = payload_center_id(model)
    lower = np.array(PAYLOAD_WORKSPACE_LOWER)
    upper = np.array(PAYLOAD_WORKSPACE_UPPER)
    center = data.geom_xpos[geom_id]
    size = model.geom_size[geom_id]
    corners = np.array(np.meshgrid(*([-1.0, 1.0],) * 3)).T.reshape(-1, 3) * size
    corners = (data.geom_xmat[geom_id].reshape(3, 3) @ corners.T).T + center
    body_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, names.PAYLOAD_BODY)
    origin = data.xpos[body_id]
    print("Payload workspace (A/B settings, not drawn):")
    print(f"  box lower/upper : {lower.tolist()} / {upper.tolist()}")
    print(f"  workspace centre: {(0.5 * (lower + upper)).tolist()}")
    print(f"  body origin     : [{origin[0]: .6f}, {origin[1]: .6f}, {origin[2]: .6f}]")
    print(f"  box centre      : [{center[0]: .6f}, {center[1]: .6f}, {center[2]: .6f}]")
    print(f"  body origin -> box centre: {np.linalg.norm(center - origin):.3e} m")
    print(
        f"  body origin offset from workspace centre: "
        f"{np.linalg.norm(origin - 0.5 * (lower + upper)):.3e} m"
    )
    print(
        f"  box centre offset from workspace centre : "
        f"{np.linalg.norm(center - 0.5 * (lower + upper)):.3e} m"
    )
    margin = np.minimum(corners.min(axis=0) - lower, upper - corners.max(axis=0))
    print(f"  corner margins per axis (x, y, z): {np.round(margin, 6).tolist()} m")
    verdict = "inside" if margin.min() >= 0 else "OUTSIDE"
    print(f"  min corner margin: {margin.min():.6f} m  ({verdict})")


def _report_collision(model: mujoco.MjModel, q: np.ndarray) -> None:
    """Print the worst monitored geom-pair clearance for a configuration."""
    from ur5e_sim.identification.collision import CollisionChecker

    checker = CollisionChecker(model, mujoco.MjData(model))
    clearances = checker.evaluate_pair_clearances(q)
    worst = int(np.argmin(clearances))
    g1, g2 = checker.monitor_pairs[worst]
    name1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g1)
    name2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, g2)
    print("Collision check (mj_geomDistance over monitored pairs):")
    print(f"  monitored pairs : {len(clearances)}")
    print(f"  min clearance   : {clearances[worst]:.6f} m  ({name1} <-> {name2})")
    print(f"  verdict         : {'clear' if clearances[worst] > 0 else 'PENETRATION'}")


def _report_frame(model: mujoco.MjModel, site: str, origin: np.ndarray, rot: np.ndarray) -> None:
    site_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site)
    body_id = int(model.site_bodyid[site_id])
    body = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id)
    print(f"FT frame site : {site} (on body {body})")
    print(f"  world origin: [{origin[0]: .6f}, {origin[1]: .6f}, {origin[2]: .6f}]")
    for axis in range(3):
        col = rot[:, axis]
        print(
            f"  {AXIS_LABELS[axis]}-axis (world): "
            f"[{col[0]: .6f}, {col[1]: .6f}, {col[2]: .6f}]  drawn {AXIS_COLOR_NAMES[axis]}"
        )


def _draw_all(
    scene: mujoco.MjvScene,
    model: mujoco.MjModel,
    data: mujoco.MjData,
    origin: np.ndarray,
    rotation: np.ndarray,
    config: ViewFtFrameConfig,
) -> None:
    add_frame_arrows(scene, origin, rotation, config.axis_length, config.axis_width, config.labels)
    if config.show_composite:
        add_composite_arrow(
            scene, origin, rotation, config.axis_length, config.axis_width, config.labels
        )
    if config.payload is not None and config.show_body_frame:
        body_origin, body_rotation = body_frame(model, data, names.PAYLOAD_BODY)
        add_frame_arrows(
            scene,
            body_origin,
            body_rotation,
            config.body_axis_length,
            config.axis_width * 0.4,
            config.labels,
            label_names=BODY_FRAME_LABELS,
        )
    if config.payload is not None and config.show_inertia_frame:
        com, principal = body_inertia_frame(model, data, names.PAYLOAD_BODY)
        add_frame_arrows(
            scene,
            com,
            principal,
            config.inertia_axis_length,
            config.axis_width * 0.5,
            config.labels,
            colors=INERTIA_RGBA,
            label_names=INERTIA_LABELS,
        )


def render_screenshot(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    origin: np.ndarray,
    rotation: np.ndarray,
    config: ViewFtFrameConfig,
    output_path: Path,
) -> None:
    width = min(config.width, int(model.vis.global_.offwidth))
    height = min(config.height, int(model.vis.global_.offheight))
    renderer = mujoco.Renderer(model, height=height, width=width)
    options = mujoco.MjvOption()
    mujoco.mjv_defaultOption(options)
    options.geomgroup[WORKSPACE_GEOM_GROUP] = 0
    options.flags[mujoco.mjtVisFlag.mjVIS_TRANSPARENT] = config.transparent
    renderer.update_scene(data, camera=_make_camera(origin, config), scene_option=options)
    _draw_all(renderer.scene, model, data, origin, rotation, config)
    image = renderer.render()
    renderer.close()

    output_path.parent.mkdir(parents=True, exist_ok=True)
    iio.imwrite(output_path, image)
    print(f"Screenshot saved to {output_path} ({width}x{height})")


def launch_gui(
    model: mujoco.MjModel,
    data: mujoco.MjData,
    origin: np.ndarray,
    rotation: np.ndarray,
    config: ViewFtFrameConfig,
) -> None:
    with mujoco.viewer.launch_passive(model, data, show_left_ui=False) as viewer:
        viewer.opt.geomgroup[WORKSPACE_GEOM_GROUP] = 0
        viewer.opt.flags[mujoco.mjtVisFlag.mjVIS_TRANSPARENT] = config.transparent
        viewer.cam.lookat[:] = origin
        viewer.cam.distance = config.camera_distance
        viewer.cam.azimuth = config.camera_azimuth
        viewer.cam.elevation = config.camera_elevation
        viewer.user_scn.ngeom = 0
        _draw_all(viewer.user_scn, model, data, origin, rotation, config)
        viewer.sync()

        start = time.time()
        while viewer.is_running():
            if config.gui_seconds is not None and time.time() - start >= config.gui_seconds:
                break
            time.sleep(0.02)


def main() -> None:
    config = tyro.cli(ViewFtFrameConfig)

    q0 = np.array(config.qpos if config.qpos is not None else IDENT_HOME_QPOS, dtype=float)
    model, data = build_posed_model(q0, config.payload)
    print(f"Payload: {config.payload or '(none)'}")

    if config.align_composite:
        frame_label = (
            f"payload body {names.PAYLOAD_BODY}"
            if config.align_frame == "payload"
            else f"FT site {config.site}"
        )
        print(f"Alignment reference frame: {config.align_frame} ({frame_label})")
        position_target: np.ndarray | None = None
        if config.align_position:
            position_target = (
                np.array(config.align_position_target)
                if config.align_position_target is not None
                else 0.5 * (np.array(PAYLOAD_WORKSPACE_LOWER) + np.array(PAYLOAD_WORKSPACE_UPPER))
            )
            print(f"Frame-origin position target: {position_target.tolist()}")
        q, angle_deg, position_error = solve_composite_alignment(
            model,
            data,
            config.site,
            q0,
            np.array(config.align_target),
            config.align_reg,
            position_target,
            config.align_frame,
        )
        _report_alignment(model, q0, q, angle_deg, position_error)
        _report_collision(model, q)

    origin, rotation = site_frame(model, data, config.site)
    _report_frame(model, config.site, origin, rotation)
    composite = composite_direction(rotation)
    print(
        f"  composite (x+y+z)/sqrt(3): "
        f"[{composite[0]: .6f}, {composite[1]: .6f}, {composite[2]: .6f}]  drawn yellow"
    )

    if config.payload is not None:
        _report_payload_body_frame(model, data, names.PAYLOAD_BODY, rotation)
        _report_payload_workspace(model, data)
        if config.show_inertia_frame:
            _report_inertia_frame(model, data, names.PAYLOAD_BODY)

    if config.screenshot is not None:
        render_screenshot(model, data, origin, rotation, config, Path(config.screenshot))
    else:
        launch_gui(model, data, origin, rotation, config)


if __name__ == "__main__":
    main()
