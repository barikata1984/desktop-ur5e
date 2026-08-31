from __future__ import annotations

from collections.abc import Callable, Sequence
from dataclasses import dataclass, field

import mujoco
import numpy as np

from ur5e_sim.core import names
from ur5e_sim.core.env import get_named_object_id
from ur5e_sim.identification.constraints import _TrajectoryCache
from ur5e_sim.identification.workspace import find_payload_constraint_geom

# UR5e link body names (shoulder through wrist_3), used only to fail fast if a
# model is missing an expected arm link.
_UR5E_LINK_NAMES: list[str] = list(names.UR5E_LINK_BODIES)

# Deprecated: default self-collision radii for the pre-mj_collision sphere-proxy
# checker. Kept only because CollisionConfig.self_collision_radii's default
# factory reads it, and that field must stay for config/YAML compatibility
# (configs/identification_default.yaml still sets it). Not read by the current
# mj_geomDistance-based check_single_config/compute_min_clearance.
_UR5E_SELF_COLLISION_RADII: list[float] = [0.06, 0.05, 0.045, 0.035, 0.035, 0.03]


def _axis_angle_rotation(axis: tuple[float, float, float], angle: float) -> np.ndarray:
    """Return a rotation matrix for deterministic native-CCD retry transforms."""
    unit_axis = np.asarray(axis, dtype=np.float64)
    unit_axis /= np.linalg.norm(unit_axis)
    x, y, z = unit_axis
    cross = np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3) + np.sin(angle) * cross + (1.0 - np.cos(angle)) * (cross @ cross)


# Native CCD can return a spurious exact zero for a pair at one world pose but
# the correct positive distance after a negligible common rigid motion. These
# transforms preserve the pair's relative geometry exactly while moving the
# query away from that numerical degeneracy. The second is needed only when
# the first retry also lands on a degenerate representation.
_NATIVE_CCD_RETRY_TRANSFORMS: tuple[tuple[np.ndarray, np.ndarray], ...] = (
    (_axis_angle_rotation((1.0, 2.0, 3.0), 1e-4), np.zeros(3)),
    (
        _axis_angle_rotation((-5.0, 2.0, 11.0), 0.271),
        np.array([-0.37, 0.19, 0.41]),
    ),
)


def _segment_aabb_distance(p1: np.ndarray, p2: np.ndarray, half_extents: np.ndarray) -> float:
    """Min distance from line segment [p1,p2] to AABB [-h,h] via alternating projection."""
    d = p2 - p1
    dd = np.dot(d, d)
    if dd < 1e-12:
        closest = np.clip(p1, -half_extents, half_extents)
        return float(np.linalg.norm(p1 - closest))
    t = 0.5
    for _ in range(8):
        pt = p1 + t * d
        closest_on_box = np.clip(pt, -half_extents, half_extents)
        t = float(np.clip(np.dot(closest_on_box - p1, d) / dd, 0.0, 1.0))
    pt = p1 + t * d
    closest_on_box = np.clip(pt, -half_extents, half_extents)
    return float(np.linalg.norm(pt - closest_on_box))


def _find_payload_box_geom(
    model: mujoco.MjModel, body_name: str = names.PAYLOAD_BODY
) -> tuple[int, np.ndarray, np.ndarray]:
    """Return (geom_parent_body_id, half_extents, geom_offset) of the constraint box.

    Resolves the box from the subtree of `body_name`, preferring the red payload
    block, and returns the geom's own parent body id so the pose can be read from
    the correct (possibly nested) frame.
    """
    geom_id = find_payload_constraint_geom(model, body_name)
    parent_body_id = int(model.geom_bodyid[geom_id])
    return parent_body_id, model.geom_size[geom_id].copy(), model.geom_pos[geom_id].copy()


def _matching_body_ids(model: mujoco.MjModel, name: str) -> list[int]:
    """Resolve a body name to matching body ids.

    A trailing underscore (e.g. ``"gripper_"``) is treated as a subtree-prefix
    match against every body name in the model; this lets one entry exclude a
    whole gripper/payload subtree without enumerating each finger/pad body by
    name (those differ per payload variant, e.g. ``payload_box_mount`` vs.
    ``payload_blue_body``/``payload_red_body``). Otherwise the name must match
    exactly. Returns an empty list if nothing matches (silently skipped so the
    same config can be reused across payload variants).
    """
    if name.endswith("_"):
        return [
            bid
            for bid in range(model.nbody)
            if (bname := mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, bid)) is not None
            and bname.startswith(name)
        ]
    body_id = get_named_object_id(model, mujoco.mjtObj.mjOBJ_BODY, name)
    return [body_id] if body_id is not None else []


def _body_in_subtree(model: mujoco.MjModel, bid: int, root_id: int) -> bool:
    """Return True if body ``bid`` is ``root_id`` itself or a descendant of it."""
    while bid != 0:
        if bid == root_id:
            return True
        bid = int(model.body_parentid[bid])
    return root_id == 0


def _path_to_root(model: mujoco.MjModel, bid: int) -> list[int]:
    """Return ``[bid, parent(bid), ..., world(0)]``."""
    path = [bid]
    while path[-1] != 0:
        path.append(int(model.body_parentid[path[-1]]))
    return path


def _kinematic_tree_distance(model: mujoco.MjModel, b1: int, b2: int) -> int:
    """Return the number of body-tree edges on the shortest path between ``b1`` and ``b2``.

    E.g. parent-child is 1, grandparent-grandchild or siblings (common
    parent) are both 2.
    """
    p1 = _path_to_root(model, b1)
    p2 = _path_to_root(model, b2)
    depth_in_p1 = {b: i for i, b in enumerate(p1)}
    for depth2, b in enumerate(p2):
        if b in depth_in_p1:
            return depth_in_p1[b] + depth2
    raise AssertionError(f"no common ancestor between bodies {b1} and {b2}")


def _collision_enabled_geoms(model: mujoco.MjModel) -> list[int]:
    """Return geom ids with nonzero contype and conaffinity (collision-participating)."""
    return [
        gi
        for gi in range(model.ngeom)
        if model.geom_contype[gi] != 0 and model.geom_conaffinity[gi] != 0
    ]


def _enumerate_monitor_pairs(
    model: mujoco.MjModel,
    excluded_body_id_pairs: set[tuple[int, int]],
) -> list[tuple[int, int]]:
    """Enumerate geom pairs to check with ``mj_geomDistance``.

    Unlike ``mj_collision``, ``mj_geomDistance`` applies none of MuJoCo's
    built-in candidate-pair filtering (same-body, parent-child adjacency,
    contype/conaffinity bitmasks, ``<exclude>`` elements): it returns the raw
    signed distance between whatever two geoms it is given, so that filtering
    has to be reproduced here. Two families of pairs are generated:

    - Robot (every collision-enabled geom in the ``base`` body's subtree) vs.
      environment (every collision-enabled geom named with the ``env_``
      attach prefix, e.g. ``env_floor``, ``env_table_surface``), minus pairs
      whose bodies match ``excluded_body_id_pairs``.
    - Self-collision: every pair of robot collision geoms, excluding pairs on
      the same body, pairs whose bodies are within kinematic-tree distance 2
      of each other (parent/child, grandparent/grandchild, or siblings under
      a common parent), and pairs whose bodies match
      ``excluded_body_id_pairs`` (e.g. the gripper's intentional grasp on the
      payload). Distance-1 (parent-child) exclusion covers direct joints;
      distance-2 is also excluded because it produces false positives at the
      home pose that are mechanical by design rather than collisions: the
      FT300s/gripper mounting bodies in between the wrist and the gripper
      carry no collision geom of their own, so their neighbors end up two
      bodies apart despite being rigidly bolted together, and the Robotiq
      2F-85's driver/spring-link pairs (siblings under the gripper base) sit
      flush by design in the fully-open home pose. Bodies farther apart than
      that but still mechanically tied together (e.g. the 2F-85's
      coupler/follower four-bar-linkage pair, which is 4 edges apart) are
      instead caught by the ``excluded_body_id_pairs`` themselves picking up
      connect/weld equality constraints; see
      ``_equality_constrained_body_pairs``.
    """
    base_id = get_named_object_id(model, mujoco.mjtObj.mjOBJ_BODY, names.BASE_BODY)
    if base_id is None:
        raise ValueError(f"Body not found: {names.BASE_BODY}")

    collision_geoms = _collision_enabled_geoms(model)
    robot_geoms = [
        gi for gi in collision_geoms if _body_in_subtree(model, int(model.geom_bodyid[gi]), base_id)
    ]
    env_geoms = [
        gi
        for gi in collision_geoms
        if (gname := mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, gi)) is not None
        and gname.startswith("env_")
    ]

    pairs: list[tuple[int, int]] = []
    for g1 in robot_geoms:
        b1 = int(model.geom_bodyid[g1])
        for g2 in env_geoms:
            b2 = int(model.geom_bodyid[g2])
            body_pair = (b1, b2) if b1 <= b2 else (b2, b1)
            if body_pair in excluded_body_id_pairs:
                continue
            pairs.append((g1, g2))

    n = len(robot_geoms)
    for i in range(n):
        g1 = robot_geoms[i]
        b1 = int(model.geom_bodyid[g1])
        for j in range(i + 1, n):
            g2 = robot_geoms[j]
            b2 = int(model.geom_bodyid[g2])
            if b1 == b2:
                continue
            if _kinematic_tree_distance(model, b1, b2) <= 2:
                continue
            body_pair = (b1, b2) if b1 <= b2 else (b2, b1)
            if body_pair in excluded_body_id_pairs:
                continue
            pairs.append((g1, g2))

    return pairs


def _equality_constrained_body_pairs(model: mujoco.MjModel) -> set[tuple[int, int]]:
    """Return body id pairs rigidly tied together by a connect/weld equality constraint.

    ``eq_obj1id``/``eq_obj2id`` hold body ids only for ``mjEQ_CONNECT`` and
    ``mjEQ_WELD`` (for other equality types, e.g. ``mjEQ_JOINT``, they index
    joints instead); those two types are the ones actually asserting "these
    two bodies touch by design", so only they are read here. This catches
    cases mere kinematic-tree adjacency misses, e.g. the Robotiq 2F-85's
    ``<connect>``-constrained follower/coupler four-bar-linkage pair, which
    are siblings-once-removed (not parent-child) in the body tree yet are
    held flush against each other by the equality constraint.
    """
    connect_val = int(mujoco.mjtEq.mjEQ_CONNECT)
    weld_val = int(mujoco.mjtEq.mjEQ_WELD)
    pairs: set[tuple[int, int]] = set()
    for i in range(model.neq):
        if int(model.eq_type[i]) not in (connect_val, weld_val):
            continue
        b1 = int(model.eq_obj1id[i])
        b2 = int(model.eq_obj2id[i])
        if b1 == b2:
            continue
        pairs.add((b1, b2) if b1 <= b2 else (b2, b1))
    return pairs


def _resolve_excluded_body_id_pairs(
    model: mujoco.MjModel, name_pairs: tuple[tuple[str, str], ...]
) -> set[tuple[int, int]]:
    """Resolve (body_name1, body_name2) pairs to canonicalized body-id pairs.

    Filters expected-by-design contacts (e.g. a gripper's intentional grasp
    on the payload, which registers a real mj_collision penetration at every
    configuration) out of the collision scan. Each side of a pair may be an
    exact body name or a trailing-underscore subtree prefix (see
    ``_matching_body_ids``); every id matching name1 is paired with every id
    matching name2. Unresolvable names (body not in this model) contribute no
    pairs, so the same config can be reused across payload variants.
    """
    resolved: set[tuple[int, int]] = set()
    for name1, name2 in name_pairs:
        for id1 in _matching_body_ids(model, name1):
            for id2 in _matching_body_ids(model, name2):
                if id1 == id2:
                    continue
                resolved.add((id1, id2) if id1 <= id2 else (id2, id1))
    return resolved


@dataclass(frozen=True)
class CollisionConfig:
    # Deprecated: read only by the pre-mj_collision analytic checker. Kept for
    # config/YAML backward compatibility (identification_default.yaml sets
    # these); ignored by the current mj_geomDistance-based check.
    ground_z_min: float = 0.327
    self_collision_min_dist: float = 0.02
    self_collision_radii: list[float] = field(
        default_factory=lambda: list(_UR5E_SELF_COLLISION_RADII)
    )
    payload_half_extents: list[float] | None = None
    payload_offset: list[float] | None = None
    safety_margin: float = 0.05

    # Active: consumed by CollisionChecker below; filters both self-collision
    # and robot-vs-environment pairs. Default excludes the
    # gripper<->payload subtree pair: the payload is rigidly mounted on
    # gripper_base (see names.py / model_builder attachment), so the
    # finger pads/followers grip it by design at every configuration
    # (~-4 to -7mm mj_collision penetration at home). That is an intentional
    # grasp contact, not a violation, and excluding it does not affect
    # detection of real self-collisions (e.g. forearm_link vs.
    # gripper_base_mount) or ground/table penetration, since neither side of
    # those pairs matches the "payload_" prefix.
    excluded_body_name_pairs: tuple[tuple[str, str], ...] = (("gripper_", "payload_"),)
    # Subtracted from the raw mj_geomDistance min distance, so a future pass can
    # fold in the visible-mesh-vs-collision-geom gap without touching
    # check_single_config (Phase B receiver; 0.0 = no margin applied yet).
    safety_margin_m: float = 0.0
    # Cutoff passed to mj_geomDistance: pairs farther apart than this are not
    # guaranteed an exact distance (the underlying narrowphase may return
    # distmax itself instead of the true distance). 0.3m comfortably exceeds
    # any clearance this checker needs to resolve accurately.
    distmax: float = 0.3


class CollisionChecker:
    def __init__(
        self,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        config: CollisionConfig | None = None,
    ) -> None:
        self.model = model
        self.data = data
        self.config = config or CollisionConfig()

        # Fail fast if the model doesn't look like a UR5e (missing an arm link).
        for name in _UR5E_LINK_NAMES:
            if get_named_object_id(model, mujoco.mjtObj.mjOBJ_BODY, name) is None:
                raise ValueError(f"Link body not found: {name}")

        payload_id = get_named_object_id(model, mujoco.mjtObj.mjOBJ_BODY, names.PAYLOAD_BODY)

        # Payload box geometry: from config or auto-extract from model. The box may
        # live on a nested child body (red block), so track the geom's own parent
        # body id for correct pose evaluation. Not consumed by the mj_geomDistance
        # check below (the real payload geom, if any, is already part of the
        # compiled model and picked up automatically); kept as introspectable
        # metadata for callers/tests.
        if self.config.payload_half_extents is not None and self.config.payload_offset is not None:
            # Use payload_box_mount if it exists, otherwise fall back to
            # gripper_mount as the reference body for the virtual payload box.
            if payload_id is not None:
                self._payload_body_id = payload_id
            else:
                self._payload_body_id = get_named_object_id(
                    model, mujoco.mjtObj.mjOBJ_BODY, names.GRIPPER_MOUNT_BODY
                )
            self._payload_half_extents = np.array(
                self.config.payload_half_extents, dtype=np.float64
            )
            self._payload_offset = np.array(self.config.payload_offset, dtype=np.float64)
        elif payload_id is not None:
            geom_body_id, he, off = _find_payload_box_geom(model, names.PAYLOAD_BODY)
            self._payload_body_id = geom_body_id
            self._payload_half_extents = he
            self._payload_offset = off
        else:
            self._payload_body_id = None
            self._payload_half_extents = np.zeros(3)
            self._payload_offset = np.zeros(3)

        # Skeleton exclusion filter (empty unless the caller opts in) plus any
        # body pairs the model itself ties together with a connect/weld
        # equality constraint; see CollisionConfig.excluded_body_name_pairs
        # and _equality_constrained_body_pairs.
        self._excluded_body_id_pairs = _resolve_excluded_body_id_pairs(
            model, self.config.excluded_body_name_pairs
        ) | _equality_constrained_body_pairs(model)

        # Geom pairs monitored by mj_geomDistance in check_single_config; see
        # _enumerate_monitor_pairs for the filtering this replicates.
        self._monitor_pairs = _enumerate_monitor_pairs(model, self._excluded_body_id_pairs)

        # Split box-vs-box pairs out from the rest: mj_geomDistance under
        # MuJoCo's native CCD pipeline (the default since 3.3.0) was found
        # empirically to return a spurious exact 0.0, with a `fromto`
        # segment far outside either box, for box-box pairs whose relative
        # orientation is an exact axis permutation (e.g. this project's
        # payload box hanging dead-vertical off the gripper at the home
        # pose). Perturbing the query configuration by as little as 1e-4 rad
        # away from that degenerate orientation recovers the correct,
        # continuous distance, and that recovered value matches what the
        # legacy CCD pipeline (box-box uses a dedicated analytic routine
        # there, so no such degeneracy) returns at the exact degenerate
        # point too -- so check_single_config uses legacy CCD for box-box
        # pairs specifically. It is not used for every pair: legacy CCD is
        # measurably less accurate (~1-2cm off in spot checks here) for the
        # capsule/cylinder/mesh pairs that make up the rest of the arm and
        # gripper, so native CCD (MuJoCo's documented-more-accurate default)
        # stays in use for those.
        box_type = int(mujoco.mjtGeom.mjGEOM_BOX)
        self._monitor_pairs_boxbox = [
            (g1, g2)
            for g1, g2 in self._monitor_pairs
            if model.geom_type[g1] == box_type and model.geom_type[g2] == box_type
        ]
        boxbox_set = set(self._monitor_pairs_boxbox)
        self._monitor_pairs_boxbox_set = boxbox_set

    def _retry_native_zero_distance(
        self,
        g1: int,
        g2: int,
        distmax: float,
        fromto: np.ndarray,
    ) -> float:
        """Retry a zero distance after distance-preserving common rigid motions."""
        original_pos = self.data.geom_xpos[[g1, g2]].copy()
        original_mat = self.data.geom_xmat[[g1, g2]].copy()
        try:
            for rotation, translation in _NATIVE_CCD_RETRY_TRANSFORMS:
                self.data.geom_xpos[g1] = rotation @ original_pos[0] + translation
                self.data.geom_xpos[g2] = rotation @ original_pos[1] + translation
                self.data.geom_xmat[g1] = (rotation @ original_mat[0].reshape(3, 3)).ravel()
                self.data.geom_xmat[g2] = (rotation @ original_mat[1].reshape(3, 3)).ravel()
                distance = mujoco.mj_geomDistance(self.model, self.data, g1, g2, distmax, fromto)
                if distance != 0.0:
                    return float(distance)
        finally:
            self.data.geom_xpos[g1], self.data.geom_xpos[g2] = original_pos
            self.data.geom_xmat[g1], self.data.geom_xmat[g2] = original_mat
        return 0.0

    def _run_kinematics(self, q: np.ndarray) -> None:
        """Write arm qpos and run mj_forward (positions + derived quantities).

        Non-arm DoFs (e.g. gripper joints) in ``data.qpos[n:]`` are left
        untouched so that a payload's world pose reflects the caller's
        current gripper state instead of a hard-coded zero configuration.
        """
        n = q.shape[0]
        if n > self.model.nq:
            raise ValueError(f"q has {n} elements but model.nq is {self.model.nq}")
        self.data.qpos[:n] = q
        mujoco.mj_forward(self.model, self.data)

    def check_single_config(self, q: np.ndarray) -> float:
        """Return minimum clearance for a single configuration.

        Evaluates ``mj_geomDistance`` on every monitored geom pair (see
        ``_enumerate_monitor_pairs``): robot-vs-environment and self-collision
        pairs, with same-body/adjacent-body/gripper-payload pairs already
        filtered out of ``self._monitor_pairs``. Unlike the previous
        ``mj_collision``-based check, ``mj_geomDistance`` is continuous and
        signed for every pair regardless of whether the geoms are actually
        touching, so this returns a real-valued clearance (not +inf) as long
        as at least one monitored pair exists — no discontinuity at the
        contact-margin boundary, which is what made the finite-difference
        gradients used by SLSQP NaN out. Sign convention matches the legacy
        checker: positive = clearance, negative = penetration depth.

        Box-vs-box pairs (``self._monitor_pairs_boxbox``) are queried with
        MuJoCo's legacy CCD pipeline instead of the native default; see the
        comment on that attribute in ``__init__`` for why. Other pairs stay on
        native CCD, but a suspicious exact zero is retried after a common
        distance-preserving rigid transform. If both native retries remain
        zero, legacy CCD is used as a final fallback. The model's disable flags
        and temporary geom poses are restored afterward so this doesn't leak
        into any other collision detection that shares this model/data pair.
        """
        return float(np.min(self.evaluate_pair_clearances(q)))

    @property
    def monitor_pairs(self) -> tuple[tuple[int, int], ...]:
        """Return monitored geom pairs in their stable evaluation order."""
        return tuple(self._monitor_pairs)

    def _evaluate_pair_indices_current_state(
        self, pair_indices: Sequence[int]
    ) -> np.ndarray:
        """Evaluate selected monitor-pair indices after kinematics has been updated."""
        selected = [int(index) for index in pair_indices]
        if not selected:
            return np.empty(0, dtype=np.float64)
        unique = list(dict.fromkeys(selected))
        for pair_index in unique:
            if not 0 <= pair_index < len(self._monitor_pairs):
                raise IndexError(f"collision pair index out of range: {pair_index}")

        original_disableflags = self.model.opt.disableflags
        distmax = self.config.distmax
        fromto = np.zeros(6)
        values: dict[int, float] = {}
        unresolved_native_zeros: list[tuple[int, int, int]] = []
        boxbox: list[tuple[int, int, int]] = []
        try:
            for pair_index in unique:
                g1, g2 = self._monitor_pairs[pair_index]
                if (g1, g2) in self._monitor_pairs_boxbox_set:
                    boxbox.append((pair_index, g1, g2))
                    continue
                d = mujoco.mj_geomDistance(self.model, self.data, g1, g2, distmax, fromto)
                if d == 0.0:
                    d = self._retry_native_zero_distance(g1, g2, distmax, fromto)
                if d == 0.0:
                    unresolved_native_zeros.append((pair_index, g1, g2))
                    continue
                values[pair_index] = float(d - self.config.safety_margin_m)
            self.model.opt.disableflags = (
                original_disableflags | mujoco.mjtDisableBit.mjDSBL_NATIVECCD
            )
            for pair_index, g1, g2 in [*boxbox, *unresolved_native_zeros]:
                d = mujoco.mj_geomDistance(self.model, self.data, g1, g2, distmax, fromto)
                values[pair_index] = float(d - self.config.safety_margin_m)
        finally:
            self.model.opt.disableflags = original_disableflags
        return np.asarray([values[index] for index in selected], dtype=np.float64)

    def evaluate_selected_pair_clearances(
        self, q: np.ndarray, pair_indices: Sequence[int]
    ) -> np.ndarray:
        """Return selected pair clearances for one configuration in input order."""
        self._run_kinematics(q)
        return self._evaluate_pair_indices_current_state(pair_indices)

    def evaluate_pair_clearances(self, q: np.ndarray) -> np.ndarray:
        """Return one signed clearance per monitored geom pair for a configuration."""
        return self.evaluate_selected_pair_clearances(q, range(len(self._monitor_pairs)))

    def evaluate_trajectory_pair_clearances(self, q_trajectory: np.ndarray) -> np.ndarray:
        """Return signed clearances with shape ``(n_steps, n_pairs)``."""
        return np.stack([self.evaluate_pair_clearances(q) for q in q_trajectory], axis=0)

    def evaluate_selected_trajectory_pair_clearances(
        self,
        q_trajectory: np.ndarray,
        keys: Sequence[tuple[int, int]],
    ) -> np.ndarray:
        """Return selected ``(time, pair)`` clearances in input order."""
        selected = [tuple(map(int, key)) for key in keys]
        if not selected:
            return np.empty(0, dtype=np.float64)

        by_time: dict[int, list[tuple[int, int]]] = {}
        for output_index, (time_index, pair_index) in enumerate(selected):
            by_time.setdefault(time_index, []).append((output_index, pair_index))

        clearances = np.empty(len(selected), dtype=np.float64)
        for time_index, requests in by_time.items():
            self._run_kinematics(q_trajectory[time_index])
            values = self._evaluate_pair_indices_current_state(
                [pair_index for _, pair_index in requests]
            )
            for (output_index, _), value in zip(requests, values, strict=True):
                clearances[output_index] = value
        return clearances

    def compute_min_clearance(self, q_trajectory: np.ndarray) -> float:
        """Return minimum clearance over full trajectory."""
        return float(np.min(self.evaluate_trajectory_pair_clearances(q_trajectory)))

    @staticmethod
    def _box_capsule_clearance(
        box_center: np.ndarray,
        box_rot: np.ndarray,
        half_extents: np.ndarray,
        cap_p1_world: np.ndarray,
        cap_p2_world: np.ndarray,
        cap_radius: float,
    ) -> float:
        """Deprecated: analytic box-capsule surface distance.

        Not called by check_single_config anymore (superseded first by
        mj_collision, now by mj_geomDistance), but kept because tests
        exercise it directly as a unit test of the underlying geometry math.
        """
        p1_local = box_rot.T @ (cap_p1_world - box_center)
        p2_local = box_rot.T @ (cap_p2_world - box_center)
        seg_dist = _segment_aabb_distance(p1_local, p2_local, half_extents)
        return seg_dist - cap_radius


def make_collision_constraint(
    cache: _TrajectoryCache,
    collision_checker: CollisionChecker,
) -> Callable[[np.ndarray], float]:
    """Return f(x)->float >= 0 iff trajectory is collision-free."""

    def constraint(x: np.ndarray) -> float:
        sample = cache.get(x)
        return collision_checker.compute_min_clearance(sample.position)

    return constraint
