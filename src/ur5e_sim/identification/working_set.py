from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING, NamedTuple

import mujoco
import numpy as np

from ur5e_sim.core import names
from ur5e_sim.identification.collision import CollisionChecker, CollisionConfig
from ur5e_sim.identification.workspace import (
    EeVelocityConfig,
    WorkspaceConstraintConfig,
    evaluate_ee_velocity_margins,
    evaluate_payload_workspace_margins,
    evaluate_selected_ee_velocity_margins,
    evaluate_selected_payload_workspace_margins,
)

if TYPE_CHECKING:
    from ur5e_sim.identification.constraints import _TrajectoryCache


class WorkspaceKey(NamedTuple):
    time_index: int
    point_index: int
    face_index: int


class CollisionKey(NamedTuple):
    time_index: int
    pair_index: int


@dataclass(frozen=True)
class WorkingSetConfig:
    """Selection and scaling settings for nonlinear trajectory constraints."""

    workspace_size: int = 18
    workspace_max_size: int = 36
    collision_size: int = 24
    collision_max_size: int = 48
    ee_velocity_size: int = 12
    ee_velocity_max_size: int = 24
    workspace_scale_m: float = 0.01
    collision_scale_m: float = 0.01
    ee_velocity_scale_m_s: float = 0.05
    add_threshold: float = 1.0
    drop_threshold: float = 2.0
    drop_after_updates: int = 2
    workspace_time_separation_s: float = 0.1
    collision_time_separation_s: float = 0.05
    ee_velocity_time_separation_s: float = 0.1

    def __post_init__(self) -> None:
        for name, value in (
            ("workspace_size", self.workspace_size),
            ("workspace_max_size", self.workspace_max_size),
            ("collision_size", self.collision_size),
            ("collision_max_size", self.collision_max_size),
            ("ee_velocity_size", self.ee_velocity_size),
            ("ee_velocity_max_size", self.ee_velocity_max_size),
        ):
            if value < 0:
                raise ValueError(f"{name} must be >= 0")
        if self.workspace_size > self.workspace_max_size:
            raise ValueError("workspace_size must be <= workspace_max_size")
        if self.collision_size > self.collision_max_size:
            raise ValueError("collision_size must be <= collision_max_size")
        if self.ee_velocity_size > self.ee_velocity_max_size:
            raise ValueError("ee_velocity_size must be <= ee_velocity_max_size")
        for name, value in (
            ("workspace_scale_m", self.workspace_scale_m),
            ("collision_scale_m", self.collision_scale_m),
            ("ee_velocity_scale_m_s", self.ee_velocity_scale_m_s),
        ):
            if value <= 0.0:
                raise ValueError(f"{name} must be > 0")
        if self.add_threshold < 0.0:
            raise ValueError("add_threshold must be >= 0")
        if self.drop_threshold <= self.add_threshold:
            raise ValueError("drop_threshold must be greater than add_threshold")
        if self.drop_after_updates < 1:
            raise ValueError("drop_after_updates must be >= 1")


@dataclass(frozen=True)
class WorkingSetSnapshot:
    workspace: np.ndarray | None = None
    collision: np.ndarray | None = None
    ee_velocity: np.ndarray | None = None


@dataclass
class WorkingSetUpdate:
    added: dict[str, int]
    removed: dict[str, int]
    sizes: dict[str, int]

    @property
    def changed(self) -> bool:
        return any(self.added.values()) or any(self.removed.values())


def _separation_samples(seconds: float, fps: float) -> int:
    return max(1, int(round(seconds * fps)))


def _spaced_worst_indices(values: np.ndarray, count: int, separation: int) -> list[int]:
    """Return low-valued time indices with deterministic temporal separation."""
    if count <= 0 or values.size == 0:
        return []
    allowed = np.arange(values.size)
    if values.size > 2:
        allowed = allowed[1:-1]
    finite = allowed[np.isfinite(values[allowed])]
    if finite.size == 0:
        return []
    if float(np.ptp(values[finite])) <= 1e-14:
        positions = np.linspace(0, finite.size - 1, min(count, finite.size), dtype=int)
        return [int(finite[i]) for i in positions]
    selected: list[int] = []
    for index in finite[np.argsort(values[finite], kind="stable")]:
        i = int(index)
        if all(abs(i - previous) >= separation for previous in selected):
            selected.append(i)
            if len(selected) == count:
                break
    return selected


def _normalized_ee_margin(
    physical_margin: np.ndarray, cfg: EeVelocityConfig, scale: float
) -> np.ndarray:
    speed = cfg.max_linear_velocity - physical_margin
    return (cfg.max_linear_velocity**2 - speed**2) / (2.0 * cfg.max_linear_velocity * scale)


class ActiveWorkingSet:
    """Select and evaluate stable subsets of nonlinear trajectory constraints."""

    def __init__(
        self,
        cache: _TrajectoryCache,
        model: mujoco.MjModel,
        data: mujoco.MjData,
        config: WorkingSetConfig,
        *,
        payload_workspace_config: WorkspaceConstraintConfig | None,
        collision_config: CollisionConfig | None,
        ee_velocity_config: EeVelocityConfig | None,
        payload_body_name: str = names.PAYLOAD_BODY,
    ) -> None:
        self.cache = cache
        self.model = model
        self.data = data
        self.config = config
        self.payload_workspace_config = payload_workspace_config
        self.ee_velocity_config = ee_velocity_config
        self.payload_body_name = payload_body_name
        self.collision_checker = (
            CollisionChecker(model, data, collision_config)
            if collision_config is not None
            else None
        )
        self.workspace_keys: list[WorkspaceKey] = []
        self.collision_keys: list[CollisionKey] = []
        self.ee_velocity_keys: list[int] = []
        self._safe_streaks: dict[tuple[str, tuple[int, ...]], int] = {}
        self._last_x: np.ndarray | None = None
        self._last_snapshot: WorkingSetSnapshot | None = None

    def scan(self, x: np.ndarray) -> WorkingSetSnapshot:
        """Evaluate every nonlinear candidate, caching repeated calls at the same x."""
        x = np.asarray(x, dtype=np.float64)
        if self._last_x is not None and np.array_equal(x, self._last_x):
            assert self._last_snapshot is not None
            return self._last_snapshot
        sample = self.cache.get(x)
        workspace = None
        if self.payload_workspace_config is not None:
            raw = evaluate_payload_workspace_margins(
                self.model,
                self.data,
                sample.position,
                self.payload_workspace_config,
                self.payload_body_name,
            )
            workspace = raw / self.config.workspace_scale_m
        collision = None
        if self.collision_checker is not None:
            raw = self.collision_checker.evaluate_trajectory_pair_clearances(sample.position)
            collision = raw / self.config.collision_scale_m
        ee_velocity = None
        if self.ee_velocity_config is not None:
            raw = evaluate_ee_velocity_margins(
                self.model,
                self.data,
                sample.position,
                sample.velocity,
                self.ee_velocity_config,
            )
            ee_velocity = _normalized_ee_margin(
                raw, self.ee_velocity_config, self.config.ee_velocity_scale_m_s
            )
        snapshot = WorkingSetSnapshot(workspace, collision, ee_velocity)
        self._last_x = x.copy()
        self._last_snapshot = snapshot
        return snapshot

    def minimum_normalized_margin(self, x: np.ndarray) -> float:
        if (
            self.payload_workspace_config is None
            and self.collision_checker is None
            and self.ee_velocity_config is None
        ):
            return float("inf")
        snapshot = self.scan(x)
        margins = [
            float(np.min(values))
            for values in (snapshot.workspace, snapshot.collision, snapshot.ee_velocity)
            if values is not None and values.size
        ]
        return min(margins, default=float("inf"))

    def _evaluate_selected_workspace(
        self, x: np.ndarray, keys: tuple[WorkspaceKey, ...]
    ) -> np.ndarray:
        assert self.payload_workspace_config is not None
        sample = self.cache.get(x)
        margins = evaluate_selected_payload_workspace_margins(
            self.model,
            self.data,
            sample.position,
            self.payload_workspace_config,
            keys,
            self.payload_body_name,
        )
        return margins / self.config.workspace_scale_m

    def _evaluate_selected_collision(
        self, x: np.ndarray, keys: tuple[CollisionKey, ...]
    ) -> np.ndarray:
        assert self.collision_checker is not None
        sample = self.cache.get(x)
        margins = self.collision_checker.evaluate_selected_trajectory_pair_clearances(
            sample.position, keys
        )
        return margins / self.config.collision_scale_m

    def _evaluate_selected_ee_velocity(
        self, x: np.ndarray, keys: tuple[int, ...]
    ) -> np.ndarray:
        assert self.ee_velocity_config is not None
        sample = self.cache.get(x)
        physical_margins = evaluate_selected_ee_velocity_margins(
            self.model,
            self.data,
            sample.position,
            sample.velocity,
            self.ee_velocity_config,
            keys,
        )
        return _normalized_ee_margin(
            physical_margins,
            self.ee_velocity_config,
            self.config.ee_velocity_scale_m_s,
        )

    def _workspace_ranked(self, snapshot: WorkingSetSnapshot) -> list[WorkspaceKey]:
        values = snapshot.workspace
        if values is None or self.config.workspace_max_size == 0:
            return []
        n_faces = values.shape[2]
        per_face = max(1, self.config.workspace_max_size // max(1, n_faces))
        separation = _separation_samples(self.config.workspace_time_separation_s, self.cache.fps)
        ranked: list[tuple[int, float, WorkspaceKey]] = []
        for face in range(n_faces):
            support = np.min(values[:, :, face], axis=1)
            time_indices = _spaced_worst_indices(support, per_face, separation)
            for event_rank, time_index in enumerate(time_indices):
                point_index = int(np.argmin(values[time_index, :, face]))
                key = WorkspaceKey(time_index, point_index, face)
                ranked.append((event_rank, float(values[key]), key))
        ranked.sort(key=lambda item: (item[0], item[1], item[2]))
        return [key for _, _, key in ranked[: self.config.workspace_max_size]]

    def _collision_ranked(self, snapshot: WorkingSetSnapshot) -> list[CollisionKey]:
        values = snapshot.collision
        if values is None or self.config.collision_max_size == 0:
            return []
        events_per_pair = 3
        n_pair_channels = max(1, self.config.collision_max_size // events_per_pair)
        pair_order = np.argsort(np.min(values, axis=0), kind="stable")[:n_pair_channels]
        separation = _separation_samples(self.config.collision_time_separation_s, self.cache.fps)
        ranked: list[tuple[float, CollisionKey]] = []
        for pair_index in pair_order:
            for time_index in _spaced_worst_indices(
                values[:, pair_index], events_per_pair, separation
            ):
                key = CollisionKey(time_index, int(pair_index))
                ranked.append((float(values[key]), key))
        ranked.sort(key=lambda item: (item[0], item[1]))
        return [key for _, key in ranked[: self.config.collision_max_size]]

    def _ee_velocity_ranked(self, snapshot: WorkingSetSnapshot) -> list[int]:
        values = snapshot.ee_velocity
        if values is None or self.config.ee_velocity_max_size == 0:
            return []
        separation = _separation_samples(self.config.ee_velocity_time_separation_s, self.cache.fps)
        return _spaced_worst_indices(values, self.config.ee_velocity_max_size, separation)

    @staticmethod
    def _key_tuple(key: WorkspaceKey | CollisionKey | int) -> tuple[int, ...]:
        return (key,) if isinstance(key, int) else tuple(key)

    def _update_family(
        self,
        family: str,
        current: list,
        ranked: list,
        values: np.ndarray | None,
        initial_size: int,
        max_size: int,
    ) -> tuple[list, int, int]:
        if values is None or max_size == 0:
            return [], 0, len(current)

        def margin(key) -> float:
            return float(values[key])

        retained: list = []
        for key in current:
            streak_key = (family, self._key_tuple(key))
            if margin(key) > self.config.drop_threshold:
                streak = self._safe_streaks.get(streak_key, 0) + 1
            else:
                streak = 0
            self._safe_streaks[streak_key] = streak
            if margin(key) < 0.0 or streak < self.config.drop_after_updates:
                retained.append(key)

        requested = [key for key in ranked if margin(key) <= self.config.add_threshold]
        for key in ranked:
            if len(requested) >= initial_size:
                break
            if key not in requested:
                requested.append(key)

        combined = list(dict.fromkeys([*retained, *requested]))
        combined.sort(
            key=lambda key: (
                margin(key) >= 0.0,
                key not in requested,
                margin(key),
                key,
            )
        )
        selected = combined[:max_size]
        old_set = set(current)
        new_set = set(selected)
        for key in new_set - old_set:
            self._safe_streaks[(family, self._key_tuple(key))] = 0
        for key in old_set - new_set:
            self._safe_streaks.pop((family, self._key_tuple(key)), None)
        return selected, len(new_set - old_set), len(old_set - new_set)

    def update(self, x: np.ndarray) -> WorkingSetUpdate:
        snapshot = self.scan(x)
        self.workspace_keys, wa, wr = self._update_family(
            "workspace",
            self.workspace_keys,
            self._workspace_ranked(snapshot),
            snapshot.workspace,
            self.config.workspace_size,
            self.config.workspace_max_size,
        )
        self.collision_keys, ca, cr = self._update_family(
            "collision",
            self.collision_keys,
            self._collision_ranked(snapshot),
            snapshot.collision,
            self.config.collision_size,
            self.config.collision_max_size,
        )
        self.ee_velocity_keys, ea, er = self._update_family(
            "ee_velocity",
            self.ee_velocity_keys,
            self._ee_velocity_ranked(snapshot),
            snapshot.ee_velocity,
            self.config.ee_velocity_size,
            self.config.ee_velocity_max_size,
        )
        return WorkingSetUpdate(
            added={"workspace": wa, "collision": ca, "ee_velocity": ea},
            removed={"workspace": wr, "collision": cr, "ee_velocity": er},
            sizes={
                "workspace": len(self.workspace_keys),
                "collision": len(self.collision_keys),
                "ee_velocity": len(self.ee_velocity_keys),
            },
        )

    def scipy_constraints(self) -> list[dict]:
        """Build vector constraints whose identities stay fixed until the next update."""
        constraints: list[dict] = []
        if self.workspace_keys:
            keys = tuple(self.workspace_keys)
            constraints.append(
                {
                    "type": "ineq",
                    "name": "payload_workspace",
                    "fun": lambda x, selected=keys: self._evaluate_selected_workspace(
                        x, selected
                    ),
                }
            )
        if self.collision_keys:
            keys = tuple(self.collision_keys)
            constraints.append(
                {
                    "type": "ineq",
                    "name": "collision",
                    "fun": lambda x, selected=keys: self._evaluate_selected_collision(
                        x, selected
                    ),
                }
            )
        if self.ee_velocity_keys:
            keys = tuple(self.ee_velocity_keys)
            constraints.append(
                {
                    "type": "ineq",
                    "name": "ee_velocity",
                    "fun": lambda x, selected=keys: self._evaluate_selected_ee_velocity(
                        x, selected
                    ),
                }
            )
        return constraints

    def describe(self) -> dict[str, list[list[int] | int]]:
        pairs = self.collision_checker.monitor_pairs if self.collision_checker is not None else ()
        return {
            "workspace": [list(key) for key in self.workspace_keys],
            "collision": [[key.time_index, *pairs[key.pair_index]] for key in self.collision_keys],
            "ee_velocity": list(self.ee_velocity_keys),
        }

    def export_keys(self) -> dict[str, list[list[int] | int]]:
        """Export stable internal keys suitable for checkpoint restoration."""
        return {
            "workspace": [list(key) for key in self.workspace_keys],
            "collision": [list(key) for key in self.collision_keys],
            "ee_velocity": list(self.ee_velocity_keys),
        }

    def restore_keys(self, payload: dict[str, list]) -> None:
        """Restore a saved key set and reset transient safety streaks."""
        workspace = [WorkspaceKey(*map(int, key)) for key in payload.get("workspace", [])]
        collision = [CollisionKey(*map(int, key)) for key in payload.get("collision", [])]
        ee_velocity = [int(key) for key in payload.get("ee_velocity", [])]
        if len(workspace) > self.config.workspace_max_size:
            raise ValueError("saved workspace working set exceeds configured maximum")
        if len(collision) > self.config.collision_max_size:
            raise ValueError("saved collision working set exceeds configured maximum")
        if len(ee_velocity) > self.config.ee_velocity_max_size:
            raise ValueError("saved EE velocity working set exceeds configured maximum")
        self.workspace_keys = workspace
        self.collision_keys = collision
        self.ee_velocity_keys = ee_velocity
        self._safe_streaks.clear()
        self._last_x = None
        self._last_snapshot = None
