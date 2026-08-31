from __future__ import annotations

import hashlib
import json
import math
import os
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

CHECKPOINT_SCHEMA_VERSION = 1
MANIFEST_SCHEMA_VERSION = 1


def _canonical_json(payload: dict[str, Any]) -> str:
    return json.dumps(
        _json_compatible(payload), sort_keys=True, separators=(",", ":"), allow_nan=False
    )


def _json_compatible(value: Any) -> Any:
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {key: _json_compatible(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_compatible(item) for item in value]
    return value


def semantic_fingerprint(payload: dict[str, Any]) -> str:
    """Return a stable SHA-256 fingerprint for a resolved semantic payload."""
    return hashlib.sha256(_canonical_json(payload).encode()).hexdigest()


def atomic_write_json(path: Path, payload: dict[str, Any]) -> None:
    """Durably replace a JSON file using a sibling temporary file."""
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f".{path.name}.tmp-{os.getpid()}")
    with open(temporary, "w", encoding="utf-8") as stream:
        json.dump(_json_compatible(payload), stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write("\n")
        stream.flush()
        os.fsync(stream.fileno())
    os.replace(temporary, path)
    directory_fd = os.open(path.parent, os.O_RDONLY)
    try:
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)


def load_jsonl_recover_tail(path: Path) -> list[dict[str, Any]]:
    """Load JSONL while ignoring only an incomplete final line."""
    if not path.exists():
        return []
    lines = path.read_bytes().splitlines(keepends=True)
    records: list[dict[str, Any]] = []
    for index, raw_line in enumerate(lines):
        if not raw_line.strip():
            continue
        try:
            records.append(json.loads(raw_line))
        except (json.JSONDecodeError, UnicodeDecodeError):
            is_final = index == len(lines) - 1
            incomplete = not raw_line.endswith((b"\n", b"\r"))
            if is_final and incomplete:
                break
            raise ValueError(f"corrupt JSONL record {index + 1} in {path}") from None
    return records


@dataclass
class SegmentRecord:
    segment_index: int
    reason: str
    start_iteration: int
    start_x: list[float]
    iteration_budget: int
    end_iteration: int | None = None
    solver_success: bool | None = None
    solver_status: int | None = None
    solver_message: str | None = None


@dataclass
class RestartCheckpoint:
    restart_index: int
    cumulative_iteration: int
    cumulative_function_evals: int
    solver_candidate_x: list[float]
    solver_candidate_z: list[float]
    accepted_x: list[float] | None
    incumbent_x: list[float] | None
    incumbent_objective: float | None
    incumbent_condition_number: float | None
    incumbent_named_margins: dict[str, float | None] = field(default_factory=dict)
    incumbent_iteration: int | None = None
    incumbent_updates: int = 0
    working_set: dict[str, list] = field(default_factory=dict)
    segments: list[dict[str, Any]] = field(default_factory=list)
    schema_version: int = CHECKPOINT_SCHEMA_VERSION
    restart_complete: bool = False

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)

    @classmethod
    def from_dict(cls, payload: dict[str, Any]) -> RestartCheckpoint:
        version = payload.get("schema_version")
        if version != CHECKPOINT_SCHEMA_VERSION:
            raise ValueError(
                f"checkpoint schema {version!r} is incompatible with {CHECKPOINT_SCHEMA_VERSION}"
            )
        return cls(**payload)


@dataclass
class RunManifest:
    resolved_config: dict[str, Any]
    q0: list[float]
    initial_points: list[list[float]]
    seed: int
    model_fingerprint: str
    payload_sha256: str | None
    git_commit: str | None
    git_dirty: bool
    max_total_iterations: int
    n_workers: int
    warm_restart: bool = True
    exact_solver_state_restored: bool = False
    schema_version: int = MANIFEST_SCHEMA_VERSION
    semantic_sha256: str = ""

    def semantic_payload(self) -> dict[str, Any]:
        payload = asdict(self)
        for key in ("max_total_iterations", "n_workers", "semantic_sha256"):
            payload.pop(key)
        return payload

    def finalize(self) -> RunManifest:
        self.semantic_sha256 = semantic_fingerprint(self.semantic_payload())
        return self

    def to_dict(self) -> dict[str, Any]:
        if not self.semantic_sha256:
            self.finalize()
        return asdict(self)

    @classmethod
    def from_dict(cls, payload: dict[str, Any]) -> RunManifest:
        manifest = cls(**payload)
        if manifest.schema_version != MANIFEST_SCHEMA_VERSION:
            raise ValueError(
                f"manifest schema {manifest.schema_version} is incompatible with "
                f"{MANIFEST_SCHEMA_VERSION}"
            )
        expected = semantic_fingerprint(manifest.semantic_payload())
        if manifest.semantic_sha256 != expected:
            raise ValueError("manifest semantic fingerprint is invalid")
        return manifest

    def assert_resume_compatible(self, requested: RunManifest) -> None:
        if requested.max_total_iterations < self.max_total_iterations:
            raise ValueError("max_total_iterations cannot be reduced when resuming")
        if semantic_fingerprint(requested.semantic_payload()) != self.semantic_sha256:
            raise ValueError(
                "resume settings differ from the saved objective, trajectory, constraints, "
                "model, code, q0, seed, or initial points"
            )


class RestartStore:
    """Crash-safe persistence owned by one restart directory."""

    def __init__(self, root: str | Path, restart_index: int) -> None:
        self.path = Path(root) / f"restart_{restart_index:02d}"
        self.path.mkdir(parents=True, exist_ok=True)
        self.journal_path = self.path / "iterations.jsonl"
        self.checkpoint_path = self.path / "checkpoint.json"
        self.result_path = self.path / "restart_result.json"

    def append_iteration(self, payload: dict[str, Any]) -> None:
        record = {"schema_version": CHECKPOINT_SCHEMA_VERSION, **payload}
        encoded = _canonical_json(record) + "\n"
        with open(self.journal_path, "a", encoding="utf-8") as stream:
            stream.write(encoded)
            stream.flush()
            os.fsync(stream.fileno())

    def write_checkpoint(self, checkpoint: RestartCheckpoint) -> None:
        atomic_write_json(self.checkpoint_path, checkpoint.to_dict())

    def load_checkpoint(self) -> RestartCheckpoint | None:
        atomic_checkpoint: RestartCheckpoint | None = None
        if self.checkpoint_path.exists():
            try:
                with open(self.checkpoint_path, encoding="utf-8") as stream:
                    atomic_checkpoint = RestartCheckpoint.from_dict(json.load(stream))
            except (OSError, ValueError, json.JSONDecodeError, TypeError):
                pass
        records = load_jsonl_recover_tail(self.journal_path)
        journal_checkpoint: RestartCheckpoint | None = None
        if records:
            checkpoint_payload = records[-1].get("checkpoint")
            if checkpoint_payload:
                journal_checkpoint = RestartCheckpoint.from_dict(checkpoint_payload)
        candidates = [
            candidate
            for candidate in (atomic_checkpoint, journal_checkpoint)
            if candidate is not None
        ]
        return max(candidates, key=lambda item: item.cumulative_iteration, default=None)

    def write_result(self, payload: dict[str, Any]) -> None:
        atomic_write_json(
            self.result_path,
            {"schema_version": CHECKPOINT_SCHEMA_VERSION, **payload},
        )

    def load_result(self) -> dict[str, Any] | None:
        if not self.result_path.exists():
            return None
        with open(self.result_path, encoding="utf-8") as stream:
            payload = json.load(stream)
        if payload.pop("schema_version", None) != CHECKPOINT_SCHEMA_VERSION:
            raise ValueError(f"incompatible restart result: {self.result_path}")
        return payload
