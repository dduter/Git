"""Shared error, collision, and debugging logger for all ROS 2 nodes and Isaac Sim scripts.

Writes standardized entries under <repo_root>/logs/:
- logs/system_debug.log       : human-readable leveled logs (INFO/WARN/ERROR + traceback)
- logs/collision_error.jsonl  : structured JSONL events for COLLISION, GRASP_FAIL, PATH_BLOCKED, INTERLOCK, OVERLOAD
"""

from __future__ import annotations

import json
import traceback
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterable, Optional, Sequence


VALID_EVENT_TYPES = {
    "COLLISION",
    "GRASP_FAIL",
    "PATH_BLOCKED",
    "INTERLOCK",
    "OVERLOAD",
    "NODE_ERROR",
}


class SystemDebugLogger:
    """Thread-safe append-only logger matching Blueprint Section 1.4."""

    def __init__(self, log_dir: Path | str, node_name: str):
        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.node_name = node_name
        self.debug_log_path = self.log_dir / "system_debug.log"
        self.collision_jsonl_path = self.log_dir / "collision_error.jsonl"

    @staticmethod
    def _utc_now() -> str:
        return datetime.now(timezone.utc).isoformat()

    def log_debug(
        self,
        level: str,
        message: str,
        robot_id: str = "system",
        state_phase: str = "IDLE",
        exc: Optional[BaseException] = None,
    ) -> str:
        """Append one leveled line (plus optional traceback) to logs/system_debug.log."""
        lvl = level.upper()
        ts = self._utc_now()
        line = f"[{ts}] [{lvl}] [{self.node_name}] [robot={robot_id}] [phase={state_phase}] {message}"
        if exc is not None:
            tb = "".join(traceback.format_exception(type(exc), exc, exc.__traceback__)).rstrip()
            line = f"{line}\n{tb}"
        with self.debug_log_path.open("a", encoding="utf-8") as f:
            f.write(line + "\n")
        return line

    def log_event(
        self,
        event_type: str,
        robot_id: str,
        object_pair: str = "",
        contact_force_n: float = 0.0,
        pose_world: Optional[Sequence[float]] = None,
        joint_positions: Optional[Iterable[float]] = None,
        snapshot_path: str = "",
        detail: str = "",
    ) -> dict:
        """Append one structured event JSON line to logs/collision_error.jsonl."""
        ev = event_type.upper()
        if ev not in VALID_EVENT_TYPES:
            ev = "NODE_ERROR"

        record = {
            "timestamp_utc": self._utc_now(),
            "node_name": self.node_name,
            "event_type": ev,
            "robot_id": robot_id,
            "object_pair": object_pair,
            "contact_force_n": round(float(contact_force_n), 3),
            "pose_world": [round(float(v), 4) for v in pose_world] if pose_world is not None else [],
            "joint_positions": [round(float(v), 4) for v in joint_positions] if joint_positions is not None else [],
            "snapshot_path": snapshot_path,
            "detail": detail,
        }
        with self.collision_jsonl_path.open("a", encoding="utf-8") as f:
            f.write(json.dumps(record, ensure_ascii=False) + "\n")
        return record
