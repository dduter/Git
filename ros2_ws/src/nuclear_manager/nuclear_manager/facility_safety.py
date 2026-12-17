"""Facility-wide industrial safety supervisor, gate/dock interlock tracker, and telemetry aggregator.

Pure-Python deterministic engine (zero-ROS) used by NuclearManagerNode and unit tests:
- Global safety state machine: NORMAL -> WARNING -> INTERLOCK_HOLD -> EMERGENCY_STOP
- Automatic E-Stop escalation on critical PatrolAlerts, severe collisions (>=50N), or overload (>180kg)
- Pre-Reset safety verification (refuses reset if overload/keepout/critical dose persists) + Operator Audit Log
- ISO 10218-2 automatic KUKA dock interlock tracking + Shielded Gate single-occupancy Zone Lock
- Duplicate drum ID idempotency guard (protects against high-rate /vision/drum_inspection repeats)
- Slot rollback transaction safety (prevents ghost bay occupancy on failed/canceled robot actions)
- Patrol robot Heartbeat Watchdog (5.0s silence -> COMM_LOST + WARNING)
- ISA-18.2 alarm flooding deduplication (merges repeated alerts within 5.0s window with count badge)
- Atomic JSON state snapshot persistence & optional restore across node restarts
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import time
from typing import Deque, Dict, List, Optional, Set, Tuple

from nuclear_manager.rule_validator import RuleValidator
from nuclear_manager.safety_guard import SafetyGuard

CRITICAL_ALERT_TYPES = {
    "ESTOP_TRIGGERED",
    "HIGH_DOSE_RETREAT",
    "KEEPOUT_VIOLATION",
    "SENSOR_FAULT",
    "LOCALIZATION_LOST",
}


@dataclass
class AlertRecord:
    timestamp_utc: str
    source: str
    alert_type: str
    severity: str
    zone_id: str
    summary: str
    dose_msvh: float = 0.0
    acknowledged: bool = False
    count: int = 1
    last_seen_utc: str = ""
    snapshot_file: str = ""
    _last_seen_mono: float = 0.0

    def to_dict(self) -> dict:
        return {
            "timestamp_utc": self.timestamp_utc,
            "last_seen_utc": self.last_seen_utc or self.timestamp_utc,
            "source": self.source,
            "alert_type": self.alert_type,
            "severity": self.severity,
            "zone_id": self.zone_id,
            "summary": self.summary,
            "dose_msvh": round(float(self.dose_msvh), 4),
            "acknowledged": self.acknowledged,
            "count": int(self.count),
            "snapshot_file": self.snapshot_file,
        }


class OperatorAuditLogger:
    """Append-only immutable audit log for operator safety actions (logs/operator_audit.jsonl)."""

    def __init__(self, log_dir: Optional[Path | str] = None):
        self.audit_path: Optional[Path] = None
        if log_dir is not None:
            d = Path(log_dir)
            d.mkdir(parents=True, exist_ok=True)
            self.audit_path = d / "operator_audit.jsonl"

    def record(
        self,
        operator_id: str,
        action: str,
        approved: bool,
        note: str,
        state_before: str,
        state_after: str,
        approver_id: str = "",
    ) -> dict:
        entry = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "operator_id": operator_id or "UNKNOWN",
            "approver_id": approver_id or "",
            "action": action,
            "approved": bool(approved),
            "note": note,
            "safety_state_before": state_before,
            "safety_state_after": state_after,
        }
        if self.audit_path is not None:
            with self.audit_path.open("a", encoding="utf-8") as f:
                f.write(json.dumps(entry, ensure_ascii=False) + "\n")
        return entry


class FacilitySafetyEngine:
    """Centralized safety, interlock, gate/dock lock, persistence, and SCADA state engine."""

    def __init__(
        self,
        drum_specs: dict,
        facility_zones: dict,
        guard: SafetyGuard,
        validator: RuleValidator,
        log_dir: Optional[Path | str] = None,
        collision_estop_force_n: float = 50.0,
        gate_lock_radius_m: float = 2.0,
        dock_interlock_radius_m: float = 1.8,
        patrol_comm_timeout_sec: float = 5.0,
        alarm_dedup_window_sec: float = 5.0,
        strict_estop_latch: bool = False,
    ):
        # strict_estop_latch: 운전원 리셋 기록(해제 표시 파일)이 없으면 시작 시 비상정지 상태로 둡니다.
        # 래치 파일 쓰기에 실패한 뒤 재시작해도 해제 상태로 올라오지 않게 하는 장치입니다.
        self.strict_estop_latch = bool(strict_estop_latch)
        self.drum_specs = drum_specs
        self.facility_zones = facility_zones
        self.guard = guard
        self.validator = validator
        self.collision_estop_force_n = float(collision_estop_force_n)
        self.gate_lock_radius_m = float(gate_lock_radius_m)
        self.dock_interlock_radius_m = float(dock_interlock_radius_m)
        self.patrol_comm_timeout_sec = float(patrol_comm_timeout_sec)
        self.alarm_dedup_window_sec = float(alarm_dedup_window_sec)

        self.log_dir = Path(log_dir) if log_dir is not None else None
        self.operator_audit = OperatorAuditLogger(log_dir)
        self.snapshot_path: Optional[Path] = (
            (self.log_dir / "facility_state_snapshot.json") if self.log_dir is not None else None
        )

        rf = drum_specs.get("radiation_field", {})
        self.critical_dose_msvh: float = float(rf.get("zone_dose_alert_msvh", 1.0)) * 2.0

        gates = facility_zones.get("gates", {})
        clean_gate_cfg = gates.get("clean_auto_door") or gates.get("clean_gate") or {}
        quarantine_gate_cfg = gates.get("quarantine_auto_door") or gates.get("quarantine_gate") or {}
        self.clean_gate_xy: Tuple[float, float] = tuple(
            map(float, clean_gate_cfg.get("center_xy", [0.0, 2.2]))
        )
        self.quarantine_gate_xy: Tuple[float, float] = tuple(
            map(float, quarantine_gate_cfg.get("center_xy", [0.0, -2.5]))
        )

        # Canonical ISO 10218-2 dock coordinates from facility_zones.yaml
        cells = facility_zones.get("cells", {})
        k1_docks = cells.get("kuka_1_sorter", {}).get("clean_pallet_docks_xy", {})
        k2_dock = cells.get("kuka_2_overpack", {}).get("overpack_pallet_dock_xy", [-2.2, -2.5])
        self.dock_coords_xy: Dict[str, Tuple[float, float]] = {
            "clean_pallet_dock_A": tuple(map(float, k1_docks.get("A", [-2.4, 3.6]))),
            "clean_pallet_dock_B": tuple(map(float, k1_docks.get("B", [-2.2, 2.2]))),
            "clean_pallet_dock_C": tuple(map(float, k1_docks.get("C", [-2.4, 0.8]))),
            "overpack_pallet_dock": tuple(map(float, k2_dock)),
        }

        # Global safety state
        self.estop_latched: bool = False
        self.estop_reason: str = ""
        self.safety_state: str = "NORMAL"  # NORMAL, WARNING, INTERLOCK_HOLD, EMERGENCY_STOP

        # Per-zone cumulative radiation exposure (mSv) & blocked lanes
        self.zone_cumulative_msv: Dict[str, float] = {
            z_id: 0.0 for z_id in facility_zones.get("storage_zones", {}).keys()
        }
        self._last_zone_dose_t: Dict[str, float] = {}
        self.blocked_lanes: Set[str] = set()

        # Duplicate drum ID idempotency guard & decon post-dispatch tracking
        self.processed_drum_ids: Set[str] = set()
        self._decon_active_drums: Dict[str, Dict] = {}
        self._decon_dispatched_ids: Set[str] = set()

        # Live robot telemetry & heartbeat tracking
        self.robot_positions_xy: Dict[str, Tuple[float, float]] = {}
        self.robot_yaws_rad: Dict[str, float] = {"nova_carter": 0.0, "forklift_b": 0.0}
        self._last_patrol_heartbeat_t: Optional[float] = None
        self.patrol_comm_ok: bool = True
        self.patrol_status: Dict = {
            "robot_id": "nova_carter",
            "fsm_state": "OFFLINE",
            "estop_latched": False,
            "battery_pct": 100.0,
            "latest_dose_msvh": 0.0,
            "cumulative_msv": 0.0,
            "speed_limit_mps": 1.1,
            "lidar_ok": True,
            "amcl_ok": True,
            "dosimeter_ok": True,
            "in_keepout": False,
            "comm_ok": True,
            "position_xy": list(facility_zones["robots"]["patrol_carter"]["spawn_xyz"][:2]),
        }
        self.conveyor_weight_kg: float = 0.0
        self.conveyor_dose_msvh: float = 0.0
        self.conveyor_surface_bq_cm2: float = 0.0
        self.conveyor_drum_tilt_deg: float = 0.0
        self.drum_tilt_limit_deg: float = float(
            drum_specs.get("safety_rules", {}).get("conveyor_drum_tilt_interlock_deg", 10.0)
        )
        self.decon_status: Dict = {
            "stage": "IDLE",
            "drum_id": "",
            "max_bq_cm2": 0.0,
            "coverage_pct": 0.0,
            "sump_level_pct": 0.0,
            "lrs_pump_active": False,
            "sump_interlock_active": False,
            "tank1_chem_valve_open": False,
            "tank2_rinse_valve_open": False,
            "north_shutter_open": False,
            "east_shutter_open": False,
            "verdict": "IDLE",
        }

        # Active 5-robot pipeline status
        self.pipeline_jobs: Dict[str, Dict] = {
            "kuka_sorter": {"state": "IDLE", "drum_id": "", "detail": "인수검사 대기"},
            "decon_arm": {"state": "IDLE", "drum_id": "", "detail": "제염 대기"},
            "kuka_overpack": {"state": "IDLE", "drum_id": "", "detail": "운전 대기"},
            "bolt_sealer": {"state": "IDLE", "drum_id": "", "detail": "볼트 체결 대기"},
            "forklift_b": {"state": "IDLE", "drum_id": "", "detail": "운전 대기"},
            "nova_carter": {"state": "IDLE", "drum_id": "", "detail": "운전 대기"},
        }
        self.recent_decisions: Deque[Dict] = deque(maxlen=25)
        self.alerts: Deque[AlertRecord] = deque(maxlen=100)
        self.patrol_trail_xy: Deque[List[float]] = deque(maxlen=240)
        self.patrol_inspection_history: Deque[Dict] = deque(maxlen=40)
        self.live_doors_state: Dict[str, Dict] = {}
        self.total_drums_processed: int = 0
        self.total_pass: int = 0
        self.total_reclassified: int = 0
        self.total_fail: int = 0
        self.total_safety_stop: int = 0

        # 비상정지 래치 파일: 매니저가 재시작해도 운전원 리셋 전까지 정지를 유지합니다.
        self.estop_latch_path: Optional[Path] = (
            (self.log_dir / "facility_estop_latch.json") if self.log_dir is not None else None
        )
        self.estop_cleared_path: Optional[Path] = (
            (self.log_dir / "facility_estop_cleared.json") if self.log_dir is not None else None
        )
        self.estop_persist_ok: bool = True
        self._load_estop_latch()

    # ------------------------------------------------------------------
    # E-Stop latch persistence (fail-safe across manager restarts)
    # ------------------------------------------------------------------
    def _load_estop_latch(self) -> None:
        path = self.estop_latch_path
        if path is None:
            return
        if not path.exists():
            if self.strict_estop_latch:
                # Fail-closed across EVERY restart in strict mode: never trust a stale
                # clear marker from a prior process (even if both unlink & write failed
                # on a read-only disk during E-Stop, restart always comes up stopped).
                self.estop_latched = True
                self.estop_reason = "STARTUP_RESET_REQUIRED (재시작 후 운전원 리셋 필요)"
                self.validator.intake_interlock_active = True
            return
        try:
            data = json.loads(path.read_text(encoding="utf-8"))
            reason = str(data.get("estop_reason") or "RESTORED_LATCH") if isinstance(data, dict) else ""
            if not reason:
                raise ValueError("latch file is not an object")
        except (OSError, ValueError):
            reason = "LATCH_FILE_UNREADABLE"
        self.estop_latched = True
        self.estop_reason = f"{reason} (재시작 후 유지)"
        self.validator.intake_interlock_active = True

    def _write_estop_latch(self) -> bool:
        path = self.estop_latch_path
        if path is None:
            return True
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp = path.with_name(path.name + ".tmp")
            tmp.write_text(
                json.dumps(
                    {"estop_latched": True, "estop_reason": self.estop_reason, "latched_at_utc": self._utc_now()},
                    ensure_ascii=False,
                ),
                encoding="utf-8",
            )
            tmp.replace(path)
            return True
        except OSError:
            return False

    def _clear_estop_latch_file(self) -> bool:
        path = self.estop_latch_path
        if path is None:
            return True
        try:
            path.unlink(missing_ok=True)
            return True
        except OSError:
            return False

    def _remove_clear_marker(self) -> bool:
        path = self.estop_cleared_path
        if path is None:
            return True
        try:
            path.unlink(missing_ok=True)
            return True
        except OSError:
            return False

    def _write_clear_marker(self, operator_id: str) -> bool:
        path = self.estop_cleared_path
        if path is None:
            return True
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            tmp = path.with_name(path.name + ".tmp")
            tmp.write_text(
                json.dumps({"cleared_by": operator_id, "cleared_at_utc": self._utc_now()}, ensure_ascii=False),
                encoding="utf-8",
            )
            tmp.replace(path)
            return True
        except OSError:
            return False

    def _safe_log(self, fn, *args, **kwargs) -> None:
        # 안전 상태가 이미 바뀐 뒤의 기록은 실패해도 상태 전이를 막지 않습니다.
        try:
            fn(*args, **kwargs)
        except Exception:  # noqa: BLE001
            pass

    def _utc_now(self) -> str:
        return datetime.now(timezone.utc).isoformat()

    def get_dock_xy(self, dock_name: str) -> Tuple[float, float]:
        return self.dock_coords_xy.get(dock_name, (-2.2, 2.2))

    def _recompute_safety_state(self) -> str:
        if self.estop_latched:
            self.safety_state = "EMERGENCY_STOP"
        elif self.validator.intake_interlock_active:
            self.safety_state = "INTERLOCK_HOLD"
        elif (
            self.blocked_lanes
            or not self.patrol_comm_ok
            or any((not a.acknowledged) and a.severity == "HIGH" for a in list(self.alerts)[:5])
        ):
            self.safety_state = "WARNING"
        else:
            self.safety_state = "NORMAL"
        return self.safety_state

    # ------------------------------------------------------------------
    # ISA-18.2 Alarm Flooding Deduplication
    # ------------------------------------------------------------------
    def record_alert(
        self,
        source: str,
        alert_type: str,
        severity: str,
        zone_id: str,
        summary: str,
        dose_msvh: float = 0.0,
        now_sec: Optional[float] = None,
        snapshot_file: str = "",
    ) -> AlertRecord:
        now_m = time.monotonic() if now_sec is None else float(now_sec)
        now_utc = self._utc_now()

        # Merge repeated identical unacknowledged alerts within dedup window (prevents alarm flooding)
        for existing in list(self.alerts)[:8]:
            if (
                not existing.acknowledged
                and existing.source == source
                and existing.alert_type == alert_type
                and existing.zone_id == zone_id
                and (now_m - existing._last_seen_mono) <= self.alarm_dedup_window_sec
            ):
                existing.count += 1
                existing.last_seen_utc = now_utc
                existing._last_seen_mono = now_m
                existing.summary = summary
                existing.dose_msvh = dose_msvh
                if snapshot_file and not existing.snapshot_file:
                    existing.snapshot_file = snapshot_file
                self._recompute_safety_state()
                return existing

        rec = AlertRecord(
            timestamp_utc=now_utc,
            last_seen_utc=now_utc,
            source=source,
            alert_type=alert_type,
            severity=severity,
            zone_id=zone_id,
            summary=summary,
            dose_msvh=dose_msvh,
            snapshot_file=snapshot_file,
            _last_seen_mono=now_m,
        )
        self.alerts.appendleft(rec)
        self._recompute_safety_state()
        return rec

    def attach_latest_alert_snapshot(self, alert_type: str, snapshot_file: str) -> None:
        if not snapshot_file:
            return
        for rec in list(self.alerts)[:5]:
            if rec.alert_type == alert_type:
                rec.snapshot_file = snapshot_file
                return
        if self.alerts:
            self.alerts[0].snapshot_file = snapshot_file

    # ------------------------------------------------------------------
    # Duplicate Drum ID Guard & Slot Rollback Transaction Safety
    # ------------------------------------------------------------------
    def is_duplicate_drum(self, drum_id: str) -> bool:
        return bool(drum_id) and (drum_id in self.processed_drum_ids)

    def mark_drum_processed(self, drum_id: str) -> None:
        if drum_id:
            self.processed_drum_ids.add(drum_id)

    def rollback_slot(
        self,
        zone: str,
        slot_idx: int,
        drum_id: str,
        lane: str,
        reason: str,
        batch_drum_ids: Optional[List[str]] = None,
    ) -> bool:
        """Roll back a reserved bay slot or staging buffer entry when an action fails/cancels."""
        rolled_back = False
        if zone in self.validator.zone_slots and 0 <= slot_idx < len(self.validator.zone_slots[zone]):
            if self.validator.zone_slots[zone][slot_idx] is not None:
                self.validator.zone_slots[zone][slot_idx] = None
                rolled_back = True
        elif lane == "CLEAN" and zone in self.validator.clean_pallet_buffers:
            if drum_id in self.validator.clean_pallet_buffers[zone]:
                self.validator.clean_pallet_buffers[zone].remove(drum_id)
                rolled_back = True

        self.processed_drum_ids.discard(drum_id)
        if batch_drum_ids:
            for bid in batch_drum_ids:
                self.processed_drum_ids.discard(bid)
        if rolled_back:
            self.validator.intake_interlock_active = True
            self.record_alert(
                "ORCHESTRATOR",
                "SLOT_ROLLBACK",
                "HIGH",
                zone or "FACILITY",
                f"Rolled back reservation for {drum_id} ({lane}/{zone}[{slot_idx}]): {reason}",
            )
            self._recompute_safety_state()
        return rolled_back

    # ------------------------------------------------------------------
    # Global E-Stop, Pre-Reset Safety Verification & Operator Audit
    # ------------------------------------------------------------------
    def trigger_estop(
        self,
        reason: str,
        source: str = "MANAGER",
        operator_id: str = "SYSTEM",
        now_sec: Optional[float] = None,
    ) -> bool:
        """Latch facility-wide E-Stop & intake interlock. Returns True if newly latched."""
        before = self.safety_state
        newly = not self.estop_latched
        self.estop_latched = True
        self.estop_reason = reason
        self.validator.intake_interlock_active = True
        # 해제 표시를 먼저 지우고 래치 파일을 씁니다. 둘 중 하나만 성공해도 재시작 시 정지 상태로 올라옵니다(strict).
        marker_removed = self._remove_clear_marker()
        latch_written = self._write_estop_latch()
        self.estop_persist_ok = bool(latch_written)
        self._safe_log(
            self.record_alert,
            source, "FACILITY_ESTOP", "HIGH", "FACILITY", f"Facility E-Stop latched: {reason}", now_sec=now_sec,
        )
        if not latch_written:
            self._safe_log(
                self.record_alert,
                "MANAGER", "ESTOP_PERSIST_FAILED", "HIGH", "FACILITY",
                "비상정지 래치 파일 기록 실패"
                + ("" if marker_removed else " · 해제 표시 삭제도 실패 — 재시작 시 정지 유지 보장 불가"),
                now_sec=now_sec,
            )
        self._safe_log(self._recompute_safety_state)
        if newly:
            self._safe_log(
                self.operator_audit.record,
                operator_id=operator_id,
                action="TRIGGER_ESTOP",
                approved=True,
                note=f"{source}: {reason}",
                state_before=before,
                state_after=self.safety_state,
            )
        return newly

    def _check_active_hazards_before_reset(self) -> List[str]:
        """Verify unresolved physical hazards are cleared before allowing E-Stop reset (ISO 13849)."""
        hazards: List[str] = []
        if self.conveyor_weight_kg > self.guard.overload_stop_kg:
            hazards.append(
                f"Conveyor overload still active ({self.conveyor_weight_kg:.1f}kg > {self.guard.overload_stop_kg:.1f}kg)"
            )
        if bool(self.patrol_status.get("in_keepout", False)):
            hazards.append("Nova Carter is still inside KUKA keepout zone (X < 0.35m)")
        live_dose = float(self.patrol_status.get("latest_dose_msvh", 0.0))
        if live_dose >= self.critical_dose_msvh:
            hazards.append(f"Critical ambient radiation still active ({live_dose:.2f} >= {self.critical_dose_msvh:.1f} mSv/h)")
        return hazards

    def _all_storage_full(self) -> bool:
        all_clean_full = all(
            all(s is not None for s in self.validator.zone_slots[z])
            for z in ("A", "B", "C")
            if z in self.validator.zone_slots
        )
        all_quarantine_full = all(
            all(s is not None for s in self.validator.zone_slots[z])
            for z in ("Q1", "Q2")
            if z in self.validator.zone_slots
        )
        return all_clean_full and all_quarantine_full

    def reset_blockers(self) -> List[str]:
        """Reasons `reset_all` would refuse now. Lets callers check before touching other subsystems."""
        blockers = list(self._check_active_hazards_before_reset())
        if self._all_storage_full():
            blockers.append("all storage bays are full (INTERLOCK_HOLD)")
        return blockers

    def reset_all(
        self, operator_id: str = "OPERATOR", note: str = "", approver_id: str = ""
    ) -> Tuple[bool, str]:
        """Verify hazards are cleared, then clear latched E-Stop, intake interlock, and blocked lanes."""
        before = self.safety_state
        hazards = self._check_active_hazards_before_reset()
        if hazards:
            msg = "Reset REFUSED — unresolved hazard(s): " + "; ".join(hazards)
            self.operator_audit.record(
                operator_id=operator_id,
                action="RESET_ALL",
                approved=False,
                note=f"{note} | {msg}".strip(" |"),
                state_before=before,
                state_after=self.safety_state,
                approver_id=approver_id,
            )
            return False, msg

        if self._all_storage_full():
            self.validator.intake_interlock_active = True
            self._recompute_safety_state()
            msg = "Reset refused: facility remains in INTERLOCK_HOLD because all storage bays are full"
            self.operator_audit.record(
                operator_id, "RESET_ALL", False, msg, before, self.safety_state, approver_id=approver_id
            )
            return False, msg

        if not self._clear_estop_latch_file():
            msg = "Reset refused: E-Stop latch file could not be cleared"
            self.operator_audit.record(
                operator_id, "RESET_ALL", False, msg, before, self.safety_state, approver_id=approver_id
            )
            return False, msg

        self.estop_latched = False
        self.estop_reason = ""
        self.blocked_lanes.clear()
        for a in self.alerts:
            a.acknowledged = True

        self.validator.intake_interlock_active = False
        self.estop_persist_ok = True
        marker_ok = self._write_clear_marker(operator_id)
        co_sign = f" · 교차승인 {approver_id}" if approver_id else ""
        detail = f"비상정지 및 인터록 해제 ({operator_id}{co_sign})" + (f" — {note}" if note else "")
        self._safe_log(self.record_alert, "OPERATOR", "FACILITY_RESET", "INFO", "FACILITY", detail)
        if not marker_ok:
            self._safe_log(
                self.record_alert, "MANAGER", "ESTOP_PERSIST_FAILED", "MEDIUM", "FACILITY",
                "해제 표시 파일 기록 실패 — 재시작 시 비상정지 상태로 올라옵니다(안전 쪽)",
            )
        self._safe_log(self._recompute_safety_state)
        self._safe_log(
            self.operator_audit.record,
            operator_id,
            "RESET_ALL",
            True,
            note or "Cleared",
            before,
            self.safety_state,
            approver_id=approver_id,
        )
        return True, "비상정지, 반입 인터록 및 통로 차단 해제 완료"

    def clear_blocked_lanes(self, operator_id: str = "OPERATOR") -> None:
        before = self.safety_state
        self.blocked_lanes.clear()
        self.record_alert("OPERATOR", "LANES_CLEARED", "INFO", "FACILITY", f"Blocked lanes cleared by {operator_id}")
        self._recompute_safety_state()
        self.operator_audit.record(operator_id, "CLEAR_LANES", True, "Blocked lanes cleared", before, self.safety_state)

    # ------------------------------------------------------------------
    # Event Ingestion (Alerts, Collisions, Sensors, Heartbeats, Gate/Dock Locks)
    # ------------------------------------------------------------------
    def handle_patrol_alert(
        self,
        alert_type: str,
        zone_id: str,
        severity: str,
        summary: str,
        dose_msvh: float = 0.0,
        now_sec: Optional[float] = None,
    ) -> bool:
        """Process /vision/patrol_alert; returns True if facility E-Stop should be broadcast."""
        self.record_alert("PATROL", alert_type, severity, zone_id, summary, dose_msvh=dose_msvh, now_sec=now_sec)

        if alert_type == "LANE_BLOCKED":
            lane_tag = "CLEAN_LANE" if zone_id in ("A", "B", "C", "CLEAN_LANE") else "QUARANTINE_LANE"
            self.blocked_lanes.add(lane_tag)

        if alert_type in CRITICAL_ALERT_TYPES:
            if alert_type == "HIGH_DOSE_RETREAT":
                self.validator.intake_interlock_active = True
                self._recompute_safety_state()
                return False
            newly = self.trigger_estop(f"PATROL_{alert_type}:{zone_id}", source="PATROL", now_sec=now_sec)
            return newly

        self._recompute_safety_state()
        return False

    def handle_collision_event(self, payload: dict, now_sec: Optional[float] = None) -> bool:
        """Process /sim/collision_event JSON; triggers E-Stop if contact force >= threshold."""
        ev_type = str(payload.get("event_type", "COLLISION"))
        robot_id = str(payload.get("robot_id", "unknown"))
        pair = str(payload.get("object_pair", ""))
        force_n = float(payload.get("contact_force_n", 0.0))
        detail = str(payload.get("detail", ""))
        summary = f"{ev_type} [{robot_id}] {pair} force={force_n:.1f}N {detail}".strip()

        self.record_alert("SIM_COLLISION", ev_type, "HIGH", robot_id, summary, now_sec=now_sec)
        if ev_type == "COLLISION" and force_n >= self.collision_estop_force_n:
            self.trigger_estop(f"SEVERE_COLLISION:{robot_id}:{force_n:.1f}N", source="SIM_COLLISION", now_sec=now_sec)
            return True
        return False

    def update_conveyor_weight(self, weight_kg: float, now_sec: Optional[float] = None) -> bool:
        """Monitor /sim/conveyor/weight_kg; triggers E-Stop if > 180 kg overload."""
        self.conveyor_weight_kg = float(weight_kg)
        if self.conveyor_weight_kg > self.guard.overload_stop_kg:
            self.trigger_estop(
                f"CONVEYOR_OVERLOAD:{self.conveyor_weight_kg:.1f}kg>{self.guard.overload_stop_kg:.1f}kg",
                source="CONVEYOR_SCALE",
                now_sec=now_sec,
            )
            return True
        return False

    def update_conveyor_dose(self, dose_msvh: float) -> None:
        self.conveyor_dose_msvh = max(0.0, float(dose_msvh))

    def update_conveyor_surface_bq(self, surface_bq_cm2: float) -> None:
        self.conveyor_surface_bq_cm2 = max(0.0, float(surface_bq_cm2))

    def update_conveyor_drum_tilt(self, tilt_deg: float, now_sec: Optional[float] = None) -> bool:
        """Monitor /sim/conveyor/drum_tilt_deg; >10 deg triggers conveyor halt + intake interlock."""
        self.conveyor_drum_tilt_deg = abs(float(tilt_deg))
        if self.conveyor_drum_tilt_deg > self.drum_tilt_limit_deg:
            self.validator.intake_interlock_active = True
            self.record_alert(
                "CONVEYOR_TILT",
                "DRUM_TIPPED",
                "HIGH",
                "FACILITY",
                f"Conveyor drum tilt {self.conveyor_drum_tilt_deg:.1f} deg (> {self.drum_tilt_limit_deg:.1f} deg) -> intake halted",
                now_sec=now_sec,
            )
            self._recompute_safety_state()
            return True
        return False

    def register_decon_drum(self, drum_id: str, meta: dict) -> None:
        if drum_id:
            self._decon_active_drums[drum_id] = dict(meta)

    def update_decon_status(self, payload: dict, now_sec: Optional[float] = None) -> Optional[Tuple[str, Dict]]:
        """Update decon telemetry & return (verdict, drum_meta) ONCE when a cycle completes."""
        self.decon_status.update(payload)
        stage = str(payload.get("stage", "IDLE"))
        did = str(payload.get("drum_id", ""))
        max_bq = float(payload.get("max_bq_cm2", 0.0))
        cov = float(payload.get("coverage_pct", 0.0))
        sump_pct = float(payload.get("sump_level_pct", 0.0))
        if stage in ("LOADING", "CHEM_SPRAY", "RINSE_SPRAY", "AIR_DRY", "VERIFY", "SPOT_RESPRAY", "UNLOADING"):
            pstate = "RUNNING"
        elif stage == "DECON_PASS":
            pstate = "DONE"
        elif stage == "DECON_FAIL_OVERPACK":
            pstate = "INTERLOCK_WAIT"
        elif stage == "ABORTED":
            pstate = "ESTOP_CANCELED"
        else:
            pstate = "IDLE"
        self.pipeline_jobs["decon_arm"] = {
            "state": pstate,
            "drum_id": did,
            "detail": f"{stage} · 최대 {max_bq:.1f} Bq/cm² · 커버 {cov:.0f}% · 배수 {sump_pct:.0f}%",
        }
        if payload.get("sump_interlock_active"):
            self.record_alert(
                "DECON_BOOTH",
                "SUMP_HIGH_LEVEL",
                "HIGH",
                "DECON_BOOTH",
                f"Decon sump level {sump_pct:.1f}% >= 90% -> new decon cycles blocked until LRS drain",
                now_sec=now_sec,
            )

        # Idempotent post-decon downstream auto-dispatch trigger
        verdict = str(payload.get("verdict", stage))
        if did and verdict in ("DECON_PASS", "DECON_FAIL_OVERPACK") and did not in self._decon_dispatched_ids:
            self._decon_dispatched_ids.add(did)
            meta = self._decon_active_drums.pop(did, None) or {
                "drum_id": did,
                "label_grade": "B",
                "measured_weight_kg": 150.0,
                "measured_dose_msvh": 0.35,
                "apriltag_id": 20,
            }
            meta["post_decon_max_bq_cm2"] = max_bq
            if verdict == "DECON_PASS":
                self.record_alert(
                    "DECON_BOOTH",
                    "DECON_COMPLETED_PASS",
                    "INFO",
                    "DECON_BOOTH",
                    f"{did} 제염 합격 ({max_bq:.2f} Bq/cm²) — 출하 도크에서 청정 저장고 자동 배차",
                    now_sec=now_sec,
                )
            else:
                self.record_alert(
                    "DECON_BOOTH",
                    "DECON_FAILED_OVERPACK",
                    "MEDIUM",
                    "DECON_BOOTH",
                    f"{did} 제염 불합격 ({max_bq:.2f} Bq/cm²) — 로봇팔 #2 320L 오버팩 자동 인계",
                    now_sec=now_sec,
                )
            return verdict, meta
        return None

    def compute_backpressure_hold(self) -> Tuple[bool, str]:
        """Pause upstream intake spawner while decon booth or overpack cell is occupied (anti-bottleneck safety)."""
        decon_state = self.pipeline_jobs.get("decon_arm", {}).get("state", "IDLE")
        overpack_state = self.pipeline_jobs.get("kuka_overpack", {}).get("state", "IDLE")
        reasons: List[str] = []
        if decon_state in ("DISPATCHED", "RUNNING"):
            reasons.append("밀폐 제염부스 가동 중")
        if self.decon_status.get("sump_interlock_active"):
            reasons.append("제염 배수조 수위 상한(≥90%)")
        if overpack_state in ("DISPATCHED", "RUNNING"):
            reasons.append("320L 재포장 셀 작업 중")
        if reasons:
            return True, " · ".join(reasons)
        return False, ""

    def _build_storage_bays_and_db(self) -> Tuple[Dict[str, Dict], List[Dict]]:
        """Build exact physical floor-slot occupancy and baseline drum DB from facility_zones.yaml.

        Matches each occupied slot coordinate in ``slots_xy`` against ``floor_slot_markers_xy``
        by distance (<0.35 m) so physical slot labels (e.g. Bay B ``B-1`` empty vs ``B-2`` occupied
        at [40.20, 24.65]) always agree with the 3D Isaac Sim scene.
        """
        storage_zones = self.facility_zones.get("storage_zones", {})
        grade_meta = {
            "A": ("저준위 (A)", "low_level", 0.50, 0.0),
            "B": ("중준위 (B)", "intermediate_level", 2.0, 0.50),
            "C": ("극저준위 (C)", "very_low_level", 0.10, 0.0),
            "Q1": ("격리 1구역 (320L)", "quarantine_primary", 2.0, 0.0),
            "Q2": ("격리 2구역 (320L)", "quarantine_backup", 2.0, 0.0),
        }
        default_doses = {
            "A": (0.20, 0.24, 0.28, 0.32),
            "B": (0.90, 1.05, 1.15, 1.30),
            "C": (0.04, 0.05, 0.06, 0.07),
            "Q1": (0.48,),
            "Q2": (0.46, 0.50),
        }
        clean_z_index = {"A": 1, "B": 2, "C": 3}
        drum_offset_m = 0.34
        bays_out: Dict[str, Dict] = {}
        db_drums: List[Dict] = []
        pallet_seq = 0

        for zid, zcfg in storage_zones.items():
            if not isinstance(zcfg, dict):
                continue
            occ_xy = [tuple(map(float, s)) for s in (zcfg.get("slots_xy") or ())]
            markers_xy = [tuple(map(float, s)) for s in (zcfg.get("floor_slot_markers_xy") or occ_xy)]
            slot_tiers_cfg = list(zcfg.get("slot_tiers") or [])
            nominals = tuple(float(v) for v in (zcfg.get("nominal_drum_doses_msvh") or default_doses.get(zid, (0.25,))))
            g_label, _, dose_max, dose_min = grade_meta.get(zid, (zid, str(zcfg.get("grade", "")), 2.0, 0.0))
            is_q = zid.startswith("Q")

            marker_to_occ_idx: Dict[int, int] = {}
            for occ_i, (ox, oy) in enumerate(occ_xy):
                best_m = -1
                best_d = 0.35
                for m_i, (mx, my) in enumerate(markers_xy):
                    d = math.hypot(mx - ox, my - oy)
                    if d < best_d:
                        best_d = d
                        best_m = m_i
                if best_m >= 0:
                    marker_to_occ_idx[best_m] = occ_i

            ys = sorted({round(p[1], 2) for p in occ_xy})
            row_split = 0.5 * (ys[0] + ys[-1]) if len(ys) >= 2 else (ys[0] - 1.0 if ys else 0.0)

            floor_slots: List[Dict] = []
            for m_i, (mx, my) in enumerate(markers_xy):
                slot_id = f"{zid}-{m_i + 1}"
                occ_i = marker_to_occ_idx.get(m_i)
                runtime_occ = None
                if zid in self.validator.zone_slots and m_i < len(self.validator.zone_slots[zid]):
                    runtime_occ = self.validator.zone_slots[zid][m_i]

                tiers = 0
                slot_drums: List[Dict] = []
                if occ_i is not None:
                    if is_q:
                        tiers = 1
                        pallet_seq += 1
                        pallet_serial = f"PLT-2026{pallet_seq:03d}"
                        serial = f"{zid}_{occ_i + 1}"
                        nom_dose = float(nominals[occ_i % len(nominals)])
                        rec = {
                            "serial": serial,
                            "pallet_serial": pallet_serial,
                            "zone": zid,
                            "slot_id": slot_id,
                            "pallet_slot_index": occ_i,
                            "tier": 1,
                            "container_type": "320L_OVERPACK",
                            "grade": zid,
                            "grade_label": g_label,
                            "nominal_dose_msvh": round(nom_dose, 3),
                            "dose_limit_msvh": dose_max,
                            "dose_min_msvh": dose_min,
                            "xy": [round(mx, 2), round(my, 2)],
                        }
                        slot_drums.append(rec)
                        db_drums.append(rec)
                    else:
                        tiers = max(1, int(slot_tiers_cfg[occ_i]) if occ_i < len(slot_tiers_cfg) else 1)
                        z_num = clean_z_index.get(zid, 9)
                        px, py = occ_xy[occ_i]
                        sign = -1.0 if py < row_split else 1.0
                        offsets = (
                            (-drum_offset_m, sign * drum_offset_m),
                            (drum_offset_m, sign * drum_offset_m),
                            (-drum_offset_m, -sign * drum_offset_m),
                            (drum_offset_m, -sign * drum_offset_m),
                        )
                        for tier in range(1, tiers + 1):
                            pallet_seq += 1
                            pallet_serial = f"PLT-2026{pallet_seq:03d}"
                            for k, (dx, dy) in enumerate(offsets):
                                serial = f"2026{z_num}{occ_i:02d}{(tier - 1) * 10 + k:03d}"
                                nom_dose = float(nominals[(occ_i + k + tier - 1) % len(nominals)])
                                rec = {
                                    "serial": serial,
                                    "pallet_serial": pallet_serial,
                                    "zone": zid,
                                    "slot_id": slot_id,
                                    "pallet_slot_index": occ_i,
                                    "tier": tier,
                                    "container_type": "200L_DRUM",
                                    "grade": zid,
                                    "grade_label": g_label,
                                    "nominal_dose_msvh": round(nom_dose, 3),
                                    "dose_limit_msvh": dose_max,
                                    "dose_min_msvh": dose_min,
                                    "xy": [round(px + dx, 2), round(py + dy, 2)],
                                }
                                slot_drums.append(rec)
                                db_drums.append(rec)
                elif runtime_occ:
                    tiers = 1

                floor_slots.append({
                    "slot_id": slot_id,
                    "marker_index": m_i,
                    "occ_index": occ_i,
                    "xy": [round(mx, 2), round(my, 2)],
                    "occupied": (occ_i is not None) or bool(runtime_occ),
                    "tiers": tiers,
                    "drum_count": len(slot_drums) if slot_drums else (1 if (runtime_occ and is_q) else (4 if runtime_occ else 0)),
                    "is_overpack": is_q,
                    "runtime_tag": runtime_occ or "",
                    "serials": [d["serial"] for d in slot_drums],
                })

            bays_out[zid] = {
                "zone": zid,
                "grade": str(zcfg.get("grade", "")),
                "grade_label": g_label,
                "lane": str(zcfg.get("lane", "QUARANTINE" if is_q else "CLEAN")),
                "entry_xy": list(map(float, zcfg.get("entry_xy", [0.0, 0.0]))),
                "occupied_slots": sum(1 for s in floor_slots if s["occupied"]),
                "capacity_slots": len(floor_slots),
                "floor_slots": floor_slots,
            }
        return bays_out, db_drums

    def build_facility_layout_spec(self) -> Dict:
        """Export YAML-driven facility geometry so scene updates sync the HMI automatically."""
        fac = self.facility_zones.get("facility", {})
        fac_bounds = fac.get("bounds_m", {})
        bounds = self.facility_zones.get("building", {})
        x_min = float(fac_bounds.get("x_min", bounds.get("x_min_m", -7.5)))
        x_max = float(fac_bounds.get("x_max", bounds.get("x_max_m", 11.0)))
        y_min = float(fac_bounds.get("y_min", bounds.get("y_min_m", -6.5)))
        y_max = float(fac_bounds.get("y_max", bounds.get("y_max_m", 6.5)))
        custom = self.facility_zones.get("layout_v2", {})
        cells = self.facility_zones.get("cells", {})
        decon_cell = cells.get("decon_booth", {})
        enclosures = self.facility_zones.get("enclosures", {})
        gates_cfg = self.facility_zones.get("gates", {})
        robots_cfg = self.facility_zones.get("robots", {})
        default_decon_rect = decon_cell.get("booth_rect_xy", enclosures.get("decon_booth", {}).get("rect_xy", [-6.6, -5.4, -3.6, -1.8]))
        default_overpack_rect = enclosures.get("overpack_hot_cell", {}).get("rect_xy", [-3.0, -5.4, -0.5, -1.8])
        patrol_airlock_rect = list(enclosures.get("patrol_airlock", {}).get("rect_xy", []))

        gates_spec = {}
        for gname in ("clean_auto_door", "quarantine_auto_door", "patrol_airlock_north", "patrol_airlock_south", "hotcell_exit_airlock"):
            g = gates_cfg.get(gname)
            if isinstance(g, dict) and g.get("center_xy"):
                gates_spec[gname] = {
                    "center_xy": [float(g["center_xy"][0]), float(g["center_xy"][1])],
                    "width_m": float(g.get("width_m", 2.0)),
                    "axis": str(g.get("axis", "y")),
                }

        storage_bays, storage_db_drums = self._build_storage_bays_and_db()
        used_pallet_count = len({
            d.get("pallet_serial")
            for d in storage_db_drums
            if d.get("pallet_serial") and d.get("pallet_serial") != "-"
        })
        staging_pallets = {
            "load_a": f"PLT-2026{used_pallet_count + 1:03d}",
            "load_b": f"PLT-2026{used_pallet_count + 2:03d}",
            "hotcell_overpack": f"PLT-2026{used_pallet_count + 3:03d}",
            "hotcell_exit": f"PLT-2026{used_pallet_count + 4:03d}",
        }
        pc_cfg = robots_cfg.get("patrol_carter", {})
        fb_cfg = robots_cfg.get("forklift_b", {})
        patrol_home = pc_cfg.get("home_safe_xy") or pc_cfg.get("spawn_xyz", [0.0, 0.0])[:2]
        forklift_home = fb_cfg.get("home_xy") or fb_cfg.get("spawn_xyz", [0.0, 0.0])[:2]

        return {
            "geometry": {key: self.facility_zones.get(key, {}) for key in
                         ("facility", "gates", "conveyors", "pallet_lanes", "enclosures", "cells", "pallet_zones", "storage_zones", "vision_cameras")},
            "x_min": float(custom.get("x_min", x_min)),
            "x_max": float(custom.get("x_max", x_max)),
            "y_min": float(custom.get("y_min", y_min)),
            "y_max": float(custom.get("y_max", y_max)),
            "central_wall_x": float(custom.get("central_wall_x", fac.get("central_wall_x_m", 0.0))),
            "shielding_wall_y": float(custom.get("shielding_wall_y", fac.get("storage_divider_y_m", -0.3))),
            "keepout_x": float(custom.get("keepout_x", fac.get("central_wall_x_m", 0.35))),
            "central_gate_y": float(custom.get("central_gate_y", self.clean_gate_xy[1])),
            "isolation_gate_x": float(custom.get("isolation_gate_x", 5.8)),
            "decon_booth_rect": list(custom.get("decon_booth_rect", default_decon_rect)),
            "overpack_cell_rect": list(custom.get("overpack_cell_rect", default_overpack_rect)),
            "patrol_airlock_rect": patrol_airlock_rect,
            "gates": gates_spec,
            "patrol_home_xy": [float(patrol_home[0]), float(patrol_home[1])],
            "forklift_home_xy": [float(forklift_home[0]), float(forklift_home[1])],
            "storage_bays": storage_bays,
            "storage_db_drums": storage_db_drums,
            "staging_pallets": staging_pallets,
        }

    def compute_automated_gate_commands(self) -> Dict[str, str]:
        """Compute deterministic automated sliding shielding gate states (CLOSED on E-Stop)."""
        if self.estop_latched:
            return {
                "central_rpm_gate": "CLOSED",
                "isolation_gate": "CLOSED",
                "decon_north_shutter": "CLOSED",
                "decon_east_shutter": "CLOSED",
            }
        clean_held = bool(self.guard._gate_locks.get("clean_gate"))
        iso_held = bool(self.guard._gate_locks.get("quarantine_gate"))
        return {
            "central_rpm_gate": "OPEN" if clean_held else "CLOSED",
            "isolation_gate": "OPEN" if iso_held else "CLOSED",
            "decon_north_shutter": "OPEN" if self.decon_status.get("north_shutter_open") else "CLOSED",
            "decon_east_shutter": "OPEN" if self.decon_status.get("east_shutter_open") else "CLOSED",
        }

    def update_zone_dose(self, zone_id: str, dose_msvh: float, now_sec: float) -> None:
        """Integrate ambient dose rate into per-zone cumulative mSv."""
        z = zone_id.upper()
        if z not in self.zone_cumulative_msv:
            return
        d = max(0.0, float(dose_msvh))
        prev_t = self._last_zone_dose_t.get(z)
        if prev_t is not None:
            dt = max(0.0, min(10.0, now_sec - prev_t))
            self.zone_cumulative_msv[z] = round(self.zone_cumulative_msv[z] + d * (dt / 3600.0), 6)
        self._last_zone_dose_t[z] = now_sec

    def update_patrol_status(self, status_dict: dict, now_sec: Optional[float] = None) -> None:
        now_m = time.monotonic() if now_sec is None else float(now_sec)
        self._last_patrol_heartbeat_t = now_m
        self.patrol_comm_ok = True
        self.patrol_status.update(status_dict)
        self.patrol_status["comm_ok"] = True
        pos = status_dict.get("position_xy")
        if isinstance(pos, (list, tuple)) and len(pos) >= 2:
            self.update_robot_position("nova_carter", float(pos[0]), float(pos[1]))
        fsm = str(status_dict.get("fsm_state", "IDLE"))
        self.pipeline_jobs["nova_carter"] = {
            "state": fsm,
            "drum_id": "",
            "detail": f"bat={status_dict.get('battery_pct', 100)}% dose={status_dict.get('latest_dose_msvh', 0):.3f}mSv/h",
        }
        self._recompute_safety_state()

    def check_heartbeats(self, now_sec: Optional[float] = None) -> bool:
        """Detect patrol robot communication loss (>5.0s silence after first heartbeat). Returns True on new fault."""
        now_m = time.monotonic() if now_sec is None else float(now_sec)
        if (
            self._last_patrol_heartbeat_t is not None
            and (now_m - self._last_patrol_heartbeat_t) > self.patrol_comm_timeout_sec
        ):
            if self.patrol_comm_ok:
                self.patrol_comm_ok = False
                self.patrol_status["comm_ok"] = False
                self.patrol_status["fsm_state"] = "COMM_LOST"
                self.pipeline_jobs["nova_carter"] = {
                    "state": "COMM_LOST",
                    "drum_id": "",
                    "detail": f"No heartbeat for >{self.patrol_comm_timeout_sec:.0f}s",
                }
                self.record_alert(
                    "WATCHDOG",
                    "PATROL_COMM_LOST",
                    "HIGH",
                    "nova_carter",
                    f"Nova Carter heartbeat silent for {now_m - self._last_patrol_heartbeat_t:.1f}s (>{self.patrol_comm_timeout_sec:.0f}s)",
                    now_sec=now_m,
                )
                return True
        return False

    def record_patrol_inspection(self, verdict: dict) -> None:
        """Record a patrol pallet/slot inspection verdict for live dashboard DB comparison."""
        entry = dict(verdict)
        entry.setdefault("received_utc", self._utc_now())
        self.patrol_status["latest_inspection"] = entry
        self.patrol_inspection_history.appendleft(entry)

    def update_live_doors(self, payload: dict) -> None:
        """Merge live door/airlock telemetry from `/patrol/sim/gates/state` or `/facility/gate/state`."""
        if not isinstance(payload, dict):
            return
        doors = payload.get("doors") if isinstance(payload.get("doors"), dict) else payload
        for k, v in doors.items():
            if isinstance(v, dict):
                self.live_doors_state[str(k)] = dict(v)
            elif isinstance(v, str):
                self.live_doors_state[str(k)] = {"status": v}

    def update_robot_position(
        self, robot_id: str, x: float, y: float, yaw_rad: Optional[float] = None
    ) -> None:
        """Track robot position/heading and automatically maintain Gate Zone Locks & ISO 10218-2 Dock Interlocks."""
        prev = self.robot_positions_xy.get(robot_id)
        fx, fy = float(x), float(y)
        self.robot_positions_xy[robot_id] = (fx, fy)
        if yaw_rad is not None:
            self.robot_yaws_rad[robot_id] = float(yaw_rad)
        elif prev is not None and math.hypot(fx - prev[0], fy - prev[1]) > 0.05:
            # Infer heading from displacement when only XY telemetry (e.g. safety_status) is available
            self.robot_yaws_rad[robot_id] = math.atan2(fy - prev[1], fx - prev[0])
        if robot_id == "nova_carter":
            self.patrol_status["position_xy"] = [round(fx, 3), round(fy, 3)]
            if not self.patrol_trail_xy or math.hypot(fx - self.patrol_trail_xy[-1][0], fy - self.patrol_trail_xy[-1][1]) >= 0.20:
                self.patrol_trail_xy.append([round(fx, 2), round(fy, 2)])

        # 1. Shielded Gate Zone Locks
        for gate_name, (gx, gy) in (
            ("clean_gate", self.clean_gate_xy),
            ("quarantine_gate", self.quarantine_gate_xy),
        ):
            in_gate = math.hypot(x - gx, y - gy) <= self.gate_lock_radius_m
            if in_gate:
                self.guard.acquire_gate_lock(gate_name, robot_id)
            else:
                self.guard.release_gate_lock(gate_name, robot_id)

        # 2. ISO 10218-2 KUKA Dock Occupancy Interlock (blocks KUKA while Forklift B is in dock ROI)
        if robot_id == "forklift_b":
            for dock_name, (dx, dy) in self.dock_coords_xy.items():
                in_dock = math.hypot(x - dx, y - dy) <= self.dock_interlock_radius_m
                if in_dock:
                    self.guard.set_dock_occupant(dock_name, "forklift_b")
                elif self.guard._dock_occupant.get(dock_name) == "forklift_b":
                    self.guard.set_dock_occupant(dock_name, None)

    def get_active_gate_holder(self) -> str:
        holders = []
        for gate_name, holder in self.guard._gate_locks.items():
            if holder:
                holders.append(f"{holder}@{gate_name}")
        return ",".join(holders)

    def record_drum_decision(
        self,
        drum_id: str,
        result: str,
        target_lane: str,
        target_zone: str,
        note: str,
        dose_msvh: float,
    ) -> None:
        self.mark_drum_processed(drum_id)
        self.total_drums_processed += 1
        if result == "PASS":
            self.total_pass += 1
        elif result == "RECLASSIFIED_PASS":
            self.total_reclassified += 1
        elif result == "FAIL":
            self.total_fail += 1
        elif result == "SAFETY_STOP":
            self.total_safety_stop += 1
            self.record_alert("EVALUATOR", "SAFETY_STOP", "HIGH", target_zone, f"{drum_id}: {note}", dose_msvh=dose_msvh)

        if target_zone in self.zone_cumulative_msv:
            self.zone_cumulative_msv[target_zone] = round(
                self.zone_cumulative_msv[target_zone] + max(0.0, dose_msvh) * 0.01, 6
            )

        self.recent_decisions.appendleft(
            {
                "timestamp_utc": self._utc_now(),
                "drum_id": drum_id,
                "result": result,
                "target_lane": target_lane,
                "target_zone": target_zone,
                "dose_msvh": round(float(dose_msvh), 4),
                "note": note,
            }
        )
        self._recompute_safety_state()

    def set_pipeline_job(self, robot_id: str, state: str, drum_id: str = "", detail: str = "") -> None:
        self.pipeline_jobs[robot_id] = {"state": state, "drum_id": drum_id, "detail": detail}

    # ------------------------------------------------------------------
    # State Snapshot Persistence (Recovery Across Restarts)
    # ------------------------------------------------------------------
    def save_state_snapshot(self, human_dose_saved_msv: float, path: Optional[Path] = None) -> Optional[Path]:
        target = path or self.snapshot_path
        if target is None:
            return None
        target.parent.mkdir(parents=True, exist_ok=True)
        payload = {
            "saved_utc": self._utc_now(),
            "zone_slots": {z: list(slots) for z, slots in self.validator.zone_slots.items()},
            "clean_pallet_buffers": {g: list(b) for g, b in self.validator.clean_pallet_buffers.items()},
            "zone_cumulative_msv": dict(self.zone_cumulative_msv),
            "processed_drum_ids": sorted(self.processed_drum_ids),
            "human_dose_saved_msv": round(float(human_dose_saved_msv), 5),
            "stats": {
                "processed": self.total_drums_processed,
                "pass": self.total_pass,
                "reclassified": self.total_reclassified,
                "fail": self.total_fail,
                "safety_stop": self.total_safety_stop,
            },
        }
        tmp = target.with_suffix(".json.tmp")
        tmp.write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")
        tmp.replace(target)
        return target

    def load_state_snapshot(self, path: Optional[Path] = None) -> Tuple[bool, float]:
        """Restore persisted bay inventory & stats. Returns (loaded, restored_human_dose_saved_msv)."""
        target = path or self.snapshot_path
        if target is None or not target.is_file():
            return False, 0.0
        data = json.loads(target.read_text(encoding="utf-8"))
        for z, slots in data.get("zone_slots", {}).items():
            if z in self.validator.zone_slots and len(slots) == len(self.validator.zone_slots[z]):
                self.validator.zone_slots[z] = list(slots)
        for g, buf in data.get("clean_pallet_buffers", {}).items():
            if g in self.validator.clean_pallet_buffers:
                self.validator.clean_pallet_buffers[g] = list(buf)
        for z, val in data.get("zone_cumulative_msv", {}).items():
            if z in self.zone_cumulative_msv:
                self.zone_cumulative_msv[z] = float(val)
        self.processed_drum_ids = set(data.get("processed_drum_ids", []))
        st = data.get("stats", {})
        self.total_drums_processed = int(st.get("processed", 0))
        self.total_pass = int(st.get("pass", 0))
        self.total_reclassified = int(st.get("reclassified", 0))
        self.total_fail = int(st.get("fail", 0))
        self.total_safety_stop = int(st.get("safety_stop", 0))
        return True, float(data.get("human_dose_saved_msv", 0.0))

    def build_dashboard_snapshot(self, human_dose_saved_msv: float) -> dict:
        zones_summary = {}
        for z_id, slots in self.validator.zone_slots.items():
            zones_summary[z_id] = {
                "occupied": sum(1 for s in slots if s is not None),
                "capacity": len(slots),
                "slots": [s or "" for s in slots],
                "cumulative_msv": round(self.zone_cumulative_msv.get(z_id, 0.0), 6),
            }

        return {
            "timestamp_utc": self._utc_now(),
            "safety_state": self.safety_state,
            "estop_latched": self.estop_latched,
            "estop_reason": self.estop_reason,
            "intake_interlock_active": self.validator.intake_interlock_active,
            "active_gate_holder": self.get_active_gate_holder(),
            "blocked_lanes": sorted(self.blocked_lanes),
            "human_dose_saved_msv": round(float(human_dose_saved_msv), 5),
            "patrol_comm_ok": self.patrol_comm_ok,
            "conveyor": {
                "weight_kg": round(self.conveyor_weight_kg, 2),
                "dose_msvh": round(self.conveyor_dose_msvh, 4),
                "surface_bq_cm2": round(self.conveyor_surface_bq_cm2, 2),
                "drum_tilt_deg": round(self.conveyor_drum_tilt_deg, 1),
            },
            "decon_booth": dict(self.decon_status),
            "automated_gates": self.compute_automated_gate_commands(),
            "backpressure_hold": self.compute_backpressure_hold()[0],
            "backpressure_reason": self.compute_backpressure_hold()[1],
            "facility_layout": self.build_facility_layout_spec(),
            "stats": {
                "processed": self.total_drums_processed,
                "pass": self.total_pass,
                "reclassified": self.total_reclassified,
                "fail": self.total_fail,
                "safety_stop": self.total_safety_stop,
            },
            "zones": zones_summary,
            "pallet_buffers": {
                grade: list(drums) for grade, drums in self.validator.clean_pallet_buffers.items()
            },
            "gate_locks": dict(self.guard._gate_locks),
            "dock_occupants": dict(self.guard._dock_occupant),
            "robots": {
                "positions_xy": {
                    rid: [round(xy[0], 3), round(xy[1], 3)] for rid, xy in self.robot_positions_xy.items()
                },
                "yaws_rad": {
                    rid: round(float(yaw), 4) for rid, yaw in self.robot_yaws_rad.items()
                },
                "patrol_status": dict(self.patrol_status),
                "pipeline_jobs": dict(self.pipeline_jobs),
            },
            "recent_decisions": list(self.recent_decisions)[:15],
            "alerts": [a.to_dict() for a in list(self.alerts)[:30]],
            "patrol_trail_xy": list(self.patrol_trail_xy),
            "patrol_inspections": list(self.patrol_inspection_history)[:25],
            "live_doors": dict(self.live_doors_state),
        }
