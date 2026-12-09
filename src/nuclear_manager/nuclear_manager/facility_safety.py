"""Facility-wide industrial safety supervisor, gate lock tracker, and telemetry aggregator.

Pure-Python deterministic engine (zero-ROS) used by NuclearManagerNode and unit tests:
- Global safety state machine: NORMAL -> WARNING -> INTERLOCK_HOLD -> EMERGENCY_STOP
- Automatic E-Stop escalation on critical PatrolAlerts, severe collisions, or crane overload (>180kg)
- Automatic shielded-gate Zone Lock tracking from live robot map positions (clean_gate / quarantine_gate)
- Zone-wise cumulative radiation integration (mSv) and blocked-lane tracking
- Unified JSON telemetry snapshot for the live SCADA Web Control Dashboard
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field
from datetime import datetime, timezone
import math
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

    def to_dict(self) -> dict:
        return {
            "timestamp_utc": self.timestamp_utc,
            "source": self.source,
            "alert_type": self.alert_type,
            "severity": self.severity,
            "zone_id": self.zone_id,
            "summary": self.summary,
            "dose_msvh": round(float(self.dose_msvh), 4),
            "acknowledged": self.acknowledged,
        }


class FacilitySafetyEngine:
    """Centralized safety, interlock, gate-lock, and SCADA state engine."""

    def __init__(
        self,
        drum_specs: dict,
        facility_zones: dict,
        guard: SafetyGuard,
        validator: RuleValidator,
        collision_estop_force_n: float = 50.0,
        gate_lock_radius_m: float = 2.0,
    ):
        self.drum_specs = drum_specs
        self.facility_zones = facility_zones
        self.guard = guard
        self.validator = validator
        self.collision_estop_force_n = float(collision_estop_force_n)
        self.gate_lock_radius_m = float(gate_lock_radius_m)

        gates = facility_zones.get("gates", {})
        self.clean_gate_xy: Tuple[float, float] = tuple(
            map(float, gates.get("clean_gate", {}).get("center_xy", [0.0, 2.2]))
        )
        self.quarantine_gate_xy: Tuple[float, float] = tuple(
            map(float, gates.get("quarantine_gate", {}).get("center_xy", [0.0, -2.5]))
        )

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

        # Live robot telemetry
        self.robot_positions_xy: Dict[str, Tuple[float, float]] = {}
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
            "position_xy": list(facility_zones["robots"]["patrol_carter"]["spawn_xyz"][:2]),
        }
        self.conveyor_weight_kg: float = 0.0
        self.conveyor_dose_msvh: float = 0.0

        # Active multi-robot pipeline status
        self.pipeline_jobs: Dict[str, Dict] = {
            "kuka_sorter": {"state": "IDLE", "drum_id": "", "detail": "Waiting for inspection"},
            "kuka_overpack": {"state": "IDLE", "drum_id": "", "detail": "Standby"},
            "forklift_b": {"state": "IDLE", "drum_id": "", "detail": "Standby"},
            "nova_carter": {"state": "IDLE", "drum_id": "", "detail": "Standby"},
        }
        self.recent_decisions: Deque[Dict] = deque(maxlen=25)
        self.alerts: Deque[AlertRecord] = deque(maxlen=100)
        self.total_drums_processed: int = 0
        self.total_pass: int = 0
        self.total_reclassified: int = 0
        self.total_fail: int = 0
        self.total_safety_stop: int = 0

    def _utc_now(self) -> str:
        return datetime.now(timezone.utc).isoformat()

    def _recompute_safety_state(self) -> str:
        if self.estop_latched:
            self.safety_state = "EMERGENCY_STOP"
        elif self.validator.intake_interlock_active:
            self.safety_state = "INTERLOCK_HOLD"
        elif self.blocked_lanes or any(
            (not a.acknowledged) and a.severity == "HIGH" for a in list(self.alerts)[:5]
        ):
            self.safety_state = "WARNING"
        else:
            self.safety_state = "NORMAL"
        return self.safety_state

    def record_alert(
        self,
        source: str,
        alert_type: str,
        severity: str,
        zone_id: str,
        summary: str,
        dose_msvh: float = 0.0,
    ) -> AlertRecord:
        rec = AlertRecord(
            timestamp_utc=self._utc_now(),
            source=source,
            alert_type=alert_type,
            severity=severity,
            zone_id=zone_id,
            summary=summary,
            dose_msvh=dose_msvh,
        )
        self.alerts.appendleft(rec)
        self._recompute_safety_state()
        return rec

    # ------------------------------------------------------------------
    # Global E-Stop & Interlock Control
    # ------------------------------------------------------------------
    def trigger_estop(self, reason: str, source: str = "MANAGER") -> bool:
        """Latch facility-wide E-Stop & intake interlock. Returns True if newly latched."""
        newly = not self.estop_latched
        self.estop_latched = True
        self.estop_reason = reason
        self.validator.intake_interlock_active = True
        self.record_alert(source, "FACILITY_ESTOP", "HIGH", "FACILITY", f"Facility E-Stop latched: {reason}")
        self._recompute_safety_state()
        return newly

    def reset_all(self) -> Tuple[bool, str]:
        """Clear latched E-Stop, intake interlock (if slots available), and blocked lanes."""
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
        self.estop_latched = False
        self.estop_reason = ""
        self.blocked_lanes.clear()
        for a in self.alerts:
            a.acknowledged = True

        if all_clean_full and all_quarantine_full:
            self.validator.intake_interlock_active = True
            self._recompute_safety_state()
            return False, "E-Stop cleared, but facility remains in INTERLOCK_HOLD because all storage bays are full"

        self.validator.intake_interlock_active = False
        self.record_alert("OPERATOR", "FACILITY_RESET", "INFO", "FACILITY", "Operator cleared E-Stop and interlocks")
        self._recompute_safety_state()
        return True, "Facility E-Stop, interlocks, and blocked lanes cleared"

    def clear_blocked_lanes(self) -> None:
        self.blocked_lanes.clear()
        self.record_alert("OPERATOR", "LANES_CLEARED", "INFO", "FACILITY", "Blocked lane flags cleared by operator")
        self._recompute_safety_state()

    # ------------------------------------------------------------------
    # Event Ingestion (Alerts, Collisions, Sensors, Robot Positions)
    # ------------------------------------------------------------------
    def handle_patrol_alert(
        self,
        alert_type: str,
        zone_id: str,
        severity: str,
        summary: str,
        dose_msvh: float = 0.0,
    ) -> bool:
        """Process /vision/patrol_alert; returns True if facility E-Stop should be broadcast."""
        self.record_alert("PATROL", alert_type, severity, zone_id, summary, dose_msvh=dose_msvh)

        if alert_type == "LANE_BLOCKED":
            lane_tag = "CLEAN_LANE" if zone_id in ("A", "B", "C", "CLEAN_LANE") else "QUARANTINE_LANE"
            self.blocked_lanes.add(lane_tag)

        if alert_type in CRITICAL_ALERT_TYPES:
            # HIGH_DOSE_RETREAT allows Nova Carter to finish retreating to HOME_SAFE without freezing it in place,
            # while activating intake interlock so no new drums enter the facility.
            if alert_type == "HIGH_DOSE_RETREAT":
                self.validator.intake_interlock_active = True
                self._recompute_safety_state()
                return False
            self.trigger_estop(f"PATROL_{alert_type}:{zone_id}", source="PATROL")
            return True

        self._recompute_safety_state()
        return False

    def handle_collision_event(self, payload: dict) -> bool:
        """Process /sim/collision_event JSON; triggers E-Stop if contact force >= threshold or critical."""
        ev_type = str(payload.get("event_type", "COLLISION"))
        robot_id = str(payload.get("robot_id", "unknown"))
        pair = str(payload.get("object_pair", ""))
        force_n = float(payload.get("contact_force_n", 0.0))
        detail = str(payload.get("detail", ""))
        summary = f"{ev_type} [{robot_id}] {pair} force={force_n:.1f}N {detail}".strip()

        self.record_alert("SIM_COLLISION", ev_type, "HIGH", robot_id, summary)
        if ev_type == "COLLISION" and force_n >= self.collision_estop_force_n:
            self.trigger_estop(f"SEVERE_COLLISION:{robot_id}:{force_n:.1f}N", source="SIM_COLLISION")
            return True
        return False

    def update_conveyor_weight(self, weight_kg: float) -> bool:
        """Monitor /sim/conveyor/weight_kg; triggers interlock if > 180 kg overload."""
        self.conveyor_weight_kg = float(weight_kg)
        if self.conveyor_weight_kg > self.guard.overload_stop_kg:
            self.trigger_estop(
                f"CONVEYOR_OVERLOAD:{self.conveyor_weight_kg:.1f}kg>{self.guard.overload_stop_kg:.1f}kg",
                source="CONVEYOR_SCALE",
            )
            return True
        return False

    def update_conveyor_dose(self, dose_msvh: float) -> None:
        self.conveyor_dose_msvh = max(0.0, float(dose_msvh))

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

    def update_patrol_status(self, status_dict: dict) -> None:
        self.patrol_status.update(status_dict)
        pos = status_dict.get("position_xy")
        if isinstance(pos, (list, tuple)) and len(pos) >= 2:
            self.update_robot_position("nova_carter", float(pos[0]), float(pos[1]))
        fsm = str(status_dict.get("fsm_state", "IDLE"))
        self.pipeline_jobs["nova_carter"] = {
            "state": fsm,
            "drum_id": "",
            "detail": f"bat={status_dict.get('battery_pct', 100)}% dose={status_dict.get('latest_dose_msvh', 0):.3f}mSv/h",
        }

    def update_robot_position(self, robot_id: str, x: float, y: float) -> None:
        """Track robot position and automatically maintain shielded gate Zone Locks."""
        self.robot_positions_xy[robot_id] = (float(x), float(y))
        for gate_name, (gx, gy) in (
            ("clean_gate", self.clean_gate_xy),
            ("quarantine_gate", self.quarantine_gate_xy),
        ):
            in_gate = math.hypot(x - gx, y - gy) <= self.gate_lock_radius_m
            if in_gate:
                self.guard.acquire_gate_lock(gate_name, robot_id)
            else:
                self.guard.release_gate_lock(gate_name, robot_id)

    def get_active_gate_holder(self) -> str:
        holders = []
        for gate_name, holder in self.guard._gate_locks.items():
            if holder:
                holders.append(f"{holder}@{gate_name}")
        return ",".join(holders)

    def record_drum_decision(self, drum_id: str, result: str, target_lane: str, target_zone: str, note: str, dose_msvh: float) -> None:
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
            # Add small initial proxy contribution when drum enters storage bay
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
            "conveyor": {
                "weight_kg": round(self.conveyor_weight_kg, 2),
                "dose_msvh": round(self.conveyor_dose_msvh, 4),
            },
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
                "patrol_status": dict(self.patrol_status),
                "pipeline_jobs": dict(self.pipeline_jobs),
            },
            "recent_decisions": list(self.recent_decisions)[:15],
            "alerts": [a.to_dict() for a in list(self.alerts)[:30]],
        }
