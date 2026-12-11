"""Industrial Safety Auto-Door & Dual-Door Airlock Interlock Controller.

CPU import-safe state machine enforcing:
- ISO 13849 PLd + RPM Radiation Portal Monitor interlock on Clean Auto-Door
- Quarantine Auto-Door 3.0s Wheel Decon dwell before exit
- Patrol Airlock strict dual-door mutual exclusion (ZERO simultaneous open / zero air backflow)
  plus mandatory 3.0s decon dwell when exiting Isolation Room (South -> North)
- Sealed Overpack Hot Cell lid-sealed + negative-pressure containment interlock
- Decon Booth negative-pressure shutter interlocks (PASS vs Direct FAIL)
- Global E-Stop fail-safe close across every door & shutter
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from pathlib import Path
import sys
from typing import Dict, List, Optional, Tuple

_ISAACSIM_ROOT = Path(__file__).resolve().parents[1]
if str(_ISAACSIM_ROOT) not in sys.path:
    sys.path.insert(0, str(_ISAACSIM_ROOT))

from facility.layout_spec import load_facility_config  # noqa: E402


LEGACY_GATE_ALIASES = {
    "central_rpm_gate": "clean_auto_door",
    "clean_gate": "clean_auto_door",
    "quarantine_gate": "quarantine_auto_door",
    "isolation_gate": "patrol_airlock_south",
}


@dataclass
class DoorState:
    gate_id: str
    display_name: str
    slide_speed_mps: float
    travel_m: float
    interlock_group: Optional[str] = None
    interlock_partner: Optional[str] = None
    decon_dwell_sec: float = 0.0
    rpm_monitor_enabled: bool = False
    requires_lid_sealed: bool = False
    requires_decon_pass: bool = False
    requires_decon_fail: bool = False

    open_fraction: float = 0.0     # 0.0 = fully closed, 1.0 = fully open
    target_open: bool = False
    decon_timer_remaining: float = 0.0
    pending_open_after_decon: bool = False
    holder_robot: Optional[str] = None
    last_rejection_reason: str = ""

    @property
    def is_closed(self) -> bool:
        return self.open_fraction <= 0.01

    @property
    def is_open(self) -> bool:
        return self.open_fraction >= 0.99

    @property
    def status_str(self) -> str:
        if self.decon_timer_remaining > 0.0:
            return "DECON_DWELL"
        if self.is_open:
            return "OPEN"
        if self.is_closed:
            return "CLOSED"
        return "OPENING" if self.target_open else "CLOSING"


@dataclass
class DoorCommandResult:
    approved: bool
    gate_id: str
    action: str
    reason: str
    decon_dwell_sec: float = 0.0


class AutoDoorController:
    """Deterministic multi-door safety interlock & airlock supervisor."""

    def __init__(self, cfg: Optional[Dict] = None):
        self.cfg = cfg if cfg is not None else load_facility_config()
        self.estop_active: bool = False
        self.rpm_alarm_active: bool = False
        self.doors: Dict[str, DoorState] = {}
        self.event_log: List[Dict] = []

        for gate_id, spec in self.cfg["gates"].items():
            axis = str(spec.get("axis", "y"))
            travel = float(spec["height_m"]) if axis == "z" else float(spec["width_m"]) / (2.0 if axis == "y" else 1.0)
            self.doors[gate_id] = DoorState(
                gate_id=gate_id,
                display_name=str(spec.get("display_name", gate_id)),
                slide_speed_mps=float(spec.get("slide_speed_mps", 1.0)),
                travel_m=max(0.2, travel),
                interlock_group=spec.get("interlock_group"),
                interlock_partner=spec.get("interlock_partner"),
                decon_dwell_sec=float(spec.get("decon_dwell_sec", 0.0)),
                rpm_monitor_enabled=bool(spec.get("rpm_monitor_enabled", False)),
                requires_lid_sealed=bool(spec.get("requires_lid_sealed", False)),
                requires_decon_pass=bool(spec.get("requires_decon_pass", False)),
                requires_decon_fail=bool(spec.get("requires_decon_fail", False)),
            )

    def resolve_gate_id(self, gate_id: str) -> str:
        return LEGACY_GATE_ALIASES.get(gate_id, gate_id)

    def set_estop(self, active: bool) -> None:
        self.estop_active = bool(active)
        if self.estop_active:
            for d in self.doors.values():
                d.target_open = False
                d.pending_open_after_decon = False
                d.decon_timer_remaining = 0.0
                d.last_rejection_reason = "GLOBAL_ESTOP"
            self.event_log.append({"event": "ESTOP_ALL_CLOSE"})

    def set_rpm_alarm(self, active: bool) -> None:
        self.rpm_alarm_active = bool(active)
        if self.rpm_alarm_active and "clean_auto_door" in self.doors:
            d = self.doors["clean_auto_door"]
            d.target_open = False
            d.last_rejection_reason = "RPM_RADIATION_ALARM"

    def request_open(
        self,
        gate_id: str,
        robot_id: str = "operator",
        *,
        from_quarantine: bool = False,
        lid_sealed: bool = False,
        decon_pass: bool = False,
        decon_fail: bool = False,
    ) -> DoorCommandResult:
        gid = self.resolve_gate_id(gate_id)
        door = self.doors.get(gid)
        if door is None:
            return DoorCommandResult(False, gid, "OPEN", f"UNKNOWN_GATE:{gid}")

        if self.estop_active:
            door.last_rejection_reason = "GLOBAL_ESTOP_ACTIVE"
            return DoorCommandResult(False, gid, "OPEN", "GLOBAL_ESTOP_ACTIVE")

        if door.rpm_monitor_enabled and self.rpm_alarm_active:
            door.last_rejection_reason = "RPM_RADIATION_ALARM_BLOCK"
            return DoorCommandResult(False, gid, "OPEN", "RPM_RADIATION_ALARM_BLOCK")

        if door.requires_lid_sealed and not lid_sealed:
            door.last_rejection_reason = "HOTCELL_LID_NOT_SEALED"
            return DoorCommandResult(False, gid, "OPEN", "HOTCELL_LID_NOT_SEALED")

        if door.requires_decon_pass and not decon_pass:
            door.last_rejection_reason = "DECON_PASS_REQUIRED"
            return DoorCommandResult(False, gid, "OPEN", "DECON_PASS_REQUIRED")

        if door.requires_decon_fail and not decon_fail:
            door.last_rejection_reason = "DECON_FAIL_REQUIRED"
            return DoorCommandResult(False, gid, "OPEN", "DECON_FAIL_REQUIRED")

        # Hard dual-door airlock / negative-pressure mutual exclusion interlock
        if door.interlock_partner:
            partner = self.doors.get(door.interlock_partner)
            if partner is not None and (not partner.is_closed or partner.target_open):
                reason = f"AIRLOCK_INTERLOCK_BLOCKED_BY:{partner.gate_id}"
                door.last_rejection_reason = reason
                return DoorCommandResult(False, gid, "OPEN", reason)

        # Mandatory 3.0s decon dwell when exiting Quarantine (Patrol Airlock S->N or Quarantine Auto-Door exit)
        if from_quarantine and door.decon_dwell_sec > 0.0 and not door.is_open:
            door.decon_timer_remaining = door.decon_dwell_sec
            door.pending_open_after_decon = True
            door.target_open = False
            door.holder_robot = robot_id
            door.last_rejection_reason = ""
            self.event_log.append({"event": "DECON_DWELL_START", "gate": gid, "robot": robot_id, "sec": door.decon_dwell_sec})
            return DoorCommandResult(True, gid, "DECON_DWELL", "MANDATORY_3S_DECON_STARTED", door.decon_dwell_sec)

        door.target_open = True
        door.pending_open_after_decon = False
        door.decon_timer_remaining = 0.0
        door.holder_robot = robot_id
        door.last_rejection_reason = ""
        self.event_log.append({"event": "OPEN_CMD", "gate": gid, "robot": robot_id})
        return DoorCommandResult(True, gid, "OPEN", "APPROVED")

    def request_close(self, gate_id: str, robot_id: str = "operator") -> DoorCommandResult:
        gid = self.resolve_gate_id(gate_id)
        door = self.doors.get(gid)
        if door is None:
            return DoorCommandResult(False, gid, "CLOSE", f"UNKNOWN_GATE:{gid}")
        door.target_open = False
        door.pending_open_after_decon = False
        door.decon_timer_remaining = 0.0
        door.holder_robot = None
        door.last_rejection_reason = ""
        self.event_log.append({"event": "CLOSE_CMD", "gate": gid, "robot": robot_id})
        return DoorCommandResult(True, gid, "CLOSE", "APPROVED")

    def handle_json_command(self, payload: str) -> DoorCommandResult:
        """Process a ROS 2 `/facility/gate/cmd` JSON message."""
        try:
            data = json.loads(payload)
        except json.JSONDecodeError as exc:
            return DoorCommandResult(False, "", "INVALID", f"JSON_ERROR:{exc}")
        gate_id = str(data.get("gate_id") or data.get("gate") or "")
        action = str(data.get("action") or data.get("cmd") or "CLOSE").upper()
        robot_id = str(data.get("robot_id") or data.get("requester") or "manager")
        if action in ("OPEN", "UNLOCK"):
            return self.request_open(
                gate_id,
                robot_id=robot_id,
                from_quarantine=bool(data.get("from_quarantine", False)),
                lid_sealed=bool(data.get("lid_sealed", False)),
                decon_pass=bool(data.get("decon_pass", False)),
                decon_fail=bool(data.get("decon_fail", False)),
            )
        if action in ("CLOSE", "LOCK"):
            return self.request_close(gate_id, robot_id=robot_id)
        if action == "ESTOP":
            self.set_estop(bool(data.get("active", True)))
            return DoorCommandResult(True, "ALL", "ESTOP", "ESTOP_UPDATED")
        return DoorCommandResult(False, gate_id, action, f"UNKNOWN_ACTION:{action}")

    def step(self, dt: float) -> Dict[str, float]:
        """Advance all door positions & decon timers by `dt` seconds; returns {gate_id: open_fraction}."""
        dt = max(0.0, float(dt))
        for d in self.doors.values():
            if d.decon_timer_remaining > 0.0:
                d.decon_timer_remaining = max(0.0, d.decon_timer_remaining - dt)
                if d.decon_timer_remaining <= 0.0 and d.pending_open_after_decon:
                    d.pending_open_after_decon = False
                    # Re-check interlock & E-Stop right before opening after decon dwell!
                    partner = self.doors.get(d.interlock_partner) if d.interlock_partner else None
                    partner_ok = partner is None or (partner.is_closed and not partner.target_open)
                    if not self.estop_active and partner_ok:
                        d.target_open = True
                        self.event_log.append({"event": "DECON_DWELL_DONE_OPEN", "gate": d.gate_id})
                    else:
                        d.last_rejection_reason = "POST_DECON_INTERLOCK_BLOCKED"

            step_frac = (d.slide_speed_mps * dt) / d.travel_m
            if d.target_open:
                d.open_fraction = min(1.0, d.open_fraction + step_frac)
            else:
                d.open_fraction = max(0.0, d.open_fraction - step_frac)

        return self.get_open_fractions()

    def get_open_fractions(self) -> Dict[str, float]:
        return {gid: round(d.open_fraction, 4) for gid, d in self.doors.items()}

    def check_airlock_invariant(self) -> bool:
        """Safety assertion: NO mutually interlocked door pair may EVER be simultaneously open."""
        for d in self.doors.values():
            if d.interlock_partner and d.interlock_partner in self.doors:
                partner = self.doors[d.interlock_partner]
                if (not d.is_closed) and (not partner.is_closed):
                    return False
        return True

    def get_status_dict(self) -> Dict:
        return {
            "estop_active": self.estop_active,
            "rpm_alarm_active": self.rpm_alarm_active,
            "airlock_invariant_ok": self.check_airlock_invariant(),
            "doors": {
                gid: {
                    "display_name": d.display_name,
                    "status": d.status_str,
                    "open_fraction": round(d.open_fraction, 3),
                    "target_open": d.target_open,
                    "decon_timer_remaining": round(d.decon_timer_remaining, 2),
                    "interlock_partner": d.interlock_partner,
                    "holder_robot": d.holder_robot,
                    "last_rejection_reason": d.last_rejection_reason,
                }
                for gid, d in self.doors.items()
            },
        }
