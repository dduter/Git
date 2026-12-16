"""Industrial Safety Auto-Door, Dual-Door Airlock & 3-Stage Decon Protocol Controller.

CPU import-safe state machine enforcing:
- ISO 13849 PLd + RPM Radiation Portal Monitor interlock on Clean Auto-Door
- 3-Stage Airlock & Wheel Decon Protocol (`WASH -> AIR_DRY -> RPM_VERIFY`) when exiting
  Quarantine / Isolation Room (60.0s real plant spec: 25s WASH + 20s AIR_DRY + 15s RPM_VERIFY)
- Configurable Digital-Twin Decon Time-Scaling (`decon_time_scale`, default `15.0x` -> `4.0s` demo dwell;
  `1.0x` -> `60.0s` 1:1 real-time plant cycle) without altering robot driving physics
- Patrol Airlock strict dual-door mutual exclusion (ZERO simultaneous open / zero air backflow)
- Sealed Overpack Hot Cell lid-sealed + negative-pressure containment interlock
- Decon Booth negative-pressure shutter interlocks (PASS vs Direct FAIL)
- Global E-Stop fail-safe close across every door & shutter
"""

from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
import sys
from typing import Callable, Dict, List, Optional, Tuple

_SCENE_DIR = Path(__file__).resolve().parents[1]
if str(_SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(_SCENE_DIR))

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
    decon_real_spec_sec: float = 0.0
    decon_dwell_sec: float = 0.0
    rpm_monitor_enabled: bool = False
    requires_lid_sealed: bool = False
    requires_decon_pass: bool = False
    requires_decon_fail: bool = False

    open_fraction: float = 0.0     # 0.0 = fully closed, 1.0 = fully open
    target_open: bool = False
    decon_timer_remaining: float = 0.0
    decon_real_elapsed_sec: float = 0.0
    decon_substage: str = "IDLE"   # IDLE | WASH | AIR_DRY | RPM_VERIFY | PASS
    decon_residual_bq_cm2: float = 0.0
    decon_completed_pass: bool = False
    decon_pass_seq: int = 0
    pending_open_after_decon: bool = False
    holder_robot: Optional[str] = None
    last_rejection_reason: str = ""
    # 감지 센서 영역 (중심 xy, 반폭 xy). 없으면 감지하지 않습니다.
    presence_zone: Optional[Tuple[float, float, float, float]] = None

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
    decon_real_spec_sec: float = 0.0
    decon_time_scale: float = 1.0


class AutoDoorController:
    """Deterministic multi-door safety interlock, dual-door airlock & 3-stage decon supervisor."""

    def __init__(self, cfg: Optional[Dict] = None, decon_time_scale: Optional[float] = None):
        self.cfg = cfg if cfg is not None else load_facility_config()
        proto = self.cfg.get("decon_protocol", {})
        stages_cfg = proto.get("stages", {})
        self.stage_wash_sec: float = float(stages_cfg.get("wash_sec", 25.0))
        self.stage_air_dry_sec: float = float(stages_cfg.get("air_dry_sec", 20.0))
        self.stage_rpm_verify_sec: float = float(stages_cfg.get("rpm_verify_sec", 15.0))
        self.protocol_real_total_sec: float = float(
            proto.get("real_total_sec", self.stage_wash_sec + self.stage_air_dry_sec + self.stage_rpm_verify_sec)
        )
        self.acceptance_limit_bq_cm2: float = float(proto.get("acceptance_limit_bq_cm2", 4.0))
        default_scale = float(proto.get("default_time_scale", 15.0))
        self.decon_time_scale: float = max(0.1, float(decon_time_scale if decon_time_scale is not None else default_scale))

        self.estop_active: bool = False
        # Every stop source latches independently; `estop_active` is the union, so one source
        # (e.g. a `/facility/gate/cmd` JSON ESTOP) can never clear a stop asserted by another.
        self.estop_sources: Dict[str, bool] = {}
        # Optional owner hook (sim_runner): JSON ESTOP commands are routed into the owner's aggregate latch.
        self.estop_handler: Optional[Callable[[str, bool], None]] = None
        self.rpm_alarm_active: bool = False
        self.doors: Dict[str, DoorState] = {}
        self.event_log: List[Dict] = []

        for gate_id, spec in self.cfg["gates"].items():
            axis = str(spec.get("axis", "y"))
            travel = float(spec["height_m"]) if axis == "z" else float(spec["width_m"]) / (2.0 if axis == "y" else 1.0)
            raw_dwell = float(spec.get("decon_dwell_sec", 0.0))
            real_spec = float(spec.get("decon_real_spec_sec", 0.0))
            if real_spec <= 0.0 and raw_dwell > 0.0:
                real_spec = self.protocol_real_total_sec
            scaled_dwell = round(real_spec / self.decon_time_scale, 4) if real_spec > 0.0 else raw_dwell
            self.doors[gate_id] = DoorState(
                gate_id=gate_id,
                display_name=str(spec.get("display_name", gate_id)),
                slide_speed_mps=float(spec.get("slide_speed_mps", 1.0)),
                travel_m=max(0.2, travel),
                interlock_group=spec.get("interlock_group"),
                interlock_partner=spec.get("interlock_partner"),
                decon_real_spec_sec=real_spec,
                decon_dwell_sec=scaled_dwell,
                rpm_monitor_enabled=bool(spec.get("rpm_monitor_enabled", False)),
                requires_lid_sealed=bool(spec.get("requires_lid_sealed", False)),
                requires_decon_pass=bool(spec.get("requires_decon_pass", False)),
                requires_decon_fail=bool(spec.get("requires_decon_fail", False)),
                presence_zone=(
                    (*map(float, spec["center_xy"]), *map(float, spec["presence_zone_half_xy"]))
                    if spec.get("presence_zone_half_xy") else None
                ),
            )
        self.occupants: Dict[str, Tuple[float, float]] = {}

    def set_decon_time_scale(self, scale: float) -> None:
        """Adjust Digital-Twin decon time compression factor (e.g. 15.0x demo vs 1.0x real-time)."""
        self.decon_time_scale = max(0.1, float(scale))
        for d in self.doors.values():
            if d.decon_real_spec_sec > 0.0:
                d.decon_dwell_sec = round(d.decon_real_spec_sec / self.decon_time_scale, 4)
                if d.decon_timer_remaining > 0.0:
                    rem_real = max(0.0, d.decon_real_spec_sec - d.decon_real_elapsed_sec)
                    d.decon_timer_remaining = rem_real / self.decon_time_scale

    def _compute_substage_and_residual(self, real_elapsed: float, real_total: float) -> tuple[str, float]:
        if real_total <= 0.0:
            return ("IDLE", 0.0)
        ratio = max(0.0, min(1.0, real_elapsed / real_total))
        w_end = self.stage_wash_sec / self.protocol_real_total_sec
        d_end = (self.stage_wash_sec + self.stage_air_dry_sec) / self.protocol_real_total_sec
        if ratio < w_end:
            sub_p = ratio / max(1e-6, w_end)
            return ("WASH", round(3.4 - 2.2 * sub_p, 2))
        if ratio < d_end:
            sub_p = (ratio - w_end) / max(1e-6, d_end - w_end)
            return ("AIR_DRY", round(1.2 - 0.7 * sub_p, 2))
        return ("RPM_VERIFY", 0.30)

    def format_decon_progress(self, gate_id: str) -> str:
        d = self.doors.get(self.resolve_gate_id(gate_id))
        if d is None or d.decon_real_spec_sec <= 0.0 or d.decon_substage == "IDLE":
            return ""
        idx_map = {"WASH": "1/3", "AIR_DRY": "2/3", "RPM_VERIFY": "3/3", "PASS": "3/3"}
        idx = idx_map.get(d.decon_substage, "3/3")
        verdict = f" <= {self.acceptance_limit_bq_cm2:.1f} Bq/cm² PASS" if d.decon_substage in ("RPM_VERIFY", "PASS") else ""
        return (
            f"[{idx} {d.decon_substage}] {d.decon_real_elapsed_sec:.1f}/{d.decon_real_spec_sec:.0f}s "
            f"({self.decon_time_scale:.1f}x) | {d.decon_residual_bq_cm2:.2f} Bq/cm²{verdict}"
        )

    def resolve_gate_id(self, gate_id: str) -> str:
        return LEGACY_GATE_ALIASES.get(gate_id, gate_id)

    def set_estop(self, active: bool, source: str = "external") -> None:
        """Assert / release one stop source. Doors stay latched while ANY source is active."""
        self.estop_sources[str(source)] = bool(active)
        was = self.estop_active
        self.estop_active = any(self.estop_sources.values())
        if self.estop_active and (bool(active) or not was):
            for d in self.doors.values():
                d.target_open = False
                d.pending_open_after_decon = False
                d.decon_timer_remaining = 0.0
                d.decon_real_elapsed_sec = 0.0
                d.decon_substage = "IDLE"
                d.decon_completed_pass = False
                d.last_rejection_reason = "GLOBAL_ESTOP"
            self.event_log.append({"event": "ESTOP_ALL_CLOSE"})

    def set_occupant(self, robot_id: str, xy: Optional[Tuple[float, float]]) -> None:
        """문 감지 센서 입력: 로봇의 현재 위치 (None 이면 해제)."""
        if xy is None:
            self.occupants.pop(robot_id, None)
        else:
            self.occupants[robot_id] = (float(xy[0]), float(xy[1]))

    def is_obstructed(self, gate_id: str) -> bool:
        door = self.doors.get(self.resolve_gate_id(gate_id))
        if door is None or door.presence_zone is None:
            return False
        cx, cy, hx, hy = door.presence_zone
        return any(abs(x - cx) <= hx and abs(y - cy) <= hy for x, y in self.occupants.values())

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

        # Mandatory 3-Stage Decon Protocol (WASH -> AIR_DRY -> RPM_VERIFY) when exiting Quarantine
        if from_quarantine and door.decon_dwell_sec > 0.0:
            if door.is_open and door.decon_completed_pass:
                return DoorCommandResult(True, gid, "OPEN", "DECON_ALREADY_PASSED")
            # If already running decon or opening after decon pass, keep current progress (idempotent)
            if door.decon_timer_remaining > 0.0 or (door.target_open and door.decon_completed_pass):
                return DoorCommandResult(
                    True,
                    gid,
                    "DECON_DWELL" if door.decon_timer_remaining > 0.0 else "OPEN",
                    "MANDATORY_3STAGE_DECON_IN_PROGRESS",
                    door.decon_dwell_sec,
                    door.decon_real_spec_sec,
                    self.decon_time_scale,
                )
            # 일반 열림 상태의 문이라도 제염 없이 격리구역 출구로 쓸 수 없으므로 닫고 3단계 제염을 시작합니다.
            door.decon_timer_remaining = door.decon_dwell_sec
            door.decon_real_elapsed_sec = 0.0
            door.decon_substage = "WASH"
            door.decon_residual_bq_cm2 = 3.40
            door.decon_completed_pass = False
            door.pending_open_after_decon = True
            door.target_open = False
            door.holder_robot = robot_id
            door.last_rejection_reason = ""
            self.event_log.append(
                {
                    "event": "DECON_STAGE_1_WASH",
                    "gate": gid,
                    "robot": robot_id,
                    "wall_sec": door.decon_dwell_sec,
                    "real_spec_sec": door.decon_real_spec_sec,
                    "time_scale": self.decon_time_scale,
                }
            )
            return DoorCommandResult(
                True,
                gid,
                "DECON_DWELL",
                "MANDATORY_3STAGE_DECON_STARTED",
                door.decon_dwell_sec,
                door.decon_real_spec_sec,
                self.decon_time_scale,
            )

        # 제염 진행 중인 문을 일반 열림 명령으로 건너뛰지 못하게 합니다 (닫힘 명령으로만 취소).
        if door.pending_open_after_decon or door.decon_timer_remaining > 0.0:
            door.last_rejection_reason = "DECON_IN_PROGRESS"
            return DoorCommandResult(False, gid, "OPEN", "DECON_IN_PROGRESS")

        door.target_open = True
        door.pending_open_after_decon = False
        door.decon_timer_remaining = 0.0
        if not door.is_open:
            # 새로 여는 일반 열림은 제염 통과 기록이 아닙니다.
            door.decon_completed_pass = False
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
        door.decon_real_elapsed_sec = 0.0
        door.decon_substage = "IDLE"
        door.decon_residual_bq_cm2 = 0.0
        door.decon_completed_pass = False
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
            active = bool(data.get("active", True))
            if self.estop_handler is not None:
                self.estop_handler("gate_cmd", active)
            else:
                self.set_estop(active, source="gate_cmd")
            detail = "ESTOP_UPDATED" if (active or not self.estop_active) else "ESTOP_HELD_BY_OTHER_SOURCE"
            return DoorCommandResult(True, "ALL", "ESTOP", detail)
        if action == "SET_TIME_SCALE":
            self.set_decon_time_scale(float(data.get("decon_time_scale", 15.0)))
            return DoorCommandResult(True, "ALL", "SET_TIME_SCALE", f"SCALE_{self.decon_time_scale:.1f}X")
        return DoorCommandResult(False, gate_id, action, f"UNKNOWN_ACTION:{action}")

    def step(self, dt: float) -> Dict[str, float]:
        """Advance all door positions & 3-stage decon timers by `dt` wall seconds."""
        dt = max(0.0, float(dt))
        for d in self.doors.values():
            if d.decon_timer_remaining > 0.0:
                prev_stage = d.decon_substage
                d.decon_timer_remaining = max(0.0, d.decon_timer_remaining - dt)
                d.decon_real_elapsed_sec = min(
                    d.decon_real_spec_sec, d.decon_real_elapsed_sec + dt * self.decon_time_scale
                )
                new_stage, resid = self._compute_substage_and_residual(
                    d.decon_real_elapsed_sec, d.decon_real_spec_sec
                )
                d.decon_substage = new_stage
                d.decon_residual_bq_cm2 = resid
                if new_stage != prev_stage:
                    if prev_stage == "WASH" and new_stage == "RPM_VERIFY":
                        self.event_log.append({"event": "DECON_STAGE_2_AIR_DRY", "gate": d.gate_id})
                    stage_ev = {
                        "AIR_DRY": "DECON_STAGE_2_AIR_DRY",
                        "RPM_VERIFY": "DECON_STAGE_3_RPM_VERIFY",
                    }.get(new_stage)
                    if stage_ev:
                        self.event_log.append({"event": stage_ev, "gate": d.gate_id, "residual_bq_cm2": resid})

                if d.decon_timer_remaining <= 0.0 and d.pending_open_after_decon:
                    d.pending_open_after_decon = False
                    # Ensure intermediate stages are logged even if stepped with coarse dt
                    if prev_stage == "WASH":
                        self.event_log.append({"event": "DECON_STAGE_2_AIR_DRY", "gate": d.gate_id})
                        self.event_log.append({"event": "DECON_STAGE_3_RPM_VERIFY", "gate": d.gate_id, "residual_bq_cm2": 0.30})
                    elif prev_stage == "AIR_DRY" and new_stage != "RPM_VERIFY":
                        self.event_log.append({"event": "DECON_STAGE_3_RPM_VERIFY", "gate": d.gate_id, "residual_bq_cm2": 0.30})
                    # Re-check interlock & E-Stop right before opening after 3-stage decon PASS!
                    partner = self.doors.get(d.interlock_partner) if d.interlock_partner else None
                    partner_ok = partner is None or (partner.is_closed and not partner.target_open)
                    if not self.estop_active and partner_ok:
                        d.decon_substage = "PASS"
                        d.decon_residual_bq_cm2 = 0.30
                        d.decon_completed_pass = True
                        d.decon_pass_seq += 1
                        d.target_open = True
                        self.event_log.append(
                            {
                                "event": "DECON_PASS_VERIFIED_OPEN",
                                "gate": d.gate_id,
                                "residual_bq_cm2": 0.30,
                                "limit_bq_cm2": self.acceptance_limit_bq_cm2,
                            }
                        )
                    else:
                        d.decon_substage = "IDLE"
                        d.last_rejection_reason = "POST_DECON_INTERLOCK_BLOCKED"

            step_frac = (d.slide_speed_mps * dt) / d.travel_m
            if d.target_open:
                d.open_fraction = min(1.0, d.open_fraction + step_frac)
            elif not d.is_closed and self.is_obstructed(d.gate_id):
                # 끼임 방지: 닫히는 중에 감지되면 다시 엽니다 (E-Stop 닫힘에도 적용).
                # 닫힘 명령은 유지되어, 비워지면 이어서 닫힙니다.
                d.open_fraction = min(1.0, d.open_fraction + step_frac)
                d.last_rejection_reason = "DOORWAY_OBSTRUCTED"
            else:
                d.open_fraction = max(0.0, d.open_fraction - step_frac)

        return self.get_open_fractions()

    def get_open_fractions(self) -> Dict[str, float]:
        return {gid: round(d.open_fraction, 4) for gid, d in self.doors.items()}

    def get_decon_substages(self) -> Dict[str, str]:
        return {gid: d.decon_substage for gid, d in self.doors.items()}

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
            "estop_sources": {k: v for k, v in self.estop_sources.items() if v},
            "rpm_alarm_active": self.rpm_alarm_active,
            "airlock_invariant_ok": self.check_airlock_invariant(),
            "decon_time_scale": self.decon_time_scale,
            "decon_real_total_sec": self.protocol_real_total_sec,
            "doors": {
                gid: {
                    "display_name": d.display_name,
                    "status": d.status_str,
                    "open_fraction": round(d.open_fraction, 3),
                    "target_open": d.target_open,
                    "decon_timer_remaining": round(d.decon_timer_remaining, 2),
                    "decon_substage": d.decon_substage,
                    "decon_real_elapsed_sec": round(d.decon_real_elapsed_sec, 1),
                    "decon_real_total_sec": round(d.decon_real_spec_sec, 1),
                    "decon_residual_bq_cm2": d.decon_residual_bq_cm2,
                    "decon_completed_pass": bool(d.decon_completed_pass),
                    "decon_pass_seq": int(d.decon_pass_seq),
                    "decon_progress_str": self.format_decon_progress(gid),
                    "interlock_partner": d.interlock_partner,
                    "holder_robot": d.holder_robot,
                    "last_rejection_reason": d.last_rejection_reason,
                }
                for gid, d in self.doors.items()
            },
        }
