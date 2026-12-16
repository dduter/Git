"""Industrial safety engine for Nova Carter patrol AMR (ISO 3691-4 / IEC 61508 / ALARA).

Provides deterministic, CPU unit-testable safety enforcement:
1. Latching Software E-Stop & Facility Interlock (requires explicit reset before resume)
2. Fail-Safe Sensor & Localization Watchdogs (LiDAR timeout, AMCL covariance/timeout, stale guards)
3. Real-time ALARA Radiation Protection (live >=1.0 mSv/h DOSE_SPIKE, >=2.0 mSv/h HIGH_DOSE_RETREAT,
   cumulative dose integration in mSv, Quarantine->Clean 3.0s decon enforcement)
4. KUKA Robot Arm Danger-Zone Keepout (X < 0.35m forbidden for patrol AMR)
5. Zone-Based Dynamic Speed Limits (0.45 m/s corners/gates/bays, 1.10 m/s open straight aisles)
6. Battery Monitoring & Low-Battery Auto Return-to-Home (<= 20%)
7. Structured Patrol Audit Log (logs/patrol_audit.jsonl) & 1Hz JSON safety_status payload
"""

from __future__ import annotations

from dataclasses import dataclass
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


PATROL_DEPENDENCIES: Dict[str, Tuple[str, ...]] = {
    "patrol_route": ("navigator", "inspector"),
    "return_home": ("navigator",),
    "snapshot": ("inspector",),
}


class PatrolDependencyEngine:
    """하위 노드(`navigator`, `inspector`) 상태 통합 및 종속성 표 판정기 (순수 파이썬)."""

    def __init__(self, offline_timeout_sec: float = 3.0) -> None:
        self.offline_timeout_sec = max(0.5, float(offline_timeout_sec))
        self.devices: Dict[str, Dict[str, Any]] = {
            "navigator": {"state": "OFFLINE", "reason": "WAITING_FIRST_HEARTBEAT", "last_seen": None, "raw": {}},
            "inspector": {"state": "OFFLINE", "reason": "WAITING_FIRST_HEARTBEAT", "last_seen": None, "raw": {}},
        }

    def update_device(self, device_id: str, payload: Dict[str, Any], now_sec: float) -> None:
        if device_id not in self.devices:
            return
        self.devices[device_id] = {
            "state": str(payload.get("state") or "READY").upper(),
            "reason": str(payload.get("reason") or "OK"),
            "last_seen": float(now_sec),
            "raw": dict(payload),
        }

    def effective_device_state(self, device_id: str, now_sec: float) -> Tuple[str, str]:
        info = self.devices.get(device_id)
        if info is None or info["last_seen"] is None:
            return ("OFFLINE", "NO_HEARTBEAT")
        if (float(now_sec) - float(info["last_seen"])) > self.offline_timeout_sec:
            return ("OFFLINE", f"HEARTBEAT_TIMEOUT>{self.offline_timeout_sec:.1f}s")
        return (str(info["state"]), str(info["reason"]))

    def check_task(self, task_name: str, now_sec: float, *, estop_latched: bool = False) -> Tuple[bool, str, str]:
        """`(실행 가능 여부, 상태 요약 'READY|WAIT|BLOCKED', 차단 원인)` 을 반환합니다."""
        if estop_latched:
            return (False, "BLOCKED", "MANAGER_ESTOP_LATCHED")
        req_devs = PATROL_DEPENDENCIES.get(task_name, ("navigator", "inspector"))
        for dev in req_devs:
            st, reason = self.effective_device_state(dev, now_sec)
            if st in ("FAULT", "OFFLINE", "BLOCKED"):
                return (False, "BLOCKED", f"{dev}:{st}({reason})")
        for dev in req_devs:
            st, reason = self.effective_device_state(dev, now_sec)
            if st == "BUSY":
                return (False, "WAIT", f"{dev}:BUSY({reason})")
        return (True, "READY", "OK")


@dataclass
class SafetyEvent:
    event_type: str   # ESTOP_TRIGGERED, SENSOR_FAULT, LOCALIZATION_LOST, KEEPOUT_VIOLATION, HIGH_DOSE_RETREAT, DOSE_SPIKE, LOW_BATTERY, DECON_COMPLETE
    severity: str     # INFO, LOW, MEDIUM, HIGH
    summary: str
    requires_stop: bool = False
    requires_retreat: bool = False


class PatrolAuditLogger:
    """Append-only structured JSONL audit log for regulatory/ALARA patrol traceability."""

    def __init__(self, log_dir: Path | str):
        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)
        self.audit_path = self.log_dir / "patrol_audit.jsonl"

    def record(
        self,
        event: str,
        zone_id: str,
        position_xy: Tuple[float, float],
        dose_msvh: float,
        cumulative_msv: float,
        battery_pct: float,
        fsm_state: str,
        detail: str = "",
    ) -> dict:
        entry = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "robot_id": "nova_carter",
            "event": event,
            "zone_id": zone_id,
            "position_xy": [round(float(position_xy[0]), 3), round(float(position_xy[1]), 3)],
            "dose_msvh": round(float(dose_msvh), 5),
            "cumulative_msv": round(float(cumulative_msv), 6),
            "battery_pct": round(float(battery_pct), 1),
            "fsm_state": fsm_state,
            "detail": detail,
        }
        with self.audit_path.open("a", encoding="utf-8") as f:
            f.write(json.dumps(entry, ensure_ascii=False) + "\n")
        return entry


@dataclass
class SimReadinessState:
    """초기 시뮬레이션 LiDAR 워밍업 완료 여부(한 번 READY에 도달하면 센서를 상시 감시)."""

    scan_stream_ready: bool = False


def evaluate_sim_readiness(
    state: SimReadinessState,
    *,
    wait_for_sim_ready: bool,
    use_sim_time: bool,
    sim_clock_ns: int,
    nav_server_ready: bool,
    scan_fresh: bool,
    mission_active: bool = False,
    clock_advancing: Optional[bool] = None,
) -> Tuple[bool, bool]:
    """실시간 준비 상태(`sim_ready_now`)와 워치독 활성화 여부(`require_sensors`)를 판정합니다.

    - `clock_ok` 와 `nav_server_ready` 는 래치하지 않고 매 주기 실시간으로 확인합니다.
    - 초기 스캔 워밍업(`state.scan_stream_ready`)만 첫 READY 달성 시 래치하며,
      이후에는 스캔이 끊겨도 `require_sensors=True` 가 유지되어 `SENSOR_FAULT` 를 놓치지 않습니다.
    - `clock_advancing` (SimClockWatch.running) 이 False 면 시뮬레이터가 멈췄거나 아직 / 이미 꺼진 것입니다.
      센서도 함께 멈추므로 READY 가 아니고, 센서 워치독도 쉽니다 (센서 고장 비상정지로 래치하지 않음).
      None 이면 예전처럼 `sim_clock_ns > 0` 만 봅니다.
    """
    sim_stopped = bool(use_sim_time) and clock_advancing is False
    if not wait_for_sim_ready:
        state.scan_stream_ready = True
        return (not sim_stopped, not sim_stopped)

    clock_ok = ((not bool(use_sim_time)) or (int(sim_clock_ns) > 0)) and not sim_stopped
    scan_ready = bool(state.scan_stream_ready or scan_fresh)
    sim_ready_now = bool(clock_ok and bool(nav_server_ready) and scan_ready)
    if sim_ready_now and not state.scan_stream_ready:
        state.scan_stream_ready = True
    require_sensors = bool((state.scan_stream_ready or mission_active) and not sim_stopped)
    return (sim_ready_now, require_sensors)


class SimClockWatch:
    """시뮬레이션 시각 (/clock) 이 앞으로 흐르는지 벽시계로 봅니다 (순수 파이썬, rclpy 없음).

    Isaac Sim 이 아직 안 떴거나, 멈췄거나, 꺼지면 /clock 과 LiDAR · AMCL · 선량이 함께 멈춥니다. 그것을 센서 고장으로
    보면 비상정지가 래치되고 patrol_estop_latch.json 으로 다음 실행까지 남습니다. 이 감시로 "시뮬레이터가 안 돎" 을 가려
    센서 워치독을 쉬게 합니다. 시각이 뒤로 가면 시뮬레이터를 다시 띄운 것입니다 (로봇이 출발점으로 돌아옴).

    update() 는 바뀐 때만 사건을 돌려줍니다: "STARTED" (처음 흐름), "STOPPED" (stall_sec 넘게 안 흐름),
    "RESUMED" (멈췄다가 다시 흐름), "RESTARTED" (시각이 뒤로 감). 그 밖에는 None. 지금 흐르는지는 running.
    """

    def __init__(self, stall_sec: float = 2.0):
        self.stall_sec = max(0.1, float(stall_sec))
        self.running: bool = False
        self.ever_ran: bool = False
        self.running_since: Optional[float] = None   # 흐르기 시작한 벽시계 시각
        self.stopped_since: Optional[float] = None   # 흐르다가 멈춘 것을 안 벽시계 시각
        self._last_ns: Optional[int] = None
        self._last_advance: Optional[float] = None

    def update(self, sim_ns: int, now_wall: float) -> Optional[str]:
        ns, now = int(sim_ns), float(now_wall)
        if self._last_ns is not None and ns < self._last_ns:
            self._last_ns = ns if ns > 0 else None
            self._last_advance = None
            self.running = False
            self.running_since = None
            self.stopped_since = now
            return "RESTARTED"
        if ns > 0:
            if self._last_ns is not None and ns > self._last_ns:
                self._last_advance = now
            self._last_ns = ns
        running = self._last_advance is not None and (now - self._last_advance) <= self.stall_sec
        event: Optional[str] = None
        if running and not self.running:
            event = "RESUMED" if self.ever_ran else "STARTED"
            self.ever_ran = True
            self.running_since = now
            self.stopped_since = None
        elif self.running and not running:
            event = "STOPPED"
            self.running_since = None
            self.stopped_since = now
        self.running = running
        return event

    def running_for(self, now_wall: float) -> float:
        """지금까지 쉬지 않고 흐른 벽시계 초 (안 흐르면 0)."""
        if not self.running or self.running_since is None:
            return 0.0
        return max(0.0, float(now_wall) - self.running_since)


class PatrolSafetyMonitor:
    """Central deterministic safety state machine for Nova Carter."""

    def __init__(
        self,
        facility_zones: dict,
        drum_specs: dict,
        keepout_x_max_m: float = 0.35,
        lidar_timeout_sec: float = 3.0,
        amcl_timeout_sec: float = 5.0,
        amcl_max_cov_m2: float = 1.5,
        low_battery_pct: float = 20.0,
        corner_speed_mps: float = 0.45,
        cruise_speed_mps: float = 1.10,
    ):
        rf = drum_specs.get("radiation_field", {})
        rules = drum_specs.get("safety_rules", {})
        self.dose_alert_msvh: float = float(rf.get("zone_dose_alert_msvh", 1.0))
        self.high_dose_retreat_msvh: float = float(self.dose_alert_msvh * 2.0)
        self.decon_dwell_sec: float = float(rules.get("quarantine_decon_checkpoint_sec", 0.0))

        pcfg = facility_zones["robots"]["patrol_carter"]
        spawn = pcfg["spawn_xyz"]
        self.home_xy: Tuple[float, float] = tuple(map(float, pcfg.get("home_safe_xy", spawn[:2])))
        self.q_safe_xy: Tuple[float, float] = tuple(map(float, pcfg.get("q_safe_xy", self.home_xy)))
        self.storage_divider_y: float = float(facility_zones.get("facility", {}).get("storage_divider_y_m", -0.3))
        central_wall_x = facility_zones.get("facility", {}).get("central_wall_x_m")
        self._central_wall_x: Optional[float] = float(central_wall_x) if central_wall_x is not None else None
        lanes = facility_zones["lanes"]
        self._clean_lane_y: float = float(lanes["clean_lane"]["y_center_m"])
        self._quarantine_lane_y: float = float(lanes["quarantine_lane"]["y_center_m"])
        self.has_patrol_airlock: bool = "patrol_airlock" in facility_zones.get("enclosures", {}) or central_wall_x is not None
        self.cross_aisle_x: float = float(lanes["cross_aisle_east"]["x_center_m"])
        if self.has_patrol_airlock:
            pa_dwell = float(facility_zones.get("enclosures", {}).get("patrol_airlock", {}).get("decon_dwell_sec", 4.0))
            self.decon_dwell_sec = max(self.decon_dwell_sec, pa_dwell)
            if abs(keepout_x_max_m - 0.35) < 1e-6 and central_wall_x is not None:
                t_central = float(
                    facility_zones.get("facility", {}).get(
                        "central_wall_thickness_m",
                        facility_zones.get("facility", {}).get("shielding_wall_thickness_m", 0.70),
                    )
                )
                keepout_x_max_m = float(central_wall_x) + t_central / 2.0

        self.camera_mode: str = str(pcfg.get("camera_mode", "off"))
        self.last_snapshot_path: str = ""
        self.snapshot_count: int = 0

        self.keepout_x_max_m = float(keepout_x_max_m)
        self.lidar_timeout_sec = float(lidar_timeout_sec)
        self.amcl_timeout_sec = float(amcl_timeout_sec)
        self.amcl_max_cov_m2 = float(amcl_max_cov_m2)
        self.low_battery_pct = float(low_battery_pct)
        self.corner_speed_mps = float(corner_speed_mps)
        self.cruise_speed_mps = float(cruise_speed_mps)

        # Runtime state
        self.fsm_state: str = "IDLE"
        self.estop_latched: bool = False
        self.estop_reason: str = ""
        self.facility_interlock_active: bool = False

        self.battery_pct: float = 100.0
        self.low_battery_triggered: bool = False

        self.latest_dose_msvh: float = float(rf.get("background_dose_msvh", 0.0002))
        self.cumulative_msv: float = 0.0
        self._last_dose_integrate_t: Optional[float] = None
        self._last_live_dose_alert_t: float = -1e9
        self.high_dose_retreat_active: bool = False

        # Watchdog timestamps (None = not yet connected -> no false positive before sensor startup)
        self._last_scan_t: Optional[float] = None
        self._last_amcl_t: Optional[float] = None
        self._last_dose_t: Optional[float] = None
        self._last_forklift_t: Optional[float] = None
        self.last_amcl_cov_m2: float = 0.0
        self.lidar_ok: bool = True
        self.amcl_ok: bool = True
        self.dosimeter_ok: bool = True
        self.in_keepout: bool = False
        self.current_speed_limit_mps: float = self.cruise_speed_mps
        self.fault_reason: str = ""

    # --- 1. E-Stop & Interlock ---
    def trigger_estop(self, reason: str = "EXTERNAL_ESTOP") -> SafetyEvent:
        self.estop_latched = True
        self.estop_reason = reason
        self.fsm_state = "ESTOP"
        return SafetyEvent(
            event_type="ESTOP_TRIGGERED",
            severity="HIGH",
            summary=f"Latching E-Stop activated: {reason}",
            requires_stop=True,
        )

    def reset_estop(self) -> Tuple[bool, str]:
        if self.facility_interlock_active:
            return False, "Cannot reset E-Stop while facility interlock is still active"
        self.estop_latched = False
        self.estop_reason = ""
        self.fault_reason = ""
        self.high_dose_retreat_active = False
        if self.fsm_state in ("ESTOP", "FAULT", "RETREAT_HOLD", "RETREATING"):
            self.fsm_state = "IDLE"
        return True, "E-Stop & fault latches cleared; ready to resume"

    def set_facility_interlock(self, active: bool) -> Optional[SafetyEvent]:
        self.facility_interlock_active = bool(active)
        if active and not self.estop_latched:
            return self.trigger_estop("FACILITY_INTERLOCK_ACTIVE")
        return None

    # --- 2. Keepout Zone (ISO 10218-2 KUKA danger zone protection) ---
    def is_in_keepout_zone(self, x: float, y: float) -> bool:
        return float(x) < self.keepout_x_max_m

    def check_position_keepout(self, x: float, y: float) -> Optional[SafetyEvent]:
        self.in_keepout = self.is_in_keepout_zone(x, y)
        if self.in_keepout:
            self.fault_reason = f"KEEPOUT_VIOLATION at ({x:.2f}, {y:.2f})"
            self.fsm_state = "FAULT"
            return SafetyEvent(
                event_type="KEEPOUT_VIOLATION",
                severity="HIGH",
                summary=f"Nova Carter crossed KUKA keepout boundary (x={x:.2f} < {self.keepout_x_max_m:.2f}m)",
                requires_stop=True,
            )
        return None

    # --- 3. Sensor & Localization Watchdogs ---
    def heartbeat_scan(self, now_sec: float) -> None:
        self._last_scan_t = now_sec
        self.lidar_ok = True
        if self.fault_reason == "LIDAR_TIMEOUT":
            self.fault_reason = ""
            if self.fsm_state == "FAULT":
                self.fsm_state = "PATROLLING"

    def is_scan_fresh(self, now_sec: float) -> bool:
        """최근 LiDAR 스캔이 타임아웃 이내에 수신되었는지 반환합니다."""
        if self._last_scan_t is None:
            return False
        return (float(now_sec) - float(self._last_scan_t)) <= self.lidar_timeout_sec

    def heartbeat_amcl(self, now_sec: float, cov_xx: float, cov_yy: float) -> Optional[SafetyEvent]:
        self._last_amcl_t = now_sec
        self.last_amcl_cov_m2 = max(0.0, float(cov_xx)) + max(0.0, float(cov_yy))
        if self.last_amcl_cov_m2 > self.amcl_max_cov_m2:
            self.amcl_ok = False
            self.fault_reason = f"AMCL_COV_HIGH:{self.last_amcl_cov_m2:.2f}"
            self.fsm_state = "FAULT"
            return SafetyEvent(
                event_type="LOCALIZATION_LOST",
                severity="HIGH",
                summary=f"AMCL covariance too high ({self.last_amcl_cov_m2:.2f} > {self.amcl_max_cov_m2:.2f} m^2); stopping fail-safe",
                requires_stop=True,
            )
        self.amcl_ok = True
        return None

    def heartbeat_forklift(self, now_sec: float) -> None:
        self._last_forklift_t = now_sec

    def rearm_watchdogs(self, now_sec: float, *, forget: bool = False) -> None:
        """시뮬레이터가 멈췄다가 다시 흐를 때 부릅니다: 멈춘 동안의 공백을 센서 고장으로 세지 않게 감시 시각을 now_sec 로
        당깁니다 (받은 적이 있는 것만). forget=True (시뮬레이터를 다시 띄움) 면 아직 받은 적 없는 상태로 되돌립니다."""
        for name in ("_last_scan_t", "_last_amcl_t", "_last_dose_t", "_last_forklift_t"):
            if forget:
                setattr(self, name, None)
            elif getattr(self, name) is not None:
                setattr(self, name, float(now_sec))

    def is_forklift_odom_stale(self, now_sec: float, stale_sec: float = 4.0) -> bool:
        if self._last_forklift_t is None:
            return False
        return (now_sec - self._last_forklift_t) > stale_sec

    def check_watchdogs(
        self,
        now_sec: float,
        require_sensors: bool = True,
        check_amcl_timeout: bool = True,
        require_scan_received: bool = False,
    ) -> List[SafetyEvent]:
        events: List[SafetyEvent] = []
        if not require_sensors:
            return events

        if require_scan_received and self._last_scan_t is None:
            if self.lidar_ok:
                self.lidar_ok = False
                self.fault_reason = "LIDAR_TIMEOUT"
                self.fsm_state = "FAULT"
                events.append(
                    SafetyEvent(
                        event_type="SENSOR_FAULT",
                        severity="HIGH",
                        summary="2D LiDAR (/nova_carter/scan) never received before active watchdog",
                        requires_stop=True,
                    )
                )
        elif self._last_scan_t is not None and (now_sec - self._last_scan_t) > self.lidar_timeout_sec:
            if self.lidar_ok:
                self.lidar_ok = False
                self.fault_reason = "LIDAR_TIMEOUT"
                self.fsm_state = "FAULT"
                events.append(
                    SafetyEvent(
                        event_type="SENSOR_FAULT",
                        severity="HIGH",
                        summary=f"2D LiDAR (/nova_carter/scan) silent for {now_sec - self._last_scan_t:.1f}s (>{self.lidar_timeout_sec:.1f}s)",
                        requires_stop=True,
                    )
                )

        if check_amcl_timeout and self._last_amcl_t is not None and (now_sec - self._last_amcl_t) > self.amcl_timeout_sec:
            if self.amcl_ok:
                self.amcl_ok = False
                self.fault_reason = "AMCL_TIMEOUT"
                self.fsm_state = "FAULT"
                events.append(
                    SafetyEvent(
                        event_type="LOCALIZATION_LOST",
                        severity="HIGH",
                        summary=f"AMCL pose (/nova_carter/amcl_pose) silent for {now_sec - self._last_amcl_t:.1f}s (>{self.amcl_timeout_sec:.1f}s)",
                        requires_stop=True,
                    )
                )

        if self._last_dose_t is not None and (now_sec - self._last_dose_t) > 8.0:
            self.dosimeter_ok = False
        return events

    # --- 4. Real-Time ALARA Dose Protection ---
    def update_dose(self, dose_msvh: float, now_sec: float, zone_hint: str = "TRANSIT") -> Optional[SafetyEvent]:
        self._last_dose_t = now_sec
        self.dosimeter_ok = True
        d = max(0.0, float(dose_msvh))
        if self._last_dose_integrate_t is not None:
            dt = max(0.0, min(10.0, now_sec - self._last_dose_integrate_t))
            self.cumulative_msv += d * (dt / 3600.0)
        self._last_dose_integrate_t = now_sec
        self.latest_dose_msvh = d

        # High dose (>= 2.0 mSv/h) -> Suspected shielding breach / anomaly source; withdraw & interlock intake
        if d >= self.high_dose_retreat_msvh:
            if not self.high_dose_retreat_active:
                self.high_dose_retreat_active = True
                self.fsm_state = "RETREATING"
                self._last_live_dose_alert_t = now_sec
                return SafetyEvent(
                    event_type="HIGH_DOSE_RETREAT",
                    severity="HIGH",
                    summary=(
                        f"Suspected shielding breach / anomaly source {d:.2f} mSv/h "
                        f"(>= {self.high_dose_retreat_msvh:.1f}) in {zone_hint}; "
                        f"withdrawing to safe zone to prevent contamination spread & triggering intake interlock"
                    ),
                    requires_stop=True,
                    requires_retreat=True,
                )
            return None

        # Moderate spike (>= 1.0 mSv/h) -> Live alert with 10s cooldown
        if d >= self.dose_alert_msvh and (now_sec - self._last_live_dose_alert_t) >= 10.0:
            self._last_live_dose_alert_t = now_sec
            return SafetyEvent(
                event_type="DOSE_SPIKE",
                severity="MEDIUM",
                summary=f"Live ambient dose spike {d:.2f} mSv/h (>= {self.dose_alert_msvh:.1f}) in {zone_hint}",
                requires_stop=False,
                requires_retreat=False,
            )
        return None

    # --- 5. Zone-Based Dynamic Speed Limit (ISO 3691-4) ---
    def compute_zone_speed_limit(self, x: float, y: float, in_transition: bool = False) -> float:
        near_cross_aisle = abs(x - self.cross_aisle_x) <= 1.0
        if self._central_wall_x is not None:
            near_gate = x <= (self._central_wall_x + 1.5)
            near_bay_entry = min(abs(y - self._clean_lane_y), abs(y - self._quarantine_lane_y)) >= 0.6
        else:
            near_gate = x <= 1.5
            near_bay_entry = abs(y) >= 2.8
        elevated_dose = self.latest_dose_msvh >= self.dose_alert_msvh

        if near_cross_aisle or near_gate or near_bay_entry or in_transition or elevated_dose:
            self.current_speed_limit_mps = self.corner_speed_mps
        else:
            self.current_speed_limit_mps = self.cruise_speed_mps
        return self.current_speed_limit_mps

    # --- 6. Battery & Low-Battery RTB ---
    def update_battery(self, battery_pct: Optional[float] = None, drain_delta: float = 0.0) -> Optional[SafetyEvent]:
        if battery_pct is not None:
            self.battery_pct = max(0.0, min(100.0, float(battery_pct)))
        elif drain_delta > 0.0:
            self.battery_pct = max(0.0, self.battery_pct - drain_delta)

        if self.battery_pct <= self.low_battery_pct and not self.low_battery_triggered:
            self.low_battery_triggered = True
            self.fsm_state = "LOW_BATTERY_RTB"
            return SafetyEvent(
                event_type="LOW_BATTERY",
                severity="MEDIUM",
                summary=f"Battery low ({self.battery_pct:.1f}% <= {self.low_battery_pct:.0f}%); interrupting patrol for safe Return-to-Home",
                requires_stop=True,
                requires_retreat=True,
            )
        if self.battery_pct > self.low_battery_pct + 5.0:
            self.low_battery_triggered = False
        return None

    def is_motion_blocked(self, allow_retreat_motion: bool = False) -> Tuple[bool, str]:
        if self.estop_latched:
            return True, f"ESTOP:{self.estop_reason}"
        if not self.lidar_ok:
            return True, "FAULT:LIDAR_TIMEOUT"
        if not self.amcl_ok:
            return True, f"FAULT:{self.fault_reason or 'LOCALIZATION_LOST'}"
        if self.in_keepout:
            return True, "FAULT:KEEPOUT_VIOLATION"
        if not allow_retreat_motion and self.high_dose_retreat_active:
            return True, "RETREAT_HOLD:HIGH_DOSE_RETREAT"
        return False, "OK"

    def select_safe_retreat_target(self, current_xy: Tuple[float, float]) -> Tuple[str, Tuple[float, float]]:
        """ALARA anti-cross-contamination retreat selector:
        - Inside Quarantine (y < storage_divider_y): retreat to Q_SAFE inside Isolation Room
          (NEVER retreat contaminated directly into Clean Storage).
        - Inside Clean Storage (y >= storage_divider_y): retreat to HOME_SAFE.
        """
        if self.has_patrol_airlock and float(current_xy[1]) < self.storage_divider_y:
            return ("Q_SAFE", self.q_safe_xy)
        return ("HOME_SAFE", self.home_xy)

    def record_snapshot(self, path: str) -> None:
        self.last_snapshot_path = str(path)
        self.snapshot_count += 1

    def clamp_remote_teleop_cmd(
        self,
        linear_x: float,
        angular_z: float,
        position_xy: Tuple[float, float],
        *,
        manual_override_enabled: bool = True,
    ) -> Tuple[float, float]:
        """Clamp MCR operator emergency remote teleop velocity on Nova Carter (ISO 3691-4 + ALARA keepout).

        - Permitted ONLY when `manual_override_enabled` is True and neither E-Stop nor facility interlock is active.
        - Linear speed clamped to `[-0.35, +0.45] m/s`, angular speed clamped to `[-0.80, +0.80] rad/s`.
        - Blocks westward motion (`linear_x < 0`) within `+0.45 m` of `keepout_x_max_m` (Central Shielding Wall).
        """
        if not manual_override_enabled or self.estop_latched or self.facility_interlock_active:
            return (0.0, 0.0)
        lin = max(-0.35, min(self.corner_speed_mps, float(linear_x)))
        if float(position_xy[0]) <= (self.keepout_x_max_m + 0.45) and lin < 0.0:
            lin = 0.0
        ang = max(-0.80, min(0.80, float(angular_z)))
        return (lin, ang)

    def compute_device_state(
        self,
        *,
        manual_override: bool = False,
        mission_active: bool = False,
        sim_ready: bool = True,
    ) -> Tuple[str, str]:
        """Map Nova Carter runtime state to unified facility device state (READY/BUSY/BLOCKED/FAULT)."""
        if not self.lidar_ok:
            return ("FAULT", "LIDAR_TIMEOUT")
        if not self.amcl_ok:
            return ("FAULT", self.fault_reason or "LOCALIZATION_LOST")
        if self.in_keepout:
            return ("FAULT", self.fault_reason or "KEEPOUT_VIOLATION")
        if not self.dosimeter_ok:
            return ("FAULT", "DOSIMETER_TIMEOUT")
        if self.fsm_state == "FAULT":
            return ("FAULT", self.fault_reason or "PATROL_FAULT")

        if self.estop_latched:
            return ("BLOCKED", f"ESTOP:{self.estop_reason}" if self.estop_reason else "ESTOP")
        if self.facility_interlock_active:
            return ("BLOCKED", "FACILITY_INTERLOCK_ACTIVE")
        if self.high_dose_retreat_active or self.fsm_state == "RETREAT_HOLD":
            return ("BLOCKED", "HIGH_DOSE_RETREAT")
        if self.low_battery_triggered and self.fsm_state != "LOW_BATTERY_RTB":
            return ("BLOCKED", "LOW_BATTERY")
        if manual_override:
            return ("BLOCKED", "MANUAL_TELEOP_OVERRIDE")
        if self.fsm_state == "YIELDING":
            return ("BLOCKED", "YIELDING_FORKLIFT")
        if not sim_ready:
            return ("BLOCKED", "WAITING_FOR_SIM_AND_NAV2")

        if mission_active or self.fsm_state in ("PATROLLING", "DECON", "RETREATING", "LOW_BATTERY_RTB"):
            return ("BUSY", self.fsm_state if self.fsm_state != "IDLE" else "PATROLLING")
        return ("READY", "OK")

    def to_status_dict(
        self,
        position_xy: Tuple[float, float],
        alerts_total: int = 0,
        *,
        manual_override: bool = False,
        mission_active: bool = False,
        upper_dose_msvh: Optional[float] = None,
        active_zone: str = "",
        manager_controlled: bool = False,
        manifest_source: str = "yaml",
    ) -> Dict:
        dev_state, dev_reason = self.compute_device_state(
            manual_override=manual_override,
            mission_active=mission_active,
        )
        return {
            "robot_id": "nova_carter",
            "device_id": "nova_carter",
            "device_state": dev_state,
            "device_reason": dev_reason,
            "fsm_state": self.fsm_state,
            "active_zone": str(active_zone or ""),
            "manager_controlled": bool(manager_controlled),
            "manifest_source": str(manifest_source or "yaml"),
            "manual_override": bool(manual_override),
            "estop_latched": self.estop_latched,
            "estop_reason": self.estop_reason,
            "high_dose_retreat_active": self.high_dose_retreat_active,
            "fault_reason": self.fault_reason,
            "position_xy": [round(float(position_xy[0]), 3), round(float(position_xy[1]), 3)],
            "home_safe_xy": [round(self.home_xy[0], 3), round(self.home_xy[1], 3)],
            "q_safe_xy": [round(self.q_safe_xy[0], 3), round(self.q_safe_xy[1], 3)],
            "camera_mode": self.camera_mode,
            "snapshot_count": int(self.snapshot_count),
            "last_snapshot_path": self.last_snapshot_path,
            "battery_pct": round(self.battery_pct, 1),
            "latest_dose_msvh": round(self.latest_dose_msvh, 5),
            "upper_dose_msvh": round(float(upper_dose_msvh), 5) if upper_dose_msvh is not None else None,
            "cumulative_msv": round(self.cumulative_msv, 6),
            "speed_limit_mps": round(self.current_speed_limit_mps, 2),
            "lidar_ok": self.lidar_ok,
            "amcl_ok": self.amcl_ok,
            "amcl_cov_m2": round(self.last_amcl_cov_m2, 4),
            "dosimeter_ok": self.dosimeter_ok,
            "in_keepout": self.in_keepout,
            "alerts_total": int(alerts_total),
        }
