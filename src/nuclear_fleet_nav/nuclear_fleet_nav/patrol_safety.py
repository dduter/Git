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
from typing import Dict, List, Optional, Tuple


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

    def is_forklift_odom_stale(self, now_sec: float, stale_sec: float = 4.0) -> bool:
        if self._last_forklift_t is None:
            return False
        return (now_sec - self._last_forklift_t) > stale_sec

    def check_watchdogs(
        self,
        now_sec: float,
        require_sensors: bool = True,
        check_amcl_timeout: bool = True,
    ) -> List[SafetyEvent]:
        events: List[SafetyEvent] = []
        if not require_sensors:
            return events

        if self._last_scan_t is not None and (now_sec - self._last_scan_t) > self.lidar_timeout_sec:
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
        near_cross_aisle = x >= (self.cross_aisle_x - 1.0)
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

    def to_status_dict(self, position_xy: Tuple[float, float], alerts_total: int = 0) -> Dict:
        return {
            "robot_id": "nova_carter",
            "fsm_state": self.fsm_state,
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
            "cumulative_msv": round(self.cumulative_msv, 6),
            "speed_limit_mps": round(self.current_speed_limit_mps, 2),
            "lidar_ok": self.lidar_ok,
            "amcl_ok": self.amcl_ok,
            "amcl_cov_m2": round(self.last_amcl_cov_m2, 4),
            "dosimeter_ok": self.dosimeter_ok,
            "in_keepout": self.in_keepout,
            "alerts_total": int(alerts_total),
        }
