"""Industrial & Nuclear Safety Supervisor for Forklift B (ABB Flexley Stack AMR F702).

100% CPU import-safe deterministic safety engine enforcing:
1. ABB Flexley Stack AMR F702 Manufacturer Envelope (ISO 22915):
   - Rated load 2,000 kg, mast option 4.0 m, residual capacity curve [(4.5m, 2000kg), (6.0m, 1183kg), (8.5m, 564kg)]
   - Vehicle mass 2,500 kg, hydraulic lift effort 24,525 N (rated x 1.25 safety factor)
   - Photoelectric fork-tip insertion interlock (`insert_dist <= insert_max_dist`) + stationary lift rule (`speed <= 0.08 m/s`)
2. ISO 3691-4 Driverless Industrial Truck Dynamic Speed & Stability Envelope:
   - Loaded drum transport speed clamp (`<= 0.50 m/s` forward, `<= 0.30 m/s` reverse) & high-speed steering rate clamp
   - Raised-mast stability creep (`fork > 0.35 m -> <= 0.15 m/s`, `fork > 1.20 m -> <= 0.05 m/s`)
   - Doorway / Workcell slow-zone (`<= 0.35 m/s`) & Nova Carter AMR laser scanner warning (`<= 3.0 m -> 0.30 m/s`)
     and protective stop field (`<= 1.45 m -> 0.0 m/s`)
   - Latching E-Stop (0.0 m/s wheel brake + hydraulic mast freeze so suspended radioactive drums never drop)
   - ROS 2 `cmd_vel` stale command watchdog (`0.50 s` timeout -> automatic brake)
3. ISO 10218-2 Manipulator Workcell Handoff Zone Lock:
   - Real-time occupancy flags (`handoff_interlock_arm1`, `handoff_interlock_arm2`) pausing FANUC/KUKA ARM #1/#2
     while Forklift B is inside `Load A`, `Load B`, or `HotCell ExitDock` ROIs.
4. ISO 13849-1 PLd Shielded Auto-Door Proximity & IAEA/KORAD 3-Stage Wheel Decon Protocol:
   - Automatic wheel contamination latching (`contaminated_wheels = True`) upon entering Quarantine Storage (`Q1/Q2`)
   - Hard cross-contamination block on `CleanAutoDoor (23.00, 13.00)` whenever `contaminated_wheels == True`
   - Mandatory 60s 3-Stage Wheel Decon (`WASH 25s -> AIR_DRY 20s -> RPM_VERIFY 15s <= 4.0 Bq/cm² PASS`)
     with stationary pad hold (`0.0 m/s`) when exiting Quarantine via `QuarantineAutoDoor (23.00, 3.00)`.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime, timezone
import json
import math
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple


FORKLIFT_USD_REL_PATH = "/Isaac/Robots/IsaacSim/ForkliftB/forklift_b.usd"
DEFAULT_FORKLIFT_PRIM_PATH = "/World/Robots/ForkliftB"


def _wrap_pi(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def _wrap_deg(angle_deg: float) -> float:
    return math.degrees(_wrap_pi(math.radians(angle_deg)))


def fork_heading_to_usd_yaw_deg(fork_heading_deg: float) -> float:
    """Convert desired world fork-forward heading (deg, +X=0, +Y=90, -Y=-90) to `ForkliftB` USD Z-yaw.

    In `ForkliftB/forklift_b.usd`, local `-X` is the fork-forward axis (`FORWARD_SIGN = -1.0`),
    so `usd_yaw = +90 deg` points the forks toward World `-Y` (`-90 deg`).
    """
    return _wrap_deg(float(fork_heading_deg) - 180.0)


def usd_yaw_to_fork_heading_rad(usd_yaw_rad: float) -> float:
    """Convert `ForkliftB` USD Z-yaw (rad) to REP-103 fork-forward world heading (rad)."""
    return _wrap_pi(float(usd_yaw_rad) + math.pi)


@dataclass
class ForkliftSafetySpec:
    """ABB Flexley Stack AMR F702 + ISO 3691-4 + KORAD ALARA specification parameters."""

    rated_load_kg: float = 2000.0
    mast_option_m: float = 4.0
    capacity_table: Tuple[Tuple[float, float], ...] = (
        (4.5, 2000.0),
        (6.0, 1183.0),
        (8.5, 564.0),
    )
    body_mass_kg: float = 2500.0
    position_accuracy_m: float = 0.010

    # Speed limits (m/s)
    spec_speed_min_mps: float = 0.03
    forward_empty_max_mps: float = 1.00
    forward_teleop_max_mps: float = 0.50
    forward_loaded_max_mps: float = 0.50
    reverse_max_mps: float = 0.30
    lift_rate_mps: float = 0.10

    # Raised-mast & proximity stability clamps (ISO 3691-4)
    raised_mast_threshold_m: float = 0.35
    raised_mast_creep_mps: float = 0.15
    high_mast_threshold_m: float = 1.20
    high_mast_creep_mps: float = 0.05
    door_dock_slow_radius_m: float = 2.80
    door_dock_slow_mps: float = 0.35
    amr_warning_radius_m: float = 3.00
    amr_warning_mps: float = 0.30
    amr_protective_stop_radius_m: float = 1.45

    # Fork insertion photoelectric check & stationary lift rule
    insert_max_dist_1x1_m: float = 0.74
    insert_max_dist_2x2_m: float = 0.84
    stationary_lift_max_speed_mps: float = 0.08
    loaded_mass_threshold_kg: float = 50.0

    # Drive & steering dynamics
    forward_wheel_sign: float = -1.0
    wheel_cmd_max_radps: float = 30.0
    speed_gain: float = 2.0
    steer_max_rad: float = 0.85
    loaded_corner_steer_max_rad: float = 0.35
    static_friction: float = 0.85
    dynamic_friction: float = 0.75

    # Door & workcell interlock geometry
    door_open_approach_x_m: float = 3.40
    door_close_clear_x_m: float = 3.95
    door_corridor_half_y_m: float = 1.85
    door_collision_stop_x_m: float = 2.25
    workcell_handoff_radius_m: float = 2.35
    ros_cmd_timeout_sec: float = 0.50

    @property
    def lift_force_n(self) -> float:
        return self.rated_load_kg * 9.81 * 1.25

    def allowed_load_kg(self, fork_height_m: float) -> float:
        """Maximum permissible payload (kg) at `fork_height_m` from manufacturer residual capacity curve."""
        h = max(0.0, float(fork_height_m))
        for limit_h, limit_kg in self.capacity_table:
            if h <= limit_h:
                return float(limit_kg)
        return 0.0


@dataclass
class PalletTargetSpec:
    """Metadata & live pose of a dynamic Forklift-compatible pallet in the facility."""

    pallet_id: str
    prim_path: str
    kind: str  # "2x2_clean" | "1x1_overpack"
    grade: str  # "A" | "B" | "OVERPACK"
    size_xy_m: float  # 1.30 for 2x2 clean, 1.10 for 1x1 overpack
    total_mass_kg: float
    base_z_m: float = 0.0
    block_h_m: float = 0.28
    deck_h_m: float = 0.03
    world_xyz: Tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass
class PalletEngagementState:
    nearest_pallet_id: Optional[str] = None
    insert_dist_m: float = 999.0
    insert_threshold_m: float = 0.70
    inserted: bool = False
    carrying_load: bool = False
    payload_kg: float = 0.0
    pallet_z_m: float = 0.0
    overloaded: bool = False


@dataclass
class ForkliftSafetyCommand:
    """Safe, regulation-clamped actuator targets for `ForkliftB`."""

    target_linear_mps: float  # Signed fork-forward speed (+ = forward, - = reverse)
    speed_limit_mps: float
    wheel_velocity_radps: float
    steer_position_rad: float
    lift_position_m: float
    protective_stop: bool
    lift_rejected_reason: str = ""
    active_safety_flags: List[str] = field(default_factory=list)


class ForkliftAuditLogger:
    """Append-only JSONL regulatory safety log for Forklift B (`logs/forklift_audit.jsonl`)."""

    def __init__(self, log_dir: Optional[Path | str] = None):
        self.audit_path: Optional[Path] = None
        if log_dir is not None:
            p = Path(log_dir)
            p.mkdir(parents=True, exist_ok=True)
            self.audit_path = p / "forklift_audit.jsonl"
        self.entries: List[Dict] = []

    def record(
        self,
        event: str,
        zone_id: str,
        position_xy: Tuple[float, float],
        fork_height_m: float,
        payload_kg: float,
        contaminated_wheels: bool,
        detail: str = "",
    ) -> Dict:
        entry = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "robot_id": "forklift_b",
            "event": event,
            "zone_id": zone_id,
            "position_xy": [round(float(position_xy[0]), 3), round(float(position_xy[1]), 3)],
            "fork_height_m": round(float(fork_height_m), 3),
            "payload_kg": round(float(payload_kg), 1),
            "contaminated_wheels": bool(contaminated_wheels),
            "detail": detail,
        }
        self.entries.append(entry)
        if len(self.entries) > 200:
            self.entries = self.entries[-200:]
        if self.audit_path is not None:
            with self.audit_path.open("a", encoding="utf-8") as f:
                f.write(json.dumps(entry, ensure_ascii=False) + "\n")
        return entry


class ForkliftSafetySupervisor:
    """Central deterministic safety & auto-door/decon supervisor for Forklift B."""

    def __init__(
        self,
        facility_cfg: Dict,
        spec: Optional[ForkliftSafetySpec] = None,
        log_dir: Optional[Path | str] = None,
    ):
        self.cfg = facility_cfg
        self.spec = spec if spec is not None else ForkliftSafetySpec()
        self.audit = ForkliftAuditLogger(log_dir)

        fac = facility_cfg.get("facility", {})
        self.bounds_x = (float(fac["bounds_m"]["x_min"]), float(fac["bounds_m"]["x_max"]))
        self.bounds_y = (float(fac["bounds_m"]["y_min"]), float(fac["bounds_m"]["y_max"]))
        self.central_wall_x = float(fac.get("central_wall_x_m", 23.00))
        self.central_wall_half_t = float(fac.get("central_wall_thickness_m", 1.00)) / 2.0
        self.storage_divider_y = float(fac.get("storage_divider_y_m", 9.60))
        self.storage_divider_half_t = float(fac.get("storage_divider_thickness_m", 1.00)) / 2.0

        gates = facility_cfg.get("gates", {})
        self.clean_door_xy: Tuple[float, float] = tuple(
            map(float, gates.get("clean_auto_door", {}).get("center_xy", [23.00, 13.00]))
        )
        self.quar_door_xy: Tuple[float, float] = tuple(
            map(float, gates.get("quarantine_auto_door", {}).get("center_xy", [23.00, 3.00]))
        )

        pz = facility_cfg.get("pallet_zones", {})
        self.load_a_xy: Tuple[float, float] = tuple(map(float, pz.get("load_a", {}).get("center_xy", [13.55, 14.40])))
        self.load_b_xy: Tuple[float, float] = tuple(map(float, pz.get("load_b", {}).get("center_xy", [15.65, 14.40])))
        self.arm1_xy: Tuple[float, float] = tuple(
            map(float, facility_cfg.get("cells", {}).get("kuka_1_sorter", {}).get("base_xyz", [12.70, 15.55])[:2])
        )
        self.exit_dock_xy: Tuple[float, float] = tuple(
            map(
                float,
                facility_cfg.get("enclosures", {})
                .get("overpack_hot_cell", {})
                .get("sealed_exit_dock_xy", [12.90, 4.80]),
            )
        )

        # Stateful latches
        self.estop_latched: bool = False
        self.contaminated_wheels: bool = False
        self.decon_hold_active: bool = False
        self.clean_door_blocked_by_contamination: bool = False
        self.handoff_interlock_arm1: bool = False
        self.handoff_interlock_load_a: bool = False
        self.handoff_interlock_load_b: bool = False
        self.handoff_interlock_arm1_swing: bool = False
        self.handoff_interlock_arm2: bool = False
        self.current_zone: str = "PROCESSING_HALL"
        self.wheel_mag_state: float = 0.0
        self.lift_target_m: float = 0.0
        self.last_engagement = PalletEngagementState()
        self.last_active_flags: List[str] = []
        self._logged_flags: set[str] = set()

    def set_estop(self, active: bool, position_xy: Tuple[float, float] = (0.0, 0.0)) -> None:
        prev = self.estop_latched
        self.estop_latched = bool(active)
        if self.estop_latched:
            self.wheel_mag_state = 0.0
        if prev != self.estop_latched:
            self.audit.record(
                "ESTOP_LATCHED" if self.estop_latched else "ESTOP_RESET",
                self.current_zone,
                position_xy,
                self.lift_target_m,
                self.last_engagement.payload_kg,
                self.contaminated_wheels,
            )

    def classify_zone(self, xy: Tuple[float, float]) -> str:
        x, y = float(xy[0]), float(xy[1])
        east_of_wall = x > (self.central_wall_x + self.central_wall_half_t)
        west_of_wall = x < (self.central_wall_x - self.central_wall_half_t)
        if east_of_wall:
            if y < (self.storage_divider_y - self.storage_divider_half_t):
                return "QUARANTINE_STORAGE"
            if y > (self.storage_divider_y + self.storage_divider_half_t):
                return "CLEAN_STORAGE"
            return "STORAGE_DIVIDER_WALL"
        if west_of_wall:
            return "PROCESSING_HALL"
        return "SHIELDED_DOOR_THRESHOLD"

    def evaluate_pallet_engagement(
        self,
        lift_link_xy: Tuple[float, float],
        fork_height_m: float,
        pallets: Sequence[PalletTargetSpec],
    ) -> PalletEngagementState:
        if not pallets:
            self.last_engagement = PalletEngagementState()
            return self.last_engagement

        lx, ly = float(lift_link_xy[0]), float(lift_link_xy[1])
        best_p: Optional[PalletTargetSpec] = None
        best_d = 999.0
        for p in pallets:
            d = math.hypot(lx - float(p.world_xyz[0]), ly - float(p.world_xyz[1]))
            if d < best_d:
                best_d = d
                best_p = p

        assert best_p is not None
        thresh = self.spec.insert_max_dist_2x2_m if best_p.size_xy_m >= 1.25 else self.spec.insert_max_dist_1x1_m
        inserted = best_d <= thresh
        pz = float(best_p.world_xyz[2])
        # Pallet is actively carried when forks are inserted AND pallet has lifted above its resting base
        # (or forks are raised above the fork pocket ceiling while inserted).
        pocket_top_z = float(best_p.base_z_m + best_p.block_h_m)
        carrying = inserted and (
            pz > (float(best_p.base_z_m) + 0.020) or float(fork_height_m) > (pocket_top_z + 0.015)
        )
        payload_kg = float(best_p.total_mass_kg) if (inserted or carrying) else 0.0
        overloaded = payload_kg > self.spec.allowed_load_kg(fork_height_m)

        self.last_engagement = PalletEngagementState(
            nearest_pallet_id=best_p.pallet_id,
            insert_dist_m=round(best_d, 4),
            insert_threshold_m=thresh,
            inserted=inserted,
            carrying_load=carrying,
            payload_kg=payload_kg,
            pallet_z_m=round(pz, 4),
            overloaded=overloaded,
        )
        return self.last_engagement

    def _emit_flag_once(self, flag: str, xy: Tuple[float, float], detail: str = "") -> None:
        if flag not in self._logged_flags:
            self._logged_flags.add(flag)
            self.audit.record(
                flag,
                self.current_zone,
                xy,
                self.lift_target_m,
                self.last_engagement.payload_kg,
                self.contaminated_wheels,
                detail=detail,
            )

    def _clear_flag_latch(self, flag: str) -> None:
        self._logged_flags.discard(flag)

    def update_door_and_zone_interlocks(
        self,
        forklift_xy: Tuple[float, float],
        fork_heading_rad: float,
        requested_linear_mps: float,
        door_ctrl,
        allowed_gate: Optional[str] = None,
    ) -> Tuple[bool, List[str]]:
        """Drive ISO 13849 shielded auto-doors, cross-contamination block, and 3-stage wheel decon.

        Returns `(must_hold_position, active_flags)`.
        """
        x, y = float(forklift_xy[0]), float(forklift_xy[1])
        self.current_zone = self.classify_zone(forklift_xy)
        flags: List[str] = []
        must_hold = False

        # 1. Entering Quarantine Storage latches wheel contamination (ALARA / KORAD contamination control)
        if self.current_zone == "QUARANTINE_STORAGE" and not self.contaminated_wheels:
            self.contaminated_wheels = True
            self.audit.record(
                "QUARANTINE_ENTERED_WHEELS_CONTAMINATED",
                self.current_zone,
                forklift_xy,
                self.lift_target_m,
                self.last_engagement.payload_kg,
                True,
                detail="3-Stage wheel decon required before returning to Clean Hall",
            )

        # 2. ISO 10218-2 Manipulator Workcell Handoff Zone Lock
        d_la = math.hypot(x - self.load_a_xy[0], y - self.load_a_xy[1])
        d_lb = math.hypot(x - self.load_b_xy[0], y - self.load_b_xy[1])
        d_a1 = math.hypot(x - self.arm1_xy[0], y - self.arm1_xy[1])
        d_ed = math.hypot(x - self.exit_dock_xy[0], y - self.exit_dock_xy[1])
        # Per-dock zone locks (ISO 10218-2 Sec. 5.11): Forklift servicing Load B must NOT freeze ARM #1 placing into Load A.
        self.handoff_interlock_load_a = d_la <= self.spec.workcell_handoff_radius_m
        self.handoff_interlock_load_b = d_lb <= self.spec.workcell_handoff_radius_m
        self.handoff_interlock_arm1_swing = d_a1 <= 2.55  # Forklift body inside ARM #1 2.55 m reach envelope
        self.handoff_interlock_arm1 = (
            self.handoff_interlock_load_a or self.handoff_interlock_load_b or self.handoff_interlock_arm1_swing
        )
        self.handoff_interlock_arm2 = d_ed <= self.spec.workcell_handoff_radius_m
        if self.handoff_interlock_arm1:
            flags.append("ISO10218_ARM1_DOCK_LOCK")
            self._emit_flag_once("ISO10218_ARM1_DOCK_LOCK", forklift_xy, "Pause ARM #1 while Forklift B in dock ROI")
        else:
            self._clear_flag_latch("ISO10218_ARM1_DOCK_LOCK")
        if self.handoff_interlock_arm2:
            flags.append("ISO10218_ARM2_EXITDOCK_LOCK")
            self._emit_flag_once("ISO10218_ARM2_EXITDOCK_LOCK", forklift_xy, "Pause ARM #2 exit transfer")
        else:
            self._clear_flag_latch("ISO10218_ARM2_EXITDOCK_LOCK")

        if door_ctrl is None:
            return (False, flags)

        # Helper: velocity component toward a door center along X
        vel_dir_x = math.cos(fork_heading_rad) * (1.0 if requested_linear_mps >= 0.0 else -1.0)
        moving = abs(requested_linear_mps) > 1e-3

        if allowed_gate == "quarantine_auto_door":
            cx, cy = self.clean_door_xy
            near_clean_door = (
                abs(x - cx) <= self.spec.door_collision_stop_x_m
                and abs(y - cy) <= self.spec.door_corridor_half_y_m
            )
            if near_clean_door and moving and (cx - x) * vel_dir_x > 0.0:
                must_hold = True
                flags.append("WRONG_STORAGE_DOOR_APPROACH")

        # 3. Clean Shielded Auto-Door (23.00, 13.00)
        cx_clean, cy_clean = self.clean_door_xy
        dx_clean = abs(x - cx_clean)
        dy_clean = abs(y - cy_clean)
        clean_door = door_ctrl.doors.get("clean_auto_door")
        self.clean_door_blocked_by_contamination = False

        if (
            allowed_gate in (None, "clean_auto_door")
            and dx_clean <= self.spec.door_open_approach_x_m
            and dy_clean <= self.spec.door_corridor_half_y_m
        ):
            if self.contaminated_wheels:
                self.clean_door_blocked_by_contamination = True
                flags.append("CONTAMINATED_CLEAN_DOOR_BLOCKED")
                self._emit_flag_once(
                    "CONTAMINATED_CLEAN_DOOR_BLOCKED",
                    forklift_xy,
                    "Contaminated wheels blocked at CleanAutoDoor; use QuarantineAutoDoor 3-stage decon",
                )
                toward_clean_door = moving and ((x < cx_clean and vel_dir_x > 0.15) or (x > cx_clean and vel_dir_x < -0.15))
                if dx_clean <= self.spec.door_collision_stop_x_m and toward_clean_door:
                    must_hold = True
            else:
                self._clear_flag_latch("CONTAMINATED_CLEAN_DOOR_BLOCKED")
                if clean_door is not None and not clean_door.target_open:
                    door_ctrl.request_open("clean_auto_door", "forklift_b", from_quarantine=False)
                if clean_door is not None and clean_door.open_fraction < 0.85:
                    toward_door = moving and ((x < cx_clean and vel_dir_x > 0.15) or (x > cx_clean and vel_dir_x < -0.15))
                    if dx_clean <= self.spec.door_collision_stop_x_m and toward_door:
                        must_hold = True
                        flags.append("WAIT_CLEAN_DOOR_OPENING")
        elif clean_door is not None and clean_door.holder_robot == "forklift_b":
            if dx_clean >= self.spec.door_close_clear_x_m or dy_clean > (self.spec.door_corridor_half_y_m + 0.45):
                door_ctrl.request_close("clean_auto_door", "forklift_b")

        # 4. Quarantine Shielded Auto-Door (23.00, 3.00) + Mandatory 3-Stage Wheel Decon
        cx_quar, cy_quar = self.quar_door_xy
        dx_quar = abs(x - cx_quar)
        dy_quar = abs(y - cy_quar)
        quar_door = door_ctrl.doors.get("quarantine_auto_door")
        self.decon_hold_active = False

        if (
            allowed_gate in (None, "quarantine_auto_door")
            and dx_quar <= self.spec.door_open_approach_x_m
            and dy_quar <= self.spec.door_corridor_half_y_m
        ):
            exiting_quarantine = (x >= cx_quar) or self.contaminated_wheels
            if exiting_quarantine:
                if quar_door is not None and not quar_door.is_open:
                    door_ctrl.request_open("quarantine_auto_door", "forklift_b", from_quarantine=True)
                if quar_door is not None and (quar_door.decon_timer_remaining > 0.0 or quar_door.open_fraction < 0.85):
                    # Hold vehicle stationary on the wheel-decon pad until 3-stage WASH -> AIR_DRY -> RPM_VERIFY PASS
                    # finishes AND the heavy 0.36m shielded door slides open.
                    self.decon_hold_active = True
                    must_hold = True
                    sub = quar_door.decon_substage if quar_door.decon_substage != "IDLE" else "DOOR_OPENING"
                    flags.append(f"WHEEL_DECON_HOLD:{sub}")
                    self._emit_flag_once(
                        "WHEEL_DECON_3STAGE_STARTED",
                        forklift_xy,
                        f"60s 3-Stage Wheel Decon active ({sub})",
                    )
            else:
                # Clean entry West -> East into Quarantine Storage (delivering sealed 320L overpack)
                if quar_door is not None and not quar_door.target_open:
                    door_ctrl.request_open("quarantine_auto_door", "forklift_b", from_quarantine=False)
                if quar_door is not None and quar_door.open_fraction < 0.85:
                    toward_door = moving and (x < cx_quar and vel_dir_x > 0.15)
                    if dx_quar <= self.spec.door_collision_stop_x_m and toward_door:
                        must_hold = True
                        flags.append("WAIT_QUARANTINE_DOOR_OPENING")

        # Clear wheel contamination once 3-stage decon passed and Forklift B has exited West of the central wall
        if (
            self.contaminated_wheels
            and x < (cx_quar - self.central_wall_half_t - 0.35)
            and quar_door is not None
            and (quar_door.decon_completed_pass or quar_door.is_open)
        ):
            self.contaminated_wheels = False
            self._clear_flag_latch("WHEEL_DECON_3STAGE_STARTED")
            self._clear_flag_latch("CONTAMINATED_CLEAN_DOOR_BLOCKED")
            self.audit.record(
                "WHEEL_DECON_PASS_CLEARED",
                self.current_zone,
                forklift_xy,
                self.lift_target_m,
                self.last_engagement.payload_kg,
                False,
                detail="Residual <= 4.0 Bq/cm^2 verified; clean transit restored",
            )

        if quar_door is not None and quar_door.holder_robot == "forklift_b":
            if (
                quar_door.decon_timer_remaining <= 0.0
                and (dx_quar >= self.spec.door_close_clear_x_m or dy_quar > (self.spec.door_corridor_half_y_m + 0.45))
            ):
                door_ctrl.request_close("quarantine_auto_door", "forklift_b")

        return (must_hold, flags)

    def step_safety(
        self,
        *,
        dt: float,
        forklift_xy: Tuple[float, float],
        fork_heading_rad: float,
        measured_speed_mps: float,
        current_fork_height_m: float,
        lift_link_xy: Tuple[float, float],
        lift_joint_upper_m: float,
        requested_linear_mps: float,
        requested_steer_rad: float,
        requested_lift_delta_m: float,
        requested_lift_abs_m: Optional[float] = None,
        is_teleop_override: bool = False,
        pallets: Sequence[PalletTargetSpec] = (),
        door_ctrl=None,
        patrol_carter_xy: Optional[Tuple[float, float]] = None,
        allowed_gate: Optional[str] = None,
        lift_joint_lower_m: float = 0.0,
    ) -> ForkliftSafetyCommand:
        """Compute regulation-compliant wheel, steering, and fork lift commands for 1 physics step."""
        dt = max(1e-4, float(dt))
        flags: List[str] = []
        protective_stop = False
        lift_rejected_reason = ""

        # Sync global E-Stop from facility AutoDoorController if active
        if door_ctrl is not None and getattr(door_ctrl, "estop_active", False):
            if not self.estop_latched:
                self.set_estop(True, forklift_xy)

        eng = self.evaluate_pallet_engagement(lift_link_xy, current_fork_height_m, pallets)

        # Initialize internal lift_target_m to current joint height on first step

        must_hold_door, door_flags = self.update_door_and_zone_interlocks(
            forklift_xy, fork_heading_rad, requested_linear_mps, door_ctrl, allowed_gate
        )
        flags.extend(door_flags)
        if must_hold_door:
            protective_stop = True

        # 1. Global / Local Latching E-Stop (ISO 3691-4 / ISO 13850):
        #    Brake wheels to 0.0 m/s AND freeze hydraulic lift in place (NEVER drop suspended radioactive drums!)
        if self.estop_latched:
            flags.append("GLOBAL_ESTOP_ACTIVE")
            self.wheel_mag_state = 0.0
            self.last_active_flags = flags
            return ForkliftSafetyCommand(
                target_linear_mps=0.0,
                speed_limit_mps=0.0,
                wheel_velocity_radps=0.0,
                steer_position_rad=0.0,
                lift_position_m=self.lift_target_m,
                protective_stop=True,
                lift_rejected_reason="GLOBAL_ESTOP_HYDRAULIC_LOCK",
                active_safety_flags=flags,
            )

        # 2. ISO 3691-4 Laser Scanner Pedestrian / Nova Carter AMR Protective & Warning Fields
        amr_speed_cap = 999.0
        if patrol_carter_xy is not None:
            d_amr = math.hypot(
                float(forklift_xy[0]) - float(patrol_carter_xy[0]),
                float(forklift_xy[1]) - float(patrol_carter_xy[1]),
            )
            if d_amr <= self.spec.amr_protective_stop_radius_m:
                protective_stop = True
                amr_speed_cap = 0.0
                flags.append("ISO3691_AMR_PROTECTIVE_STOP")
                self._emit_flag_once("ISO3691_AMR_PROTECTIVE_STOP", forklift_xy, f"Nova Carter within {d_amr:.2f}m")
            elif d_amr <= self.spec.amr_warning_radius_m:
                amr_speed_cap = self.spec.amr_warning_mps
                flags.append("ISO3691_AMR_SLOW_ZONE")
                self._clear_flag_latch("ISO3691_AMR_PROTECTIVE_STOP")
            else:
                self._clear_flag_latch("ISO3691_AMR_PROTECTIVE_STOP")

        # 3. Facility Outer Boundary Guard (prevent driving outside [0.9..35.1] x [0.9..19.1])
        bx_min, bx_max = self.bounds_x[0] + 0.95, self.bounds_x[1] - 0.95
        by_min, by_max = self.bounds_y[0] + 0.95, self.bounds_y[1] - 0.95
        vx_world = math.cos(fork_heading_rad) * requested_linear_mps
        vy_world = math.sin(fork_heading_rad) * requested_linear_mps
        if (
            (forklift_xy[0] <= bx_min and vx_world < -0.02)
            or (forklift_xy[0] >= bx_max and vx_world > 0.02)
            or (forklift_xy[1] <= by_min and vy_world < -0.02)
            or (forklift_xy[1] >= by_max and vy_world > 0.02)
        ):
            protective_stop = True
            flags.append("FACILITY_WALL_BOUNDARY_GUARD")

        # 4. Fork Lift Interlocks (ABB Flexley F702 Insertion Sensor + Residual Capacity + Stationary Rule)
        lift_max = min(self.spec.mast_option_m, max(0.2, float(lift_joint_upper_m)))
        desired_lift = self.lift_target_m
        if requested_lift_abs_m is not None:
            max_step = self.spec.lift_rate_mps * dt
            diff = float(requested_lift_abs_m) - self.lift_target_m
            desired_lift = self.lift_target_m + max(-max_step, min(max_step, diff))
        elif abs(requested_lift_delta_m) > 1e-9:
            desired_lift = self.lift_target_m + float(requested_lift_delta_m)
        desired_lift = max(lift_joint_lower_m, min(lift_max, desired_lift))

        lifting_up = desired_lift > (self.lift_target_m + 1e-6)
        if lifting_up:
            # Find nearest pallet base_z to check if we are attempting to pick up a pallet without full insertion
            nearest_p = None
            if pallets and eng.nearest_pallet_id:
                for p in pallets:
                    if p.pallet_id == eng.nearest_pallet_id:
                        nearest_p = p
                        break
            engage_band_low = float(nearest_p.base_z_m) if nearest_p is not None else 0.0
            near_pallet_attempt = eng.insert_dist_m <= 1.85

            if (
                near_pallet_attempt
                and not eng.inserted
                and self.lift_target_m >= (engage_band_low - 0.01)
                and self.lift_target_m < (engage_band_low + 0.08)
            ):
                lift_rejected_reason = (
                    f"FORK_INSERTION_INCOMPLETE({eng.insert_dist_m:.2f}m>{eng.insert_threshold_m:.2f}m)"
                )
                flags.append("FORK_INSERTION_BLOCKED")
                self._emit_flag_once("FORK_INSERTION_BLOCKED", forklift_xy, lift_rejected_reason)
            elif eng.inserted and measured_speed_mps > self.spec.stationary_lift_max_speed_mps:
                lift_rejected_reason = f"MOVING_LIFT_PROHIBITED({measured_speed_mps:.2f}m/s)"
                flags.append("ISO3691_STATIONARY_LIFT_INTERLOCK")
            elif eng.payload_kg > self.spec.allowed_load_kg(desired_lift):
                allow_kg = self.spec.allowed_load_kg(desired_lift)
                lift_rejected_reason = f"OVERLOAD({eng.payload_kg:.0f}kg>{allow_kg:.0f}kg@{desired_lift:.2f}m)"
                flags.append("F702_RESIDUAL_CAPACITY_REJECTED")
                self._emit_flag_once("F702_RESIDUAL_CAPACITY_REJECTED", forklift_xy, lift_rejected_reason)
            else:
                self.lift_target_m = desired_lift
                self._clear_flag_latch("FORK_INSERTION_BLOCKED")
                self._clear_flag_latch("F702_RESIDUAL_CAPACITY_REJECTED")
        else:
            # Lowering forks is permitted when stationary or creeping slowly
            if eng.carrying_load and measured_speed_mps > (self.spec.stationary_lift_max_speed_mps + 0.07):
                lift_rejected_reason = f"MOVING_LOWER_PROHIBITED({measured_speed_mps:.2f}m/s)"
                flags.append("ISO3691_STATIONARY_LOWER_INTERLOCK")
            else:
                self.lift_target_m = desired_lift

        # 5. Dynamic Speed Envelope Calculation (ISO 3691-4 + KORAD Loaded Drum Rule)
        is_loaded = eng.carrying_load or eng.payload_kg >= self.spec.loaded_mass_threshold_kg
        forward_req = requested_linear_mps >= 0.0
        if not forward_req:
            base_cap = self.spec.reverse_max_mps
        elif is_loaded:
            base_cap = self.spec.forward_loaded_max_mps
            flags.append("LOADED_SPEED_LIMIT_0.5MPS")
        elif is_teleop_override:
            base_cap = self.spec.forward_teleop_max_mps
        else:
            base_cap = self.spec.forward_empty_max_mps

        speed_cap = min(base_cap, amr_speed_cap)

        # Raised-mast creep speed interlock (prevents high-CoG overturn!)
        eff_fork_h = max(float(current_fork_height_m), self.lift_target_m)
        if eff_fork_h > self.spec.high_mast_threshold_m:
            speed_cap = min(speed_cap, self.spec.high_mast_creep_mps)
            flags.append("HIGH_MAST_CREEP_0.05MPS")
        elif eff_fork_h > self.spec.raised_mast_threshold_m:
            speed_cap = min(speed_cap, self.spec.raised_mast_creep_mps)
            flags.append("RAISED_MAST_CREEP_0.15MPS")

        # Doorway / Workcell proximity slow zone
        d_doors = min(
            math.hypot(forklift_xy[0] - self.clean_door_xy[0], forklift_xy[1] - self.clean_door_xy[1]),
            math.hypot(forklift_xy[0] - self.quar_door_xy[0], forklift_xy[1] - self.quar_door_xy[1]),
        )
        if d_doors <= self.spec.door_dock_slow_radius_m or self.handoff_interlock_arm1 or self.handoff_interlock_arm2:
            speed_cap = min(speed_cap, self.spec.door_dock_slow_mps)
            flags.append("DOOR_OR_DOCK_SLOW_ZONE")

        if protective_stop or abs(requested_linear_mps) < self.spec.spec_speed_min_mps:
            target_speed_mag = 0.0
            self.wheel_mag_state = 0.0
            wheel_vel = 0.0
            signed_target_mps = 0.0
        else:
            target_speed_mag = min(abs(float(requested_linear_mps)), speed_cap)
            self.wheel_mag_state = float(
                max(
                    0.0,
                    min(
                        self.spec.wheel_cmd_max_radps,
                        self.wheel_mag_state + self.spec.speed_gain * (target_speed_mag - float(measured_speed_mps)),
                    ),
                )
            )
            direction = self.spec.forward_wheel_sign if forward_req else -self.spec.forward_wheel_sign
            wheel_vel = direction * self.wheel_mag_state
            signed_target_mps = target_speed_mag if forward_req else -target_speed_mag

        # Anti-rollover cornering clamp when carrying drums above 0.25 m/s
        steer_cap = (
            self.spec.loaded_corner_steer_max_rad
            if (is_loaded and measured_speed_mps > 0.25)
            else self.spec.steer_max_rad
        )
        safe_steer = max(-steer_cap, min(steer_cap, float(requested_steer_rad)))

        self.last_active_flags = flags
        return ForkliftSafetyCommand(
            target_linear_mps=round(signed_target_mps, 4),
            speed_limit_mps=round(0.0 if protective_stop else speed_cap, 4),
            wheel_velocity_radps=round(wheel_vel, 4),
            steer_position_rad=round(safe_steer, 4),
            lift_position_m=round(self.lift_target_m, 4),
            protective_stop=protective_stop,
            lift_rejected_reason=lift_rejected_reason,
            active_safety_flags=flags,
        )

    def get_status_dict(
        self,
        forklift_xy: Tuple[float, float],
        fork_heading_rad: float,
        measured_speed_mps: float,
        fork_height_m: float,
    ) -> Dict:
        eng = self.last_engagement
        status = {
            "robot_id": "forklift_b",
            "model": "ABB_Flexley_Stack_AMR_F702",
            "control_mode": "AUTONOMOUS_WAYPOINT_ONLY",
            "rtx_sensors_enabled": False,
            "zone_id": self.current_zone,
            "position_xy": [round(float(forklift_xy[0]), 3), round(float(forklift_xy[1]), 3)],
            "fork_heading_deg": round(math.degrees(fork_heading_rad), 1),
            "speed_mps": round(float(measured_speed_mps), 3),
            "fork_height_m": round(float(fork_height_m), 3),
            "lift_target_m": round(self.lift_target_m, 3),
            "allowed_load_kg": round(self.spec.allowed_load_kg(fork_height_m), 1),
            "nearest_pallet_id": eng.nearest_pallet_id,
            "insert_dist_m": eng.insert_dist_m,
            "inserted": eng.inserted,
            "carrying_load": eng.carrying_load,
            "payload_kg": round(eng.payload_kg, 1),
            "contaminated_wheels": self.contaminated_wheels,
            "decon_hold_active": self.decon_hold_active,
            "clean_door_blocked_by_contamination": self.clean_door_blocked_by_contamination,
            "handoff_interlock_arm1": self.handoff_interlock_arm1,
            "handoff_interlock_load_a": self.handoff_interlock_load_a,
            "handoff_interlock_load_b": self.handoff_interlock_load_b,
            "handoff_interlock_arm1_swing": self.handoff_interlock_arm1_swing,
            "handoff_interlock_arm2": self.handoff_interlock_arm2,
            "estop_latched": self.estop_latched,
            "active_safety_flags": list(self.last_active_flags),
        }
        return status



# Pallet pocket docking geometry (ABB Flexley F702 on ForkliftB USD, measured in GPU sim)
OVERPACK_DOCK_STANDOFF_M: float = 1.60  # clears the front rollers and chassis from the 1x1 pallet
FORK_CENTER_FROM_ORIGIN_M: float = 1.44   # forklift origin -> fork-pair centre (pallet centre when fully inserted)
DOCK_STAGE_LEN_M: float = 2.40            # straight-line run-in on the pocket axis before the forks enter
DOCK_ALIGN_TOL_DEG: float = 3.0           # fork axis vs pocket axis tolerance on arrival (retry otherwise)
DOCK_LATERAL_TOL_M: float = 0.05          # fork centre lateral offset tolerance (4-way pocket clearance ~70 mm)
FORK_ENTRY_H_2X2_M: float = 0.10          # 2x2 4-way pallet pocket (0.03 .. 0.25 m) entry height
FORK_CARRY_H_2X2_M: float = 0.30          # lifts the pallet 0.20 m clear of the floor for travel
OVERPACK_POCKET_TOP_M: float = 0.124  # underside of the 150 mm supply pallet deck
FORK_TOP_ABOVE_LIFT_ORIGIN_M: float = 0.233  # measured F702 fork collision mesh at zero lift


@dataclass
class ForkliftWaypointStep:
    """Single deterministic autonomous AGV waypoint & fork target (zero RTX LiDAR/Camera overhead).

    * `line_origin_xy` set   -> straight-line tracking from origin to target (pallet pocket run-in / extraction),
                                with heading alignment (K-turn) first and arrival judged along the line axis.
    * `dock_heading_deg` set -> forks must be within `DOCK_ALIGN_TOL_DEG` of this heading on arrival, else the
                                truck backs out along the axis and retries (max 2) - never lifts a pallet diagonally.
    * `stationary`           -> lift/lower the mast in place for `hold_sec` (ISO 3691-4 stationary lift rule).
    * `event_at_end`         -> emit `on_arrive_event` after the hold (drop: release once forks are lowered).
    """

    target_xy: Tuple[float, float]
    fork_height_m: float = 0.16
    reverse: bool = False
    arrival_tol_m: float = 0.46
    hold_sec: float = 0.20
    on_arrive_event: str = ""
    event_meta: Dict = field(default_factory=dict)
    line_origin_xy: Optional[Tuple[float, float]] = None
    dock_heading_deg: Optional[float] = None
    stationary: bool = False
    event_at_end: bool = False
    precise_dock: bool = False
    require_alignment: bool = False


OVERPACK_DELIVERY_ACTIONS = ("DELIVER_SEALED_OVERPACK", "TRANSPORT_OVERPACK")


class ForkliftAutonomousPlanner:
    """Command-driven pallet transport, empty-pallet refill, & overpack delivery planner for Forklift B."""

    def __init__(self, facility_cfg: Dict):
        self.cfg = facility_cfg
        self.queue: List[ForkliftWaypointStep] = []
        self.pending_missions: List[Dict] = []
        self.emitted_events: List[Dict] = []
        self.completed_missions: List[str] = []
        self.dock_alignment_log: List[Dict] = []
        self.active_mission_name: str = "IDLE"
        self.active_mission_spec: Dict = {}
        self._hold_remaining: float = 0.0
        self._arrived_event_fired: bool = False
        self._kturn_aligning: bool = False
        self._line_phase: str = "ALIGN"
        self._kturn_leg_dir: int = 1
        self._kturn_leg_start: Optional[Tuple[float, float]] = None
        self._dock_retries: int = 0
        self._arrival_check: Dict = {}
        self.fork_top_at_zero_m = FORK_TOP_ABOVE_LIFT_ORIGIN_M
        self.dock_fault = ""

    # ------------------------------------------------------------------------------------------------ queue API
    @property
    def is_busy(self) -> bool:
        return bool(self.queue) or bool(self.pending_missions)

    def cancel(self) -> None:
        self.queue.clear()
        self.pending_missions.clear()
        self.active_mission_name = "IDLE"
        self.active_mission_spec = {}
        self.dock_fault = ""
        self._reset_step_state()

    def _reset_step_state(self) -> None:
        self._hold_remaining = 0.0
        self._arrived_event_fired = False
        self._kturn_aligning = False
        self._line_phase = "ALIGN"
        self._kturn_leg_dir = 1
        self._kturn_leg_start = None
        self._arrival_check = {}

    def pop_events(self) -> List[Dict]:
        ev = list(self.emitted_events)
        self.emitted_events.clear()
        return ev

    def enqueue_mission_dict(self, cmd: Dict) -> Dict:
        """Queue sealed overpacks ahead of pending clean jobs without interrupting a live move."""
        action = str(cmd.get("action", "TRANSPORT")).upper()
        if action == "CANCEL":
            self.cancel()
            return {"ok": True, "status": "CANCELLED", "mission": "IDLE", "queued": 0}
        if self.queue:
            if action in OVERPACK_DELIVERY_ACTIONS:
                insertion = next(
                    (i for i, waiting in enumerate(self.pending_missions)
                     if str(waiting.get("action", "")).upper() not in OVERPACK_DELIVERY_ACTIONS),
                    len(self.pending_missions),
                )
                self.pending_missions.insert(insertion, dict(cmd))
            else:
                self.pending_missions.append(dict(cmd))
            return {"ok": True, "status": "QUEUED", "active_mission": self.active_mission_name, "queued": len(self.pending_missions)}
        steps = self._start_mission_dict(cmd)
        return {"ok": True, "status": "STARTED", "mission": self.active_mission_name, "waypoints": len(steps), "queued": len(self.pending_missions)}

    def _start_mission_dict(self, cmd: Dict) -> List[ForkliftWaypointStep]:
        action = str(cmd.get("action", "TRANSPORT")).upper()
        self.active_mission_spec = dict(cmd)
        if action in ("EXCHANGE_CLEAN_PALLET", "EXCHANGE_AND_DELIVER"):
            dock = str(cmd.get("dock", cmd.get("source_dock", "LOAD_A"))).upper()
            grade = "B" if "B" in dock else "A"
            zone = str(cmd.get("target_zone", grade)).upper()
            slot_idx = int(cmd.get("target_slot", cmd.get("target_slot_index", 0)))
            return self.plan_clean_pallet_exchange_mission(grade=grade, target_zone=zone, slot_index=slot_idx)
        if action in ("REFILL_EMPTY_PALLET", "REFILL_EMPTY"):
            dock = str(cmd.get("dock", cmd.get("target_dock", "LOAD_A"))).upper()
            return self.plan_refill_empty_pallet_mission(grade="B" if "B" in dock else "A")
        if action in OVERPACK_DELIVERY_ACTIONS:
            zone = str(cmd.get("target_zone", "Q1")).upper()
            slot_idx = int(cmd.get("target_slot", cmd.get("target_slot_index", 0)))
            return self.plan_deliver_sealed_overpack_mission(target_zone=zone, slot_index=slot_idx)
        zone = str(cmd.get("target_zone", "B")).upper()
        slot_idx = int(cmd.get("target_slot_index", cmd.get("target_slot", 0)))
        return self.plan_corridor_to_bay_mission(zone, slot_idx)

    def _set_mission(self, name: str, steps: List[ForkliftWaypointStep]) -> List[ForkliftWaypointStep]:
        self.queue = list(steps)
        self.active_mission_name = name
        self._dock_retries = 0
        self._reset_step_state()
        return steps

    # ------------------------------------------------------------------------------------------ geometry helpers
    def _home_xy(self) -> Tuple[float, float]:
        fcfg = self.cfg.get("robots", {}).get("forklift_b", {})
        return tuple(map(float, fcfg.get("home_xy", [19.20, 10.20])))  # type: ignore[return-value]

    def _slot_xy(self, zone: str, slot_index: int) -> Tuple[float, float]:
        zones = self.cfg.get("storage_zones", {})
        zspec = zones.get(zone, zones.get("A"))
        slots = zspec.get("slots_xy") or zspec.get("floor_slot_markers_xy") or [zspec["entry_xy"]]
        return tuple(map(float, slots[slot_index % len(slots)]))  # type: ignore[return-value]

    def _storage_pre_align(self, zone: str, slot_xy: Tuple[float, float]) -> float:
        """Keep the truck tail (~0.9 m behind origin) >= 0.25 m off the storage divider / outer wall while squaring up."""
        fac = self.cfg["facility"]
        div_y = float(fac.get("storage_divider_y_m", 9.60))
        half_t = float(fac.get("storage_divider_thickness_m", 1.00)) / 2.0
        wall_face = (div_y + half_t) if zone in ("A", "B") else (float(fac["bounds_m"]["y_min"]) + float(fac.get("shielding_wall_thickness_m", 0.8)) / 2.0)
        stop_y = float(slot_xy[1]) - FORK_CENTER_FROM_ORIGIN_M
        room = stop_y - DOCK_STAGE_LEN_M - 0.90 - 0.25 - wall_face
        return max(0.0, min(1.20, room))

    @staticmethod
    def dock_points(
        pallet_xy: Tuple[float, float], heading_deg: float, stage_len_m: float = DOCK_STAGE_LEN_M,
        standoff_m: float = FORK_CENTER_FROM_ORIGIN_M,
    ):
        """Return `(stop_xy, stage_xy)`: forklift origin when forks are fully inserted, and the run-in start point."""
        h = math.radians(float(heading_deg))
        ux, uy = math.cos(h), math.sin(h)
        stop = (float(pallet_xy[0]) - standoff_m * ux, float(pallet_xy[1]) - standoff_m * uy)
        stage = (stop[0] - float(stage_len_m) * ux, stop[1] - float(stage_len_m) * uy)
        return stop, stage

    def _dock_steps(
        self,
        pallet_xy: Tuple[float, float],
        heading_deg: float,
        *,
        mode: str,
        event: str,
        meta: Optional[Dict] = None,
        entry_h: float = FORK_ENTRY_H_2X2_M,
        carry_h: float = FORK_CARRY_H_2X2_M,
        floor_h: Optional[float] = None,
        stage_len_m: float = DOCK_STAGE_LEN_M,
        pre_align_m: float = 1.20,
        require_alignment: bool = False,
    ) -> List[ForkliftWaypointStep]:
        """Square-on pallet pocket docking: stage -> straight run-in (aligned) -> stationary lift/lower -> straight extraction."""
        overpack_dock = event in ("PICK_EXIT_OVERPACK", "DROP_AT_QUARANTINE")
        standoff_m = OVERPACK_DOCK_STANDOFF_M if overpack_dock else FORK_CENTER_FROM_ORIGIN_M
        stop, stage = self.dock_points(pallet_xy, heading_deg, stage_len_m, standoff_m)
        # Run-in line starts `pre_align_m` further out so the truck squares up before the 2.4 m final approach
        h_rad = math.radians(float(heading_deg))
        pre = (stage[0] - float(pre_align_m) * math.cos(h_rad), stage[1] - float(pre_align_m) * math.sin(h_rad))
        m = dict(meta or {})
        m.update({"pallet_xy": (float(pallet_xy[0]), float(pallet_xy[1])), "dock_heading_deg": float(heading_deg)})
        pick = mode.upper() == "PICK"
        travel_h = entry_h if pick else carry_h
        release_h = entry_h if floor_h is None else float(floor_h)
        steps = [
            ForkliftWaypointStep(pre, fork_height_m=travel_h, arrival_tol_m=0.55, hold_sec=0.05),
            ForkliftWaypointStep(
                stop, fork_height_m=travel_h, arrival_tol_m=0.03, hold_sec=0.20,
                line_origin_xy=pre, dock_heading_deg=float(heading_deg),
                precise_dock=overpack_dock,
                require_alignment=require_alignment,
            ),
        ]
        if pick:
            steps.append(ForkliftWaypointStep(stop, fork_height_m=carry_h, stationary=True, hold_sec=2.4, on_arrive_event=event, event_meta=m))
            steps.append(ForkliftWaypointStep(stage, fork_height_m=carry_h, reverse=True, arrival_tol_m=0.10, line_origin_xy=stop))
        else:
            steps.append(
                ForkliftWaypointStep(stop, fork_height_m=release_h, stationary=True, hold_sec=2.6, on_arrive_event=event, event_meta=m, event_at_end=True)
            )
            steps.append(ForkliftWaypointStep(stage, fork_height_m=release_h, reverse=True, arrival_tol_m=0.10, line_origin_xy=stop))
        return steps

    # --------------------------------------------------------------------------------------------- mission plans
    def _east_hall_to_west_side(self) -> List[ForkliftWaypointStep]:
        return [ForkliftWaypointStep((19.40, 10.40), fork_height_m=FORK_CARRY_H_2X2_M), ForkliftWaypointStep((9.30, 10.40), fork_height_m=FORK_CARRY_H_2X2_M)]

    def _west_side_to_east_hall(self) -> List[ForkliftWaypointStep]:
        return [ForkliftWaypointStep((9.30, 10.40), fork_height_m=FORK_CARRY_H_2X2_M), ForkliftWaypointStep((19.40, 10.40), fork_height_m=FORK_CARRY_H_2X2_M)]

    def _refill_empty_substeps(self, grade: str) -> List[ForkliftWaypointStep]:
        g = "B" if grade.upper() == "B" else "A"
        pz = self.cfg["pallet_zones"]
        em_cfg = pz["empty_pallet_stack"]
        dispense_xy = tuple(map(float, em_cfg.get("dispense_xy", em_cfg["center_xy"])))
        load_xy = tuple(map(float, pz["load_b" if g == "B" else "load_a"]["center_xy"]))
        steps = self._dock_steps(
            dispense_xy,
            90.0,
            mode="PICK",
            event="PICK_EMPTY_STACK",
            meta={"grade": g, "dispense_xy": dispense_xy},
            pre_align_m=1.0,
        )
        if g == "B":
            steps += self._dock_steps(load_xy, 180.0, mode="DROP", event="REFILL_DOCK_EMPTY", meta={"grade": "B"})
        else:
            steps += self._east_hall_to_west_side()
            steps += self._dock_steps(load_xy, 0.0, mode="DROP", event="REFILL_DOCK_EMPTY", meta={"grade": "A"})
            steps += self._west_side_to_east_hall()
        return steps

    def plan_refill_empty_pallet_mission(self, grade: str = "A") -> List[ForkliftWaypointStep]:
        """Fetch an empty 2x2 pallet from the NE Empty Stack and seat it square into `Load A` or `Load B`."""
        g = "B" if grade.upper() == "B" else "A"
        steps = self._refill_empty_substeps(g) + [ForkliftWaypointStep(self._home_xy(), fork_height_m=0.06)]
        return self._set_mission(f"REFILL_EMPTY_LOAD_{g}", steps)

    def _clean_door_in(self) -> List[ForkliftWaypointStep]:
        cx = float(self.cfg["facility"]["central_wall_x_m"])
        dy = float(self.cfg["gates"]["clean_auto_door"]["center_xy"][1])
        return [ForkliftWaypointStep((cx - 1.60, dy), fork_height_m=FORK_CARRY_H_2X2_M), ForkliftWaypointStep((cx + 1.40, dy), fork_height_m=FORK_CARRY_H_2X2_M)]

    def _clean_door_out(self) -> List[ForkliftWaypointStep]:
        cx = float(self.cfg["facility"]["central_wall_x_m"])
        dy = float(self.cfg["gates"]["clean_auto_door"]["center_xy"][1])
        return [ForkliftWaypointStep((cx + 1.40, dy), fork_height_m=0.10), ForkliftWaypointStep((cx - 1.60, dy), fork_height_m=0.10)]

    @staticmethod
    def refill_heading(zone: Dict, default: str) -> float:
        direction = str(zone.get("refill_approach_dir", default)).strip()
        try:
            return {"+x": 0.0, "+y": 90.0, "-x": 180.0, "-y": 270.0}[direction]
        except KeyError as exc:
            raise ValueError(f"Invalid refill_approach_dir: {direction!r}") from exc

    def _load_dock(self, grade: str, *, mode: str, event: str) -> List[ForkliftWaypointStep]:
        zone = self.cfg["pallet_zones"][f"load_{grade.lower()}"]
        heading = self.refill_heading(zone, "-x" if grade == "B" else "+x")
        floor = float(zone.get("floor_z_m", 0.0))
        stage, pre = self.clean_pick_run_in(grade, heading) if mode == "PICK" else (DOCK_STAGE_LEN_M, 1.20)
        return self._dock_steps(
            tuple(map(float, zone["center_xy"])), heading, mode=mode,
            event=event, meta={"grade": grade},
            entry_h=FORK_ENTRY_H_2X2_M + floor, carry_h=FORK_CARRY_H_2X2_M + floor,
            stage_len_m=stage, pre_align_m=pre, require_alignment=event == "PICK_DOCK_PALLET",
        )

    def _west_dock_approach(self, approach_xy: Tuple[float, float]) -> bool:
        # Keep west-facing approaches connected through the existing west hall route.
        return approach_xy[0] < self.cfg["cells"]["kuka_1_sorter"]["base_xyz"][0]

    @staticmethod
    def clean_pick_run_in(grade: str, heading_deg: float) -> Tuple[float, float]:
        if grade == "A" and heading_deg == 90.0:
            return 0.69, 0.33
        return DOCK_STAGE_LEN_M, 1.20

    def _south_load_a_exchange(self, slot_xy, slot_index):
        """Enter A from the south, then square up to the clean door in both directions."""
        zone = self.cfg["pallet_zones"]["load_a"]
        x, y = map(float, zone["center_xy"])
        floor = float(zone.get("floor_z_m", 0.0))
        entry_h = FORK_ENTRY_H_2X2_M + floor
        carry_h = FORK_CARRY_H_2X2_M + floor
        cx = float(self.cfg["facility"]["central_wall_x_m"])
        door_y = float(self.cfg["gates"]["clean_auto_door"]["center_xy"][1])

        def waypoint(x, y, *, reverse=False, tol=0.20, height=carry_h):
            return ForkliftWaypointStep((x, y), fork_height_m=height, reverse=reverse,
                                        arrival_tol_m=tol, hold_sec=0.05)

        steps = [
            waypoint(17.80, 11.63, height=entry_h),
            waypoint(x + 0.94, 10.87, height=entry_h),
            waypoint(x - 0.13, y - 2.87, height=entry_h),
        ]
        steps += self._load_dock("A", mode="PICK", event="PICK_DOCK_PALLET")
        steps += [
            waypoint(18.03, 11.51, reverse=True),
            waypoint(17.48, 12.01),
            waypoint(cx - 5.00, door_y - 0.25),
            ForkliftWaypointStep((cx + 0.85, door_y - 0.33), fork_height_m=carry_h,
                                 line_origin_xy=(cx - 5.00, door_y - 0.33),
                                 arrival_tol_m=0.05, hold_sec=0.05),
            waypoint(slot_xy[0] - 0.05, slot_xy[1] - 3.08, tol=0.13),
        ]
        storage = self._dock_steps(
            slot_xy, 90.0, mode="DROP", event="DROP_AT_STORAGE", stage_len_m=2.63,
            meta={"grade": "A", "zone": "A", "slot_index": slot_index, "drop_xy": slot_xy},
            pre_align_m=0.19, require_alignment=True,
        )
        # The preceding waypoint replaces the storage pre-approach turn.
        # Keep the final run-in and the reverse leg on the slot axis.
        storage[-1].target_xy = (slot_xy[0], door_y - 0.77)
        steps += storage[1:]
        steps += [
            waypoint(cx + 4.89, door_y - 0.11, tol=0.28, height=0.10),
            waypoint(cx + 6.29, door_y, height=0.10),
            ForkliftWaypointStep((cx - 4.60, door_y), fork_height_m=0.10, reverse=True,
                                 line_origin_xy=(cx + 4.00, door_y), arrival_tol_m=0.10),
            waypoint(*self._home_xy(), height=0.05),
        ]
        return steps

    def plan_clean_pallet_exchange_mission(self, grade: str = "A", target_zone: str = "A", slot_index: int = 0) -> List[ForkliftWaypointStep]:
        """Pick up the loaded dock pallet and deliver it directly to a clean storage slot."""
        g = "B" if grade.upper() == "B" else "A"
        z = target_zone.upper() if target_zone.upper() in ("A", "B") else g
        slot_xy = self._slot_xy(z, slot_index)
        dock = self._load_dock(g, mode="PICK", event="PICK_DOCK_PALLET")
        if g == z == "A" and dock[1].dock_heading_deg == 90.0 and slot_xy == self._slot_xy("A", 0):
            steps = self._south_load_a_exchange(slot_xy, slot_index)
            return self._set_mission(f"EXCHANGE_LOAD_{g}_TO_BAY_{z}_SLOT_{slot_index}", steps)
        via_west = self._west_dock_approach(dock[0].target_xy)

        steps = self._east_hall_to_west_side() if via_west else []
        steps += dock
        if via_west:
            steps += self._west_side_to_east_hall()
        if not via_west and dock[1].dock_heading_deg == 180.0:
            # Carry the load through the clean door in reverse on its axis.
            # Clear the wall before turning into a storage slot.
            cx = float(self.cfg["facility"]["central_wall_x_m"])
            dy = float(self.cfg["gates"]["clean_auto_door"]["center_xy"][1])
            entry, exit_xy = (cx - 3.20, dy), (cx + 5.80, dy)
            steps += [
                ForkliftWaypointStep(entry, fork_height_m=FORK_CARRY_H_2X2_M,
                                     reverse=True, arrival_tol_m=0.20, hold_sec=0.05),
                ForkliftWaypointStep(exit_xy, fork_height_m=FORK_CARRY_H_2X2_M,
                                     reverse=True, line_origin_xy=entry, arrival_tol_m=0.10, hold_sec=0.10),
                ForkliftWaypointStep((exit_xy[0] + 0.70, dy + 0.40), fork_height_m=FORK_CARRY_H_2X2_M,
                                     reverse=True, arrival_tol_m=0.20, hold_sec=0.05),
            ]
        else:
            steps += self._clean_door_in()
        steps += self._dock_steps(
            slot_xy, 90.0, mode="DROP", event="DROP_AT_STORAGE",
            meta={"grade": g, "zone": z, "slot_index": slot_index, "drop_xy": slot_xy},
            pre_align_m=self._storage_pre_align(z, slot_xy), require_alignment=True,
        )
        steps += self._clean_door_out()
        steps.append(ForkliftWaypointStep(self._home_xy(), fork_height_m=0.05))
        return self._set_mission(f"EXCHANGE_LOAD_{g}_TO_BAY_{z}_SLOT_{slot_index}", steps)

    def plan_arm1_stack_local_unload(self) -> Tuple[float, float, float]:
        """Queue one bundled unload and return its local lane start pose (x, y, heading rad)."""
        stack = self.cfg["pallet_zones"]["arm1_pallet_stack"]
        floor = float(stack.get("floor_z_m", 0.0))
        steps = self._dock_steps(
            tuple(map(float, stack["center_xy"])), self.refill_heading(stack, "+y"),
            mode="DROP", event="DROP_AT_ARM1_STACK",
            carry_h=FORK_CARRY_H_2X2_M + floor, floor_h=FORK_ENTRY_H_2X2_M + floor,
            require_alignment=True,
        )
        lane = self.cfg["lanes"]["clean_lane"]
        x, y = lane["x_range_m"][0], lane["y_center_m"]
        if stack["center_xy"][1] > self.cfg["cells"]["kuka_1_sorter"]["base_xyz"][1]:
            # Swing north of the arm from the western edge of the existing lane.
            start_pose = (x, y + lane["width_m"] / 2 - 0.20, math.pi / 2)
            steps.insert(0, ForkliftWaypointStep(
                (x - 0.30, y + 4.20), fork_height_m=FORK_CARRY_H_2X2_M + floor,
                arrival_tol_m=0.20, hold_sec=0.05,
            ))
        else:
            start_pose = (x, y, math.pi)
        self._set_mission("UNLOAD_ARM1_PALLET_STACK", steps)
        return start_pose

    def plan_buffer_local_dock(self, key: str, *, pick: bool) -> Tuple[float, float, float]:
        """Start and finish a buffer operation on the clean lane."""
        if key != "buffer_b":
            raise ValueError(f"Invalid temporary buffer: {key!r}")
        center = tuple(map(float, self.cfg["pallet_zones"][key]["center_xy"]))
        lane = self.cfg["lanes"]["clean_lane"]
        left, right = map(float, lane["x_range_m"])
        stage_distance = FORK_CENTER_FROM_ORIGIN_M + DOCK_STAGE_LEN_M
        start_x = min(right - 0.20, center[0] - stage_distance - 1.20)
        if start_x >= left:
            heading = 0.0
        else:
            heading = 180.0
            start_x = max(left + 0.20, center[0] + stage_distance + 1.20)
        if start_x > right or abs(center[1] - lane["y_center_m"]) > lane["width_m"] / 2:
            raise ValueError("Buffer has no straight run-in from the clean lane")
        start_xy = (start_x, center[1])
        event = "PICK_BUFFER_PALLET" if pick else "DROP_AT_BUFFER"
        steps = self._dock_steps(
            center, heading, mode="PICK" if pick else "DROP", event=event,
            meta={"grade": key[-1].upper(), "buffer_xy": center}, require_alignment=True,
        )
        steps[-1].target_xy = start_xy
        self._set_mission(f"{event}_{key[-1].upper()}", steps)
        return (*start_xy, math.radians(heading))

    def plan_deliver_sealed_overpack_mission(self, target_zone: str = "Q1", slot_index: int = 0) -> List[ForkliftWaypointStep]:
        """Sealed 320L overpack: ExitDock (square pick from East) -> Quarantine Auto-Door -> Q1/Q2 slot -> wheel decon -> Home."""
        z = target_zone.upper() if target_zone.upper() in ("Q1", "Q2") else "Q1"
        fcfg = self.cfg.get("robots", {}).get("forklift_b", {})
        exit_xy = tuple(map(float, self.cfg["pallet_lanes"]["south_overpack_lane"]["exit_dock_xy"]))
        slot_xy = self._slot_xy(z, slot_index)
        cx = float(self.cfg["facility"]["central_wall_x_m"])
        door_y = float(self.cfg["gates"]["quarantine_auto_door"]["center_xy"][1])
        decon_pad = tuple(map(float, fcfg.get("decon_east_pad_xy", [cx + 1.50, door_y])))
        pocket_top_z = float(self.cfg["pallet_lanes"]["pallet_surface_z_m"]) + OVERPACK_POCKET_TOP_M
        entry_h = pocket_top_z - self.fork_top_at_zero_m - 0.035
        carry_h = pocket_top_z - self.fork_top_at_zero_m + 0.065
        drop_h = OVERPACK_POCKET_TOP_M - self.fork_top_at_zero_m
        dock_steps = self._dock_steps(
            exit_xy, 180.0, mode="PICK", event="PICK_EXIT_OVERPACK", meta={"zone": z, "slot_index": slot_index},
            entry_h=entry_h, carry_h=carry_h, pre_align_m=0.65,
        )
        # Back down the hall, then turn into the dock axis without passing the clean door.
        approach_xy = (self._home_xy()[0], exit_xy[1] + 1.65)
        steps = [
            ForkliftWaypointStep(approach_xy, fork_height_m=entry_h, reverse=True, arrival_tol_m=0.25),
            ForkliftWaypointStep(dock_steps[0].target_xy, fork_height_m=entry_h, reverse=True, arrival_tol_m=0.25),
            *dock_steps[1:],
        ]
        steps += [
            ForkliftWaypointStep((19.80, door_y), fork_height_m=carry_h),
            ForkliftWaypointStep((cx - 1.60, door_y), fork_height_m=carry_h),
            ForkliftWaypointStep((cx + 1.40, door_y), fork_height_m=carry_h),
        ]
        # Lower the physical fork surface to the pocket underside at floor level.
        steps += self._dock_steps(
            slot_xy, 90.0, mode="DROP", event="DROP_AT_QUARANTINE", meta={"zone": z, "slot_index": slot_index, "drop_xy": slot_xy},
            entry_h=entry_h, carry_h=carry_h, floor_h=drop_h,
            pre_align_m=self._storage_pre_align(z, slot_xy),
        )
        steps += [
            ForkliftWaypointStep(decon_pad, fork_height_m=0.10, hold_sec=0.5),
            ForkliftWaypointStep((cx - 1.80, door_y), fork_height_m=0.10),
            ForkliftWaypointStep(self._home_xy(), fork_height_m=0.05),
        ]
        return self._set_mission(f"DELIVER_OVERPACK_TO_{z}_SLOT_{slot_index}", steps)

    def plan_corridor_to_bay_mission(self, target_zone: str = "B", slot_index: int = 0) -> List[ForkliftWaypointStep]:
        """Empty-fork corridor -> auto-door -> storage aisle transit (inspection / repositioning)."""
        z = target_zone.upper()
        home_xy = self._home_xy()
        zones = self.cfg.get("storage_zones", {})
        zspec = zones.get(z, zones.get("B"))
        entry_xy = tuple(map(float, zspec["entry_xy"]))
        lane = str(zspec.get("lane", "CLEAN")).upper()
        cx = float(self.cfg["facility"]["central_wall_x_m"])
        if lane == "CLEAN":
            door_y = float(self.cfg["gates"]["clean_auto_door"]["center_xy"][1])
            steps = [
                ForkliftWaypointStep((home_xy[0], door_y), fork_height_m=0.18),
                ForkliftWaypointStep((cx + 1.40, door_y), fork_height_m=0.18),
                ForkliftWaypointStep(entry_xy, fork_height_m=0.18, hold_sec=1.0),
                ForkliftWaypointStep((cx + 1.40, door_y), fork_height_m=0.12, reverse=True),
                ForkliftWaypointStep(home_xy, fork_height_m=0.05),
            ]
        else:
            fcfg = self.cfg.get("robots", {}).get("forklift_b", {})
            door_y = float(self.cfg["gates"]["quarantine_auto_door"]["center_xy"][1])
            decon_pad = tuple(map(float, fcfg.get("decon_east_pad_xy", [cx + 1.50, door_y])))
            steps = [
                ForkliftWaypointStep((home_xy[0], door_y), fork_height_m=0.18),
                ForkliftWaypointStep((cx + 1.40, door_y), fork_height_m=0.18),
                ForkliftWaypointStep(entry_xy, fork_height_m=0.18, hold_sec=1.0),
                ForkliftWaypointStep(decon_pad, fork_height_m=0.10, hold_sec=0.5),
                ForkliftWaypointStep((cx - 1.80, door_y), fork_height_m=0.10),
                ForkliftWaypointStep(home_xy, fork_height_m=0.05),
            ]
        return self._set_mission(f"TRANSPORT_{z}_{slot_index}", steps)

    # ------------------------------------------------------------------------------------------------ control
    def _finish_step(self) -> None:
        self.queue.pop(0)
        self._reset_step_state()
        if not self.queue:
            self.completed_missions.append(self.active_mission_name)
            if self.pending_missions:
                self._start_mission_dict(self.pending_missions.pop(0))
            else:
                self.active_mission_name = "IDLE"

    def _emit(self, step: ForkliftWaypointStep, extra: Optional[Dict] = None) -> None:
        if step.on_arrive_event:
            ev = {"event": step.on_arrive_event, "mission": self.active_mission_name, "xy": step.target_xy, **step.event_meta}
            if extra:
                ev.update(extra)
            self.emitted_events.append(ev)

    def compute_command(
        self,
        dt: float,
        forklift_xy: Tuple[float, float],
        fork_heading_rad: float,
        *,
        cruise_speed_mps: float = 0.50,
        reverse_speed_mps: float = 0.30,
        max_steer_rad: float = 0.55,
    ) -> Tuple[float, float, Optional[float]]:
        """Return `(requested_linear_mps, requested_steer_rad, requested_lift_abs_m)`."""
        if not self.queue:
            if self.pending_missions:
                self._start_mission_dict(self.pending_missions.pop(0))
            else:
                self.active_mission_name = "IDLE"
                return (0.0, 0.0, None)

        step = self.queue[0]
        if self.dock_fault:
            return (0.0, 0.0, step.fork_height_m)
        if step.stationary:
            return self._hold_and_maybe_finish(step, dt)
        if step.line_origin_xy is not None:
            return self._compute_line_command(step, dt, forklift_xy, fork_heading_rad, cruise_speed_mps, reverse_speed_mps, max_steer_rad)

        # Track the minimum-phase front-axle / mast point (+0.50m ahead of rear origin) in forward drive
        if step.reverse:
            ctrl_x, ctrl_y = float(forklift_xy[0]), float(forklift_xy[1])
        else:
            ctrl_x = float(forklift_xy[0]) + 0.50 * math.cos(fork_heading_rad)
            ctrl_y = float(forklift_xy[1]) + 0.50 * math.sin(fork_heading_rad)
        dist_center = math.hypot(float(step.target_xy[0]) - float(forklift_xy[0]), float(step.target_xy[1]) - float(forklift_xy[1]))
        dx = float(step.target_xy[0]) - ctrl_x
        dy = float(step.target_xy[1]) - ctrl_y
        dist = min(dist_center, math.hypot(dx, dy))

        if dist <= step.arrival_tol_m:
            return self._hold_and_maybe_finish(step, dt)

        desired_travel_yaw = math.atan2(dy, dx)
        ref_heading = _wrap_pi(fork_heading_rad + math.pi) if step.reverse else fork_heading_rad
        yaw_err = _wrap_pi(desired_travel_yaw - ref_heading)

        # Anti-orbit 2-point K-turn alignment when a waypoint slips inside the minimum turning radius
        if not self._kturn_aligning and dist < 1.80 and abs(yaw_err) > 1.18:
            self._kturn_aligning = True
        elif self._kturn_aligning and (abs(yaw_err) <= 0.30 or dist >= 2.35):
            self._kturn_aligning = False

        eff_reverse = (not step.reverse) if self._kturn_aligning else step.reverse
        # Hardware-probed `ForkliftB/forklift_b.usd` kingpin (`back_wheel_swivel` axis = -Z):
        # Forward drive: `+steer` rotates chassis CCW (+Z). Reverse drive: `-steer` rotates chassis CCW (+Z).
        steer_gain = 1.85 if self._kturn_aligning else 1.45
        steer = max(-max_steer_rad, min(max_steer_rad, steer_gain * yaw_err * (-1.0 if eff_reverse else 1.0)))
        if self._kturn_aligning:
            k_spd = (reverse_speed_mps if eff_reverse else cruise_speed_mps) * 0.80
            return (-k_spd if eff_reverse else k_spd, steer, step.fork_height_m)

        turn_scale = max(0.48, 1.0 - 0.52 * abs(yaw_err) / math.pi)
        approach_scale = min(1.0, max(0.42, dist / 0.90))
        spd = (reverse_speed_mps if eff_reverse else cruise_speed_mps) * turn_scale * approach_scale
        return (-spd if eff_reverse else spd, steer, step.fork_height_m)

    def _hold_and_maybe_finish(self, step: ForkliftWaypointStep, dt: float, extra: Optional[Dict] = None) -> Tuple[float, float, Optional[float]]:
        if not self._arrived_event_fired:
            self._arrived_event_fired = True
            self._hold_remaining = max(0.05, step.hold_sec)
            if not step.event_at_end:
                self._emit(step, extra)
        self._hold_remaining -= max(0.0, float(dt))
        if self._hold_remaining <= 0.0:
            if step.event_at_end:
                self._emit(step, extra)
            self._finish_step()
        return (0.0, 0.0, step.fork_height_m)

    def _compute_line_command(
        self,
        step: ForkliftWaypointStep,
        dt: float,
        forklift_xy: Tuple[float, float],
        fork_heading_rad: float,
        cruise_speed_mps: float,
        reverse_speed_mps: float,
        max_steer_rad: float,
    ) -> Tuple[float, float, Optional[float]]:
        ox, oy = float(step.line_origin_xy[0]), float(step.line_origin_xy[1])
        tx, ty = float(step.target_xy[0]), float(step.target_xy[1])
        seg_len = max(1e-6, math.hypot(tx - ox, ty - oy))
        ux, uy = (tx - ox) / seg_len, (ty - oy) / seg_len
        line_heading = math.atan2(uy, ux)
        px, py = float(forklift_xy[0]), float(forklift_xy[1])
        s_rem = (tx - px) * ux + (ty - py) * uy
        lateral = -(px - ox) * uy + (py - oy) * ux
        desired_fork_heading = _wrap_pi(line_heading + math.pi) if step.reverse else line_heading
        e_fork = _wrap_pi(desired_fork_heading - fork_heading_rad)

        unsafe_entry = (
            step.precise_dock and step.dock_heading_deg is not None and s_rem <= 0.45
            and (abs(e_fork) > math.radians(8.0) or abs(lateral) > 0.13)
        )
        if s_rem <= step.arrival_tol_m or unsafe_entry:
            if not self._arrived_event_fired and step.dock_heading_deg is not None:
                fork_err_deg = math.degrees(_wrap_pi(math.radians(step.dock_heading_deg) - fork_heading_rad))
                fork_lat = lateral  # fork centre lies on the same axis as the origin when heading is aligned
                aligned = abs(fork_err_deg) <= DOCK_ALIGN_TOL_DEG and abs(fork_lat) <= DOCK_LATERAL_TOL_M
                self.dock_alignment_log.append(
                    {"mission": self.active_mission_name, "target": step.target_xy, "heading_err_deg": round(fork_err_deg, 2),
                     "lateral_m": round(fork_lat, 3), "aligned": aligned, "retry": self._dock_retries}
                )
                if not aligned and self._dock_retries < 2:
                    # Back out straight along the axis and re-run the run-in (never lift a pallet diagonally)
                    self._dock_retries += 1
                    retry_in = ForkliftWaypointStep(**{**step.__dict__})
                    back_out = ForkliftWaypointStep(
                        step.line_origin_xy, fork_height_m=step.fork_height_m, reverse=True,
                        arrival_tol_m=0.10, line_origin_xy=step.target_xy,
                        precise_dock=step.precise_dock,
                    )
                    self.queue.pop(0)
                    self.queue[0:0] = [back_out, retry_in]
                    self._reset_step_state()
                    return (0.0, 0.0, step.fork_height_m)
                if not aligned and (step.precise_dock or step.require_alignment):
                    self.dock_fault = f"DOCK_ALIGNMENT_FAILED:{fork_err_deg:.1f}deg,{fork_lat:.3f}m"
                    return (0.0, 0.0, step.fork_height_m)
                self._dock_retries = 0
                if self.queue and len(self.queue) > 1 and self.queue[1].stationary:
                    self.queue[1].event_meta = {**self.queue[1].event_meta, "dock_aligned": aligned,
                                                "dock_heading_err_deg": round(fork_err_deg, 2), "dock_lateral_m": round(fork_lat, 3)}
            return self._hold_and_maybe_finish(step, dt)

        # 1) ALIGN: K-turn in place until the fork axis matches the pocket axis (+-8 deg)
        if self._line_phase == "ALIGN":
            if abs(e_fork) <= math.radians(8.0):
                self._line_phase = "TRACK"
            else:
                if self._kturn_leg_start is None:
                    self._kturn_leg_start = (px, py)
                    self._kturn_leg_dir = 1
                travelled = math.hypot(px - self._kturn_leg_start[0], py - self._kturn_leg_start[1])
                if travelled >= 0.70:
                    self._kturn_leg_dir *= -1
                    self._kturn_leg_start = (px, py)
                sgn = 1.0 if e_fork > 0.0 else -1.0
                if self._kturn_leg_dir > 0:
                    return (0.34, max_steer_rad * sgn, step.fork_height_m)
                return (-0.28, -max_steer_rad * sgn, step.fork_height_m)

        # 2) TRACK: pure pursuit on the pocket axis using the leading (minimum-phase) axle point
        if abs(e_fork) > math.radians(25.0):
            self._line_phase = "ALIGN"
            self._kturn_leg_start = None
        hx, hy = math.cos(fork_heading_rad), math.sin(fork_heading_rad)
        tracking_offset = 0.82 if step.precise_dock and not step.reverse else 0.50
        if step.reverse:
            cx, cy = px - 0.50 * hx, py - 0.50 * hy
        else:
            cx, cy = px + tracking_offset * hx, py + tracking_offset * hy
        lat_c = -(cx - ox) * uy + (cy - oy) * ux          # leading-axle cross-track error (left of line > 0)
        ref_heading = _wrap_pi(fork_heading_rad + math.pi) if step.reverse else fork_heading_rad
        e_travel = _wrap_pi(line_heading - ref_heading)    # travel-direction heading error (CCW needed > 0)
        v_max = min(0.36, reverse_speed_mps if step.reverse else cruise_speed_mps)
        if step.precise_dock and s_rem < 0.75:
            v_max = min(v_max, 0.18)
        spd = max(0.07 if step.precise_dock else 0.10, v_max * min(1.0, s_rem / 0.70))
        # Stanley law on the minimum-phase point: heading term + cross-track term (turn back toward the axis)
        cmd_turn = 1.25 * e_travel - math.atan2(2.4 * lat_c, spd + 0.25)
        # Forward: +steer -> CCW.  Reverse: -steer -> CCW (hardware-probed kingpin polarity).
        steer = max(-max_steer_rad, min(max_steer_rad, cmd_turn * (-1.0 if step.reverse else 1.0)))
        return (-spd if step.reverse else spd, steer, step.fork_height_m)
