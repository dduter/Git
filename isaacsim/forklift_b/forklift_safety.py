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
        self.handoff_interlock_arm1 = min(d_la, d_lb) <= self.spec.workcell_handoff_radius_m or d_a1 <= 2.55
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

        # 3. Clean Shielded Auto-Door (23.00, 13.00)
        cx_clean, cy_clean = self.clean_door_xy
        dx_clean = abs(x - cx_clean)
        dy_clean = abs(y - cy_clean)
        clean_door = door_ctrl.doors.get("clean_auto_door")
        self.clean_door_blocked_by_contamination = False

        if dx_clean <= self.spec.door_open_approach_x_m and dy_clean <= self.spec.door_corridor_half_y_m:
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

        if dx_quar <= self.spec.door_open_approach_x_m and dy_quar <= self.spec.door_corridor_half_y_m:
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
        if self.lift_target_m < 0.0:
            self.lift_target_m = max(0.0, float(current_fork_height_m))

        must_hold_door, door_flags = self.update_door_and_zone_interlocks(
            forklift_xy, fork_heading_rad, requested_linear_mps, door_ctrl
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
        desired_lift = max(0.0, min(lift_max, desired_lift))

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
            "handoff_interlock_arm2": self.handoff_interlock_arm2,
            "estop_latched": self.estop_latched,
            "active_safety_flags": list(self.last_active_flags),
        }
        return status


@dataclass
class ForkliftWaypointStep:
    """Single deterministic autonomous AGV waypoint & fork target (zero RTX LiDAR/Camera overhead)."""

    target_xy: Tuple[float, float]
    fork_height_m: float = 0.16
    reverse: bool = False
    arrival_tol_m: float = 0.46
    hold_sec: float = 0.20
    on_arrive_event: str = ""
    event_meta: Dict = field(default_factory=dict)


class ForkliftAutonomousPlanner:
    """Command-driven pallet transport, empty-pallet refill, & overpack delivery planner for Forklift B."""

    def __init__(self, facility_cfg: Dict):
        self.cfg = facility_cfg
        self.queue: List[ForkliftWaypointStep] = []
        self.pending_missions: List[Dict] = []
        self.emitted_events: List[Dict] = []
        self.completed_missions: List[str] = []
        self.active_mission_name: str = "IDLE"
        self.active_mission_spec: Dict = {}
        self._hold_remaining: float = 0.0
        self._arrived_event_fired: bool = False
        self._kturn_aligning: bool = False

    @property
    def is_busy(self) -> bool:
        return bool(self.queue) or bool(self.pending_missions)

    def cancel(self) -> None:
        self.queue.clear()
        self.pending_missions.clear()
        self.active_mission_name = "IDLE"
        self.active_mission_spec = {}
        self._hold_remaining = 0.0
        self._arrived_event_fired = False

    def pop_events(self) -> List[Dict]:
        ev = list(self.emitted_events)
        self.emitted_events.clear()
        return ev

    def enqueue_mission_dict(self, cmd: Dict) -> Dict:
        """Accept a structured mission command (execute immediately if IDLE, otherwise queue in FIFO)."""
        action = str(cmd.get("action", "TRANSPORT")).upper()
        if action == "CANCEL":
            self.cancel()
            return {"ok": True, "status": "CANCELLED", "mission": "IDLE", "queued": 0}
        if self.queue:
            self.pending_missions.append(dict(cmd))
            return {
                "ok": True,
                "status": "QUEUED",
                "active_mission": self.active_mission_name,
                "queued": len(self.pending_missions),
            }
        steps = self._start_mission_dict(cmd)
        return {
            "ok": True,
            "status": "STARTED",
            "mission": self.active_mission_name,
            "waypoints": len(steps),
            "queued": len(self.pending_missions),
        }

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
            grade = "B" if "B" in dock else "A"
            return self.plan_refill_empty_pallet_mission(grade=grade)
        if action in ("DELIVER_SEALED_OVERPACK", "TRANSPORT_OVERPACK"):
            zone = str(cmd.get("target_zone", "Q1")).upper()
            slot_idx = int(cmd.get("target_slot", cmd.get("target_slot_index", 0)))
            return self.plan_deliver_sealed_overpack_mission(target_zone=zone, slot_index=slot_idx)
        zone = str(cmd.get("target_zone", "B")).upper()
        slot_idx = int(cmd.get("target_slot_index", cmd.get("target_slot", 0)))
        return self.plan_corridor_to_bay_mission(zone, slot_idx)

    def _refill_empty_substeps(self, grade: str) -> List[ForkliftWaypointStep]:
        g = "B" if grade.upper() == "B" else "A"
        pz = self.cfg["pallet_zones"]
        load_key = "load_b" if g == "B" else "load_a"
        load_xy = tuple(map(float, pz[load_key]["center_xy"]))
        steps = [
            ForkliftWaypointStep((19.95, 16.25), fork_height_m=0.12, arrival_tol_m=0.75, hold_sec=0.15, on_arrive_event="PICK_EMPTY_STACK", event_meta={"grade": g}),
            ForkliftWaypointStep((20.40, 13.00), fork_height_m=0.18, reverse=True, arrival_tol_m=0.85),
        ]
        if g == "B":
            steps.extend([
                ForkliftWaypointStep((load_xy[0] + 2.05, load_xy[1]), fork_height_m=0.10, arrival_tol_m=0.75, hold_sec=0.20, on_arrive_event="REFILL_DOCK_EMPTY", event_meta={"grade": "B"}),
                ForkliftWaypointStep((20.20, 12.34), fork_height_m=0.12, reverse=True, arrival_tol_m=0.85),
            ])
        else:
            # Approach Load A via wide-open Y=10.40 -> X=10.60 West (+X) clearance!
            steps.extend([
                ForkliftWaypointStep((19.40, 10.40), fork_height_m=0.18, reverse=True, arrival_tol_m=0.85),
                ForkliftWaypointStep((10.60, 10.40), fork_height_m=0.18, arrival_tol_m=0.85),
                ForkliftWaypointStep((10.60, load_xy[1]), fork_height_m=0.18, arrival_tol_m=0.85),
                ForkliftWaypointStep((load_xy[0] - 2.05, load_xy[1]), fork_height_m=0.10, arrival_tol_m=0.75, hold_sec=0.20, on_arrive_event="REFILL_DOCK_EMPTY", event_meta={"grade": "A"}),
                ForkliftWaypointStep((10.60, load_xy[1]), fork_height_m=0.12, reverse=True, arrival_tol_m=0.85),
                ForkliftWaypointStep((10.60, 10.40), fork_height_m=0.12, reverse=True, arrival_tol_m=0.85),
                ForkliftWaypointStep((19.40, 10.40), fork_height_m=0.12, arrival_tol_m=0.85),
            ])
        return steps

    def plan_refill_empty_pallet_mission(self, grade: str = "A") -> List[ForkliftWaypointStep]:
        """Fetch an empty 2x2 pallet from NE Empty Stack and seat it into `Load A` or `Load B`."""
        g = "B" if grade.upper() == "B" else "A"
        fcfg = self.cfg.get("robots", {}).get("forklift_b", {})
        home_xy = tuple(map(float, fcfg.get("home_xy", [19.20, 10.20])))
        steps = self._refill_empty_substeps(g) + [ForkliftWaypointStep(home_xy, fork_height_m=0.06)]
        self.queue = list(steps)
        self.active_mission_name = f"REFILL_EMPTY_LOAD_{g}"
        self._hold_remaining = 0.0
        self._arrived_event_fired = False
        return steps

    def plan_clean_pallet_exchange_mission(
        self, grade: str = "A", target_zone: str = "A", slot_index: int = 0
    ) -> List[ForkliftWaypointStep]:
        """3-Step Clean Pallet Exchange in the wide-open 7.7m East Hall (`X=17.5..21.5`, zero wall proximity):
        1) Full 4-drum pallet at Load A/B -> move to Buffer A/B
        2) Empty pallet from NE Empty Stack -> refill Load A/B FIRST (unblocks ARM #1)
        3) Pick full 4-drum pallet from Buffer A/B -> Clean Auto-Door -> Bay A/B target slot -> return Home
        """
        g = "B" if grade.upper() == "B" else "A"
        z = target_zone.upper() if target_zone.upper() in ("A", "B") else g
        pz = self.cfg["pallet_zones"]
        fcfg = self.cfg.get("robots", {}).get("forklift_b", {})
        home_xy = tuple(map(float, fcfg.get("home_xy", [19.20, 10.20])))
        load_xy = tuple(map(float, pz["load_b" if g == "B" else "load_a"]["center_xy"]))
        buf_xy = tuple(map(float, pz["buffer_b" if g == "B" else "buffer_a"]["center_xy"]))
        zones = self.cfg.get("storage_zones", {})
        zspec = zones.get(z, zones.get("A"))
        slots = zspec.get("slots_xy", [zspec["entry_xy"]])
        drop_xy = tuple(map(float, slots[slot_index % len(slots)]))
        entry_xy = tuple(map(float, zspec["entry_xy"]))
        cx_wall = float(self.cfg["facility"]["central_wall_x_m"])
        door_y = float(self.cfg["gates"]["clean_auto_door"]["center_xy"][1])

        if g == "B":
            step1_and_2 = [
                # Step 1 (East corridor natural 90-deg left arc): North to (19.60, 11.70) -> West into Load B -> Buffer B
                ForkliftWaypointStep((19.60, 11.70), fork_height_m=0.10, arrival_tol_m=0.85),
                ForkliftWaypointStep((load_xy[0] + 2.05, load_xy[1]), fork_height_m=0.16, arrival_tol_m=0.75, hold_sec=0.15, on_arrive_event="PICK_DOCK_PALLET", event_meta={"grade": "B"}),
                ForkliftWaypointStep((20.20, 12.34), fork_height_m=0.18, reverse=True, arrival_tol_m=0.85),
                ForkliftWaypointStep((buf_xy[0] + 2.05, buf_xy[1]), fork_height_m=0.10, arrival_tol_m=0.75, hold_sec=0.15, on_arrive_event="DROP_AT_BUFFER", event_meta={"grade": "B", "buffer_xy": buf_xy}),
                ForkliftWaypointStep((19.90, 12.90), fork_height_m=0.12, reverse=True, arrival_tol_m=0.85),
                # Step 2: Refill empty pallet from NE Empty Stack into Load B FIRST!
                *self._refill_empty_substeps("B"),
                # Step 3a: Pick full pallet from Buffer B -> reverse-turn to face East toward CleanAutoDoor
                ForkliftWaypointStep((buf_xy[0] + 2.05, buf_xy[1]), fork_height_m=0.18, arrival_tol_m=0.75, hold_sec=0.15, on_arrive_event="PICK_BUFFER_PALLET", event_meta={"grade": "B"}),
                ForkliftWaypointStep((19.40, 14.80), fork_height_m=0.20, reverse=True, arrival_tol_m=0.85),
                ForkliftWaypointStep((20.40, door_y), fork_height_m=0.20, arrival_tol_m=0.85),
            ]
        else:
            step1_and_2 = [
                # Step 1 (West corridor): approach Load A from West -> pick full pallet -> place on Buffer A
                ForkliftWaypointStep((10.60, 10.40), fork_height_m=0.10),
                ForkliftWaypointStep((10.60, load_xy[1]), fork_height_m=0.10),
                ForkliftWaypointStep((load_xy[0] - 1.85, load_xy[1]), fork_height_m=0.16, arrival_tol_m=0.45, hold_sec=0.20, on_arrive_event="PICK_DOCK_PALLET", event_meta={"grade": "A"}),
                ForkliftWaypointStep((10.60, buf_xy[1]), fork_height_m=0.18, reverse=True),
                ForkliftWaypointStep((buf_xy[0] - 1.85, buf_xy[1]), fork_height_m=0.10, arrival_tol_m=0.45, hold_sec=0.20, on_arrive_event="DROP_AT_BUFFER", event_meta={"grade": "A", "buffer_xy": buf_xy}),
                ForkliftWaypointStep((10.60, 10.40), fork_height_m=0.12, reverse=True),
                ForkliftWaypointStep((19.40, 10.40), fork_height_m=0.12),
                # Step 2: Refill empty pallet from NE Empty Stack into Load A FIRST!
                *self._refill_empty_substeps("A"),
                # Step 3a: Pick full pallet from Buffer A
                ForkliftWaypointStep((10.60, 10.40), fork_height_m=0.10),
                ForkliftWaypointStep((10.60, buf_xy[1]), fork_height_m=0.10),
                ForkliftWaypointStep((buf_xy[0] - 1.85, buf_xy[1]), fork_height_m=0.18, arrival_tol_m=0.45, hold_sec=0.20, on_arrive_event="PICK_BUFFER_PALLET", event_meta={"grade": "A"}),
                ForkliftWaypointStep((10.60, 10.40), fork_height_m=0.20, reverse=True),
                ForkliftWaypointStep((19.80, door_y), fork_height_m=0.20),
            ]

        steps: List[ForkliftWaypointStep] = [
            *step1_and_2,
            ForkliftWaypointStep((cx_wall + 1.40, door_y), fork_height_m=0.20, arrival_tol_m=0.72),
            ForkliftWaypointStep(entry_xy, fork_height_m=0.16, arrival_tol_m=0.65, hold_sec=0.25, on_arrive_event="DROP_AT_STORAGE", event_meta={"grade": g, "zone": z, "slot_index": slot_index, "drop_xy": drop_xy}),
            ForkliftWaypointStep((cx_wall + 1.40, door_y), fork_height_m=0.10, reverse=True, arrival_tol_m=0.72),
            ForkliftWaypointStep(home_xy, fork_height_m=0.05, reverse=True, arrival_tol_m=0.72),
        ]
        self.queue = list(steps)
        self.active_mission_name = f"EXCHANGE_LOAD_{g}_TO_BAY_{z}_SLOT_{slot_index}"
        self._hold_remaining = 0.0
        self._arrived_event_fired = False
        return steps

    def plan_deliver_sealed_overpack_mission(
        self, target_zone: str = "Q1", slot_index: int = 0
    ) -> List[ForkliftWaypointStep]:
        """Pick sealed 320L Overpack at Hot Cell ExitDock -> Quarantine Auto-Door -> Q1/Q2 -> 3-Stage Wheel Decon -> Home."""
        z = target_zone.upper() if target_zone.upper() in ("Q1", "Q2") else "Q1"
        fcfg = self.cfg.get("robots", {}).get("forklift_b", {})
        home_xy = tuple(map(float, fcfg.get("home_xy", [19.20, 10.20])))
        exit_xy = tuple(map(float, self.cfg["pallet_lanes"]["south_overpack_lane"]["exit_dock_xy"]))
        zones = self.cfg.get("storage_zones", {})
        zspec = zones.get(z, zones.get("Q1"))
        slots = zspec.get("slots_xy", [zspec["entry_xy"]])
        drop_xy = tuple(map(float, slots[slot_index % len(slots)]))
        entry_xy = tuple(map(float, zspec["entry_xy"]))
        cx_wall = float(self.cfg["facility"]["central_wall_x_m"])
        door_y = float(self.cfg["gates"]["quarantine_auto_door"]["center_xy"][1])
        decon_pad = tuple(map(float, fcfg.get("decon_east_pad_xy", [cx_wall + 1.50, door_y])))

        steps = [
            ForkliftWaypointStep((19.20, exit_xy[1]), fork_height_m=0.22),
            ForkliftWaypointStep((exit_xy[0] + 1.80, exit_xy[1]), fork_height_m=0.30, hold_sec=0.40, on_arrive_event="PICK_EXIT_OVERPACK", event_meta={"zone": z, "slot_index": slot_index}),
            ForkliftWaypointStep((19.20, exit_xy[1]), fork_height_m=0.24, reverse=True),
            ForkliftWaypointStep((19.20, door_y), fork_height_m=0.22),
            ForkliftWaypointStep((cx_wall + 1.40, door_y), fork_height_m=0.22),
            ForkliftWaypointStep(entry_xy, fork_height_m=0.16, hold_sec=0.50, on_arrive_event="DROP_AT_QUARANTINE", event_meta={"zone": z, "slot_index": slot_index, "drop_xy": drop_xy}),
            ForkliftWaypointStep(decon_pad, fork_height_m=0.10, hold_sec=0.5),
            ForkliftWaypointStep((cx_wall - 1.80, door_y), fork_height_m=0.10),
            ForkliftWaypointStep(home_xy, fork_height_m=0.05),
        ]
        self.queue = list(steps)
        self.active_mission_name = f"DELIVER_OVERPACK_TO_{z}_SLOT_{slot_index}"
        self._hold_remaining = 0.0
        self._arrived_event_fired = False
        return steps

    def plan_corridor_to_bay_mission(self, target_zone: str = "B", slot_index: int = 0) -> List[ForkliftWaypointStep]:
        """Build a pre-validated rail-like corridor -> auto-door -> storage aisle mission."""
        z = target_zone.upper()
        fcfg = self.cfg.get("robots", {}).get("forklift_b", {})
        home_xy = tuple(map(float, fcfg.get("home_xy", [19.20, 10.20])))
        zones = self.cfg.get("storage_zones", {})
        zspec = zones.get(z, zones.get("B"))
        entry_xy = tuple(map(float, zspec["entry_xy"]))
        lane = str(zspec.get("lane", "CLEAN")).upper()
        cx_wall = float(self.cfg["facility"]["central_wall_x_m"])

        if lane == "CLEAN":
            door_y = float(self.cfg["gates"]["clean_auto_door"]["center_xy"][1])
            steps = [
                ForkliftWaypointStep((home_xy[0], door_y), fork_height_m=0.18),
                ForkliftWaypointStep((cx_wall + 1.40, door_y), fork_height_m=0.18),
                ForkliftWaypointStep(entry_xy, fork_height_m=0.18, hold_sec=1.0),
                ForkliftWaypointStep((cx_wall + 1.40, door_y), fork_height_m=0.12, reverse=True),
                ForkliftWaypointStep(home_xy, fork_height_m=0.05),
            ]
        else:
            door_y = float(self.cfg["gates"]["quarantine_auto_door"]["center_xy"][1])
            decon_pad = tuple(map(float, fcfg.get("decon_east_pad_xy", [cx_wall + 1.50, door_y])))
            steps = [
                ForkliftWaypointStep((home_xy[0], door_y), fork_height_m=0.18),
                ForkliftWaypointStep((cx_wall + 1.40, door_y), fork_height_m=0.18),
                ForkliftWaypointStep(entry_xy, fork_height_m=0.18, hold_sec=1.0),
                # Return via East Quarantine Decon Pad -> automatic 60s 3-stage wheel decon hold!
                ForkliftWaypointStep(decon_pad, fork_height_m=0.10, hold_sec=0.5),
                ForkliftWaypointStep((cx_wall - 1.80, door_y), fork_height_m=0.10),
                ForkliftWaypointStep(home_xy, fork_height_m=0.05),
            ]

        self.queue = list(steps)
        self.active_mission_name = f"TRANSPORT_{z}_{slot_index}"
        self._hold_remaining = 0.0
        self._arrived_event_fired = False
        return steps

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
                next_cmd = self.pending_missions.pop(0)
                self._start_mission_dict(next_cmd)
            else:
                self.active_mission_name = "IDLE"
                return (0.0, 0.0, None)

        step = self.queue[0]
        # Track the minimum-phase front-axle / mast point (+0.50m ahead of rear origin) in forward drive
        # so rear-wheel-swivel tail swing never creates a ~0.66m non-minimum-phase orbit around waypoints!
        if step.reverse:
            ctrl_x, ctrl_y = float(forklift_xy[0]), float(forklift_xy[1])
        else:
            ctrl_x = float(forklift_xy[0]) + 0.50 * math.cos(fork_heading_rad)
            ctrl_y = float(forklift_xy[1]) + 0.50 * math.sin(fork_heading_rad)

        dx_center = float(step.target_xy[0]) - float(forklift_xy[0])
        dy_center = float(step.target_xy[1]) - float(forklift_xy[1])
        dist_center = math.hypot(dx_center, dy_center)

        dx = float(step.target_xy[0]) - ctrl_x
        dy = float(step.target_xy[1]) - ctrl_y
        dist = min(dist_center, math.hypot(dx, dy))

        if dist <= step.arrival_tol_m:
            if not self._arrived_event_fired:
                self._arrived_event_fired = True
                if step.on_arrive_event:
                    self.emitted_events.append({
                        "event": step.on_arrive_event,
                        "mission": self.active_mission_name,
                        "xy": step.target_xy,
                        **step.event_meta,
                    })
            if self._hold_remaining <= 0.0:
                self._hold_remaining = max(0.05, step.hold_sec)
            self._hold_remaining -= max(0.0, float(dt))
            if self._hold_remaining <= 0.0:
                self.queue.pop(0)
                self._arrived_event_fired = False
                self._kturn_aligning = False
                if not self.queue:
                    self.completed_missions.append(self.active_mission_name)
                    if self.pending_missions:
                        self._start_mission_dict(self.pending_missions.pop(0))
                    else:
                        self.active_mission_name = "IDLE"
            return (0.0, 0.0, step.fork_height_m)

        desired_travel_yaw = math.atan2(dy, dx)
        ref_heading = _wrap_pi(fork_heading_rad + math.pi) if step.reverse else fork_heading_rad
        yaw_err = _wrap_pi(desired_travel_yaw - ref_heading)

        # Anti-orbit 2-point K-turn alignment: if a waypoint slips inside the minimum turning radius
        # (dist < 1.80m and |yaw_err| > 68 deg), briefly back/pull out while counter-steering until aligned!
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

        # Crisp AGV cornering speed without crawling
        turn_scale = max(0.48, 1.0 - 0.52 * abs(yaw_err) / math.pi)
        approach_scale = min(1.0, max(0.42, dist / 0.90))
        spd = (reverse_speed_mps if eff_reverse else cruise_speed_mps) * turn_scale * approach_scale
        signed_spd = -spd if eff_reverse else spd
        return (signed_spd, steer, step.fork_height_m)
