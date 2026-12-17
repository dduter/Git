"""Industrial & Nuclear Safety Supervisor for Forklift B (ABB Flexley Stack AMR F702).

100% CPU import-safe deterministic safety engine enforcing:
1. ABB Flexley Stack AMR F702 Manufacturer Envelope (ISO 22915):
   - Rated load 2,000 kg, mast option 4.0 m, residual capacity curve [(4.5m, 2000kg), (6.0m, 1183kg), (8.5m, 564kg)]
   - Vehicle mass 2,500 kg, hydraulic lift effort 24,525 N (rated x 1.25 safety factor)
   - Photoelectric fork-tip insertion interlock (`insert_dist <= insert_max_dist`) + stationary lift rule (`speed <= 0.08 m/s`)
2. ISO 3691-4 Driverless Industrial Truck Dynamic Speed & Stability Envelope:
   - Loaded drum transport speed clamp (`<= 0.50 m/s` forward, `<= 0.30 m/s` reverse) & loaded anti-rollover steering clamp
     (lateral acceleration `v^2 * tan(steer) / L <= 0.5 m/s^2`)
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

from dataclasses import dataclass, field, replace
from datetime import datetime, timezone
import json
import math
import sys
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

_SCENE_DIR = Path(__file__).resolve().parents[1] / "scene"
if str(_SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(_SCENE_DIR))

from facility.layout_spec import STORAGE_BOLLARD_RADIUS_M, storage_door_bollards  # noqa: E402

from .forklift_clearance import CLEARANCE_MIN_M, ClearanceMap  # noqa: E402


FORKLIFT_USD_REL_PATH = "/Isaac/Robots/IsaacSim/ForkliftC/forklift_c.usd"
DEFAULT_FORKLIFT_PRIM_PATH = "/World/Robots/ForkliftB"


def _wrap_pi(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def _wrap_deg(angle_deg: float) -> float:
    return math.degrees(_wrap_pi(math.radians(angle_deg)))


def fork_heading_to_usd_yaw_deg(fork_heading_deg: float) -> float:
    """ForkliftC's fork-forward axis is local +X, matching the world yaw convention."""
    return _wrap_deg(float(fork_heading_deg))


def usd_yaw_to_fork_heading_rad(usd_yaw_rad: float) -> float:
    """Convert ForkliftC USD Z-yaw to REP-103 fork-forward world heading."""
    return _wrap_pi(float(usd_yaw_rad))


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
    lift_rate_mps: float = 0.15          # [한글] 0.10 -> 0.15 (들어올림·내림을 1.5배). 실제 속도는 여기에 speed_scale 을 곱한 값
    # [한글] 주행·승강 속도 배율. 1.0 = 규격값. AMR 접근 감속(amr_warning_mps)에는 곱하지 않는다.
    speed_scale: float = 1.0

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

    # Centre-to-centre tolerance: the 1x1 dock stops 0.16 m short of centre,
    # while the wider 2x2 deck allows slightly more error around its centre.
    insert_max_dist_1x1_m: float = 0.28
    insert_max_dist_2x2_m: float = 0.32
    stationary_lift_max_speed_mps: float = 0.08
    loaded_mass_threshold_kg: float = 50.0

    # Drive & steering dynamics
    forward_wheel_sign: float = -1.0
    wheel_cmd_max_radps: float = 30.0
    speed_gain: float = 2.0
    drive_wheel_radius_m: float = 0.10
    wheel_accel_max_radps2: float = 8.0
    wheel_decel_max_radps2: float = 12.0
    steer_max_rad: float = 0.85
    # [한글] 적재 코너 넘어짐 방지: 실제 속도 v 와 조향으로 생기는 횡가속도 v^2 * tan(steer) / L 이 이 값을 넘지 않게 조향을 줄인다.
    #        예전 규칙(실제 속도 0.25 m/s 를 넘으면 조향 0.35 rad)은 적재 직진 속도 1.4 m/s 에서는 횡가속도 약 0.5 m/s^2 로
    #        이 규칙과 같지만, 0.3~0.7 m/s 처럼 느린 호에서도 조향을 막아 적재 호를 0.18 m/s 로 기게 만들었다.
    loaded_lateral_accel_max_mps2: float = 0.50
    # [한글] 횡가속도 계산에 쓰는 유효 축거: Isaac 실측 호 반경 2.26 m @ 0.55 rad 에 맞춘 값 (2.26 x tan 0.55).
    #        기구학 축거 1.652 m 보다 작아 같은 조향에서 곡률을 더 크게(안전 쪽으로) 본다.
    loaded_corner_wheelbase_m: float = 1.386
    static_friction: float = 0.85
    dynamic_friction: float = 0.75

    # Door & workcell interlock geometry
    # [한글] 문 열기 요청 범위 3.40 -> 5.00 m, 닫는 기준 3.95 -> 5.55 m (열기 범위보다 바깥이라 열었다 닫았다 하지 않는다).
    #        칸 하차 뒤 후진 호 시작점(문에서 최대 4.9 m)에서 서 있는 동안 문이 열리고 격리 쪽은 바퀴 제염이 시작된다.
    door_open_approach_x_m: float = 5.00
    door_close_clear_x_m: float = 5.55
    door_corridor_half_y_m: float = 1.85
    # [한글] 문 열기 요청(격리 쪽은 바퀴 제염 시작)을 거는 문 중심선 기준 y 범위. 정지 판단(1.85)보다 넓게 잡아,
    #        칸 하차 뒤 문 쪽으로 도는 후진 호를 시작하기 전(서 있는 자리)에서 문이 열리고 제염이 끝나게 한다.
    #        호 도중에 서면 다시 출발할 때 조향이 0부터 올라가는 동안 호에서 밀려 문 기둥에 가까워진다 (Isaac 확인: Q1-0).
    door_open_request_half_y_m: float = 3.20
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
    block_h_m: float = 0.124
    deck_h_m: float = 0.026
    world_xyz: Tuple[float, float, float] = (0.0, 0.0, 0.0)


@dataclass
class PalletEngagementState:
    nearest_pallet_id: Optional[str] = None
    insert_dist_m: float = 999.0
    insert_threshold_m: float = ForkliftSafetySpec.insert_max_dist_1x1_m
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
        self.wheel_velocity_state: float = 0.0
        self.steer_state: float = 0.0
        self.lift_target_m: float = 0.0
        self.last_engagement = PalletEngagementState()
        self.last_active_flags: List[str] = []
        self._logged_flags: set[str] = set()

    def set_estop(self, active: bool, position_xy: Tuple[float, float] = (0.0, 0.0)) -> None:
        prev = self.estop_latched
        self.estop_latched = bool(active)
        if self.estop_latched:
            self.wheel_mag_state = 0.0
            self.wheel_velocity_state = 0.0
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

        # The rig supplies the centre of the fork pair in lift_link_xy.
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
            and dy_clean <= self.spec.door_open_request_half_y_m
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
            if dx_clean >= self.spec.door_close_clear_x_m or dy_clean > (self.spec.door_open_request_half_y_m + 0.45):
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
            and dy_quar <= self.spec.door_open_request_half_y_m
        ):
            exiting_quarantine = (x >= cx_quar) or self.contaminated_wheels
            if exiting_quarantine:
                if quar_door is not None and not quar_door.is_open:
                    door_ctrl.request_open("quarantine_auto_door", "forklift_b", from_quarantine=True)
                if quar_door is not None and quar_door.decon_timer_remaining > 0.0:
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
                elif quar_door is not None and quar_door.open_fraction < 0.85:
                    must_hold = True
                    flags.append("WAIT_QUARANTINE_DOOR_OPENING")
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
                and (dx_quar >= self.spec.door_close_clear_x_m or dy_quar > (self.spec.door_open_request_half_y_m + 0.45))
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
        measured_forward_speed_mps: Optional[float] = None,
        door_approach_linear_mps: Optional[float] = None,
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
            forklift_xy, fork_heading_rad,
            requested_linear_mps if door_approach_linear_mps is None else door_approach_linear_mps,
            door_ctrl, allowed_gate,
        )
        flags.extend(door_flags)
        if must_hold_door:
            protective_stop = True

        # 1. Global / Local Latching E-Stop (ISO 3691-4 / ISO 13850):
        #    Brake wheels to 0.0 m/s AND freeze hydraulic lift in place (NEVER drop suspended radioactive drums!)
        if self.estop_latched:
            flags.append("GLOBAL_ESTOP_ACTIVE")
            self.wheel_mag_state = 0.0
            self.wheel_velocity_state = 0.0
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
            max_step = self.spec.lift_rate_mps * self.spec.speed_scale * dt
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

        speed_cap = min(speed_cap * self.spec.speed_scale, amr_speed_cap)

        if protective_stop or abs(requested_linear_mps) < self.spec.spec_speed_min_mps:
            target_speed_mag = 0.0
            self.wheel_mag_state = 0.0
            self.wheel_velocity_state = 0.0
            wheel_vel = 0.0
            signed_target_mps = 0.0
        else:
            target_speed_mag = min(abs(float(requested_linear_mps)), speed_cap)
            signed_target_mps = target_speed_mag if forward_req else -target_speed_mag
            # Wheel drives take rad/s; body feedback is m/s. Use a wheel-radius
            # feedforward and bounded feedback so a blocked wheel cannot wind up.
            measured_forward = (
                float(measured_forward_speed_mps)
                if measured_forward_speed_mps is not None
                else float(measured_speed_mps) * (1.0 if forward_req else -1.0)
            )
            radius = max(0.01, self.spec.drive_wheel_radius_m)
            correction = max(-2.0, min(2.0, self.spec.speed_gain * (signed_target_mps - measured_forward) / radius))
            desired_wheel = self.spec.forward_wheel_sign * (signed_target_mps / radius + correction)
            desired_wheel = max(-self.spec.wheel_cmd_max_radps, min(self.spec.wheel_cmd_max_radps, desired_wheel))
            reversing = self.wheel_velocity_state * desired_wheel < 0.0
            rate = self.spec.wheel_decel_max_radps2 if reversing else self.spec.wheel_accel_max_radps2
            delta = max(-rate * dt, min(rate * dt, desired_wheel - self.wheel_velocity_state))
            self.wheel_velocity_state += delta
            wheel_vel = self.wheel_velocity_state
            self.wheel_mag_state = abs(wheel_vel)

        # Anti-rollover cornering clamp + smooth steering slew-rate limit to eliminate motion jitter
        steer_cap = self.spec.steer_max_rad
        if is_loaded:
            # [한글] 넘어짐은 실제 속도로 정해진다: 배속을 곱하지 않는다 (예전: 0.25 x 8 = 2.0 m/s 라 8배속에서 제한이 꺼졌다).
            #        횡가속도 v^2 * tan(steer) / L <= loaded_lateral_accel_max_mps2 가 되는 조향까지 허용한다.
            v_sq = float(measured_speed_mps) ** 2
            if v_sq > 1e-6:
                steer_cap = min(steer_cap, math.atan(
                    self.spec.loaded_corner_wheelbase_m * self.spec.loaded_lateral_accel_max_mps2 / v_sq))
        raw_steer = max(-steer_cap, min(steer_cap, float(requested_steer_rad)))
        max_dsteer = 4.0 * dt
        self.steer_state = max(-steer_cap, min(steer_cap, self.steer_state + max(-max_dsteer, min(max_dsteer, raw_steer - self.steer_state))))
        safe_steer = self.steer_state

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



# Pallet pocket docking geometry (NVIDIA ForkliftC 4-wheel Ackermann, measured in GPU sim)
FORKLIFT_WHEELBASE_M: float = 1.652       # front-to-rear axle distance
FORKLIFT_REAR_OVERHANG_M: float = 1.87    # measured ForkliftC counterweight rear extent behind origin
FORKLIFT_FRONT_OVERHANG_M: float = 1.87   # measured ForkliftC fork tip extent ahead of origin
LOAD_PICK_STANDOFF_M: float = 1.49       # [한글] Load A/B 팔레트(1.36 m, 고정)를 집을 때 원점 -> 팔레트 중심. 반입 라인(forklift_cell.py)의 minjin 실측 1.49 와 같다. 기본 1.44 는 1.30 m 팔레트용이라 6 cm 모자라 도킹이 끝나지 않았다 (Isaac Load A 에서 1.506 m 에 멈춤). 시설 전체 FORK_CENTER_FROM_ORIGIN_M 은 그대로
LOAD_DOCK_EXIT_LEN_M: float = 2.50       # [한글] Load A/B 에서 팔레트를 든 뒤 돌기 전까지 곧게 후진하는 거리 (ARM #1 펜스 출입구)
FORKLIFT_HALF_WIDTH_M: float = 0.69       # measured ForkliftC half-width (1.364 m full width + margin)
OVERPACK_TRAVEL_FRONT_M: float = 2.06    # [한글] 원점에서 실은 1.14 m 팔레트 먼 쪽 끝까지 (가운데 1.46 + 반 폭 0.57 + 여유 0.03)
PORTAL_LOOKAHEAD_M: float = 0.20
PORTAL_MARGIN_M: float = 0.06
CLEARANCE_STALL_SEC: float = 3.0           # guarded this long without net travel raises a fault
CLEARANCE_PROGRESS_M: float = 0.15
CLEARANCE_ALIGNMENT_PROGRESS_RAD: float = math.radians(5.0)
KTURN_LEG_MAX_M: float = 1.80             # [한글] 방향 맞추기 한 번에 움직이는 최대 길이 (최대 조향에서 약 31 deg 회전)
KTURN_LEG_MIN_M: float = 0.30
KTURN_LEG_DOCK_MAX_M: float = 0.90        # [한글] 팔레트 진입선(정밀 도킹) 앞에서는 짧게: 길게 돌면 진입선 좌우 오차가 커져 재시도가 생긴다
ARC_RADIUS_MEASURED_M: float = 2.26        # [한글] Isaac 에서 잰 최대 조향 전진 호 반경 (ForkliftC, 0.55 rad)
DOOR_ADJACENT_ARC_M: float = 2.50          # [한글] 칸 진입 호 시작점이 문 바깥 면에서 이보다 가까우면 하차 뒤 동쪽으로 돌아 문을 직선으로 지난다
CLEAN_DOOR_LINE_OFFSET_M: float = 0.20    # [한글] 청정문 통과선을 문 중심(y)보다 북쪽으로 0.2 m: 칸 x-2.69 에서 꺾을 때 문틀과의 틈이 0.23 -> 0.43 m
KTURN_COAST_MARGIN_M: float = 0.12        # [한글] 명령을 멈춘 뒤에도 차가 더 미끄러지는 거리(속도 지연)만큼 여유를 더 둔다
PALLET_CARRY_FRONT_M: float = 2.15        # [한글] 2x2 팔레트를 포크 끝까지 꽂아 들었을 때 원점에서 팔레트 먼 쪽 끝까지
# [한글] 출고 도크에서 들 때와 격리칸에 내려놓을 때 원점에서 오버팩 팔레트 가운데까지. 오버팩은 포크에 고정(kinematic)된 채
#        옮겨지므로 두 값이 같아야 격리칸 가운데에 놓인다. 예전 1.60 은 포크가 0.16 m 덜 들어가 포크 끝이 팔레트 반대편에
#        못 미쳤다 (2026-12-17). 1.44 (포크 가운데 = 팔레트 가운데) 면 운전석 앞면 (원점 앞 0.821 m) 과 팔레트 (반 폭 0.57)
#        사이가 5 cm 뿐이라 정지 오차를 생각해 1.46 (포크 가운데가 팔레트 가운데에서 2 cm 앞, 운전석과 7 cm).
OVERPACK_DOCK_STANDOFF_M: float = 1.46
# [한글] 오버팩 배송: 두 호(남향 후진 호, 동향 전진 호)가 끝나 격리문 통과선에 서는 점이 격리문 가운데에서 이만큼은 떨어져 있어야 함
#        (출고 도크 15.65 시설에서 Isaac 으로 확인한 거리 27.60 - 23.77). 출고 도크에서 곧게 후진하는 거리는 최소 OVERPACK_DOCK_MIN_BACK_M
OVERPACK_DOOR_ARC_CLEAR_M: float = 3.83
OVERPACK_DOCK_MIN_BACK_M: float = 0.60
# [한글] Load 가 차서 싣기 전의 오버팩 임무를 미룰 때: 지게차 원점이 출고 도크 가운데에서 이 거리 안이면 미루지 않고 오버팩을 끝까지 나름
# [한글] Load 는 오버팩 임무를 지게차가 출발하기 전 (임무 시작 자리에서 이만큼 안) 에만 가로챈다. 출발한 뒤 가로채면 오버팩 도크로 가는
#        길 (동쪽 호 -> 남쪽 -> 서쪽 도크 진입) 어디서든 돌아 나오다 QUARANTINE_CLEARANCE_BLOCKED 로 막혔다 (기구학 시험: 시작 자리에서만
#        통과, 예전 기준 "도크에서 4.5 m 밖" 은 6.8 m 도크 진입 K턴 중에 가로채 Isaac 에서 멈춤, 2026-12-17). 출발했으면 오버팩을 끝까지 나름
OVERPACK_PREEMPT_MAX_TRAVEL_M: float = 0.30
OVERPACK_FRONT_KTURN_LEAD_M: float = 2.50    # [한글] 격리 앞줄: K턴 시작점이 통로보다 남쪽이면 그 앞을 이만큼 정동향 직선으로 들어감
OVERPACK_FRONT_KTURN_SHORT_M: float = 0.30  # [한글] 격리 앞줄: 들어가는 K턴이 끝나는 점을 내려놓을 자리보다 이만큼 앞 (곧게 마저 들어감)
FORK_CENTER_FROM_ORIGIN_M: float = 1.44   # forklift origin -> fork-pair centre (pallet centre when fully inserted)
# [한글] 배속(speed_scale)을 올려도 실제 차가 낼 수 있는 제동·조향 한계는 그대로다 (forklift_rig.py AckermannController 값).
#        계획기는 이 한계 안에서만 속도를 올린다: 남은 거리에서 설 수 있는 속도, 제동거리만큼 앞을 보는 충돌 검사.
DRIVE_ACCEL_MPS2: float = 0.50            # [한글] forklift_rig.py AckermannController(max_acceleration=0.50) 와 같아야 한다
BRAKE_PLAN_DECEL_MPS2: float = 0.40       # [한글] 계획에 쓰는 감속도: 실제 0.50 에서 20 % 여유
STEER_RATE_RADPS: float = 1.50            # [한글] forklift_rig.py AckermannController(max_steering_angle_velocity=1.50) 와 같아야 한다
# [한글] 적재 상태 최대 조향 호 속도. 감시기는 횡가속도 0.5 m/s^2 까지 조향을 허용한다: 최대 조향 0.55 rad 는 실제 속도
#        1.06 m/s 까지 그대로 쓸 수 있어, 0.70 m/s 로 달리다 속도가 튀어도 호 반경이 커지지 않는다 (횡가속도 0.22 m/s^2).
#        예전 0.18 m/s 는 '실제 속도 0.25 m/s 초과 시 조향 0.35 rad' 규칙 때문에 둔 값이라 문 앞 코너·Load 후진 호가 기어갔다.
LOADED_CORNER_SPEED_MPS: float = 0.70


def _footprint_box_clearance(
    origin: Tuple[float, float], c: float, s: float, front: float, box: Tuple[float, float, float, float],
) -> Tuple[float, float]:
    """Separating-axis gap and a signed tie-breaker for overlapping footprints."""
    x0, x1, y0, y1 = box
    half_l = (front + FORKLIFT_REAR_OVERHANG_M) / 2.0
    half_w = FORKLIFT_HALF_WIDTH_M
    mid = (front - FORKLIFT_REAR_OVERHANG_M) / 2.0
    dx = origin[0] + mid * c - (x0 + x1) / 2.0
    dy = origin[1] + mid * s - (y0 + y1) / 2.0
    rx, ry = (x1 - x0) / 2.0, (y1 - y0) / 2.0
    gaps = (
        abs(dx) - (rx + half_l * abs(c) + half_w * abs(s)),
        abs(dy) - (ry + half_l * abs(s) + half_w * abs(c)),
        abs(dx * c + dy * s) - (half_l + rx * abs(c) + ry * abs(s)),
        abs(dy * c - dx * s) - (half_w + rx * abs(s) + ry * abs(c)),
    )
    gap = max(gaps)
    return gap, sum(gaps) if gap < 0.0 else 0.0


def _footprint_post_clearance(
    origin: Tuple[float, float], c: float, s: float, front: float, post: Tuple[float, float],
) -> float:
    """Signed distance from the post centre to the chassis rectangle."""
    dx, dy = post[0] - origin[0], post[1] - origin[1]
    along, across = dx * c + dy * s, -dx * s + dy * c
    edge_x = max(-FORKLIFT_REAR_OVERHANG_M - along, along - front)
    edge_y = abs(across) - FORKLIFT_HALF_WIDTH_M
    return math.hypot(max(edge_x, 0.0), max(edge_y, 0.0)) + min(max(edge_x, edge_y), 0.0)


def fork_center_xy(origin_xy: Tuple[float, float], heading_rad: float) -> Tuple[float, float]:
    """World XY of the fork-pair centre, the reference point of the insertion sensor."""
    return (
        float(origin_xy[0]) + FORK_CENTER_FROM_ORIGIN_M * math.cos(heading_rad),
        float(origin_xy[1]) + FORK_CENTER_FROM_ORIGIN_M * math.sin(heading_rad),
    )


DOCK_STAGE_LEN_M: float = 2.00            # straight-line run-in on the pocket axis before the forks enter
DOCK_ALIGN_TOL_DEG: float = 5.0           # fork axis vs pocket axis tolerance on arrival (retry otherwise)
DOCK_LATERAL_TOL_M: float = 0.12          # fork centre lateral offset tolerance
PALLET_DOCK_TOL_DEG: float = 1.5          # [한글] 팔레트 집기(포크를 구멍에 넣음) 각도 허용
STORAGE_DROP_TOL_DEG: float = DOCK_ALIGN_TOL_DEG  # [한글] 저장 칸 내려놓기 각도 허용 (5 deg). 내려놓기는 칸 중심에 놓이므로 1.5 deg 는 과했고,
                                                  #        92.8 deg 로 들어와 재시도(후진 -> 제염 대기 -> 재진입)가 났다
OVERPACK_DOCK_TOL_DEG: float = 2.5        # [한글] 출고 도크 진입은 좁은 1x1 팔레트라 재시도 여유를 둔다
# [한글] 팔레트 진입선 확정 지점: 포크 끝이 팔레트 앞면에 닿기(남은 거리 약 1.2 m) 전에 옆 오차·각도를 확인한다.
#        K턴 정렬 중 차가 옆으로 밀려 45 cm 벗어난 채 들어가다 포크 옆면이 팔레트 다리에 박혀 멈춘 적이 있다.
#        벗어나 있으면 진입선을 따라 DOCK_RUNIN_BACKOUT_EXTRA_M 만큼 더 뒤로 빠졌다가 다시 들어간다.
DOCK_RUNIN_COMMIT_M: float = 1.60
DOCK_RUNIN_COMMIT_TOL_DEG: float = 4.0
DOCK_RUNIN_BACKOUT_EXTRA_M: float = 1.00
DOCK_RUNIN_MAX_RETRIES: int = 3
DOCK_RUNIN_STALL_SEC: float = 5.0          # [한글] 진입 중 이 시간 동안 2 cm 도 못 가면 (박힘) 빠졌다가 다시 진입
STORAGE_CARRY_CENTER_M: float = 1.49      # [한글] 내려놓을 때 지게차 원점 -> 팔레트 중심 (측정값)
STACK_CARRY_H_M: float = 1.45             # [한글] 2층 적재: 위 팔레트 바닥이 아래 드럼 윗면(0.31 + 0.884 = 1.194 m)보다 약 0.16 m 위
STACK_RELEASE_H_M: float = 1.30           # [한글] 2층 내려놓기: 포크 진입 높이(0.10) + 1.194 m -> 팔레트 바닥이 아래 드럼 윗면에 얹힘
STACK_LIFT_SETTLE_SEC: float = 0.3         # [한글] 2층 적재: 포크가 목표 높이에 닿은 뒤 더 기다리는 시간 (높이 도달은 wait_fork 가 확인한다. 예전 20 s 는 상승을 기다리던 값이라 도달 뒤에도 서 있었다)
STACK_RELEASE_SETTLE_SEC: float = 1.5      # [한글] 2층 내려놓기: 팔레트가 드럼 위에 얹힌 뒤 안정되기를 기다리는 시간 (예전 4 s)
FORK_HEIGHT_FAULT_GRACE_SEC: float = 3.0   # [한글] 보통 정지 스텝에서 포크가 높이에 못 닿았을 때 오류를 내기까지 (hold 이후)
FORK_WAIT_FAULT_GRACE_SEC: float = 25.0    # [한글] wait_fork 스텝은 올리는 시간이 hold 에 포함되지 않으므로 넉넉하게 (옛 hold 20 s + 3 s 와 같은 총 대기)
STACK_RUNIN_M: float = 1.60               # [한글] 올린 채 천천히 진입하는 직선 거리
STACK_ALIGN_RUN_MIN_M: float = 3.30       # [한글] 2층 들어올림 지점까지 곧게 들어가며 옆 오차를 바로잡는 최소 직선 (뒷줄은 호 끝에서 3.9 m 라 그대로)
FORK_ENTRY_H_2X2_M: float = 0.10          # 2x2 pallet pocket entry height (minjin value)
FORK_CARRY_H_2X2_M: float = 0.30          # lifts the pallet 0.20 m clear of the floor for travel (minjin value)
# [한글] 0.124 였을 때는 ForkliftC 포크를 끝까지 내려도 윗면(0.142 m)이 포크 구멍 윗면보다 높아 바닥(격리 칸)에
#        내려놓을 수 없었다 (포크에 걸린 채 끌려 나옴: Isaac에서 확인). 포크 구멍을 0.20 m로 높인다.
OVERPACK_POCKET_TOP_M: float = 0.286      # [한글] 높이 0.31 m (A/B 팔레트와 같음) 1x1 오버팩 팔레트 PalletDeck 충돌체 아랫면 (0.310 - 0.024 = 0.286 m, mockup_pallet_factory.py)
OVERPACK_RELEASE_CLEAR_M: float = 0.04    # [한글] 바닥에 내려놓을 때 포크 윗면을 구멍 윗면보다 이만큼 더 내린다
FORK_TOP_ABOVE_LIFT_ORIGIN_M: float = 0.142  # measured ForkliftC horizontal tine top at zero lift
FORK_TOP_ABOVE_LIFT_ORIGIN_F702_M: float = 0.233  # measured ForkliftB (ABB F702) fork collision mesh at zero lift (lift_collision.json)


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
    # [한글] 직선 스텝 시작 시 제자리 K턴 정렬 허용 각도(deg). None이면 기존값(2.5, precise_dock은 10).
    #        저장 칸 이탈 후 후진 원호로 방향을 대부분 돌려 놓은 직선 스텝에 크게 줘서 K턴을 없앤다 (직선 추종이 나머지를 보정).
    align_tol_deg: Optional[float] = None
    # [한글] 원호 회전 스텝: target_xy는 무시하고, 조향을 끝까지 꺾은 채(reverse면 후진) 포크 방향이
    #        이 각도(deg, +-turn_tol_deg)가 될 때까지 돈다. 회전 반경이 일정해 벽 여유를 미리 계산할 수 있다.
    turn_to_heading_deg: Optional[float] = None
    turn_tol_deg: float = 3.0
    # [한글] 도킹 도착 판정 각도(deg). None이면 DOCK_ALIGN_TOL_DEG(5). 2x2 팔레트 집기·저장 칸 내려놓기는 좁게 줘서
    #        벽과 삐뚤게 놓지 않게 한다 (넘으면 축을 따라 후진해 다시 진입, 최대 2회).
    dock_tol_deg: Optional[float] = None
    # [한글] 도킹 카메라 보정 여부. 정해진 자리의 2x2 팔레트·저장 칸은 끈다 (카메라 추정이 3 deg까지 틀려 삐뚤게 집음).
    vision_correct: bool = True
    # [한글] 정지 작업에서 포크가 목표 높이에 실제로 도달할 때까지 기다린다 (2층 적재처럼 크게 올리고 내릴 때).
    wait_fork: bool = False


DOCK_VISION_TRUST_M = 0.04     # [한글] 이보다 큰 도킹 비전 좌우 보정은 적용하지 않는다
LOAD_PALLET_ACTIONS = ("DIRECT_TO_STORAGE", "LOAD_TO_STORAGE", "EXCHANGE_CLEAN_PALLET", "EXCHANGE_AND_DELIVER")
OVERPACK_DELIVERY_ACTIONS = ("DELIVER_SEALED_OVERPACK", "TRANSPORT_OVERPACK")


class ForkliftAutonomousPlanner:
    """Command-driven pallet transport, empty-pallet refill, & overpack delivery planner for Forklift B."""

    def __init__(self, facility_cfg: Dict):
        self.cfg = facility_cfg
        self._quarantine_bollards = tuple(
            xy for _, xy in storage_door_bollards(facility_cfg, "quarantine_auto_door")
        )
        facility = facility_cfg["facility"]
        door = facility_cfg["gates"]["quarantine_auto_door"]
        door_x, door_y = map(float, door["center_xy"])
        half_w, half_t = float(door["width_m"]) / 2.0, float(facility["central_wall_thickness_m"]) / 2.0
        # Central-wall jambs either side of the opening as (x0, x1, y0, y1).
        self._quarantine_jambs = (
            (door_x - half_t, door_x + half_t, door_y - half_w - 3.0, door_y - half_w),
            (door_x - half_t, door_x + half_t, door_y + half_w, door_y + half_w + 3.0),
        )
        self._south_wall_face_y = float(facility["bounds_m"]["y_min"]) + float(facility["shielding_wall_thickness_m"])
        self._carrying_overpack = False
        self._carrying_pallet = False
        # [한글] 모든 벽·문 기둥·ARM #1 받침대·롤러 베드·팔레트와의 여유거리 검사 (이미 놓인 팔레트는 이벤트로 갱신)
        self.clearance = ClearanceMap(facility_cfg, rear_m=FORKLIFT_REAR_OVERHANG_M, half_width_m=FORKLIFT_HALF_WIDTH_M)
        self._kturn_leg_len: float = 0.60
        self.queue: List[ForkliftWaypointStep] = []
        self.pending_missions: List[Dict] = []
        # [한글] 마지막 오버팩 이후 옮긴 Load 등급. A, B 를 한 번씩 옮겼으면 출구 도크 오버팩 차례다 (overpack_turn)
        self._loads_since_overpack: set = set()
        self.emitted_events: List[Dict] = []
        self.completed_missions: List[str] = []
        self.dock_alignment_log: List[Dict] = []
        self.active_mission_name: str = "IDLE"
        self.active_mission_spec: Dict = {}
        self._hold_remaining: float = 0.0
        self._guard_progress: Optional[Tuple[bool, float]] = None
        self._guard_stall_sec: float = 0.0
        self._guard_blocked: bool = False
        self.blocked_approach_linear_mps: Optional[float] = None
        self._arrived_event_fired: bool = False
        self._kturn_aligning: bool = False
        self._line_phase: str = "ALIGN"
        self._kturn_leg_dir: int = 1
        self._kturn_leg_start: Optional[Tuple[float, float]] = None
        self._kturn_stall_sec: float = 0.0
        self.speed_scale: float = 1.0
        # [한글] 짐을 든 호 상한 · K턴 배속 상한 (반입 라인은 forklift.yaml nav.forklift_b 로 바꿈)
        self.loaded_corner_speed_mps: float = LOADED_CORNER_SPEED_MPS
        self.kturn_boost_max: float = 1.8
        self.turn_slow_deg: float = 10.0   # [한글] 호 끝 이 각도 안에서는 배속 없이 (1배속) 돈다
        self._last_heading_rad: float = math.pi / 2.0
        self._last_xy: Tuple[float, float] = self._home_xy()
        self._dock_retries: int = 0
        self._dock_vision_applied: bool = False
        self._arrival_check: Dict = {}
        self._runin_committed: bool = False
        self._runin_best_srem: Optional[float] = None
        self._runin_stall_sec: float = 0.0
        self._last_cmd_moving: bool = False
        self.fork_top_at_zero_m = FORK_TOP_ABOVE_LIFT_ORIGIN_M
        self.lift_joint_lower_m = -math.inf
        self.dock_fault = ""

        self._last_cmd_steer: float = 0.0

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
        self._guard_progress = None
        self._guard_stall_sec = 0.0
        self._guard_blocked = False
        self.blocked_approach_linear_mps = None
        self._arrived_event_fired = False
        self._kturn_aligning = False
        self._line_phase = "ALIGN"
        self._kturn_leg_dir = 1
        self._kturn_leg_start = None
        self._kturn_stall_sec = 0.0
        self._dock_vision_applied = False
        self._arrival_check = {}
        self._runin_committed = False
        self._runin_best_srem = None
        self._runin_stall_sec = 0.0

    def should_request_dock_vision(
        self,
        forklift_xy: Tuple[float, float],
        *,
        trigger_dist_m: float = 1.60,
    ) -> bool:
        """Return True when the active step is a forward docking run-in within `trigger_dist_m`."""
        if not self.queue or self._dock_vision_applied:
            return False
        step = self.queue[0]
        if (step.line_origin_xy is None or step.reverse or step.stationary or step.dock_heading_deg is None
                or not step.vision_correct):
            return False
        return math.dist(forklift_xy, step.target_xy) <= float(trigger_dist_m)

    def mark_dock_vision_attempted(self) -> None:
        """[한글] 현재 도킹 스텝의 비전 캡처는 1회만 (결과가 없어도). 다음 스텝에서 _reset_step_state로 다시 허용된다."""
        self._dock_vision_applied = True

    def apply_dock_vision_offset(
        self,
        dx_local_m: float,
        dy_local_m: float,
        dyaw_rad: float = 0.0,
        *,
        max_offset_m: float = 0.08,
        max_yaw_rad: float = 0.04,
    ) -> bool:
        """Apply a bounded On-Demand vision alignment offset to the active docking target."""
        if not self.queue or self._dock_vision_applied:
            return False
        step = self.queue[0]
        if (step.line_origin_xy is None or step.reverse or step.stationary or step.dock_heading_deg is None
                or not step.vision_correct):
            return False

        # [한글] 카메라 추정은 밝은 픽셀 중심을 쓰는 단순한 방식이다. 크게 벗어난 값은 오검출로 보고 버린다
        #        (8 cm 옮긴 정지 지점에서 포크가 받침 블록에 걸려 멈춤: Isaac에서 확인)
        if abs(float(dy_local_m)) > DOCK_VISION_TRUST_M + 1e-9:
            self._dock_vision_applied = True
            return False
        dx_c = max(-float(max_offset_m), min(float(max_offset_m), float(dx_local_m)))
        dy_c = max(-float(max_offset_m), min(float(max_offset_m), float(dy_local_m)))
        dyaw_c = max(-float(max_yaw_rad), min(float(max_yaw_rad), float(dyaw_rad)))

        h_rad = math.radians(float(step.dock_heading_deg))
        ux, uy = math.cos(h_rad), math.sin(h_rad)
        # Fork-local (+X forward, +Y left) -> world (dx_w, dy_w)
        dx_w = dx_c * ux - dy_c * uy
        dy_w = dx_c * uy + dy_c * ux

        old_stop = step.target_xy
        new_stop = (float(old_stop[0]) + dx_w, float(old_stop[1]) + dy_w)
        new_heading_deg = float(step.dock_heading_deg) + math.degrees(dyaw_c)
        self.queue[0] = replace(step, target_xy=new_stop, dock_heading_deg=new_heading_deg)

        if len(self.queue) > 1 and self.queue[1].stationary and self.queue[1].target_xy == old_stop:
            self.queue[1] = replace(self.queue[1], target_xy=new_stop)
        if len(self.queue) > 2 and self.queue[2].reverse and self.queue[2].line_origin_xy == old_stop:
            self.queue[2] = replace(self.queue[2], line_origin_xy=new_stop)

        self._dock_vision_applied = True
        self.dock_alignment_log.append(
            {
                "mission": self.active_mission_name,
                "vision_offset_local": (dx_c, dy_c, dyaw_c),
                "adjusted_stop_xy": new_stop,
            }
        )
        return True

    def pop_events(self) -> List[Dict]:
        ev = list(self.emitted_events)
        self.emitted_events.clear()
        return ev

    def enqueue_mission_dict(self, cmd: Dict) -> Dict:
        """Queue full Load A/B pallets ahead of waiting overpacks without interrupting a live move."""
        action = str(cmd.get("action", "TRANSPORT")).upper()
        if action == "CANCEL":
            self.cancel()
            return {"ok": True, "status": "CANCELLED", "mission": "IDLE", "queued": 0}
        if action in LOAD_PALLET_ACTIONS and self._overpack_pickup_pending() and not self.overpack_turn:
            return self._preempt_overpack_for_load(cmd)
        if self.queue:
            # [한글] 우선순위는 Load A/B: 꽉 찬 팔레트 임무는 기다리는 오버팩 배송보다 앞에 선다
            #        (팔레트끼리는 들어온 순서. 오버팩을 아직 싣기 전이면 위에서 중단하고, 실은 뒤에는 끝까지 나른다)
            #        단, A 와 B 를 한 번씩 옮긴 뒤(overpack_turn)에는 오버팩 한 번이 먼저다 -> 뒤에 줄 선다
            if action in LOAD_PALLET_ACTIONS and not self.overpack_turn:
                insertion = next(
                    (i for i, waiting in enumerate(self.pending_missions)
                     if str(waiting.get("action", "")).upper() in OVERPACK_DELIVERY_ACTIONS),
                    len(self.pending_missions),
                )
                self.pending_missions.insert(insertion, dict(cmd))
            else:
                self.pending_missions.append(dict(cmd))
            return {"ok": True, "status": "QUEUED", "active_mission": self.active_mission_name, "queued": len(self.pending_missions)}
        steps = self._start_mission_dict(cmd)
        return {"ok": True, "status": "STARTED", "mission": self.active_mission_name, "waypoints": len(steps), "queued": len(self.pending_missions)}

    @property
    def overpack_turn(self) -> bool:
        """[한글] 마지막 오버팩 이후 Load A 와 B 를 한 번씩 옮겼으면 True: 출구 도크 오버팩 한 번을 Load 보다 먼저 나른다."""
        return {"A", "B"} <= self._loads_since_overpack

    def _next_pending(self) -> Dict:
        """[한글] 다음 임무: 보통은 들어온 순서. 오버팩 차례면 기다리는 오버팩 배송을 먼저 꺼낸다."""
        if self.overpack_turn:
            for i, waiting in enumerate(self.pending_missions):
                if str(waiting.get("action", "")).upper() in OVERPACK_DELIVERY_ACTIONS:
                    return self.pending_missions.pop(i)
        return self.pending_missions.pop(0)

    def _overpack_pickup_pending(self) -> bool:
        """[한글] 오버팩 배송 임무가 아직 출발 전인지 (Load 가 가로챌 수 있는지).
        임무 시작 자리에서 OVERPACK_PREEMPT_MAX_TRAVEL_M 넘게 움직였으면 False: 그때는 오버팩을 끝까지 나르고 Load 로 간다."""
        last, start = getattr(self, "_last_xy", None), getattr(self, "_mission_start_xy", None)
        if last is not None and start is not None and math.dist(last, start) > OVERPACK_PREEMPT_MAX_TRAVEL_M:
            return False
        return (
            bool(self.queue)
            and str(getattr(self, "active_mission_spec", {}).get("action", "")).upper() in OVERPACK_DELIVERY_ACTIONS
            and self.queue[0].on_arrive_event != "PICK_EXIT_OVERPACK"
            and any(step.on_arrive_event == "PICK_EXIT_OVERPACK" for step in self.queue)
        )

    def _preempt_overpack_for_load(self, cmd: Dict) -> Dict:
        """[한글] 싣기 전의 오버팩 임무를 미루고 대기 위치를 거쳐 꽉 찬 Load 팔레트로 간다."""
        step = self.queue[0]
        leave: List[ForkliftWaypointStep] = []
        if step.dock_heading_deg is not None and step.line_origin_xy is not None:
            # 팔레트로 진입하던 중이면 먼저 같은 직선으로 곧게 빠져나온다
            leave.append(ForkliftWaypointStep(step.line_origin_xy, fork_height_m=step.fork_height_m, reverse=True,
                                              arrival_tol_m=0.15, line_origin_xy=step.target_xy))
        self.pending_missions.insert(0, dict(self.active_mission_spec))
        self._start_mission_dict(cmd)
        home_x, home_y = self._home_xy()
        if self._last_xy[1] < home_y - 1.50:
            # 도크 근처에서 곧장 대기 위치로 돌면 차 뒤가 출고 도크 롤러 베드에 걸린다 -> 접근 지점까지 먼저 후진
            exit_y = float(self.cfg["pallet_lanes"]["south_overpack_lane"]["exit_dock_xy"][1])
            leave.append(ForkliftWaypointStep((home_x + 3.20, exit_y + 2.00), fork_height_m=FORK_ENTRY_H_2X2_M,
                                              reverse=math.cos(self._last_heading_rad) < 0.0, arrival_tol_m=0.45))
        # [한글] 대기 위치를 거치지 않는다: 중단한 자리(또는 도크 접근 지점)에서 곧장 Load 로 간다 (왔다 갔다 방지)
        self.queue[0:0] = leave
        return {"ok": True, "status": "PREEMPTED_OVERPACK", "mission": self.active_mission_name,
                "queued": len(self.pending_missions)}

    def _start_mission_dict(self, cmd: Dict) -> List[ForkliftWaypointStep]:
        action = str(cmd.get("action", "TRANSPORT")).upper()
        self.active_mission_spec = dict(cmd)
        if action in LOAD_PALLET_ACTIONS:
            # [한글] 버퍼 없이 Load A/B의 꽉 찬 팔레트를 바로 저장 칸으로 (예: LOAD_B -> A-2)
            dock = str(cmd.get("dock", cmd.get("source_dock", "LOAD_B"))).upper()
            grade = "B" if "B" in dock else "A"
            zone = str(cmd.get("target_zone", grade)).upper()
            slot_idx = int(cmd.get("target_slot", cmd.get("target_slot_index", 0)))
            return self.plan_direct_pallet_to_storage_mission(grade=grade, target_zone=zone, slot_index=slot_idx,
                                                              stack=bool(cmd.get("stack")), slot_xy=cmd.get("slot_xy"))
        if action in OVERPACK_DELIVERY_ACTIONS:
            zone = str(cmd.get("target_zone", "Q1")).upper()
            slot_idx = int(cmd.get("target_slot", cmd.get("target_slot_index", 0)))
            return self.plan_deliver_sealed_overpack_mission(target_zone=zone, slot_index=slot_idx, slot_xy=cmd.get("slot_xy"))
        zone = str(cmd.get("target_zone", "B")).upper()
        slot_idx = int(cmd.get("target_slot_index", cmd.get("target_slot", 0)))
        return self.plan_corridor_to_bay_mission(zone, slot_idx)

    def _set_mission(self, name: str, steps: List[ForkliftWaypointStep]) -> List[ForkliftWaypointStep]:
        self.queue = list(steps)
        self.active_mission_name = name
        self._mission_start_xy = getattr(self, "_last_xy", None)   # [한글] 임무를 받은 자리 (출발 전 가로채기 판단)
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

    def _storage_dock_runin(self, zone: str, slot_xy: Tuple[float, float], standoff_m: float = FORK_CENTER_FROM_ORIGIN_M) -> Tuple[float, float]:
        """Return `(stage_len_m, pre_align_m)` keeping ForkliftC's 1.87 m tail >= 0.30 m off the divider / outer wall."""
        fac = self.cfg["facility"]
        div_y = float(fac.get("storage_divider_y_m", 9.60))
        half_t = float(fac.get("storage_divider_thickness_m", 1.00)) / 2.0
        wall_face = (
            (div_y + half_t)
            if zone in ("A", "B")
            else (float(fac["bounds_m"]["y_min"]) + float(fac.get("shielding_wall_thickness_m", 0.8)))
        )
        stop_y = float(slot_xy[1]) - float(standoff_m)
        min_origin_y = wall_face + FORKLIFT_REAR_OVERHANG_M + 0.40
        avail = max(1.10, stop_y - min_origin_y)
        stage_len = min(2.00, avail)
        pre_align = max(0.0, min(0.85, avail - stage_len))
        return stage_len, pre_align

    def _storage_pre_align(self, zone: str, slot_xy: Tuple[float, float]) -> float:
        """Return pre-alignment extension while keeping ForkliftC's tail clear of the rear wall."""
        standoff = OVERPACK_DOCK_STANDOFF_M if zone in ("Q1", "Q2") else FORK_CENTER_FROM_ORIGIN_M
        _, pre_align = self._storage_dock_runin(zone, slot_xy, standoff)
        return pre_align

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
    ) -> List[ForkliftWaypointStep]:
        """Square-on pallet pocket docking: stage -> straight run-in (aligned) -> stationary lift/lower -> straight extraction."""
        overpack_dock = event in ("PICK_EXIT_OVERPACK", "DROP_AT_QUARANTINE")
        standoff_m = OVERPACK_DOCK_STANDOFF_M if overpack_dock else (LOAD_PICK_STANDOFF_M if event == "PICK_DOCK_PALLET" else FORK_CENTER_FROM_ORIGIN_M)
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
            ForkliftWaypointStep(pre, fork_height_m=travel_h, arrival_tol_m=0.22, hold_sec=0.05),
            ForkliftWaypointStep(
                stop, fork_height_m=travel_h, arrival_tol_m=0.03, hold_sec=0.20,
                line_origin_xy=pre, dock_heading_deg=float(heading_deg),
                precise_dock=overpack_dock,
                dock_tol_deg=(STORAGE_DROP_TOL_DEG if event == "DROP_AT_QUARANTINE"
                              else OVERPACK_DOCK_TOL_DEG if overpack_dock else PALLET_DOCK_TOL_DEG),
                vision_correct=event == "PICK_EXIT_OVERPACK",
            ),
        ]
        if pick:
            steps.append(ForkliftWaypointStep(stop, fork_height_m=carry_h, stationary=True, hold_sec=2.4,
                                              on_arrive_event=event, event_meta=m, event_at_end=overpack_dock))
            steps.append(ForkliftWaypointStep(stage, fork_height_m=carry_h, reverse=True, arrival_tol_m=0.10, line_origin_xy=stop))
        else:
            steps.append(
                ForkliftWaypointStep(stop, fork_height_m=release_h, stationary=True, hold_sec=2.6, on_arrive_event=event, event_meta=m, event_at_end=True)
            )
            steps.append(ForkliftWaypointStep(stage, fork_height_m=release_h, reverse=True, arrival_tol_m=0.10, line_origin_xy=stop))
        return steps

    # --------------------------------------------------------------------------------------------- mission plans
    @staticmethod
    def _min_turn_radius_m(max_steer_rad: float = 0.55) -> float:
        """[한글] 호 경로를 계획할 때 쓰는 반경. 기구학 값(1.652 / tan 0.55 = 2.69 m)이 아니라 Isaac 실측 전진 호 반경을 쓴다
        (전진 호 7개 측정 2.25~2.27 m). 2.69 m 로 계획하면 호가 칸 축보다 0.4 m 안쪽에서 끝나 문 기둥에 가까워졌다."""
        return ARC_RADIUS_MEASURED_M

    def _load_approach_arcs(self, load_xy: Tuple[float, float]) -> List[ForkliftWaypointStep]:
        """[한글] 대기 위치(북향)에서 Load 축으로 S자(왼쪽/오른쪽 호 각 1번, 반경 2.69 m)로 올라선다.
        점 -> 점 이동은 도착했을 때 방향이 틀어져 K턴·진입 재시도를 불렀다 (Load A: 도착 방향 129 deg).
        대기 위치 근처에서 북향으로 출발할 때만 쓰고, 그 밖(중단 후 재출발 등)은 기존 점 이동에 맡긴다."""
        hx, hy = self._home_xy()
        near_home = math.dist(self._last_xy, (hx, hy)) < 1.5 and abs(_wrap_pi(self._last_heading_rad - math.pi / 2.0)) < math.radians(25.0)
        if not near_home:
            return []
        rr = self._min_turn_radius_m()
        lateral = float(self._last_xy[0]) - float(load_xy[0])          # + 이면 Load 가 서쪽
        if abs(lateral) < 0.05:
            return []
        theta = math.acos(max(-1.0, 1.0 - min(abs(lateral), 2.0 * rr) / (2.0 * rr)))
        sgn = 1.0 if lateral > 0.0 else -1.0
        mid_heading = 90.0 + sgn * math.degrees(theta)
        return [
            ForkliftWaypointStep(self._last_xy, fork_height_m=FORK_ENTRY_H_2X2_M, turn_to_heading_deg=mid_heading, turn_tol_deg=1.0),
            ForkliftWaypointStep(self._last_xy, fork_height_m=FORK_ENTRY_H_2X2_M, turn_to_heading_deg=90.0, turn_tol_deg=1.0),
        ]

    def _exit_swings_east(self, slot_xy: Tuple[float, float]) -> bool:
        """[한글] 하차 뒤 후진 호를 동쪽(열린 공간)으로 돌고 문은 직선 전진으로 지날지.
        진입 호 시작점이 문 바깥 면에서 DOOR_ADJACENT_ARC_M 안이면(문 가까운 칸) 들어온 호를 그대로 거꾸로 돌 때
        호 끝이 문틀 사이에 걸린다. Isaac 에서는 후진 호가 계획보다 0.5 m 밀려 문 기둥과 0.15 m 미만이 되어 멈췄다 (Q1-0).
        단, 동쪽으로 돌 때 차 뒤가 순찰로봇 통로(에어락 서쪽 0.45 m)를 넘으면 쓰지 않는다."""
        cx = float(self.cfg["facility"]["central_wall_x_m"])
        face = cx + float(self.cfg["facility"].get("central_wall_thickness_m", 1.0)) / 2.0
        rr = self._min_turn_radius_m()
        near_door = (float(slot_xy[0]) - rr) - face < DOOR_ADJACENT_ARC_M
        airlock_x0 = float(self.cfg.get("enclosures", {}).get("patrol_airlock", {}).get("rect_xy", [39.22])[0])
        swing_east_x = float(slot_xy[0]) + rr + FORKLIFT_REAR_OVERHANG_M
        if airlock_x0 > float(slot_xy[0]):
            return near_door and swing_east_x + 0.15 <= airlock_x0 - 0.45
        return near_door

    def _door_line_y(self) -> float:
        return float(self.cfg["gates"]["clean_auto_door"]["center_xy"][1]) + CLEAN_DOOR_LINE_OFFSET_M

    def _clean_entry_arc_steps(self, slot_xy: Tuple[float, float]) -> List[ForkliftWaypointStep]:
        """[한글] 청정문을 지난 뒤 칸 x - R 지점에서 곧바로 왼쪽 호(R=2.69 m)로 북향이 되어 칸 축에 올라선다.
        제자리 K턴 없이 들어간다 (북쪽 +4 m 확장으로 호 끝(y≈18.5)에서 칸 정지점까지 직선 5 m 이상이 남는다)."""
        cx = float(self.cfg["facility"]["central_wall_x_m"])
        ly, rr = self._door_line_y(), self._min_turn_radius_m()
        pre = (cx - 3.60, ly)
        arc_start = (float(slot_xy[0]) - rr, ly)
        return [
            ForkliftWaypointStep(pre, fork_height_m=FORK_CARRY_H_2X2_M, arrival_tol_m=0.35),
            ForkliftWaypointStep(arc_start, fork_height_m=FORK_CARRY_H_2X2_M, arrival_tol_m=0.10, line_origin_xy=pre),
            ForkliftWaypointStep(arc_start, fork_height_m=FORK_CARRY_H_2X2_M, turn_to_heading_deg=90.0, turn_tol_deg=1.0),
        ]

    def _clean_door_out(self) -> List[ForkliftWaypointStep]:
        cx = float(self.cfg["facility"]["central_wall_x_m"])
        dy = float(self.cfg["gates"]["clean_auto_door"]["center_xy"][1])
        pre = (cx + 3.00, dy)
        post = (cx - 3.60, dy)
        return [
            ForkliftWaypointStep((cx + 4.50, dy), fork_height_m=0.10, arrival_tol_m=0.45),
            ForkliftWaypointStep(pre, fork_height_m=0.10, arrival_tol_m=0.35),
            ForkliftWaypointStep(post, fork_height_m=0.10, arrival_tol_m=0.25, line_origin_xy=pre),
        ]

    def _storage_drop_steps(self, slot_xy: Tuple[float, float], *, event: str, meta: Dict,
                            stack: bool = False) -> List[ForkliftWaypointStep]:
        """[한글] 저장 칸 내려놓기 (호 경로): 진입 호가 끝난 점(칸 x, 문 통과선 y + R)에서 칸 정지점까지 곧게 진입
        -> 정지 상태 하강 -> 들어온 길을 그대로 후진해 대기 위치로 (직선 후진 -> 후진 호 -> 문 통과선 -> 후진 호 -> 대기 위치).

        북쪽 4 m 확장 지도에서는 호 끝(y≈18.5)과 칸 정지점(y≈21.5~23.5) 사이에 직선이 3~5 m 남아 제자리 K턴이 필요 없다.
        """
        dy = float(self.cfg["gates"]["clean_auto_door"]["center_xy"][1])
        # [한글] 내려놓은 팔레트는 포크 중심(1.44 m)보다 0.05 m 더 앞에 놓인다 (Isaac 측정) -> 그만큼 덜 들어간다
        stop = (float(slot_xy[0]), float(slot_xy[1]) - STORAGE_CARRY_CENTER_M)
        rr = self._min_turn_radius_m()
        # [한글] 진입 호가 끝나는 점이 직선 진입선의 시작이다 (옛 K턴 방식은 문 높이 (칸 x, dy))
        origin = (float(slot_xy[0]), self._door_line_y() + rr)
        m = dict(meta)
        m.update({"pallet_xy": (float(slot_xy[0]), float(slot_xy[1])), "dock_heading_deg": 90.0})
        if stack:
            # [한글] 2층 적재: 아래 팔레트 앞 1.6 m에서 정지해 올림 -> 천천히 직선 진입 -> 정지 상태에서 내려놓음
            #        -> 직선 후진으로 포크를 뺀 뒤 정지 상태에서 포크를 내린다.
            pre = (stop[0], max(stop[1] - STACK_RUNIN_M, dy + 0.30))
            place = []
            if pre[1] - origin[1] < STACK_ALIGN_RUN_MIN_M:
                # [한글] 앞줄 2층: 진입 호 끝(origin)에서 들어올림 지점(pre)까지 직선이 1.8 m 뿐이다. Isaac 에서 호는 계획보다
                #        약 0.2 m 바깥·0.25 m 앞에서 끝나는데 (지게차 원점이 회전 중심 축보다 약 0.26 m 뒤), 1.8 m 로는 못 바로잡아
                #        진입 확인에서 두 번 뒤로 빠졌다 (2026-12-16, A 칸 2). 칸 축을 따라 먼저 곧게 후진해 직선을 늘린다.
                back = (origin[0], pre[1] - STACK_ALIGN_RUN_MIN_M)
                place.append(ForkliftWaypointStep(back, fork_height_m=FORK_CARRY_H_2X2_M, reverse=True, arrival_tol_m=0.10,
                                                  line_origin_xy=pre))
            place += [
                ForkliftWaypointStep(pre, fork_height_m=FORK_CARRY_H_2X2_M, arrival_tol_m=0.05, hold_sec=0.20,
                                     line_origin_xy=origin, dock_heading_deg=90.0, dock_tol_deg=STORAGE_DROP_TOL_DEG,
                                     vision_correct=False),
                ForkliftWaypointStep(pre, fork_height_m=STACK_CARRY_H_M, stationary=True, hold_sec=STACK_LIFT_SETTLE_SEC, wait_fork=True),
                ForkliftWaypointStep(stop, fork_height_m=STACK_CARRY_H_M, arrival_tol_m=0.03, hold_sec=0.20,
                                     line_origin_xy=pre, dock_heading_deg=90.0, dock_tol_deg=STORAGE_DROP_TOL_DEG,
                                     vision_correct=False, align_tol_deg=4.0),
                ForkliftWaypointStep(stop, fork_height_m=STACK_RELEASE_H_M, stationary=True, hold_sec=STACK_RELEASE_SETTLE_SEC,
                                     on_arrive_event=event, event_meta=m, event_at_end=True, wait_fork=True),
                ForkliftWaypointStep(pre, fork_height_m=STACK_RELEASE_H_M, reverse=True, arrival_tol_m=0.10,
                                     line_origin_xy=stop),
                ForkliftWaypointStep(pre, fork_height_m=FORK_ENTRY_H_2X2_M, stationary=True, hold_sec=STACK_LIFT_SETTLE_SEC, wait_fork=True),
            ]
        else:
            place = [
                ForkliftWaypointStep(stop, fork_height_m=FORK_CARRY_H_2X2_M, arrival_tol_m=0.03, hold_sec=0.20,
                                     line_origin_xy=origin, dock_heading_deg=90.0, dock_tol_deg=STORAGE_DROP_TOL_DEG,
                                     vision_correct=False),
                ForkliftWaypointStep(stop, fork_height_m=FORK_ENTRY_H_2X2_M, stationary=True, hold_sec=2.6,
                                     on_arrive_event=event, event_meta=m, event_at_end=True),
            ]
        # [한글] 하차 뒤: 들어온 길을 그대로 후진한다 (직선 후진 -> 후진 호로 동향 -> 문 통과선 후진 -> 후진 호로 북향 -> 대기 위치).
        #        전부 후진이라 하차 뒤 전진<->후진 전환이 없고, 대기 위치에는 북향으로 선다 (오버팩 임무의 출발 가정과 같다).
        ly = self._door_line_y()
        hx, hy = self._home_xy()
        door_exit = (hx + rr, ly)                       # 문 통과선에서 북향 호를 시작하는 점
        if self._exit_swings_east(slot_xy):
            # [한글] 문 가까운 칸: 직선 후진 -> 후진 호로 서향(차 뒤가 동쪽 빈 곳으로) -> 문 통과선을 직선 전진으로 문 통과
            #        -> 오른쪽 호로 북향 -> 대기 위치 축을 후진으로 내려와 북향으로 선다
            swing = (float(slot_xy[0]) + rr, ly)
            return place + [
                ForkliftWaypointStep(origin, fork_height_m=FORK_ENTRY_H_2X2_M, reverse=True, arrival_tol_m=0.10, line_origin_xy=stop),
                ForkliftWaypointStep(origin, fork_height_m=FORK_ENTRY_H_2X2_M, reverse=True, turn_to_heading_deg=180.0, turn_tol_deg=1.0),
                ForkliftWaypointStep(door_exit, fork_height_m=FORK_ENTRY_H_2X2_M, arrival_tol_m=0.15, line_origin_xy=swing),
                ForkliftWaypointStep(door_exit, fork_height_m=FORK_ENTRY_H_2X2_M, turn_to_heading_deg=90.0, turn_tol_deg=1.0),
                ForkliftWaypointStep((hx, hy), fork_height_m=0.05, reverse=True, arrival_tol_m=0.15, line_origin_xy=(hx, ly + rr)),
            ]
        return place + [
            ForkliftWaypointStep(origin, fork_height_m=FORK_ENTRY_H_2X2_M, reverse=True, arrival_tol_m=0.10, line_origin_xy=stop),
            ForkliftWaypointStep(origin, fork_height_m=FORK_ENTRY_H_2X2_M, reverse=True, turn_to_heading_deg=0.0, turn_tol_deg=1.0),
            ForkliftWaypointStep(door_exit, fork_height_m=FORK_ENTRY_H_2X2_M, reverse=True, arrival_tol_m=0.15,
                                 line_origin_xy=(float(slot_xy[0]) - rr, ly)),
            ForkliftWaypointStep(door_exit, fork_height_m=FORK_ENTRY_H_2X2_M, reverse=True, turn_to_heading_deg=90.0, turn_tol_deg=1.0),
            ForkliftWaypointStep((hx, hy), fork_height_m=0.05, reverse=True, arrival_tol_m=0.15, line_origin_xy=(hx, ly - rr)),
        ]

    def plan_direct_pallet_to_storage_mission(self, grade: str = "B", target_zone: str = "A", slot_index: int = 0,
                                              stack: bool = False, slot_xy=None) -> List[ForkliftWaypointStep]:
        """[한글] 버퍼 없는 직행 미션: Load A/B 꽉 찬 팔레트 -> 청정 자동문 -> 저장 칸(slot_index) -> 대기 위치.

        1) Load 정면 진입(정렬 +-5 deg / +-0.12 m, 최대 2회 재시도) -> 정지 상태 인양 2.4 s -> 직선 후진
           (Load B는 이어서 대기 위치까지 후진으로 복귀)
        2) 청정문 앞(중앙벽 -3.6 m)에서 정렬 -> 문 통과(+3.0 m)
        3) 저장 칸에 북쪽(90 deg)으로 정면 진입 -> 정지 상태 하강 2.6 s -> 직선 후진
        4) 청정문으로 나와 대기 위치로 복귀
        빈 팔레트 보충은 하지 않는다 (Load는 빈 채로 남고 안착 센서가 꺼져 로봇팔 #1이 그 Load에는 적재하지 않음).
        """
        g = "B" if grade.upper() == "B" else "A"
        z = target_zone.upper() if target_zone.upper() in ("A", "B") else g
        pz = self.cfg["pallet_zones"]
        load_xy = tuple(map(float, pz["load_b" if g == "B" else "load_a"]["center_xy"]))
        # [한글] slot_xy 를 주면 그 자리 (반입 라인의 저장 칸 장부가 고른 칸). 없으면 시설 설정의 slot_index 번째 칸
        slot_xy = (float(slot_xy[0]), float(slot_xy[1])) if slot_xy is not None else self._slot_xy(z, slot_index)

        steps: List[ForkliftWaypointStep] = []
        steps += self._load_approach_arcs(load_xy)
        # [한글] Load A, B 모두 남쪽(y-)에서 북쪽(y+)으로 정면 진입한다 (4방향 팔레트라 가능, L자 가이드는 북쪽에만 있음).
        #        Load A 는 본선 벨트가 바로 북쪽이라 서쪽 진입이 안 되고, Load B 도 같은 방향으로 맞춰 경로를 하나로 통일한다.
        #        집은 뒤 직선 후진 -> 후진 원호로 동쪽을 보게 돌려 청정문으로 간다.
        dock_heading = 90.0
        dock = self._dock_steps(
            load_xy, dock_heading, mode="PICK", event="PICK_DOCK_PALLET", meta={"grade": g},
            stage_len_m=2.10, pre_align_m=0.60,
        )
        # [한글] ARM #1 안전 펜스(출입구 = 뮤팅 라이트 커튼): 2.10 m 에서 돌기 시작하면 실은 팔레트 앞 끝이 아직 출입구 안이라
        #        도는 동안 펜스와의 여유가 0.15 m 한계에 닿아 멈춘다 (2026-12-16 실행). 팔레트가 펜스 선을 0.3 m 넘게 빠져나오도록
        #        2.50 m 까지 곧게 후진한 뒤 돈다 (후진 원호에서 펜스 여유 약 0.37 m).
        #        집은 뒤 직선 후진은 한 번에 2.50 m 를 간다 (예전: 2.10 m 에서 한 번 서고 0.40 m 를 더 후진해 느려 보였다).
        _, exit_a = self.dock_points(load_xy, dock_heading, LOAD_DOCK_EXIT_LEN_M, LOAD_PICK_STANDOFF_M)
        dock[-1].target_xy = exit_a
        steps += dock
        steps.append(ForkliftWaypointStep(exit_a, fork_height_m=FORK_CARRY_H_2X2_M, reverse=True, turn_to_heading_deg=0.0))
        steps += self._clean_entry_arc_steps(slot_xy)
        steps += self._storage_drop_steps(
            slot_xy, event="DROP_AT_STORAGE",
            meta={"grade": g, "zone": z, "slot_index": slot_index, "drop_xy": slot_xy, "stack": bool(stack)},
            stack=stack,
        )
        # [한글] 대기 위치 복귀까지 _storage_drop_steps 의 후진 스텝이 맡는다
        return self._set_mission(f"DIRECT_LOAD_{g}_TO_BAY_{z}_SLOT_{slot_index}", steps)

    def plan_deliver_sealed_overpack_mission(self, target_zone: str = "Q1", slot_index: int = 0,
                                             slot_xy=None) -> List[ForkliftWaypointStep]:
        """Sealed 320L overpack: ExitDock (square pick from East) -> Quarantine Auto-Door -> Q1/Q2 slot -> wheel decon -> Home.

        [한글] 호 경로 (반경 R=2.69 m, 전진<->후진 전환 5번 이하):
          대기(북향) -> 전진 호 3개(동 -> 남 -> 서)로 출고 도크 축(y=5.2)에 올라섬 -> 곧게 진입·인양 -> 직선 후진
          -> 후진 호로 남향 -> 남쪽으로 직진해 격리문 통과선(y=문 중심+0.2) -> 왼쪽 호로 동향 -> 문 통과
          -> 칸 x-R 에서 왼쪽 호로 북향 -> 곧게 진입·하차 -> 들어온 길을 그대로 후진해 문 밖으로
          -> 홀에서 전진 호로 북향 -> 대기 위치에 후진으로 복귀(북향).
        """
        z = target_zone.upper() if target_zone.upper() in ("Q1", "Q2") else "Q1"
        exit_xy = tuple(map(float, self.cfg["pallet_lanes"]["south_overpack_lane"]["exit_dock_xy"]))
        slot_xy = (float(slot_xy[0]), float(slot_xy[1])) if slot_xy is not None else self._slot_xy(z, slot_index)
        door_y = float(self.cfg["gates"]["quarantine_auto_door"]["center_xy"][1])
        pocket_top_z = float(self.cfg["pallet_lanes"]["pallet_surface_z_m"]) + OVERPACK_POCKET_TOP_M
        entry_h = pocket_top_z - self.fork_top_at_zero_m - 0.035
        carry_h = pocket_top_z - self.fork_top_at_zero_m + 0.065
        drop_h = max(self.lift_joint_lower_m, OVERPACK_POCKET_TOP_M - OVERPACK_RELEASE_CLEAR_M - self.fork_top_at_zero_m)
        q_stage_len, _ = self._storage_dock_runin(z, slot_xy, OVERPACK_DOCK_STANDOFF_M)
        rr = self._min_turn_radius_m()
        hx, hy = self._home_xy()
        lane_y = door_y + CLEAN_DOOR_LINE_OFFSET_M               # 격리문 통과선 (문 중심보다 북쪽 0.2 m)
        dock_steps = self._dock_steps(
            exit_xy, 180.0, mode="PICK", event="PICK_EXIT_OVERPACK", meta={"zone": z, "slot_index": slot_index},
            entry_h=entry_h, carry_h=carry_h, stage_len_m=2.00, pre_align_m=0.0,
        )
        stage_xy = dock_steps[0].target_xy                       # 출고 도크 앞 2 m 지점 (x = 도크 + 3.6)

        def turn(at, deg, h, reverse=False, tol=1.0):
            return ForkliftWaypointStep(at, fork_height_m=h, reverse=reverse, turn_to_heading_deg=float(deg), turn_tol_deg=tol)

        # ---- 1) 출고 도크 접근
        near_home = (math.dist(self._last_xy, (hx, hy)) < 1.5
                     and abs(_wrap_pi(self._last_heading_rad - math.pi / 2.0)) < math.radians(25.0))
        if near_home:
            loop_x = hx + 2.0 * rr
            steps = [
                turn((hx, hy), 0.0, entry_h),                    # 오른쪽 호: 북 -> 동
                turn((hx, hy), -90.0, entry_h),                  # 오른쪽 호: 동 -> 남
                ForkliftWaypointStep((loop_x, exit_xy[1] + rr), fork_height_m=entry_h, arrival_tol_m=0.20,
                                     line_origin_xy=(loop_x, hy)),
                turn((loop_x, exit_xy[1] + rr), 180.0, entry_h),  # 오른쪽 호: 남 -> 서 (도크 축 y=5.2 에 올라섬)
            ]
        else:
            # 대기 위치가 아닌 곳(중단 후 재출발 등)에서는 기존 점 이동: 북향이면 후진으로, 아니면 전진으로 접근 지점에 간다
            approach_xy = (hx + 2.60, exit_xy[1] + 2.00)
            steps = [ForkliftWaypointStep(approach_xy, fork_height_m=entry_h, reverse=math.sin(self._last_heading_rad) > 0.0,
                                          arrival_tol_m=0.35)]
        # [한글] 도크에서 곧게 후진해 남향 후진 호를 시작하는 점. 두 호를 지나면 x 가 2R 늘어 격리문 통과선에 서는데,
        #        그 점이 격리문에서 OVERPACK_DOOR_ARC_CLEAR_M 보다 가까우면 돌면서 실은 오버팩 앞이 문 기둥에 닿는다
        #        (main 시설은 핫셀이 동쪽으로 1.3 m 커져 출고 도크가 16.95 로 옮겨짐, 2026-12-17). 그만큼 덜 후진한다.
        door_x = float(self.cfg["gates"]["quarantine_auto_door"]["center_xy"][0])
        stop_x = dock_steps[2].target_xy[0]
        back_x = min(stage_xy[0], door_x - OVERPACK_DOOR_ARC_CLEAR_M - 2.0 * rr)
        back_x = max(back_x, stop_x + OVERPACK_DOCK_MIN_BACK_M)
        back_xy = (back_x, stage_xy[1])
        dock_steps[-1].target_xy = back_xy
        steps += [
            ForkliftWaypointStep(stage_xy, fork_height_m=entry_h, arrival_tol_m=0.22),
            *dock_steps[1:],                                     # 직선 진입 -> 인양 -> 직선 후진
        ]
        # ---- 2) 도크에서 격리문 통과선으로: 후진 호로 남향 -> 직진 -> 왼쪽 호로 동향
        south_x, south_y = back_xy[0] + rr, back_xy[1] + rr
        steps += [
            turn(back_xy, -90.0, carry_h, reverse=True),
            ForkliftWaypointStep((south_x, lane_y + rr), fork_height_m=carry_h, arrival_tol_m=0.20, line_origin_xy=(south_x, south_y)),
            turn((south_x, lane_y + rr), 0.0, carry_h),
        ]
        # ---- 3) 격리문을 지나 칸 x-R 에서 왼쪽 호로 북향 -> 곧게 진입·하차
        sx = float(slot_xy[0])
        stop_y = float(slot_xy[1]) - OVERPACK_DOCK_STANDOFF_M
        # [한글] 앞줄 (y 6.2): 통로에서 한 호로 돌면 호 끝 (통로 + R) 이 내려놓을 자리보다 북쪽이고, 내려놓은 뒤 한 호로 돌아 나오면
        #        차 뒤 (1.87 m) 가 남벽에 0.15 m 안으로 붙는다. 그래서 두 번 꺾는다 (K턴): 들어갈 때는 칸 동쪽에서 후진 호 (동향 -> 북동)
        #        + 전진 호 (북동 -> 북향), 나올 때는 그 반대 (후진 호 북향 -> 북동, 전진 호 북동 -> 동향) 로 통로에 서서 문까지 후진.
        #        예전에는 앞줄에서 호 끝 (북쪽) 으로 "후진" 하라고 해서, 남쪽을 보도록 돌아선 뒤 방금 놓은 오버팩 쪽으로 후진하다
        #        막혔다 (2026-12-17 Isaac Q1 칸 3).
        front = stop_y < lane_y + rr - 0.05

        if front:
            k_end = (sx, stop_y - OVERPACK_FRONT_KTURN_SHORT_M)       # 마지막 호 끝 (북향): 내려놓을 자리 바로 앞
            in_legs = self._front_kturn_legs(k_end, 90.0, rr, (south_x + rr, lane_y), carrying=True, exit=False)
            # [한글] K턴 시작점은 통로 (lane_y) 보다 남쪽일 수 있다 (Q2 칸 3 은 1.2 m). 통로에서 대각선으로 바로 가면
            #        남쪽을 본 채 (-5 deg) 첫 호를 시작해 호 끝이 동쪽으로 밀리고 (Isaac 0.4 m, 2026-12-17 B16 정렬 실패),
            #        그래서 시작점 앞 OVERPACK_FRONT_KTURN_LEAD_M 은 정동향 직선으로 들어간다.
            kx, ky = in_legs[0][0]
            if abs(ky - lane_y) > 0.05:
                lead = (kx - OVERPACK_FRONT_KTURN_LEAD_M, ky)
                steps.append(ForkliftWaypointStep(lead, fork_height_m=carry_h, arrival_tol_m=0.20,
                                                  line_origin_xy=(south_x + rr, lane_y)))
                steps.append(ForkliftWaypointStep(in_legs[0][0], fork_height_m=carry_h, arrival_tol_m=0.10, line_origin_xy=lead))
            else:
                steps.append(ForkliftWaypointStep(in_legs[0][0], fork_height_m=carry_h, arrival_tol_m=0.10,
                                                  line_origin_xy=(south_x + rr, lane_y)))
            steps += [turn(p0, h1, carry_h, reverse=rev) for p0, h1, rev in in_legs]
            arc_start, arc_end = (sx - rr, lane_y), k_end
        else:
            arc_start = (sx - rr, lane_y)
            arc_end = (sx, lane_y + rr)
            steps += [
                ForkliftWaypointStep(arc_start, fork_height_m=carry_h, arrival_tol_m=0.10, line_origin_xy=(south_x + rr, lane_y)),
                turn(arc_start, 90.0, carry_h),
            ]
        steps += self._dock_steps(
            slot_xy, 90.0, mode="DROP", event="DROP_AT_QUARANTINE", meta={"zone": z, "slot_index": slot_index, "drop_xy": slot_xy},
            entry_h=entry_h, carry_h=carry_h, floor_h=drop_h, pre_align_m=0.0, stage_len_m=q_stage_len,
        )[1:3]
        stop_xy = steps[-1].target_xy
        door_exit = (hx + rr, lane_y)
        if front:
            # ---- 4c) 앞줄: 제자리에서 포크를 들고 -> 후진 호 (북향 -> 북동) -> 전진 호 (북동 -> 동향) -> 통로를 따라 문 밖까지 후진
            out_legs, e_end = self._front_kturn_legs(stop_xy, 90.0, rr, door_exit, carrying=False, exit=True)
            steps.append(ForkliftWaypointStep(stop_xy, fork_height_m=0.10, stationary=True, hold_sec=1.5))
            steps += [turn(p0, h1, 0.10, reverse=rev) for p0, h1, rev in out_legs]
            steps.append(ForkliftWaypointStep(door_exit, fork_height_m=0.10, reverse=True, arrival_tol_m=0.15, line_origin_xy=e_end,
                                              hold_sec=0.5))
            return self._finish_overpack_return(steps, door_exit, hx, hy, rr, z, slot_index, turn)
        steps += [
            ForkliftWaypointStep(arc_end, fork_height_m=0.10, reverse=True, arrival_tol_m=0.10, line_origin_xy=stop_xy),
            # 내려놓을 때 포크를 바닥까지 내리므로, 돌기 전에 제자리에서 들어 올린다 (포크가 끌린 채 돌면 바퀴가 헛돈다)
            ForkliftWaypointStep(arc_end, fork_height_m=0.10, stationary=True, hold_sec=1.5),
        ]
        if self._exit_swings_east(slot_xy):
            # ---- 4a) 문 가까운 칸(Q1): 후진 호로 서향(차 뒤가 동쪽 빈 곳으로) -> 통과선을 직선 전진으로 격리문 통과(바퀴 제염)
            #          -> 오른쪽 호로 북향 -> 대기 위치까지 전진 (북향 도착)
            swing = (float(slot_xy[0]) + rr, lane_y)
            steps += [
                turn(arc_end, 180.0, 0.10, reverse=True),
                ForkliftWaypointStep(door_exit, fork_height_m=0.10, arrival_tol_m=0.15, line_origin_xy=swing, hold_sec=0.5),
                turn(door_exit, 90.0, 0.10),
                ForkliftWaypointStep((hx, hy), fork_height_m=0.05, arrival_tol_m=0.15, line_origin_xy=(hx, lane_y + rr)),
            ]
            return self._set_mission(f"DELIVER_OVERPACK_TO_{z}_SLOT_{slot_index}", steps)
        # ---- 4b) 문에서 먼 칸(Q2): 들어온 길을 그대로 후진해 문 밖으로 (동쪽으로 돌면 순찰로봇 통로를 침범한다)
        steps += [
            turn(arc_end, 0.0, 0.10, reverse=True),
            ForkliftWaypointStep(door_exit, fork_height_m=0.10, reverse=True, arrival_tol_m=0.15, line_origin_xy=arc_start, hold_sec=0.5),
        ]
        return self._finish_overpack_return(steps, door_exit, hx, hy, rr, z, slot_index, turn)

    @staticmethod
    def _arc_to(p: Tuple[float, float], h0: float, h1: float, r: float) -> Tuple[float, float]:
        """[한글] p 에서 방향 h0 -> h1 (도) 를 부호 있는 반경 r (= 진행 거리 / 회전각: 전진 CCW · 후진 CW 는 +R) 로 돈 끝점."""
        a0, a1 = math.radians(h0), math.radians(h1)
        return (p[0] + r * (math.sin(a1) - math.sin(a0)), p[1] - r * (math.cos(a1) - math.cos(a0)))

    def _front_kturn_legs(self, pose_xy, heading_deg: float, rr: float, lane_pt, *, carrying: bool, exit: bool):
        """[한글] 격리 앞줄 K턴 (최대 조향 호 2 ~ 3 번). 몇 가지 꺾는 각도 중 휩쓰는 자리와 장애물 사이가 가장 넉넉한 것을 고른다
        (동벽에 가까운 Q2 칸 3 은 칸 동쪽에서 돌 수 없어 통로 남쪽에서 거의 한 호로 듦).
        들어갈 때 (exit=False): pose_xy (북향) 에서 끝나는 [(시작점, 목표 방향, 후진?)...], 시작점은 동향.
        나올 때 (exit=True): pose_xy (북향) 에서 시작해 동향으로 끝남 -> ([(시작점, 목표 방향, 후진?)...], 끝점)."""
        h = float(heading_deg)
        if exit:   # 후진 CW h -> c, 전진 CW c -> d, 후진 CW d -> 0
            cands = [(45.0, 0.0), (45.0, 25.0), (55.0, 30.0), (65.0, 45.0), (75.0, 60.0), (80.0, 70.0), (85.0, 80.0)]
        else:      # 전진 CCW 0 -> a, 후진 CCW a -> b, 전진 CCW b -> h
            cands = [(0.0, 45.0), (25.0, 45.0), (30.0, 55.0), (45.0, 65.0), (60.0, 75.0), (70.0, 80.0), (80.0, 85.0)]
        best = None
        saved = self._carrying_overpack
        self._carrying_overpack = carrying
        try:
            for p1, p2 in cands:
                if exit:
                    seq = [(h, p1, True), (p1, p2, False), (p2, 0.0, True)]
                    pts, cur = [], tuple(pose_xy)
                    for h0, h1, rev in seq:
                        if abs(h1 - h0) < 1e-6:
                            continue
                        pts.append((cur, h0, h1, rev))
                        cur = self._arc_to(cur, h0, h1, rr if rev else -rr)
                    legs, end = [(p0, h1, rev) for p0, h0, h1, rev in pts], cur
                    path_line = (end, lane_pt)
                else:
                    seq = [(0.0, p1, False), (p1, p2, True), (p2, h, False)]
                    pts, cur = [], tuple(pose_xy)
                    for h0, h1, rev in reversed(seq):                  # 끝에서 거꾸로
                        if abs(h1 - h0) < 1e-6:
                            continue
                        start = self._arc_to(cur, h1, h0, -rr if rev else rr)
                        pts.insert(0, (start, h0, h1, rev))
                        cur = start
                    legs, end = [(p0, h1, rev) for p0, h0, h1, rev in pts], None
                    path_line = (lane_pt, cur)
                worst = self._sweep_gap(pts, rr, path_line, reverse_line=exit)
                if best is None or worst > best[0] + 1e-6:          # 가장 넉넉한 것 (Isaac 에서는 조향이 늦게 들어 호가 계획보다 밀림)
                    best = (worst, legs, end)
        finally:
            self._carrying_overpack = saved
        _, legs, end = best
        return (legs, end) if exit else legs

    def _sweep_gap(self, arcs, rr: float, line, reverse_line: bool = False) -> float:
        """[한글] 호들 (시작점, h0, h1, 후진?) 과 직선 line (a -> b) 을 0.1 m 마다 따라가며 장애물과의 가장 작은 틈."""
        worst = math.inf
        for p0, h0, h1, rev in arcs:
            n = max(2, int(abs(math.radians(h1 - h0)) * rr / 0.10) + 1)
            for i in range(n + 1):
                hi = h0 + (h1 - h0) * i / n
                xy = self._arc_to(p0, h0, hi, rr if (h1 > h0) != rev else -rr)
                worst = min(worst, self.clearance_gap(xy, math.radians(hi))[0])
        (ax, ay), (bx, by) = line
        seg = math.hypot(bx - ax, by - ay)
        hd = math.atan2(by - ay, bx - ax) + (math.pi if reverse_line else 0.0)   # 후진으로 따라가면 차는 반대를 봄
        if arcs and seg > 1e-6:
            # 직선 구간은 호에 붙은 쪽 3 m 만 본다 (나머지는 원래 통로)
            near_b = not arcs or line[1] == arcs[0][0]
            for i in range(31):
                t = i * 0.10 / seg
                if t > 1.0:
                    break
                px, py = (bx - (bx - ax) * t, by - (by - ay) * t) if near_b else (ax + (bx - ax) * t, ay + (by - ay) * t)
                worst = min(worst, self.clearance_gap((px, py), hd)[0])
        return worst

    def _finish_overpack_return(self, steps, door_exit, hx, hy, rr, z, slot_index, turn) -> List[ForkliftWaypointStep]:
        """[한글] 격리문 밖 (door_exit, 동향) 에서 대기 위치로 (북향 도착)."""
        # ---- 5) 홀에서 전진 호로 북향 -> S자로 대기 위치 축에 맞춘 뒤 후진으로 복귀 (북향 도착)
        ax, ay = door_exit[0] + rr, door_exit[1] + rr             # 왼쪽 호 끝 (북향)
        lateral = ax - hx
        theta = math.acos(max(-1.0, 1.0 - min(abs(lateral), 2.0 * rr) / (2.0 * rr)))
        mid = 90.0 + math.degrees(theta)
        steps += [turn(door_exit, 90.0, 0.10)]
        y_end = ay
        if abs(lateral) > 0.05:
            steps += [turn((ax, ay), mid, 0.10), turn((ax, ay), 90.0, 0.10)]
            y_end = ay + 2.0 * rr * math.sin(theta)
        steps += [ForkliftWaypointStep((hx, hy), fork_height_m=0.05, reverse=True, arrival_tol_m=0.15, line_origin_xy=(hx, y_end))]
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
            west = (cx - 3.00, door_y)
            inspection = (entry_xy[0], door_y)
            steps = [
                # Back south out of the north-facing home pose (R_min=2.69m cannot U-turn forward at y=10.2)
                ForkliftWaypointStep(west, fork_height_m=0.18, reverse=True, arrival_tol_m=0.35),
                ForkliftWaypointStep(inspection, fork_height_m=0.18, line_origin_xy=west, hold_sec=1.0),
                # Back out along the entry line; there is no room to turn around inside.
                ForkliftWaypointStep(decon_pad, fork_height_m=0.10, reverse=True, line_origin_xy=inspection, hold_sec=0.5),
                # Turning for home any closer to the doorway swings into its posts.
                ForkliftWaypointStep((cx - 6.00, door_y), fork_height_m=0.10, reverse=True, line_origin_xy=decon_pad),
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
                self._start_mission_dict(self._next_pending())
            else:
                self.active_mission_name = "IDLE"

    def _emit(self, step: ForkliftWaypointStep, extra: Optional[Dict] = None) -> None:
        meta = step.event_meta
        if step.on_arrive_event == "PICK_EXIT_OVERPACK":
            self._carrying_overpack = True
            self._loads_since_overpack.clear()
            self.clearance.remove_pallet(("exit",))
        elif step.on_arrive_event == "DROP_AT_QUARANTINE":
            self._carrying_overpack = False
            self.clearance.set_pallet(("slot", meta.get("zone"), meta.get("slot_index")), meta["drop_xy"], 1.14, "Stored_Overpack")
        elif step.on_arrive_event == "PICK_DOCK_PALLET":
            self._carrying_pallet = True
            self._loads_since_overpack.add(str(meta.get("grade", "A")).upper())
            self.clearance.remove_pallet(("load", str(meta.get("grade", "A")).upper()))
        elif step.on_arrive_event == "DROP_AT_STORAGE":
            self._carrying_pallet = False
            self.clearance.set_pallet(("slot", meta.get("zone"), meta.get("slot_index")), meta["drop_xy"], 1.36, "Stored_Pallet")
        if step.on_arrive_event:
            ev = {"event": step.on_arrive_event, "mission": self.active_mission_name, "xy": step.target_xy, **step.event_meta}
            if extra:
                ev.update(extra)
            self.emitted_events.append(ev)

    # ------------------------------------------------------------------------------------ 여유거리 검사
    def _carry_front(self) -> float:
        """[한글] 지금 상태의 차체 앞쪽 끝 (싣고 있으면 화물 끝까지)."""
        if self._carrying_overpack:
            return OVERPACK_TRAVEL_FRONT_M
        return PALLET_CARRY_FRONT_M if self._carrying_pallet else FORKLIFT_FRONT_OVERHANG_M

    def _clearance_exempt(self) -> set:
        """[한글] 이번 임무가 직접 다루는 팔레트(집을 Load, 내려놓을 칸, 출고 도크)는 검사에서 뺀다."""
        spec = self.active_mission_spec or {}
        action = str(spec.get("action", "")).upper()
        zone = str(spec.get("target_zone", "")).upper()
        slot = int(spec.get("target_slot", spec.get("target_slot_index", 0)) or 0)
        keys = {("slot", zone, slot)}
        if action in LOAD_PALLET_ACTIONS:
            keys.add(("load", "B" if "B" in str(spec.get("dock", spec.get("source_dock", "LOAD_B"))).upper() else "A"))
        elif action in OVERPACK_DELIVERY_ACTIONS:
            keys.add(("exit",))
        return keys

    def _exit_pallet_waiting(self) -> bool:
        """[한글] 출고 도크에 오버팩 팔레트가 있다고 볼 수 있는지 (오버팩 임무가 진행·대기 중이고 아직 안 실었다)."""
        active = str((self.active_mission_spec or {}).get("action", "")).upper() in OVERPACK_DELIVERY_ACTIONS
        pending = any(str(m.get("action", "")).upper() in OVERPACK_DELIVERY_ACTIONS for m in self.pending_missions)
        return (active and not self._carrying_overpack and bool(self.queue)) or pending

    def clearance_gap(self, xy: Tuple[float, float], heading: float) -> Tuple[float, str]:
        """[한글] 차체와 가장 가까운 장애물까지의 틈 (m)과 그 이름."""
        if self._exit_pallet_waiting():
            self.clearance.set_pallet(("exit",), self.clearance.exit_xy, 1.14, "ExitDock_Pallet")
        else:
            self.clearance.remove_pallet(("exit",))
        return self.clearance.gap(xy, heading, self._carry_front(), self._clearance_exempt())

    def _leg_length(self, xy: Tuple[float, float], heading: float, direction: int, sgn: float,
                    max_steer_rad: float = 0.55, max_len_m: float = KTURN_LEG_MAX_M) -> float:
        """[한글] 방향 맞추기 한 번에 움직일 길이: 최대 조향 호를 따라가며 모든 장애물과 0.15 m 이상 남는 가장 긴 길이.
        (이미 0.15 m 안쪽이면 더 나빠지지 않는 동안만 허용)"""
        curvature = math.tan(max_steer_rad) / FORKLIFT_WHEELBASE_M
        x, y, h = float(xy[0]), float(xy[1]), float(heading)
        gap0, _ = self.clearance_gap((x, y), h)
        step = 0.10
        best = 0.0
        coast_steps = int(round(KTURN_COAST_MARGIN_M / step))
        blocked_at = None
        for i in range(1, int((max_len_m + KTURN_COAST_MARGIN_M) / step) + 1):
            dh = sgn * step * curvature
            mid = h + dh / 2.0
            x += direction * step * math.cos(mid)
            y += direction * step * math.sin(mid)
            h += dh
            gap, _ = self.clearance_gap((x, y), h)
            if gap < CLEARANCE_MIN_M and gap < gap0 - 0.005:
                blocked_at = i
                break
        # [한글] 명령을 멈춘 뒤에도 차가 KTURN_COAST_MARGIN_M 만큼 더 미끄러지므로, 막히는 지점보다 그만큼 앞에서 멈춘다
        reach = (blocked_at - 1 - coast_steps) if blocked_at is not None else int(max_len_m / step)
        best = max(0, min(reach, int(max_len_m / step))) * step
        return max(best, KTURN_LEG_MIN_M)

    def _speed_boost(self, xy: Tuple[float, float], heading_rad: float) -> float:
        """[한글] 속도 배율. 목표(특히 팔레트 진입점)에 가까워지면 1배로 줄여 정렬·정지 정확도를 지킨다."""
        scale = float(self.speed_scale)
        if scale <= 1.0 or not self.queue:
            return 1.0
        step = self.queue[0]
        if self._kturn_aligning or (step.line_origin_xy is not None and self._line_phase == "ALIGN"):
            return min(scale, self.kturn_boost_max)  # 짧게 오가는 K턴은 조향이 따라올 만큼만 올린다
        if step.turn_to_heading_deg is not None:
            err = abs(_wrap_pi(math.radians(float(step.turn_to_heading_deg)) - heading_rad))
            ramp = (err - math.radians(self.turn_slow_deg)) / math.radians(30.0)
        elif step.line_origin_xy is not None:
            (ox, oy), (tx, ty) = step.line_origin_xy, step.target_xy
            seg = max(1e-6, math.hypot(tx - ox, ty - oy))
            s_rem = ((tx - xy[0]) * (tx - ox) + (ty - xy[1]) * (ty - oy)) / seg
            ramp = (s_rem - (0.9 if step.dock_heading_deg is not None else 0.3)) / 1.2
            if step.dock_heading_deg is not None:
                # [한글] 팔레트 진입선에서 옆으로 벗어나 있으면 배속 없이 1배로 바로잡는다 (빠르게 꺾다 포크가 다리에 박힘)
                lat = abs(-(xy[0] - ox) * (ty - oy) / seg + (xy[1] - oy) * (tx - ox) / seg)
                if lat > 0.05:
                    ramp = 0.0
        else:
            ramp = (math.dist(xy, step.target_xy) - 0.6) / 1.2
        return 1.0 + (scale - 1.0) * max(0.0, min(1.0, ramp))

    def compute_command(
        self,
        dt: float,
        forklift_xy: Tuple[float, float],
        fork_heading_rad: float,
        *,
        cruise_speed_mps: float = 0.50,
        reverse_speed_mps: float = 0.30,
        max_steer_rad: float = 0.55,
        fork_top_z_m: Optional[float] = None,
        lift_inhibited: bool = False,
        defer_clearance_timer: bool = False,
    ) -> Tuple[float, float, Optional[float]]:
        """Return `(requested_linear_mps, requested_steer_rad, requested_lift_abs_m)`."""
        self.blocked_approach_linear_mps = None
        self._guard_blocked = False
        self._last_heading_rad = float(fork_heading_rad)
        self._last_xy = (float(forklift_xy[0]), float(forklift_xy[1]))
        if lift_inhibited:
            self._last_cmd_moving = False
            return (0.0, 0.0, self.queue[0].fork_height_m if self.queue else None)

        linear, steer, lift = self._compute_waypoint_command(
            dt, forklift_xy, fork_heading_rad, cruise_speed_mps, reverse_speed_mps, max_steer_rad, fork_top_z_m,
        )
        if linear:
            base = abs(linear)
            boosted = base * self._speed_boost(forklift_xy, fork_heading_rad)
            # [한글] 배속을 올려도 남은 거리 안에서 설 수 있는 속도까지만 (v <= sqrt(2 a s)). 1배속 명령보다 낮추지는 않는다
            v_stop = math.sqrt(2.0 * BRAKE_PLAN_DECEL_MPS2 * self._remaining_travel_m(forklift_xy, fork_heading_rad))
            v = min(boosted, max(base, v_stop))
            if self.queue[0].turn_to_heading_deg is not None and (self._carrying_pallet or self._carrying_overpack):
                # [한글] 짐을 든 호는 배속과 상관없이 LOADED_CORNER_SPEED_MPS 이하
                #        (감시기의 횡가속도 제한에 걸려 조향이 줄면 호 반경이 커지고 계획한 길을 벗어난다)
                v = min(v, max(base, self.loaded_corner_speed_mps))
            linear = math.copysign(v, linear)
        self._last_cmd_steer = float(steer)
        if not linear:
            self._guard_progress = None
            self._guard_stall_sec = 0.0
            self._last_cmd_moving = False
            return linear, steer, lift

        step = self.queue[0]
        aligning = step.line_origin_xy is not None and self._line_phase == "ALIGN"
        self._guard_blocked = not self._clears_quarantine_obstacles(forklift_xy, fork_heading_rad, linear, steer)
        if self._guard_blocked or self._guard_progress is not None:
            # A K-turn can translate on either leg. Judge advancement by its best heading
            # error, then by distance remaining once tracking the waypoint.
            if aligning:
                ox, oy = step.line_origin_xy
                tx, ty = step.target_xy
                desired = math.atan2(ty - oy, tx - ox) + (math.pi if step.reverse else 0.0)
                remaining = abs(_wrap_pi(desired - fork_heading_rad))
                progress_threshold = CLEARANCE_ALIGNMENT_PROGRESS_RAD
            else:
                remaining = math.dist(forklift_xy, step.target_xy)
                progress_threshold = CLEARANCE_PROGRESS_M

            previous = self._guard_progress
            if previous is None or previous[0] != aligning:
                self._guard_progress = (aligning, remaining) if self._guard_blocked else None
                self._guard_stall_sec = 0.0
            elif previous[1] - remaining >= progress_threshold:
                self._guard_progress = (aligning, remaining)
                self._guard_stall_sec = 0.0

        if self._guard_blocked:
            # The other leg of a K-turn preserves the direction of rotation.
            if (aligning and self._kturn_leg_start is not None
                    and self._clears_quarantine_obstacles(forklift_xy, fork_heading_rad, -linear, -steer)):
                self._kturn_leg_dir *= -1
                self._kturn_leg_start = forklift_xy
                linear, steer = -linear, -steer
            else:
                self.blocked_approach_linear_mps = linear
                linear, steer = 0.0, 0.0

        if not defer_clearance_timer and self.advance_clearance_timer(dt):
            self._last_cmd_moving = False
            return (0.0, 0.0, lift)
        self._last_cmd_moving = bool(linear)
        return linear, steer, lift

    def _remaining_travel_m(self, xy: Tuple[float, float], heading: float) -> float:
        """[한글] 지금 스텝이 끝나 차가 서야 하는 곳까지 남은 주행 거리 (m). 스텝 끝마다 차는 한 번 선다."""
        if not self.queue:
            return 0.0
        step = self.queue[0]
        if step.stationary:
            return 0.0
        if step.turn_to_heading_deg is not None:
            e = abs(_wrap_pi(math.radians(float(step.turn_to_heading_deg)) - heading))
            return max(0.0, e - math.radians(float(step.turn_tol_deg))) * self._min_turn_radius_m()
        if step.line_origin_xy is not None:
            if self._line_phase == "ALIGN":
                if self._kturn_leg_start is None:
                    return 0.0
                return max(0.0, self._kturn_leg_len - math.dist(xy, self._kturn_leg_start))
            (ox, oy), (tx, ty) = step.line_origin_xy, step.target_xy
            seg = max(1e-6, math.hypot(tx - ox, ty - oy))
            s_rem = ((tx - xy[0]) * (tx - ox) + (ty - xy[1]) * (ty - oy)) / seg
            return max(0.0, s_rem - float(step.arrival_tol_m))
        if self._kturn_aligning and self._kturn_leg_start is not None:
            return max(0.0, 1.20 - math.dist(xy, self._kturn_leg_start))
        return max(0.0, math.dist(xy, step.target_xy) - float(step.arrival_tol_m))

    def advance_clearance_timer(self, dt: float, *, supervisor_stopped: bool = False) -> bool:
        """Record active time after the supervisor has evaluated its interlocks."""
        if supervisor_stopped:
            self._last_cmd_moving = False   # [한글] 감시기가 세운 정지는 진입 박힘으로 세지 않는다
        if supervisor_stopped or (not self._guard_blocked and self._guard_stall_sec == 0.0):
            return False
        self._guard_stall_sec += max(0.0, dt)
        if self._guard_blocked and self._guard_stall_sec >= CLEARANCE_STALL_SEC:
            self.dock_fault = "QUARANTINE_CLEARANCE_BLOCKED"
            self._last_cmd_moving = False
            return True
        return False

    def _clears_facility(self, xy: Tuple[float, float], heading: float, linear: float, steer: float) -> bool:
        """[한글] 모든 벽·문 기둥·ARM #1 받침대·롤러 베드·저장/Load 팔레트와 0.15 m 이상 남는지 앞으로 0.6 m 호를 따라 검사.
        이미 0.15 m 안쪽이면 더 가까워지지 않는 동안만 통과시킨다 (빠져나올 수는 있어야 한다)."""
        curvature = math.tan(steer) / FORKLIFT_WHEELBASE_M
        x, y, h = float(xy[0]), float(xy[1]), float(heading)
        gap0, _ = self.clearance_gap((x, y), h)
        step = 0.15
        sign = 1.0 if linear >= 0.0 else -1.0
        # [한글] 목표 지점(팔레트 정지 위치 등)을 넘어서까지 내다보면 정상적으로 멈출 자리 앞에서 막힌다 -> 남은 거리까지만 본다
        # [한글] 막기 판단은 원래대로 0.6 m 만 본다. 제동거리만큼 길게 보면 지금 조향이 그대로 유지된다고 가정한 호가
        #        몇 m 앞 문 기둥·중앙벽에 닿아 곧게 가는 차를 헛막는다 (2026-12-16 청정문 앞 QUARANTINE_CLEARANCE_BLOCKED).
        #        속도는 남은 거리 제동(v_stop)으로 이미 제한된다.
        max_samples = 4
        samples = max_samples
        if self.queue and not self._kturn_aligning:
            tgt = self.queue[0]
            if tgt.line_origin_xy is not None and self._line_phase == "ALIGN" and self._kturn_leg_start is not None:
                # [한글] 방향 맞추기 한 번의 이동은 길이가 이미 정해져 있다: 그 남은 길이까지만 본다
                left = self._kturn_leg_len - math.dist((x, y), self._kturn_leg_start)
                samples = max(1, min(max_samples, int(math.ceil(max(left, 0.05) / step))))
            elif tgt.turn_to_heading_deg is not None and abs(curvature) > 1e-6:
                # [한글] 호 스텝은 목표 각도까지 남은 호 길이만큼만 본다 (끝나가는 호가 더 돌아가는 것으로 계산해 문틀에 닿는다고 막지 않게)
                left_ang = abs(_wrap_pi(math.radians(float(tgt.turn_to_heading_deg)) - h))
                left = left_ang / abs(curvature)
                samples = max(1, min(max_samples, int(math.ceil(left / step))))
                # [한글] 올림만큼 호 끝을 넘어 더 돌아간 자세를 보지 않게 칸 길이를 줄인다 (격리 앞줄로 드는 호가 뒷줄 오버팩에 닿는다고
                #        헛막았음, 2026-12-17)
                if left < max_samples * step:
                    step = max(left, 0.05) / samples
            elif tgt.turn_to_heading_deg is None and not tgt.stationary:
                left = math.dist((x, y), tgt.target_xy)
                samples = max(1, min(max_samples, int(math.ceil(left / step))))
                # [한글] 칸 수를 올림하면 목표를 최대 0.15 m 넘어서 본다 -> 출고 도크에서 포크를 끝까지 넣기 전에
                #        롤러 베드에 닿는다고 헛막았다 (2026-12-17). 남은 거리가 짧으면 칸 길이를 줄여 목표까지만 본다.
                if left < max_samples * step:
                    step = max(left, 0.05) / samples
        for _ in range(samples):
            dh = sign * step * curvature
            mid = h + dh / 2.0
            x += sign * step * math.cos(mid)
            y += sign * step * math.sin(mid)
            h += dh
            gap, _ = self.clearance_gap((x, y), h)
            if gap < CLEARANCE_MIN_M and gap < gap0 - 0.005:
                return False
        return True

    def _clears_quarantine_obstacles(
        self, xy: Tuple[float, float], heading: float, linear: float, steer: float,
    ) -> bool:
        return self._clears_door_posts_and_walls(xy, heading, linear, steer) and self._clears_facility(xy, heading, linear, steer)

    def _clears_door_posts_and_walls(
        self, xy: Tuple[float, float], heading: float, linear: float, steer: float,
    ) -> bool:
        """Check the swept footprint against the door posts, wall jambs and the south wall."""
        x, y = xy
        near_posts = [
            (bx, by) for bx, by in self._quarantine_bollards
            if abs(bx - x) < 3.0 and abs(by - y) < 3.0
        ]
        near_south_wall = y < self._south_wall_face_y + 3.0
        near_jambs = self._quarantine_jambs if abs(x - self._quarantine_jambs[0][0]) < 4.0 else ()
        if not near_posts and not near_south_wall and not near_jambs:
            return True
        curvature = math.tan(steer) / FORKLIFT_WHEELBASE_M
        radius = STORAGE_BOLLARD_RADIUS_M + PORTAL_MARGIN_M
        front = OVERPACK_TRAVEL_FRONT_M if self._carrying_overpack else FORKLIFT_FRONT_OVERHANG_M
        c, s = math.cos(heading), math.sin(heading)
        current_south_edge = y + min(-FORKLIFT_REAR_OVERHANG_M * s, front * s) - FORKLIFT_HALF_WIDTH_M * abs(c)
        south_limit = min(self._south_wall_face_y + PORTAL_MARGIN_M, current_south_edge)
        jamb_limits = [
            (box, min((0.0, 0.0), _footprint_box_clearance(xy, c, s, front, box))) for box in near_jambs
        ]
        post_limits = [(post, min(radius, _footprint_post_clearance(xy, c, s, front, post))) for post in near_posts]
        for fraction in (0.25, 0.50, 0.75, 1.0):
            advance = math.copysign(PORTAL_LOOKAHEAD_M * fraction, linear)
            angle = heading + curvature * advance
            mid = (heading + angle) / 2.0
            px, py = x + advance * math.cos(mid), y + advance * math.sin(mid)
            c, s = math.cos(angle), math.sin(angle)
            if near_south_wall:
                south_edge = py + min(-FORKLIFT_REAR_OVERHANG_M * s, front * s) - FORKLIFT_HALF_WIDTH_M * abs(c)
                if south_edge < south_limit:
                    return False
            for box, (limit, penetration) in jamb_limits:
                gap, projected = _footprint_box_clearance((px, py), c, s, front, box)
                if gap < limit - 1e-9 or (limit < 0.0 and abs(gap - limit) <= 1e-9 and projected < penetration - 1e-9):
                    return False
            if any(_footprint_post_clearance((px, py), c, s, front, post) < limit - 1e-9
                   for post, limit in post_limits):
                return False
        return True

    def _compute_waypoint_command(
        self, dt, forklift_xy, fork_heading_rad, cruise_speed_mps, reverse_speed_mps, max_steer_rad, fork_top_z_m,
    ) -> Tuple[float, float, Optional[float]]:
        if not self.queue:
            if self.pending_missions:
                self._start_mission_dict(self._next_pending())
            else:
                self.active_mission_name = "IDLE"
                return (0.0, 0.0, None)

        step = self.queue[0]
        if self.dock_fault:
            return (0.0, 0.0, step.fork_height_m)
        if step.stationary:
            lift_ready = True
            if step.wait_fork and fork_top_z_m is not None:
                lift_ready = abs(fork_top_z_m - (self.fork_top_at_zero_m + step.fork_height_m)) <= 0.03
            elif fork_top_z_m is not None and step.on_arrive_event in ("PICK_EXIT_OVERPACK", "DROP_AT_QUARANTINE"):
                target_top_z = self.fork_top_at_zero_m + max(self.lift_joint_lower_m, step.fork_height_m)
                if step.on_arrive_event == "PICK_EXIT_OVERPACK":
                    lift_ready = fork_top_z_m >= target_top_z - 0.02
                else:
                    lift_ready = fork_top_z_m <= target_top_z + 0.02
            return self._hold_and_maybe_finish(step, dt, lift_ready=lift_ready)
        if step.turn_to_heading_deg is not None:
            return self._compute_turn_command(step, dt, fork_heading_rad, cruise_speed_mps, reverse_speed_mps, max_steer_rad)
        if step.line_origin_xy is not None:
            return self._compute_line_command(step, dt, forklift_xy, fork_heading_rad, cruise_speed_mps, reverse_speed_mps, max_steer_rad)

        # Track the minimum-phase front-axle / mast point (+0.50m ahead of origin) in forward drive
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

        # Anti-orbit K-turn alignment sized for ForkliftC's turning radius (R_min = 1.652 / tan(0.55) = 2.69 m)
        if not self._kturn_aligning and dist < 2.90 and abs(yaw_err) > 1.15:
            self._kturn_aligning = True
            self._kturn_leg_start = (float(forklift_xy[0]), float(forklift_xy[1]))
        elif self._kturn_aligning and (abs(yaw_err) <= 0.35 or dist >= 3.50):
            self._kturn_aligning = False
            self._kturn_leg_start = None

        eff_reverse = (not step.reverse) if self._kturn_aligning else step.reverse
        # Forward drive: `+steer` rotates chassis CCW (+Z). Reverse drive: `-steer` rotates chassis CCW (+Z).
        steer_gain = 1.85 if self._kturn_aligning else 1.45
        steer = max(-max_steer_rad, min(max_steer_rad, steer_gain * yaw_err * (-1.0 if eff_reverse else 1.0)))
        if self._kturn_aligning:
            # Cap single K-turn back-out leg to 1.20 m so the 1.87 m rear counterweight does not back into walls
            if self._kturn_leg_start is not None:
                leg_dist = math.hypot(float(forklift_xy[0]) - self._kturn_leg_start[0], float(forklift_xy[1]) - self._kturn_leg_start[1])
                if leg_dist >= 1.20:
                    self._kturn_aligning = False
                    self._kturn_leg_start = None
            k_spd = (reverse_speed_mps if eff_reverse else cruise_speed_mps) * 0.80
            return (-k_spd if eff_reverse else k_spd, steer, step.fork_height_m)

        turn_scale = max(0.38, 1.0 - 0.65 * abs(yaw_err) / math.pi)
        approach_scale = min(1.0, max(0.42, dist / 0.90))
        spd = (reverse_speed_mps if eff_reverse else cruise_speed_mps) * turn_scale * approach_scale
        if abs(yaw_err) > 0.45:
            spd = min(spd, 0.22)  # [한글] 크게 꺾을 때 1배속 기준 0.22 m/s (배속은 compute_command 에서 곱하고 감시기가 횡가속도로 조향을 제한)
        return (-spd if eff_reverse else spd, steer, step.fork_height_m)

    def _compute_turn_command(
        self, step: ForkliftWaypointStep, dt: float, fork_heading_rad: float,
        cruise_speed_mps: float, reverse_speed_mps: float, max_steer_rad: float,
    ) -> Tuple[float, float, Optional[float]]:
        """[한글] 최대 조향 원호로 포크 방향을 turn_to_heading_deg까지 돌린다 (한 방향, K턴 없음)."""
        e = _wrap_pi(math.radians(float(step.turn_to_heading_deg)) - fork_heading_rad)
        if abs(e) <= math.radians(float(step.turn_tol_deg)) or self._arrived_event_fired:
            return self._hold_and_maybe_finish(step, dt)
        ccw = 1.0 if e > 0.0 else -1.0
        # Forward: +steer -> CCW.  Reverse: -steer -> CCW.
        steer = max_steer_rad * ccw * (-1.0 if step.reverse else 1.0)
        # [한글] 1배속 기준 0.22 m/s (배속은 compute_command 에서 곱하고, 짐을 든 호는 LOADED_CORNER_SPEED_MPS 까지). 목표 각도에 가까워지면 감속해 넘치지 않게 한다
        # [한글] 끝 감속: 예전에는 남은 각도 20 deg 부터 0.4배(약 0.09 m/s)까지 줄어 호 끝에서 4~6초씩 기어가 '멈춘 것처럼' 보였다.
        #        남은 각도 12 deg 부터 0.65배(약 0.14 m/s)까지만 줄인다 (호 반경 2.26 m 에서 각속도 약 3.5 deg/s 라 1 deg 허용을 넘지 않는다)
        spd = min(0.22, (reverse_speed_mps if step.reverse else cruise_speed_mps)) * max(0.65, min(1.0, abs(e) / math.radians(12.0)))
        return (-spd if step.reverse else spd, steer, step.fork_height_m)

    def _hold_and_maybe_finish(
        self, step: ForkliftWaypointStep, dt: float, extra: Optional[Dict] = None, *, lift_ready: bool = True,
    ) -> Tuple[float, float, Optional[float]]:
        if not self._arrived_event_fired:
            self._arrived_event_fired = True
            self._hold_remaining = max(0.05, step.hold_sec)
            if not step.event_at_end:
                self._emit(step, extra)
        self._hold_remaining -= max(0.0, float(dt))
        if self._hold_remaining <= -(FORK_WAIT_FAULT_GRACE_SEC if step.wait_fork else FORK_HEIGHT_FAULT_GRACE_SEC) and not lift_ready:
            self.dock_fault = f"FORK_HEIGHT_NOT_REACHED:{step.on_arrive_event}"
        if self._hold_remaining <= 0.0 and lift_ready:
            if step.event_at_end:
                self._emit(step, extra)
            self._finish_step()
        return (0.0, 0.0, step.fork_height_m)

    def _retry_dock_runin(self, step: ForkliftWaypointStep, reason: str, lateral: float, e_fork: float):
        """[한글] 팔레트 진입선을 따라 (시작점보다 DOCK_RUNIN_BACKOUT_EXTRA_M 더) 똑바로 후진한 뒤 진입을 다시 한다.
        후진하는 동안 선을 따라가므로 옆 오차는 팔레트와 떨어진 곳에서 바로잡힌다."""
        ox, oy = step.line_origin_xy
        tx, ty = step.target_xy
        seg = max(1e-6, math.hypot(tx - ox, ty - oy))
        ux, uy = (tx - ox) / seg, (ty - oy) / seg
        back_xy = (ox - DOCK_RUNIN_BACKOUT_EXTRA_M * ux, oy - DOCK_RUNIN_BACKOUT_EXTRA_M * uy)
        self._dock_retries += 1
        self.dock_alignment_log.append(
            {"mission": self.active_mission_name, "target": step.target_xy, "runin_retry": reason,
             "heading_err_deg": round(math.degrees(e_fork), 2), "lateral_m": round(lateral, 3), "retry": self._dock_retries}
        )
        back_out = ForkliftWaypointStep(back_xy, fork_height_m=step.fork_height_m, reverse=True,
                                        arrival_tol_m=0.10, line_origin_xy=step.target_xy)
        retry_in = ForkliftWaypointStep(**{**step.__dict__})
        self.queue.pop(0)
        self.queue[0:0] = [back_out, retry_in]
        self._reset_step_state()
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
                tol_deg = DOCK_ALIGN_TOL_DEG if step.dock_tol_deg is None else float(step.dock_tol_deg)
                aligned = abs(fork_err_deg) <= tol_deg and abs(fork_lat) <= DOCK_LATERAL_TOL_M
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
                if not aligned and step.precise_dock:
                    self.dock_fault = f"DOCK_ALIGNMENT_FAILED:{fork_err_deg:.1f}deg,{fork_lat:.3f}m"
                    return (0.0, 0.0, step.fork_height_m)
                self._dock_retries = 0
                if self.queue and len(self.queue) > 1 and self.queue[1].stationary:
                    self.queue[1].event_meta = {**self.queue[1].event_meta, "dock_aligned": aligned,
                                                "dock_heading_err_deg": round(fork_err_deg, 2), "dock_lateral_m": round(fork_lat, 3)}
            return self._hold_and_maybe_finish(step, dt)

        # 1) ALIGN: K-turn in place until the fork axis matches the pocket axis (+-2.5 deg)
        if self._line_phase == "ALIGN":
            # [한글] 팔레트 진입선(dock_heading 있음)은 2.5 deg 로 정밀하게, 문 통과 같은 넓은 통로 직선은 12 deg 면 충분하다
            #        (정밀 도킹은 TRACK 구간에서 ±5 deg / ±12 cm 로 따로 검사한다)
            align_tol_deg = (10.0 if step.precise_dock else (2.5 if step.dock_heading_deg is not None else 12.0)) \
                if step.align_tol_deg is None else float(step.align_tol_deg)
            if abs(e_fork) <= math.radians(align_tol_deg):
                self._line_phase = "TRACK"
            else:
                sgn = 1.0 if e_fork > 0.0 else -1.0
                if self._kturn_leg_start is None:
                    self._kturn_leg_start = (px, py)
                    # [한글] 앞·뒤 중 더 길게 갈 수 있는 쪽부터 시작한다
                    leg_cap = KTURN_LEG_DOCK_MAX_M if step.precise_dock else KTURN_LEG_MAX_M
                    fwd = self._leg_length((px, py), fork_heading_rad, 1, sgn, max_steer_rad, leg_cap)
                    rev = self._leg_length((px, py), fork_heading_rad, -1, sgn, max_steer_rad, leg_cap)
                    self._kturn_leg_dir = 1 if fwd >= 0.8 * rev else -1
                    self._kturn_leg_len = fwd if self._kturn_leg_dir > 0 else rev
                travelled = math.hypot(px - self._kturn_leg_start[0], py - self._kturn_leg_start[1])
                # [한글] 무언가에 걸려 K턴 한쪽 다리가 6 s 동안 0.10 m도 못 가면 반대 방향으로 뺀다
                self._kturn_stall_sec = self._kturn_stall_sec + max(0.0, dt) if travelled < 0.10 else 0.0
                if travelled >= self._kturn_leg_len or self._kturn_stall_sec >= 6.0:
                    self._kturn_leg_dir *= -1
                    self._kturn_leg_start = (px, py)
                    self._kturn_stall_sec = 0.0
                    # [한글] 한 번에 움직이는 길이를 0.6 m 고정 대신 열린 공간만큼 늘린다 (0.6 m는 약 10 deg 밖에 못 돈다)
                    leg_cap = KTURN_LEG_DOCK_MAX_M if step.precise_dock else KTURN_LEG_MAX_M
                    self._kturn_leg_len = self._leg_length((px, py), fork_heading_rad, self._kturn_leg_dir, sgn, max_steer_rad, leg_cap)
                if self._kturn_leg_dir > 0:
                    return (0.34, max_steer_rad * sgn, step.fork_height_m)
                return (-0.28, -max_steer_rad * sgn, step.fork_height_m)

        # 2) TRACK: pure pursuit on the pocket axis using the leading (minimum-phase) axle point
        # [한글] 선에서 옆으로 크게 벗어난 채 따라가면 방향이 25 deg 를 넘어 ALIGN 으로 되돌아가 왔다 갔다 한다
        #        -> 팔레트 진입선이 아닌 직선은 40 deg 까지 TRACK 을 유지한다
        track_limit = 25.0 if step.dock_heading_deg is not None else 40.0
        if abs(e_fork) > math.radians(max(track_limit, float(step.align_tol_deg or 0.0))):
            self._line_phase = "ALIGN"
            self._kturn_leg_start = None
        if step.dock_heading_deg is not None and not step.precise_dock and not step.reverse:
            # [한글] 포크가 팔레트에 닿기 전 확정 지점에서 옆 오차·각도가 크면 다시 진입
            if not self._runin_committed and s_rem <= DOCK_RUNIN_COMMIT_M:
                off = abs(lateral) > DOCK_LATERAL_TOL_M or abs(e_fork) > math.radians(DOCK_RUNIN_COMMIT_TOL_DEG)
                if off and self._dock_retries < DOCK_RUNIN_MAX_RETRIES:
                    return self._retry_dock_runin(step, "commit", lateral, e_fork)
                self._runin_committed = True
            # [한글] 진입 중 박혀서 못 나가면 (멈춘 채 바퀴만 도는 상태) 빠졌다가 다시 진입
            if self._runin_best_srem is None or self._runin_best_srem - s_rem >= 0.02:
                self._runin_best_srem = s_rem
                self._runin_stall_sec = 0.0
            elif self._last_cmd_moving:   # [한글] 직전에 실제로 전진 명령을 냈는데 안 움직인 경우만 (가드 정지는 제외)
                self._runin_stall_sec += max(0.0, dt)
                if self._runin_stall_sec >= DOCK_RUNIN_STALL_SEC and self._dock_retries < DOCK_RUNIN_MAX_RETRIES:
                    return self._retry_dock_runin(step, "stall", lateral, e_fork)
        hx, hy = math.cos(fork_heading_rad), math.sin(fork_heading_rad)
        if step.reverse:
            cx, cy = px - 0.50 * hx, py - 0.50 * hy
        else:
            cx, cy = px + 0.50 * hx, py + 0.50 * hy
        lat_c = -(cx - ox) * uy + (cy - oy) * ux          # leading-axle cross-track error (left of line > 0)
        ref_heading = _wrap_pi(fork_heading_rad + math.pi) if step.reverse else fork_heading_rad
        e_travel = _wrap_pi(line_heading - ref_heading)    # travel-direction heading error (CCW needed > 0)
        v_max = min(0.36, reverse_speed_mps if step.reverse else cruise_speed_mps)
        if step.precise_dock and s_rem < 0.75:
            v_max = min(v_max, 0.18)
        spd = max(0.07 if step.precise_dock else 0.10, v_max * min(1.0, s_rem / 0.70))
        # Stanley law on the minimum-phase point (tuned for ForkliftC's 1.652m wheelbase / 0.55 rad steer)
        cmd_turn = 2.40 * e_travel - math.atan2(2.60 * lat_c, max(spd, 0.12) + 0.22)
        if step.precise_dock:
            # Anticipate cross-track error along the dock axis while damping heading corrections.
            cmd_turn = 3.2 * e_travel - math.atan2(3.0 * lateral, 1.0)
        # Forward: +steer -> CCW.  Reverse: -steer -> CCW (hardware-probed kingpin polarity).
        steer = max(-max_steer_rad, min(max_steer_rad, cmd_turn * (-1.0 if step.reverse else 1.0)))
        return (-spd if step.reverse else spd, steer, step.fork_height_m)