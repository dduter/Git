"""Pure-Python patrol route planner, Forklift B right-of-way yield, detour recovery, and dose-spike checks.

Designed for zero-ROS CPU unit testing and future multi-robot coexistence with Forklift B:
- Automatically inserts East Cross-Aisle transition waypoints when switching between Clean (North)
  and Quarantine (South) lanes so Nova Carter never crosses the central horizontal shielding wall.
- Enforces Forklift B right-of-way yield (heavy 4-drum radioactive pallet carrier always gets priority
  in narrow aisles and shielded gates to prevent head-on deadlocks).
- Handles blocked-aisle recovery (emits LANE_BLOCKED alert + re-routes via East Cross-Aisle or skips
  unreachable zone cleanly so the remaining patrol still completes).
- Monitors ambient radiation against drum_specs.yaml radiation_field.zone_dose_alert_msvh (1.0 mSv/h).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Sequence, Tuple


@dataclass
class PatrolWaypoint:
    zone_id: str          # "A", "B", "Q1", "Q2", "CROSS_AISLE", "YIELD_PULLOFF"
    x: float
    y: float
    yaw_rad: float
    lane: str             # "CLEAN", "QUARANTINE", "CROSS_AISLE"
    is_transition: bool = False
    decon_dwell_sec: float = 0.0  # Non-zero when crossing QUARANTINE -> CLEAN (surface contamination check)
    patrol_only: bool = False     # True for rear inspection aisles not used by Forklift B


@dataclass
class YieldDecision:
    should_yield: bool
    reason: str
    standoff_xy: Optional[Tuple[float, float]] = None


@dataclass
class DoseAlertPayload:
    triggered: bool
    severity: str         # "LOW", "MEDIUM", "HIGH"
    zone_id: str
    dose_msvh: float
    summary: str


@dataclass
class DetourDecision:
    action: str           # "DETOUR_VIA_CROSS_AISLE", "SKIP_ZONE", "ABORT"
    detour_waypoints: List[PatrolWaypoint] = field(default_factory=list)
    reason: str = ""


class PatrolPlanner:
    """Deterministic patrol waypoint planner + multi-robot Forklift yield & obstacle recovery engine."""

    def __init__(self, facility_zones: dict, drum_specs: dict):
        self.facility_zones = facility_zones
        self.drum_specs = drum_specs

        rf = drum_specs.get("radiation_field", {})
        rules = drum_specs.get("safety_rules", {})
        self.zone_dose_alert_msvh: float = float(rf.get("zone_dose_alert_msvh", 1.0))
        self.decon_dwell_sec: float = float(rules.get("quarantine_decon_checkpoint_sec", 0.0))
        central_wall_x = facility_zones.get("facility", {}).get("central_wall_x_m")
        t_central = float(
            facility_zones.get("facility", {}).get(
                "central_wall_thickness_m",
                facility_zones.get("facility", {}).get("shielding_wall_thickness_m", 0.70),
            )
        )
        self.has_patrol_airlock: bool = "patrol_airlock" in facility_zones.get("enclosures", {}) or "clean_auto_door" in facility_zones.get("gates", {})
        self.storage_divider_y: float = float(facility_zones.get("facility", {}).get("storage_divider_y_m", -0.3))
        self.east_storage_x_min: float = float(central_wall_x) if central_wall_x is not None else 0.0
        self.keepout_x_max_m: float = (float(central_wall_x) + t_central / 2.0) if central_wall_x is not None else 0.35

        lanes = facility_zones["lanes"]
        self.clean_lane_y: float = float(lanes["clean_lane"]["y_center_m"])
        self.quarantine_lane_y: float = float(lanes["quarantine_lane"]["y_center_m"])
        self.cross_aisle_x: float = float(lanes["cross_aisle_east"]["x_center_m"])
        fac_b = facility_zones.get("facility", {})
        self.east_inner_x: float = float(fac_b.get("bounds_m", {}).get("x_max", 36.0)) - float(fac_b.get("shielding_wall_thickness_m", 0.80))

        gates = facility_zones["gates"]
        cg = gates.get("clean_auto_door") or gates["clean_gate"]
        qg = gates.get("quarantine_auto_door") or gates["quarantine_gate"]
        self.clean_gate_xy: Tuple[float, float] = tuple(map(float, cg["center_xy"]))
        self.quarantine_gate_xy: Tuple[float, float] = tuple(map(float, qg["center_xy"]))
        # 매니저의 임무 레인 잠금(active_lanes)은 지게차가 그 레인 안(차폐벽 동쪽)에 있거나, 그 레인 차폐문에서 이 거리 안으로
        # 다가왔을 때만 적용합니다. 임무 전체 기간(도크에서 오버팩을 집는 동안 등)으로 잠그면 순찰이 무한히 밀립니다.
        self.lane_lock_approach_m: float = 8.0
        # 격리 -> 청정: 청정 레인이 잠겨 있어도 지게차가 에어록 북쪽 출구 · 청정 차폐문에서 이만큼 떨어져 있으면
        # 출구를 건너 HOME_SAFE 에서 기다립니다 (에어록 안에서 하염없이 기다리지 않게)
        self.crossing_clear_m: float = 10.0

        # Patrol Airlock & ALARA safe points
        pcfg = facility_zones.get("robots", {}).get("patrol_carter", {})
        self.home_safe_xy: Tuple[float, float] = tuple(map(float, pcfg.get("home_safe_xy", pcfg.get("spawn_xyz", [self.cross_aisle_x, self.clean_lane_y])[:2])))
        self.q_safe_xy: Tuple[float, float] = tuple(map(float, pcfg.get("q_safe_xy", [self.cross_aisle_x, self.quarantine_lane_y])))
        self.airlock_north_wait_xy: Tuple[float, float] = tuple(map(float, pcfg.get("airlock_north_wait_xy", [self.cross_aisle_x, self.clean_lane_y])))
        self.airlock_inside_xy: Tuple[float, float] = tuple(map(float, pcfg.get("airlock_inside_xy", [self.cross_aisle_x, self.storage_divider_y])))
        self.airlock_south_wait_xy: Tuple[float, float] = tuple(map(float, pcfg.get("airlock_south_wait_xy", [self.cross_aisle_x, self.quarantine_lane_y])))
        if self.has_patrol_airlock:
            pa_dwell = float(facility_zones.get("enclosures", {}).get("patrol_airlock", {}).get("decon_dwell_sec", 3.0))
            self.decon_dwell_sec = max(self.decon_dwell_sec, pa_dwell)

        # Build canonical zone -> smooth pass-through patrol point along aisle travel direction
        self.zone_waypoints: Dict[str, PatrolWaypoint] = {}
        self.rear_inspection_waypoints: Dict[str, List[PatrolWaypoint]] = {}
        fac_cfg = facility_zones.get("facility", {})
        y_max = float(fac_cfg.get("bounds_m", {}).get("y_max", 20.0))
        wall_t = float(fac_cfg.get("shielding_wall_thickness_m", 0.80))
        north_inner_wall = y_max - wall_t
        self.north_inner_wall: float = north_inner_wall
        self.east_safe_x: float = max(self.cross_aisle_x + 1.5, self.east_inner_x - 1.0)
        self.clean_rear_safe_y: float = max(self.home_safe_xy[1] - 0.30, north_inner_wall - 1.05)

        for z_id, zcfg in facility_zones["storage_zones"].items():
            ex, _ = map(float, zcfg["entry_xy"])
            lane = str(zcfg["lane"]).upper()
            if lane == "CLEAN":
                # Follow natural Westbound Clean Lane travel direction (no redundant 90-deg bay spin)
                wp = PatrolWaypoint(z_id, ex, self.clean_lane_y, math.pi, "CLEAN")
                slots = list(zcfg.get("slots_xy", []))
                if slots:
                    xs = [float(s[0]) for s in slots]
                    ys = [float(s[1]) for s in slots]
                    y_rear = min(north_inner_wall - 0.65, max(ys) + 1.35)
                    y_mid = (min(ys) + max(ys)) / 2.0
                    # 넓어진 팔레트 열 사이 세로 통로(center_x)로 가운데·뒤쪽 점검 통로에 들어가고 서쪽 세로 통로(exit_x)로 나옵니다
                    center_x = (min(xs) + max(xs)) / 2.0
                    exit_x = min(xs) - 1.18
                    self.rear_inspection_waypoints[z_id] = [
                        PatrolWaypoint(f"{z_id}_AISLE_ENTRY", center_x, self.clean_lane_y, math.pi / 2.0, "CLEAN", is_transition=True, patrol_only=True),
                        PatrolWaypoint(f"{z_id}_MID_AISLE", center_x, y_mid, math.pi / 2.0, "CLEAN", is_transition=True, patrol_only=True),
                        PatrolWaypoint(f"{z_id}_REAR_CORNER", center_x, y_rear, math.pi, "CLEAN", is_transition=True, patrol_only=True),
                        PatrolWaypoint(z_id, center_x, y_rear, -math.pi / 2.0, "CLEAN", is_transition=False, patrol_only=True),
                        PatrolWaypoint(f"{z_id}_REAR_EXIT_CORNER", exit_x, y_rear, -math.pi / 2.0, "CLEAN", is_transition=True, patrol_only=True),
                        PatrolWaypoint(f"{z_id}_REAR_EXIT", exit_x, self.clean_lane_y, math.pi, "CLEAN", is_transition=True, patrol_only=True),
                    ]
            else:
                # Follow natural Eastbound Quarantine Lane travel direction (no redundant 90-deg bay spin)
                wp = PatrolWaypoint(z_id, ex, self.quarantine_lane_y, 0.0, "QUARANTINE")
            self.zone_waypoints[z_id] = wp

        # Safe pull-off pockets completely off Forklift B/C main travel corridors & door alignments
        cross_standoff = self.airlock_inside_xy if self.has_patrol_airlock else (self.cross_aisle_x, 0.0)
        self.yield_standoff_points: Dict[str, Tuple[float, float]] = {
            "CLEAN": self.home_safe_xy,
            "QUARANTINE": self.q_safe_xy,
            "CROSS_AISLE": cross_standoff,
        }

    def is_in_safe_pocket(self, xy: Tuple[float, float]) -> bool:
        """지게차 주행·회전 반경 밖의 안전 대기 구역(에어록 내부, 청정 북쪽 뒤통로·HOME_SAFE, 격리 Q_SAFE 포켓)인지 판정합니다."""
        px, py = float(xy[0]), float(xy[1])
        p_lane = self.classify_lane(px, py)
        if p_lane == "CROSS_AISLE":
            return True
        if p_lane == "CLEAN":
            return (
                py >= (self.north_inner_wall - 2.20)
                or math.hypot(px - self.home_safe_xy[0], py - self.home_safe_xy[1]) <= 0.95
            )
        return (
            math.hypot(px - self.q_safe_xy[0], py - self.q_safe_xy[1]) <= 0.95
            or math.hypot(px - self.east_safe_x, py - self.q_safe_xy[1]) <= 0.95
            or math.hypot(px - self.airlock_south_wait_xy[0], py - self.airlock_south_wait_xy[1]) <= 0.85
        )

    def select_pulloff_point(
        self,
        patrol_xy: Tuple[float, float],
        forklift_xy: Optional[Tuple[float, float]] = None,
    ) -> PatrolWaypoint:
        """지게차 경로 밖 안전 대피 웨이포인트를 고릅니다.

        기본은 에어록 쪽 세이프존입니다 (격리 레인 Q_SAFE, 청정 레인 HOME_SAFE). 지게차가 이미 차폐벽 안 같은 레인에서
        순찰 로봇과 세이프존 사이(서쪽)에 있을 때만 동쪽 끝 포켓으로 갑니다 (서쪽으로 가면 지게차와 정면으로 만남).
        지게차가 아직 차폐벽 밖이면 세이프존까지 갈 시간이 있습니다 (차폐문 근처에서 만나면 지게차가 서고,
        evaluate_forklift_yield 의 forklift_stopped 로 순찰 로봇은 계속 빠집니다)."""
        px, py = float(patrol_xy[0]), float(patrol_xy[1])
        p_lane = self.classify_lane(px, py)
        if p_lane == "CROSS_AISLE":
            sx, sy = self.yield_standoff_points["CROSS_AISLE"]
            return PatrolWaypoint("YIELD_PULLOFF", sx, sy, -math.pi / 2.0, "CROSS_AISLE", is_transition=True, patrol_only=True)

        def forklift_between(west_x: float) -> bool:
            if forklift_xy is None:
                return False
            fx, fy = float(forklift_xy[0]), float(forklift_xy[1])
            return (
                fx >= self.east_storage_x_min - 1.0          # 차폐문을 지나 레인에 들어옴 (포크 끝이 문틀에 걸린 경우 포함)
                and self.classify_lane(fx, fy) == p_lane
                and fx < px - 0.5
                and px > west_x + 3.0
            )

        if p_lane == "QUARANTINE":
            west_xy = self.q_safe_xy
            east_xy = (self.east_safe_x, self.q_safe_xy[1])
            sx, sy = east_xy if forklift_between(west_xy[0]) else west_xy
            return PatrolWaypoint("YIELD_PULLOFF", sx, sy, math.pi / 2.0, "QUARANTINE", is_transition=True, patrol_only=True)
        west_xy = self.home_safe_xy
        east_xy = (self.east_safe_x, self.clean_rear_safe_y)
        sx, sy = east_xy if forklift_between(west_xy[0]) else west_xy
        return PatrolWaypoint("YIELD_PULLOFF", sx, sy, math.pi, "CLEAN", is_transition=True, patrol_only=True)

    def build_return_home_route(self, current_xy: Tuple[float, float]) -> List[PatrolWaypoint]:
        """순찰 종료 후 지게차 주행 통로에 정차해 길을 막지 않도록(격리 구역이면 3단계 제염 에어록 경유) HOME_SAFE 로 귀환합니다."""
        if math.hypot(current_xy[0] - self.home_safe_xy[0], current_xy[1] - self.home_safe_xy[1]) <= 0.90:
            return []
        cur_lane = self.classify_lane(current_xy[0], current_xy[1])
        route: List[PatrolWaypoint] = []
        if cur_lane == "QUARANTINE":
            if current_xy[1] < self.q_safe_xy[1] - 0.50:
                route.append(
                    PatrolWaypoint("Q_SAFE", self.q_safe_xy[0], self.q_safe_xy[1], math.pi / 2.0, "QUARANTINE", is_transition=True, patrol_only=True)
                )
            if self.has_patrol_airlock:
                route.extend([
                    PatrolWaypoint("AIRLOCK_SOUTH_WAIT", self.airlock_south_wait_xy[0], self.airlock_south_wait_xy[1], math.pi / 2.0, "CROSS_AISLE", is_transition=True),
                    PatrolWaypoint("AIRLOCK_INSIDE", self.airlock_inside_xy[0], self.airlock_inside_xy[1], math.pi / 2.0, "CROSS_AISLE", is_transition=True, decon_dwell_sec=self.decon_dwell_sec),
                    PatrolWaypoint("AIRLOCK_NORTH_EXIT", self.airlock_north_wait_xy[0], self.airlock_north_wait_xy[1], math.pi, "CROSS_AISLE", is_transition=True),
                ])
            else:
                route.extend([
                    PatrolWaypoint("CROSS_AISLE_S", self.cross_aisle_x, self.quarantine_lane_y, math.pi / 2.0, "CROSS_AISLE", is_transition=True),
                    PatrolWaypoint("CROSS_AISLE_MID", self.cross_aisle_x, 0.0, math.pi / 2.0, "CROSS_AISLE", is_transition=True, decon_dwell_sec=self.decon_dwell_sec),
                    PatrolWaypoint("CROSS_AISLE_N", self.cross_aisle_x, self.clean_lane_y, math.pi, "CROSS_AISLE", is_transition=True),
                ])
        elif cur_lane == "CROSS_AISLE" and self.has_patrol_airlock:
            route.append(
                PatrolWaypoint("AIRLOCK_NORTH_EXIT", self.airlock_north_wait_xy[0], self.airlock_north_wait_xy[1], math.pi, "CROSS_AISLE", is_transition=True)
            )
        route.append(
            PatrolWaypoint("HOME_SAFE", self.home_safe_xy[0], self.home_safe_xy[1], 0.0, "CLEAN", is_transition=True, patrol_only=True)
        )
        return route

    def classify_lane(self, x: float, y: float) -> str:
        if self.has_patrol_airlock:
            # 에어록 통로 구간만 CROSS_AISLE (양 끝 대기점은 각 레인 중심선 위라 레인으로 판정)
            if abs(x - self.cross_aisle_x) <= 1.0 and (self.airlock_south_wait_xy[1] + 0.05 <= y <= self.airlock_north_wait_xy[1] - 0.05):
                return "CROSS_AISLE"
            return "CLEAN" if y >= self.storage_divider_y else "QUARANTINE"
        if x >= self.cross_aisle_x - 1.0:
            return "CROSS_AISLE"
        return "CLEAN" if y >= self.storage_divider_y else "QUARANTINE"

    def build_route(
        self,
        target_zones: List[str],
        start_xy: Tuple[float, float],
        *,
        include_rear_aisle: bool = False,
    ) -> List[PatrolWaypoint]:
        """Build collision-free patrol waypoint sequence with East Cross-Aisle / Patrol Airlock transitions."""
        default_zones = [z for z in ("B", "A", "Q2", "Q1") if z in self.zone_waypoints] if self.has_patrol_airlock else ["A", "B", "Q2", "Q1"]
        zones = list(target_zones) if target_zones else default_zones
        route: List[PatrolWaypoint] = []
        cur_lane = self.classify_lane(start_xy[0], start_xy[1])

        for z_id in zones:
            if z_id not in self.zone_waypoints:
                continue
            target = self.zone_waypoints[z_id]
            # Crossing between North (CLEAN) and South (QUARANTINE) must pass through East Cross-Aisle / Patrol Airlock
            if cur_lane in ("CLEAN", "QUARANTINE") and target.lane != cur_lane:
                if self.has_patrol_airlock:
                    if cur_lane == "CLEAN":
                        route.extend([
                            PatrolWaypoint("AIRLOCK_NORTH_WAIT", self.airlock_north_wait_xy[0], self.airlock_north_wait_xy[1], -math.pi / 2.0, "CROSS_AISLE", is_transition=True),
                            PatrolWaypoint("AIRLOCK_INSIDE", self.airlock_inside_xy[0], self.airlock_inside_xy[1], -math.pi / 2.0, "CROSS_AISLE", is_transition=True),
                            PatrolWaypoint("AIRLOCK_SOUTH_EXIT", self.airlock_south_wait_xy[0], self.airlock_south_wait_xy[1], math.pi, "CROSS_AISLE", is_transition=True),
                        ])
                    else:
                        route.extend([
                            PatrolWaypoint("AIRLOCK_SOUTH_WAIT", self.airlock_south_wait_xy[0], self.airlock_south_wait_xy[1], math.pi / 2.0, "CROSS_AISLE", is_transition=True),
                            PatrolWaypoint("AIRLOCK_INSIDE", self.airlock_inside_xy[0], self.airlock_inside_xy[1], math.pi / 2.0, "CROSS_AISLE", is_transition=True, decon_dwell_sec=self.decon_dwell_sec),
                            PatrolWaypoint("AIRLOCK_NORTH_EXIT", self.airlock_north_wait_xy[0], self.airlock_north_wait_xy[1], math.pi, "CROSS_AISLE", is_transition=True),
                        ])
                elif cur_lane == "CLEAN":
                    route.append(
                        PatrolWaypoint(
                            "CROSS_AISLE_N", self.cross_aisle_x, self.clean_lane_y, -math.pi / 2.0,
                            "CROSS_AISLE", is_transition=True,
                        )
                    )
                    route.append(
                        PatrolWaypoint(
                            "CROSS_AISLE_MID", self.cross_aisle_x, 0.0, -math.pi / 2.0,
                            "CROSS_AISLE", is_transition=True,
                        )
                    )
                    route.append(
                        PatrolWaypoint(
                            "CROSS_AISLE_S", self.cross_aisle_x, self.quarantine_lane_y, math.pi,
                            "CROSS_AISLE", is_transition=True,
                        )
                    )
                else:
                    route.append(
                        PatrolWaypoint(
                            "CROSS_AISLE_S", self.cross_aisle_x, self.quarantine_lane_y, math.pi / 2.0,
                            "CROSS_AISLE", is_transition=True,
                        )
                    )
                    route.append(
                        PatrolWaypoint(
                            "CROSS_AISLE_MID", self.cross_aisle_x, 0.0, math.pi / 2.0,
                            "CROSS_AISLE", is_transition=True, decon_dwell_sec=self.decon_dwell_sec,
                        )
                    )
                    route.append(
                        PatrolWaypoint(
                            "CROSS_AISLE_N", self.cross_aisle_x, self.clean_lane_y, math.pi,
                            "CROSS_AISLE", is_transition=True,
                        )
                    )
            route.append(target)
            if include_rear_aisle and z_id in self.rear_inspection_waypoints:
                route.extend(self.rear_inspection_waypoints[z_id])
            cur_lane = target.lane

        return route

    def forklift_engages_lane(self, forklift_xy: Tuple[float, float], lane: str, *, carrying: bool = False) -> bool:
        """지게차가 보관 레인(CLEAN | QUARANTINE)을 실제로 점유하거나 곧 들어올 것인지.

        - 짐을 실음: 그 레인 임무의 짐(오버팩 · 적재 팔레트)을 들고 저장 구역으로 가는 중 (짐을 실으면 최대 2.5 m/s 라
          문 앞에서 잠그면 순찰 로봇이 비킬 시간이 없으므로 짐을 드는 순간부터 잠급니다)
        - 레인 안: 차폐벽 동쪽(x >= east_storage_x_min)이고 그 레인 쪽 y
        - 다가옴: 차폐벽 서쪽에서 그 레인 차폐문 중심까지 lane_lock_approach_m 이내 (빈 차로 다가올 때)
        """
        if carrying:
            return True
        fx, fy = float(forklift_xy[0]), float(forklift_xy[1])
        lane = str(lane).upper()
        if fx >= self.east_storage_x_min and self.classify_lane(fx, fy) == lane:
            return True
        gate = self.clean_gate_xy if lane == "CLEAN" else self.quarantine_gate_xy
        return fx < self.east_storage_x_min and math.hypot(fx - gate[0], fy - gate[1]) <= self.lane_lock_approach_m

    def airlock_north_crossing_clear(self, forklift_xy: Optional[Tuple[float, float]]) -> bool:
        """에어록 북쪽 출구(청정 레인 위, 청정 차폐문에서 약 1.8 m)를 건너 HOME_SAFE 로 가도 되는지.

        지게차 위치를 알고, 출구와 청정 차폐문 모두에서 crossing_clear_m 이상 떨어져 있어야 합니다."""
        if not self.has_patrol_airlock or forklift_xy is None:
            return False
        fx, fy = float(forklift_xy[0]), float(forklift_xy[1])
        ex, ey = self.airlock_north_wait_xy
        gx, gy = self.clean_gate_xy
        return math.hypot(fx - ex, fy - ey) >= self.crossing_clear_m and math.hypot(fx - gx, fy - gy) >= self.crossing_clear_m

    def is_airlock_north_crossing(self, patrol_xy: Tuple[float, float], next_wp: Optional[PatrolWaypoint]) -> bool:
        """에어록 안(또는 북쪽 출구)에서 북쪽 출구로 나가는 중인지."""
        if not self.has_patrol_airlock or next_wp is None:
            return False
        ex, ey = self.airlock_north_wait_xy
        if math.hypot(next_wp.x - ex, next_wp.y - ey) > 0.5:
            return False
        px, py = float(patrol_xy[0]), float(patrol_xy[1])
        return abs(px - ex) <= 1.0 and (self.airlock_inside_xy[1] - 0.5) <= py <= (ey + 0.5)

    def evaluate_forklift_yield(
        self,
        patrol_xy: Tuple[float, float],
        forklift_xy: Optional[Tuple[float, float]],
        next_wp: Optional[PatrolWaypoint] = None,
        yield_distance_m: float = 2.6,
        gate_clearance_m: float = 2.0,
        *,
        active_forklift_lanes: Sequence[str] = (),
        forklift_carrying: bool = False,
        forklift_stopped: bool = False,
    ) -> YieldDecision:
        """Give Forklift B/C strict right-of-way in shared aisles and shielded gates.

        forklift_carrying: 지게차가 짐을 들고 있음 (매니저 임무 레인 잠금을 바로 적용)
        forklift_stopped: 지게차가 서 있음 (순찰 로봇 때문에 양보 중일 수 있으므로 대피 이동은 막지 않음: 마주 보고 서로 기다리는 교착 방지)
        """
        locked_lanes = {str(x).upper() for x in (active_forklift_lanes or ())}
        if forklift_xy is None and not locked_lanes:
            return YieldDecision(False, "NO_FORKLIFT_DATA")

        px, py = patrol_xy
        p_lane = self.classify_lane(px, py)

        # 안전 대피 포켓(YIELD_PULLOFF / HOME_SAFE / Q_SAFE)으로 빠져나가는 이동은 지게차와 초근접하지 않는 한 허용(통로 내 얼어붙음 방지)
        if next_wp is not None and next_wp.zone_id in ("YIELD_PULLOFF", "HOME_SAFE", "Q_SAFE"):
            # 지게차가 서 있으면(대개 순찰 로봇에게 길을 비워 달라고 기다리는 중) 대피를 멈추지 않습니다.
            # 여기서 순찰 로봇까지 서면 지게차와 마주 본 채 둘 다 움직이지 않습니다.
            if forklift_xy is not None and not forklift_stopped:
                fx0, fy0 = forklift_xy
                if p_lane == self.classify_lane(fx0, fy0) and math.hypot(px - fx0, py - fy0) <= 1.8:
                    return YieldDecision(True, "YIELD_CLOSE_DURING_PULLOFF", standoff_xy=(next_wp.x, next_wp.y))
            return YieldDecision(False, "PULLOFF_EVACUATION")

        # 격리 -> 청정 건너가기: 지게차가 출구 · 청정 차폐문에서 멀면 에어록 북쪽 출구로 나갑니다.
        # 나간 뒤 청정 레인이 여전히 잠겨 있으면 내비게이터가 곧바로 HOME_SAFE 로 대피시켜 거기서 기다립니다.
        if self.is_airlock_north_crossing(patrol_xy, next_wp) and self.airlock_north_crossing_clear(forklift_xy):
            return YieldDecision(False, "CROSSING_TO_HOME")

        if forklift_xy is not None:
            fx, fy = forklift_xy
            dist = math.hypot(px - fx, py - fy)
            f_lane = self.classify_lane(fx, fy)

            # 1. Shared shielded gate Zone Lock check (never enter a gate occupied or being aligned by Forklift B/C)
            for gate_name, gate_lane, (gx, gy) in (
                ("clean_gate", "CLEAN", self.clean_gate_xy),
                ("quarantine_gate", "QUARANTINE", self.quarantine_gate_xy),
            ):
                forklift_in_gate = math.hypot(fx - gx, fy - gy) <= gate_clearance_m
                patrol_near_gate = math.hypot(px - gx, py - gy) <= (gate_clearance_m + 1.0)
                if forklift_in_gate and patrol_near_gate:
                    pull = self.select_pulloff_point(patrol_xy, forklift_xy)
                    return YieldDecision(
                        True,
                        f"YIELD_GATE_LOCK:{gate_name}",
                        standoff_xy=(pull.x, pull.y),
                    )
                # 지게차가 차폐문 서쪽 정렬 구간(문 중심 -3.6 m 이내, |y - 문| <= 2.2 m)에 진입하면 해당 레인 사전 잠금
                if (self.east_storage_x_min - 3.6) <= fx < self.east_storage_x_min and abs(fy - gy) <= 2.2:
                    locked_lanes.add(gate_lane)

            # 2. Same-lane close proximity check (Forklift carries heavy load -> strict right-of-way)
            if p_lane == f_lane and dist <= yield_distance_m:
                pull = self.select_pulloff_point(patrol_xy, forklift_xy)
                return YieldDecision(
                    True,
                    f"YIELD_SAME_LANE:{p_lane} dist={dist:.2f}m",
                    standoff_xy=(pull.x, pull.y),
                )

            # 2b. Aisle-level mutual exclusion (Aisle Lock): prohibit simultaneous presence in the same
            # storage aisle when Forklift is operating east of the central shielding wall.
            # 단, 순찰로봇이 이미 청정 북쪽 적재 구역(20.5 <= y < 25.0) 안에 있으면 갇히지 않고 빠져나가도록 허용하고,
            # 안전 포켓(뒤통로 y >= 25.0, Q_SAFE, 에어록) 안에서는 안전 구역 간 이동만 허용하고 공유 통로 진입 전 대기합니다.
            if f_lane in ("CLEAN", "QUARANTINE") and fx >= self.east_storage_x_min:
                in_north_clean = p_lane == "CLEAN" and py >= 20.5
                in_pocket = self.is_in_safe_pocket(patrol_xy)
                next_is_safe = next_wp is not None and (
                    next_wp.lane != f_lane or self.is_in_safe_pocket((next_wp.x, next_wp.y))
                )
                if p_lane == f_lane and not (in_north_clean or in_pocket):
                    pull = self.select_pulloff_point(patrol_xy, forklift_xy)
                    return YieldDecision(
                        True,
                        f"YIELD_AISLE_LOCK:{f_lane} dist={dist:.2f}m",
                        standoff_xy=(pull.x, pull.y),
                    )
                if (
                    next_wp is not None
                    and next_wp.lane == f_lane
                    and not next_is_safe
                    and not (in_north_clean and not in_pocket)
                ):
                    hold_xy = (px, py) if (p_lane == f_lane and in_pocket) else self.yield_standoff_points.get("CROSS_AISLE")
                    return YieldDecision(
                        True,
                        f"YIELD_AISLE_LOCK:{f_lane} hold_at={p_lane}",
                        standoff_xy=hold_xy,
                    )

            # 3. Target waypoint directly occupied by Forklift
            if next_wp is not None and math.hypot(fx - next_wp.x, fy - next_wp.y) <= 1.6:
                pull = self.select_pulloff_point(patrol_xy, forklift_xy)
                return YieldDecision(
                    True,
                    f"YIELD_WAYPOINT_OCCUPIED:{next_wp.zone_id}",
                    standoff_xy=(pull.x, pull.y),
                )

        # 4. Manager mission-level lane lock (active EXCHANGE -> CLEAN, OVERPACK -> QUARANTINE)
        #    지게차 위치를 알면 실제로 그 레인에 들어와 있거나 차폐문에 다가오는 동안만 잠급니다 (위치 기준 잠금).
        #    위치를 모르면(None) 보수적으로 임무 잠금을 그대로 따릅니다 (유효 시간은 호출하는 쪽이 정함).
        for locked_lane in ("QUARANTINE", "CLEAN"):
            if locked_lane not in locked_lanes:
                continue
            if forklift_xy is not None and not self.forklift_engages_lane(forklift_xy, locked_lane, carrying=forklift_carrying):
                continue
            next_enters_shared = (
                next_wp is not None
                and next_wp.lane == locked_lane
                and not self.is_in_safe_pocket((next_wp.x, next_wp.y))
            )
            if p_lane != locked_lane and next_enters_shared:
                hold_xy = (px, py) if self.is_in_safe_pocket(patrol_xy) else self.yield_standoff_points.get("CROSS_AISLE")
                return YieldDecision(
                    True,
                    f"YIELD_LANE_LOCK:{locked_lane} hold_at={p_lane}",
                    standoff_xy=hold_xy,
                )
            if p_lane == locked_lane:
                if self.is_in_safe_pocket(patrol_xy):
                    if next_enters_shared:
                        return YieldDecision(
                            True,
                            f"YIELD_LANE_LOCK:{locked_lane} hold_at_safe_pocket",
                            standoff_xy=(px, py),
                        )
                elif not (locked_lane == "CLEAN" and py >= 20.5):
                    pull = self.select_pulloff_point(patrol_xy, forklift_xy)
                    return YieldDecision(
                        True,
                        f"YIELD_LANE_LOCK:{locked_lane}",
                        standoff_xy=(pull.x, pull.y),
                    )

        return YieldDecision(False, "CLEAR")

    def plan_detour_on_block(
        self,
        blocked_wp: PatrolWaypoint,
        remaining_wps: List[PatrolWaypoint],
        patrol_xy: Tuple[float, float],
    ) -> DetourDecision:
        """Compute deterministic recovery when Nav2 cannot traverse a fully blocked aisle."""
        if blocked_wp.zone_id.startswith("AIRLOCK_"):
            return DetourDecision(
                action="ABORT",
                detour_waypoints=[],
                reason=f"Airlock waypoint {blocked_wp.zone_id} blocked; cannot bypass airlock",
            )
        # If there are still waypoints in the opposite lane, detour via East Cross-Aisle
        other_lane_wps = [w for w in remaining_wps if not w.is_transition and w.lane != blocked_wp.lane]
        if other_lane_wps:
            target_zones = [w.zone_id for w in other_lane_wps]
            detour_route = self.build_route(target_zones, patrol_xy)
            return DetourDecision(
                action="DETOUR_VIA_CROSS_AISLE",
                detour_waypoints=detour_route,
                reason=f"Zone {blocked_wp.zone_id} blocked; rerouting via East Cross-Aisle to {target_zones}",
            )

        # If another zone in the same lane remains beyond the blocked one, skip the blocked zone
        same_lane_remaining = [
            w for w in remaining_wps if not w.is_transition and w.zone_id != blocked_wp.zone_id
        ]
        if same_lane_remaining:
            return DetourDecision(
                action="SKIP_ZONE",
                detour_waypoints=same_lane_remaining,
                reason=f"Zone {blocked_wp.zone_id} blocked; skipping to remaining zones {[w.zone_id for w in same_lane_remaining]}",
            )

        return DetourDecision(
            action="ABORT",
            detour_waypoints=[],
            reason=f"Final patrol target {blocked_wp.zone_id} unreachable due to lane blockage",
        )

    def check_dose_spike(self, zone_id: str, ambient_dose_msvh: float) -> DoseAlertPayload:
        """Evaluate ambient dose rate against patrol-lane alert threshold (default 1.0 mSv/h)."""
        if ambient_dose_msvh >= self.zone_dose_alert_msvh * 2.0:
            return DoseAlertPayload(
                triggered=True,
                severity="HIGH",
                zone_id=zone_id,
                dose_msvh=ambient_dose_msvh,
                summary=f"Critical ambient dose {ambient_dose_msvh:.2f} mSv/h in {zone_id} (>= {self.zone_dose_alert_msvh * 2.0:.1f})",
            )
        if ambient_dose_msvh >= self.zone_dose_alert_msvh:
            return DoseAlertPayload(
                triggered=True,
                severity="MEDIUM",
                zone_id=zone_id,
                dose_msvh=ambient_dose_msvh,
                summary=f"Ambient dose spike {ambient_dose_msvh:.2f} mSv/h in {zone_id} (>= {self.zone_dose_alert_msvh:.1f})",
            )
        return DoseAlertPayload(
            triggered=False,
            severity="LOW",
            zone_id=zone_id,
            dose_msvh=ambient_dose_msvh,
            summary="Normal ambient dose",
        )
