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
from typing import Dict, List, Optional, Tuple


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

        # Safe pull-off pockets along East Cross-Aisle & lane margins for yielding to Forklift B
        cross_standoff = self.airlock_inside_xy if self.has_patrol_airlock else (self.cross_aisle_x, 0.0)
        self.yield_standoff_points: Dict[str, Tuple[float, float]] = {
            "CLEAN": (self.cross_aisle_x, self.clean_lane_y),
            "QUARANTINE": (self.cross_aisle_x, self.quarantine_lane_y),
            "CROSS_AISLE": cross_standoff,
        }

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

    def evaluate_forklift_yield(
        self,
        patrol_xy: Tuple[float, float],
        forklift_xy: Optional[Tuple[float, float]],
        next_wp: Optional[PatrolWaypoint] = None,
        yield_distance_m: float = 2.6,
        gate_clearance_m: float = 2.0,
    ) -> YieldDecision:
        """Give Forklift B strict right-of-way in shared aisles and shielded gates."""
        if forklift_xy is None:
            return YieldDecision(False, "NO_FORKLIFT_DATA")

        px, py = patrol_xy
        fx, fy = forklift_xy
        dist = math.hypot(px - fx, py - fy)
        p_lane = self.classify_lane(px, py)
        f_lane = self.classify_lane(fx, fy)

        # 1. Shared shielded gate Zone Lock check (never enter a gate occupied by Forklift B)
        for gate_name, (gx, gy) in (
            ("clean_gate", self.clean_gate_xy),
            ("quarantine_gate", self.quarantine_gate_xy),
        ):
            forklift_in_gate = math.hypot(fx - gx, fy - gy) <= gate_clearance_m
            patrol_near_gate = math.hypot(px - gx, py - gy) <= (gate_clearance_m + 1.0)
            if forklift_in_gate and patrol_near_gate:
                return YieldDecision(
                    True,
                    f"YIELD_GATE_LOCK:{gate_name}",
                    standoff_xy=self.yield_standoff_points.get(p_lane),
                )

        # 2. Same-lane close proximity check (Forklift B carries up to ~745 kg -> strict right-of-way)
        if p_lane == f_lane and dist <= yield_distance_m:
            return YieldDecision(
                True,
                f"YIELD_SAME_LANE:{p_lane} dist={dist:.2f}m",
                standoff_xy=self.yield_standoff_points.get(p_lane),
            )

        # 2b. Aisle-level mutual exclusion (Aisle Lock): prohibit simultaneous presence in the same
        # storage aisle when Forklift B is operating east of the central shielding wall.
        # 단, 순찰로봇이 이미 청정 저장고 북쪽 적재 구역(y >= 20.5, 팔레트 앞/뒷줄) 안에 있고 지게차와
        # 충분한 거리(> yield_distance_m)가 있으면 제자리에 얼어붙지 않고 빠져나가도록 허용(상호 교착 방지).
        if f_lane in ("CLEAN", "QUARANTINE") and fx >= self.east_storage_x_min:
            if p_lane == f_lane and not (p_lane == "CLEAN" and py >= 20.5):
                return YieldDecision(
                    True,
                    f"YIELD_AISLE_LOCK:{f_lane} dist={dist:.2f}m",
                    standoff_xy=self.yield_standoff_points.get(p_lane),
                )
            if next_wp is not None and next_wp.lane == f_lane and not (p_lane == "CLEAN" and py >= 20.5):
                return YieldDecision(
                    True,
                    f"YIELD_AISLE_LOCK:{f_lane} hold_at={p_lane}",
                    standoff_xy=self.yield_standoff_points.get("CROSS_AISLE"),
                )

        # 3. Target waypoint directly occupied by Forklift B
        if next_wp is not None and math.hypot(fx - next_wp.x, fy - next_wp.y) <= 1.6:
            return YieldDecision(
                True,
                f"YIELD_WAYPOINT_OCCUPIED:{next_wp.zone_id}",
                standoff_xy=self.yield_standoff_points.get(p_lane),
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
