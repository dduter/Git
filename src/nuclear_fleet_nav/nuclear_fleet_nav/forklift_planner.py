"""Pure-Python Forklift B logistics route planner, speed-limit governor, gate Zone Lock, and decon policy.

Implements Blueprint & config/drum_specs.yaml + config/facility_zones.yaml rules:
- Strict Clean vs Quarantine 2-lane physical separation (cross-lane mismatch -> SAFETY_STOP)
- Loaded speed limit: 0.5 m/s when carrying payload (4-drum Clean batch ~745 kg or 320L overpack ~240 kg),
  1.0 m/s when returning unloaded
- Shielded Gate Zone Lock (max_robots_per_gate = 1): checks Nova Carter position before entering
  clean_gate or quarantine_gate
- Quarantine Gate 3.0s automatic decontamination checkpoint (decon_checkpoint_xy = [-0.8, -2.5])
  before returning to reception/home after Quarantine drop-off
- East Cross-Aisle detour fallback if main aisle is blocked
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Tuple


@dataclass
class ForkliftStep:
    phase: str              # APPROACH_DOCK, STRAP_LOCK, LIFT_PALLET, WAIT_GATE, TRANSIT, DETOUR, DROP_PALLET, DECON_CHECK, RETURN
    label: str
    x: float
    y: float
    yaw_rad: float
    max_speed_mps: float
    dwell_sec: float = 0.0
    requires_gate: Optional[str] = None   # "clean_gate" or "quarantine_gate"
    is_loaded: bool = False


@dataclass
class TransportPlanResult:
    valid: bool
    error_code: str         # "OK", "SAFETY_STOP", "DOCK_FAIL"
    reason: str
    steps: List[ForkliftStep] = field(default_factory=list)
    loaded_speed_mps: float = 0.5
    empty_speed_mps: float = 1.0


@dataclass
class GateLockDecision:
    can_enter: bool
    reason: str


class ForkliftPlanner:
    """Deterministic Forklift B mission planner enforcing nuclear logistics safety rules."""

    MAX_PALLET_PAYLOAD_KG = 900.0  # 4 x 180kg drums + 25kg pallet + safety margin

    def __init__(self, facility_zones: dict, drum_specs: dict):
        self.facility_zones = facility_zones
        self.drum_specs = drum_specs

        rules = drum_specs.get("safety_rules", {})
        self.empty_max_mps: float = float(rules.get("forklift_empty_max_mps", 1.0))
        self.loaded_max_mps: float = float(rules.get("forklift_loaded_max_mps", 0.5))
        self.decon_dwell_sec: float = float(rules.get("quarantine_decon_checkpoint_sec", 3.0))

        lanes = facility_zones["lanes"]
        self.clean_lane_y: float = float(lanes["clean_lane"]["y_center_m"])
        self.quarantine_lane_y: float = float(lanes["quarantine_lane"]["y_center_m"])
        self.cross_aisle_x: float = float(lanes["cross_aisle_east"]["x_center_m"])

        gates = facility_zones["gates"]
        self.clean_gate_xy: Tuple[float, float] = tuple(map(float, gates["clean_gate"]["center_xy"]))
        self.quarantine_gate_xy: Tuple[float, float] = tuple(map(float, gates["quarantine_gate"]["center_xy"]))
        self.decon_checkpoint_xy: Tuple[float, float] = tuple(
            map(float, gates["quarantine_gate"].get("decon_checkpoint_xy", [-0.8, -2.5]))
        )
        self.home_xy: Tuple[float, float] = tuple(map(float, facility_zones["robots"]["forklift_b"]["home_xy"]))

        self.storage_zones: Dict[str, dict] = facility_zones["storage_zones"]
        self.clean_docks: Dict[str, Tuple[float, float]] = {
            k: tuple(map(float, v)) for k, v in facility_zones["cells"]["kuka_1_sorter"]["clean_pallet_docks_xy"].items()
        }
        self.overpack_dock_xy: Tuple[float, float] = tuple(
            map(float, facility_zones["cells"]["kuka_2_overpack"]["overpack_pallet_dock_xy"])
        )

    def speed_limit_for_load(self, loaded: bool, payload_mass_kg: float = 0.0) -> float:
        if loaded and payload_mass_kg > 0.0:
            return self.loaded_max_mps
        return self.loaded_max_mps if loaded else self.empty_max_mps

    def check_gate_zone_lock(
        self,
        gate_name: str,
        patrol_xy: Optional[Tuple[float, float]],
        clearance_m: float = 2.0,
    ) -> GateLockDecision:
        """Enforce max_robots_per_gate = 1 before crossing a shielded gate."""
        if patrol_xy is None:
            return GateLockDecision(True, "NO_PATROL_DATA")
        gx, gy = self.clean_gate_xy if gate_name == "clean_gate" else self.quarantine_gate_xy
        dist = math.hypot(patrol_xy[0] - gx, patrol_xy[1] - gy)
        if dist <= clearance_m:
            return GateLockDecision(False, f"GATE_LOCK_WAIT:{gate_name} patrol_dist={dist:.2f}m")
        return GateLockDecision(True, f"GATE_CLEAR:{gate_name}")

    def build_transport_plan(
        self,
        lane: str,
        target_zone: str,
        target_slot_index: int = 0,
        payload_mass_kg: float = 0.0,
        strap_lock_required: bool = True,
        pickup_xy: Optional[Tuple[float, float]] = None,
        dropoff_xy: Optional[Tuple[float, float]] = None,
    ) -> TransportPlanResult:
        lane_u = str(lane).upper()
        zone_u = str(target_zone).upper()

        if lane_u not in ("CLEAN", "QUARANTINE"):
            return TransportPlanResult(False, "SAFETY_STOP", f"Invalid lane '{lane}' (must be CLEAN or QUARANTINE)")
        if zone_u not in self.storage_zones:
            return TransportPlanResult(False, "DOCK_FAIL", f"Unknown storage zone '{target_zone}'")

        zcfg = self.storage_zones[zone_u]
        expected_lane = str(zcfg["lane"]).upper()
        if lane_u != expected_lane:
            return TransportPlanResult(
                False,
                "SAFETY_STOP",
                f"Cross-contamination blocked: lane={lane_u} cannot deliver to zone={zone_u} (lane={expected_lane})",
            )

        if payload_mass_kg > self.MAX_PALLET_PAYLOAD_KG:
            return TransportPlanResult(
                False,
                "SAFETY_STOP",
                f"Pallet overload {payload_mass_kg:.1f}kg > {self.MAX_PALLET_PAYLOAD_KG:.1f}kg limit",
            )

        # Resolve pickup dock coordinates
        if pickup_xy is None:
            if lane_u == "CLEAN":
                pickup_xy = self.clean_docks.get(zone_u, (-2.2, self.clean_lane_y))
            else:
                pickup_xy = self.overpack_dock_xy

        # Resolve bay entry & slot coordinates
        entry_x, entry_y = map(float, zcfg["entry_xy"])
        slots = zcfg.get("slots_xy", [])
        if dropoff_xy is None:
            if slots and 0 <= target_slot_index < len(slots):
                dropoff_xy = (float(slots[target_slot_index][0]), float(slots[target_slot_index][1]))
            else:
                dropoff_xy = (entry_x, entry_y)

        lane_y = self.clean_lane_y if lane_u == "CLEAN" else self.quarantine_lane_y
        gate_name = "clean_gate" if lane_u == "CLEAN" else "quarantine_gate"
        gate_x, gate_y = self.clean_gate_xy if lane_u == "CLEAN" else self.quarantine_gate_xy
        bay_yaw = math.pi / 2.0 if lane_u == "CLEAN" else -math.pi / 2.0

        loaded_v = self.speed_limit_for_load(True, payload_mass_kg)
        empty_v = self.speed_limit_for_load(False, 0.0)

        steps: List[ForkliftStep] = [
            # 1. Approach pickup dock (unloaded -> 1.0 m/s)
            ForkliftStep("APPROACH_DOCK", f"DOCK_{zone_u}", pickup_xy[0], pickup_xy[1], math.pi, empty_v),
        ]
        # 2. Engage strap lock & lift pallet
        if strap_lock_required:
            steps.append(
                ForkliftStep("STRAP_LOCK", f"STRAP_{zone_u}", pickup_xy[0], pickup_xy[1], 0.0, loaded_v, dwell_sec=1.0, is_loaded=True)
            )
        steps.append(
            ForkliftStep("LIFT_PALLET", f"LIFT_{zone_u}", pickup_xy[0], pickup_xy[1], 0.0, loaded_v, dwell_sec=1.0, is_loaded=True)
        )
        # 3. Cross shielded gate under Zone Lock (loaded -> 0.5 m/s)
        steps.append(
            ForkliftStep(
                "WAIT_GATE",
                f"GATE_OUT_{lane_u}",
                gate_x + 0.8,
                gate_y,
                0.0,
                loaded_v,
                requires_gate=gate_name,
                is_loaded=True,
            )
        )
        # 4. Transit along dedicated lane to target bay aisle point (loaded -> 0.5 m/s)
        steps.append(
            ForkliftStep("TRANSIT", f"AISLE_{zone_u}", entry_x, lane_y, bay_yaw, loaded_v, is_loaded=True)
        )
        # 5. Drop pallet at bay entry/slot
        steps.append(
            ForkliftStep(
                "DROP_PALLET",
                f"DROP_{zone_u}_S{target_slot_index}",
                dropoff_xy[0],
                dropoff_xy[1],
                bay_yaw,
                loaded_v,
                dwell_sec=1.5,
                is_loaded=True,
            )
        )
        # 6. Back out to aisle centerline (now empty -> 1.0 m/s)
        steps.append(
            ForkliftStep("RETURN", f"BACKOUT_{zone_u}", entry_x, lane_y, math.pi, empty_v, is_loaded=False)
        )
        # 7. Return through shielded gate; Quarantine lane requires 3.0s decon checkpoint!
        if lane_u == "QUARANTINE":
            steps.append(
                ForkliftStep(
                    "RETURN",
                    "DECON_CHECKPOINT",
                    self.decon_checkpoint_xy[0],
                    self.decon_checkpoint_xy[1],
                    math.pi,
                    empty_v,
                    dwell_sec=self.decon_dwell_sec,
                    requires_gate="quarantine_gate",
                    is_loaded=False,
                )
            )
        else:
            steps.append(
                ForkliftStep(
                    "RETURN",
                    "HOME_CLEAN",
                    self.home_xy[0],
                    self.home_xy[1],
                    0.0,
                    empty_v,
                    is_loaded=False,
                )
            )

        return TransportPlanResult(
            valid=True,
            error_code="OK",
            reason=f"{lane_u} transport to {zone_u} slot {target_slot_index} planned ({len(steps)} steps)",
            steps=steps,
            loaded_speed_mps=loaded_v,
            empty_speed_mps=empty_v,
        )

    def build_detour_steps(self, target_zone: str, payload_mass_kg: float) -> List[ForkliftStep]:
        """East Cross-Aisle detour if primary lane segment is blocked."""
        zcfg = self.storage_zones[str(target_zone).upper()]
        ex = float(zcfg["entry_xy"][0])
        lane_u = str(zcfg["lane"]).upper()
        lane_y = self.clean_lane_y if lane_u == "CLEAN" else self.quarantine_lane_y
        loaded_v = self.speed_limit_for_load(True, payload_mass_kg)
        return [
            ForkliftStep("DETOUR", "CROSS_AISLE_MID", self.cross_aisle_x, 0.0, 0.0, loaded_v, is_loaded=True),
            ForkliftStep("DETOUR", f"DETOUR_{target_zone}", ex, lane_y, 0.0, loaded_v, is_loaded=True),
        ]
