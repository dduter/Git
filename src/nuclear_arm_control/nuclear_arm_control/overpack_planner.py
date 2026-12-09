"""Zero-drop 320L Overpack encapsulation & lid-sealing trajectory planner for KUKA KR210 #2.

Enforces all Day 1 frozen safety & physical rules from config/drum_specs.yaml:
- Valid 200L DAW drum payload <= 180 kg (KUKA KR210 210 kg - ~30 kg rim clamp)
- ISO 10218 dock handoff interlock check before starting
- Strict 0.05 m/s vertical descent speed into hollow 320L overpack (40 mm radial clearance)
- 0.0 mm drop height: drum bottom contacts overpack floor before mechanical rim clamp release
- 5 kg shielded 320L lid placement & sealing before Forklift B Quarantine dispatch
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Tuple
import numpy as np


@dataclass(frozen=True)
class OverpackCellGeometry:
    """Local coordinates around KUKA KR210 #2 base at (0, 0, 0)."""

    drum_pickup_xy: Tuple[float, float] = (0.0, 1.55)
    drum_pickup_base_z: float = 0.15            # Transfer stand top Z (m)
    overpack_xy: Tuple[float, float] = (1.55, 0.0)
    lid_stand_xy: Tuple[float, float] = (0.95, -1.20)
    lid_stand_top_z: float = 0.40               # Lid dispenser stand top Z (m)
    pallet_height_m: float = 0.15
    overpack_floor_thickness_m: float = 0.03
    lid_thickness_m: float = 0.04
    clamp_stalk_length_m: float = 0.24          # Slim vertical stalk reaching 71 mm into 320L mouth
    rim_clearance_margin_m: float = 0.14        # Drum bottom clearance above 320L rim during transfer


@dataclass(frozen=True)
class WaypointStep:
    phase: str
    target_flange_xyz: np.ndarray
    max_speed_mps: float
    clamp_cmd: str = "NONE"                     # NONE, LOCK_DRUM, RELEASE_DRUM, LOCK_LID, RELEASE_LID
    dwell_sec: float = 0.0


class OverpackSequencePlanner:
    """Builds and validates the 15-phase zero-drop 320L overpack + lid-sealing sequence."""

    def __init__(self, drum_specs: dict, geom: OverpackCellGeometry | None = None):
        self.drum_specs = drum_specs
        self.geom = geom or OverpackCellGeometry()

        d200 = drum_specs["containers"]["drum_200l"]
        op320 = drum_specs["containers"]["overpack_320l"]
        safety = drum_specs["safety_rules"]

        self.drum_diameter_m = float(d200["outer_diameter_m"])
        self.drum_height_m = float(d200["height_m"])
        self.overload_stop_kg = float(d200["overload_stop_kg"])

        self.overpack_inner_diameter_m = float(op320["inner_diameter_m"])
        self.overpack_height_m = float(op320["height_m"])
        self.radial_clearance_m = (self.overpack_inner_diameter_m - self.drum_diameter_m) / 2.0

        self.descent_speed_mps = float(safety.get("overpack_descent_speed_mps", 0.05))
        self.drop_height_mm = float(safety.get("overpack_drop_height_mm", 0.0))
        self.lid_seal_required = bool(safety.get("overpack_lid_seal_required", True))

        self.transit_speed_mps = 0.35
        self.approach_speed_mps = 0.18

    @property
    def overpack_floor_top_z(self) -> float:
        return self.geom.pallet_height_m + self.geom.overpack_floor_thickness_m

    @property
    def overpack_rim_top_z(self) -> float:
        return self.overpack_floor_top_z + self.overpack_height_m

    @property
    def drum_seated_center_z(self) -> float:
        return self.overpack_floor_top_z + self.drum_height_m / 2.0

    @property
    def drum_seated_flange_z(self) -> float:
        # Zero-drop rule: release flange Z equals exact floor contact height + drop_height_mm (0.0)
        return self.overpack_floor_top_z + self.drum_height_m + self.geom.clamp_stalk_length_m + (self.drop_height_mm / 1000.0)

    @property
    def drum_clearance_flange_z(self) -> float:
        # Drum bottom clears 320L rim by rim_clearance_margin_m
        return self.overpack_rim_top_z + self.geom.rim_clearance_margin_m + self.drum_height_m + self.geom.clamp_stalk_length_m

    @property
    def lid_seated_flange_z(self) -> float:
        return self.overpack_rim_top_z + self.geom.lid_thickness_m + self.geom.clamp_stalk_length_m

    def check_preconditions(
        self,
        drum_mass_kg: float,
        forklift_in_overpack_dock: bool = False,
    ) -> Tuple[bool, str]:
        """Verify KUKA KR210 payload safety limit and ISO 10218 dock interlock before motion."""
        if drum_mass_kg > self.overload_stop_kg:
            return (
                False,
                f"OVERLOAD_BLOCKED: {drum_mass_kg:.1f}kg > {self.overload_stop_kg:.1f}kg (reroute to KR500/crane)",
            )
        if forklift_in_overpack_dock:
            return False, "HANDOFF_INTERLOCK_ACTIVE: Forklift B inside overpack dock ROI"
        return True, "PRECONDITIONS_OK"

    def check_overpack_radial_clearance(
        self,
        drum_xy: Tuple[float, float],
        safety_margin_m: float = 0.005,
    ) -> Tuple[bool, float]:
        """Return (is_safe, radial_error_m) against the 40 mm radial gap inside 320L overpack."""
        dx = float(drum_xy[0]) - self.geom.overpack_xy[0]
        dy = float(drum_xy[1]) - self.geom.overpack_xy[1]
        radial_err = float(np.hypot(dx, dy))
        allowed = max(0.0, self.radial_clearance_m - safety_margin_m)
        return radial_err <= allowed, radial_err

    def build_sequence(self) -> List[WaypointStep]:
        """Generate ordered Cartesian waypoints for zero-drop 200L insertion + 320L lid sealing."""
        g = self.geom
        px, py = g.drum_pickup_xy
        ox, oy = g.overpack_xy
        lx, ly = g.lid_stand_xy

        pickup_rim_flange_z = g.drum_pickup_base_z + self.drum_height_m + g.clamp_stalk_length_m
        pickup_hover_z = self.drum_clearance_flange_z
        overpack_mouth_entry_z = self.overpack_rim_top_z + 0.08 + self.drum_height_m + g.clamp_stalk_length_m
        overpack_seated_z = self.drum_seated_flange_z

        lid_pickup_z = g.lid_stand_top_z + g.lid_thickness_m + g.clamp_stalk_length_m
        lid_hover_z = self.overpack_rim_top_z + 0.35 + g.clamp_stalk_length_m
        lid_seated_z = self.lid_seated_flange_z

        home_xyz = np.array([1.20, 0.35, 1.95], dtype=np.float64)

        steps: List[WaypointStep] = [
            WaypointStep("HOME", home_xyz, self.transit_speed_mps),
            WaypointStep("APPROACH_DRUM", np.array([px, py, pickup_hover_z]), self.transit_speed_mps),
            WaypointStep("DESCEND_TO_RIM", np.array([px, py, pickup_rim_flange_z]), self.approach_speed_mps),
            WaypointStep("CLAMP_LOCK_DRUM", np.array([px, py, pickup_rim_flange_z]), self.descent_speed_mps, clamp_cmd="LOCK_DRUM", dwell_sec=0.4),
            WaypointStep("LIFT_DRUM", np.array([px, py, pickup_hover_z]), self.approach_speed_mps),
            WaypointStep("MOVE_OVER_OVERPACK", np.array([ox, oy, pickup_hover_z]), self.transit_speed_mps),
            WaypointStep("ALIGN_OVERPACK_MOUTH", np.array([ox, oy, overpack_mouth_entry_z]), self.approach_speed_mps, dwell_sec=0.25),
            # Strict zero-drop slow descent (0.05 m/s) to exact overpack floor contact (0 mm drop)
            WaypointStep("SLOW_DESCENT_SEAT", np.array([ox, oy, overpack_seated_z]), self.descent_speed_mps),
            WaypointStep("CLAMP_RELEASE_DRUM", np.array([ox, oy, overpack_seated_z]), self.descent_speed_mps, clamp_cmd="RELEASE_DRUM", dwell_sec=0.4),
            WaypointStep("RETRACT_FROM_OVERPACK", np.array([ox, oy, lid_hover_z]), self.approach_speed_mps),
        ]

        if self.lid_seal_required:
            steps.extend(
                [
                    WaypointStep("APPROACH_LID", np.array([lx, ly, lid_hover_z]), self.transit_speed_mps),
                    WaypointStep("DESCEND_TO_LID", np.array([lx, ly, lid_pickup_z]), self.approach_speed_mps),
                    WaypointStep("CLAMP_LOCK_LID", np.array([lx, ly, lid_pickup_z]), self.descent_speed_mps, clamp_cmd="LOCK_LID", dwell_sec=0.3),
                    WaypointStep("LIFT_LID", np.array([lx, ly, lid_hover_z]), self.approach_speed_mps),
                    WaypointStep("MOVE_LID_OVER_OVERPACK", np.array([ox, oy, lid_hover_z]), self.transit_speed_mps),
                    WaypointStep("SEAT_LID", np.array([ox, oy, lid_seated_z]), self.descent_speed_mps),
                    WaypointStep("CLAMP_RELEASE_LID", np.array([ox, oy, lid_seated_z]), self.descent_speed_mps, clamp_cmd="RELEASE_LID", dwell_sec=0.3),
                    WaypointStep("RETRACT_AFTER_SEAL", np.array([ox, oy, lid_hover_z]), self.approach_speed_mps),
                ]
            )

        steps.append(WaypointStep("RETURN_HOME", home_xyz, self.transit_speed_mps))
        return steps


def interpolate_cartesian_target(
    current_target: np.ndarray,
    goal: np.ndarray,
    max_speed_mps: float,
    dt: float,
) -> Tuple[np.ndarray, bool]:
    """Advance an interpolated Cartesian reference point at <= max_speed_mps."""
    diff = goal - current_target
    dist = float(np.linalg.norm(diff))
    step = max_speed_mps * dt
    if dist <= max(step, 1e-4):
        return goal.copy(), True
    return current_target + diff * (step / dist), False
