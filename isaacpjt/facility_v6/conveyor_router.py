"""3-Branch Radiation-Ordered Conveyor Router & North/South Mockup Pallet Supply (v6.1).

CPU import-safe deterministic kinematic router coupled to `AutoDoorController`:
- Intake ordering along +X (HIGHEST -> LOWEST):
  [1] Diverter #1 (>2.0 mSv/h or Damaged) -> Enclosed Shielded Bypass -> Hot Cell
  [2] Diverter #2 (>4.0 Bq/cm^2) -> Decon Booth (In-Booth Sensor)
      - PASS (<=4.0 Bq/cm^2) -> Clean PASS Auto Shutter -> Clean Return Belt -> [3] Clean Pickup -> Original Grade (A or B)
      - FAIL (>4.0 Bq/cm^2)  -> Sealed Direct FAIL Shutter -> Hot Cell (Zero Open-Air Exposure!)
  [3] Clean Direct (MID A / LOW B) -> [3] Clean Pickup -> ARM #1 -> Load A (Short) or Load B
- North Empty Pallet Auto-Supply + Load A East Interlocked Cross-Transfer (pauses Lane B empty feed ~3s)
- South Empty 320L Overpack + 1x1 Pallet Auto-Supply + Internal 320L Lid Magazine + Sealed Exit Airlock
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Tuple

from isaacpjt.facility_v6.auto_door_controller import AutoDoorController
from isaacpjt.facility_v6.layout_spec import load_v6_config
from isaacpjt.facility_v6.mockup_pallet_factory import LidMagazineState, MockupPalletState


KORAD_DOSE_LIMIT_MSVH = 2.0
KORAD_SURFACE_LIMIT_BQ_CM2 = 4.0


@dataclass
class DrumSpecInput:
    drum_id: str
    legal_grade: str               # "A" (MID / ILW) or "B" (LOW / LLW) — Bq/g unchanged by surface decon
    dose_msvh: float               # >2.0 -> [1] High-Dose Bypass
    surface_bq_cm2: float = 0.5    # >4.0 -> [2] Decon Booth
    damaged: bool = False          # True -> [1] High-Dose/Damaged Bypass
    post_decon_bq_cm2: float = 1.2 # In-Booth Sensor reading after wet decon (>4.0 -> Direct FAIL Shutter)


@dataclass
class ActiveDrum:
    spec: DrumSpecInput
    route: str                     # HIGH_DOSE_BYPASS | DECON_PASS | DECON_FAIL | CLEAN_DIRECT
    waypoints: List[Tuple[float, float]]
    wp_index: int = 0
    xy: Tuple[float, float] = (-1.10, 14.55)
    z: float = 0.65
    state: str = "MOVING"          # MOVING | DECON_PROCESSING | HOTCELL_SEALING | DELIVERED
    dwell_remaining: float = 0.0
    exposed_to_open_air_while_contam: bool = False
    delivered_target: Optional[str] = None  # "LOAD_A" | "LOAD_B" | "SEALED_EXIT_DOCK"


class FacilityConveyorRouter:
    """Kinematic conveyor + North/South pallet + Lid Magazine + Auto-Door orchestrator."""

    def __init__(self, cfg: Optional[Dict] = None, door_ctrl: Optional[AutoDoorController] = None):
        self.cfg = cfg if cfg is not None else load_v6_config()
        self.doors = door_ctrl if door_ctrl is not None else AutoDoorController(self.cfg)
        self.belt_speed_mps = float(self.cfg["conveyors"]["speed_mps"])
        self.belt_z = float(self.cfg["conveyors"]["surface_z_m"])
        self.pallet_z = float(self.cfg["pallet_lanes"]["pallet_surface_z_m"])

        self.active_drums: Dict[str, ActiveDrum] = {}
        self.completed_drums: List[Dict] = []

        # Interlock state for Load A East cross-transfer over Lane B empty feed
        self.cross_transfer_interlock_remaining: float = 0.0
        self.lane_b_feed_paused: bool = False

        # Pallet & Lid Magazine states
        pl = self.cfg["pallet_lanes"]
        hc = self.cfg["enclosures"]["overpack_hot_cell"]
        self._pallet_seq = 0
        self.pallet_load_a = self._spawn_pallet("2x2_clean", "A", tuple(pl["north_lane_a_short"]["load_xy"]))
        self.pallet_load_b = self._spawn_pallet("2x2_clean", "B", tuple(pl["north_lane_b"]["load_xy"]))
        self.pallet_overpack = self._spawn_pallet("1x1_overpack", "OVERPACK", tuple(pl["south_overpack_lane"]["load_xy"]))
        self.outfeed_bay_a: List[MockupPalletState] = []
        self.outfeed_bay_b: List[MockupPalletState] = []
        self.outfeed_sealed_320l: List[MockupPalletState] = []
        self.lid_magazine = LidMagazineState(xy=tuple(hc["lid_magazine_xy"]), max_lids=8, remaining_lids=8)

        # Conveyor counters for SCADA telemetry
        self.route_counts = {
            "HIGH_DOSE_BYPASS": 0,
            "DECON_PASS": 0,
            "DECON_FAIL": 0,
            "CLEAN_DIRECT": 0,
        }

    def _spawn_pallet(self, kind: str, lane: str, xy: Tuple[float, float]) -> MockupPalletState:
        self._pallet_seq += 1
        return MockupPalletState(
            pallet_id=f"PAL_{lane}_{self._pallet_seq:03d}",
            kind=kind,
            lane=lane,
            xy=(float(xy[0]), float(xy[1])),
            z=self.pallet_z,
            state="LOADING",
        )

    def classify_route(self, spec: DrumSpecInput) -> str:
        """Radiation-ordered classification matching Diverter #1 -> #2 -> #3."""
        if spec.damaged or spec.dose_msvh > KORAD_DOSE_LIMIT_MSVH:
            return "HIGH_DOSE_BYPASS"
        if spec.surface_bq_cm2 > KORAD_SURFACE_LIMIT_BQ_CM2:
            if spec.post_decon_bq_cm2 <= KORAD_SURFACE_LIMIT_BQ_CM2:
                return "DECON_PASS"
            return "DECON_FAIL"
        return "CLEAN_DIRECT"

    def build_route_waypoints(self, route: str) -> List[Tuple[float, float]]:
        c = self.cfg["conveyors"]
        im = c["intake_mainline"]
        spawn = tuple(im["spawn_xy"])
        scanner = tuple(im["scanner_xy"])
        d1 = tuple(im["diverter_1_high_dose_xy"])
        d2 = tuple(im["diverter_2_surface_decon_xy"])
        pickup = tuple(im["clean_pickup_xy"])

        if route == "HIGH_DOSE_BYPASS":
            return [spawn, scanner] + [tuple(p) for p in c["enclosed_bypass_tunnel"]["waypoints_xy"]]
        if route == "DECON_PASS":
            return (
                [spawn, scanner, d1]
                + [tuple(p) for p in c["decon_intake_branch"]["waypoints_xy"]]
                + [tuple(p) for p in c["decon_pass_return_branch"]["waypoints_xy"][1:]]
            )
        if route == "DECON_FAIL":
            return (
                [spawn, scanner, d1]
                + [tuple(p) for p in c["decon_intake_branch"]["waypoints_xy"]]
                + [tuple(p) for p in c["decon_fail_direct_branch"]["waypoints_xy"][1:]]
            )
        return [spawn, scanner, d1, d2, pickup]

    def inject_drum(self, spec: DrumSpecInput) -> ActiveDrum:
        route = self.classify_route(spec)
        wps = self.build_route_waypoints(route)
        drum = ActiveDrum(spec=spec, route=route, waypoints=wps, wp_index=1, xy=wps[0], z=self.belt_z)
        self.active_drums[spec.drum_id] = drum
        self.route_counts[route] += 1
        return drum

    def _on_drum_arrived(self, drum: ActiveDrum) -> None:
        pl = self.cfg["pallet_lanes"]
        if drum.route in ("CLEAN_DIRECT", "DECON_PASS"):
            # ARM #1 places onto original legal grade (MID -> Load A Short, LOW -> Load B)
            if drum.spec.legal_grade.upper() == "A":
                self.pallet_load_a.add_drum(drum.spec.drum_id)
                drum.delivered_target = "LOAD_A"
                if self.pallet_load_a.is_full:
                    self._dispatch_load_a_outfeed()
            else:
                self.pallet_load_b.add_drum(drum.spec.drum_id)
                drum.delivered_target = "LOAD_B"
                if self.pallet_load_b.is_full:
                    self._dispatch_load_b_outfeed()
        else:
            # HIGH_DOSE_BYPASS or DECON_FAIL -> Inside Sealed Overpack Hot Cell (ARM #2)
            # Ensure Decon FAIL shutter is sealed closed before opening Hot Cell Exit Airlock!
            self.doors.request_close("decon_fail_shutter", "conveyor_router")
            self.doors.step(5.0)
            self.pallet_overpack.add_drum(drum.spec.drum_id)
            lid_ok = self.lid_magazine.dispense_lid()
            self.pallet_overpack.lid_sealed = lid_ok
            res = self.doors.request_open("hotcell_exit_airlock", "arm2_overpack", lid_sealed=lid_ok)
            if res.approved:
                self.doors.step(3.0)
                self.pallet_overpack.xy = tuple(pl["south_overpack_lane"]["exit_dock_xy"])
                self.pallet_overpack.state = "AT_OUTFEED"
                self.outfeed_sealed_320l.append(self.pallet_overpack)
                self.doors.request_close("hotcell_exit_airlock", "arm2_overpack")
                self.doors.step(3.0)
                self.pallet_overpack = self._spawn_pallet("1x1_overpack", "OVERPACK", tuple(pl["south_overpack_lane"]["load_xy"]))
            drum.delivered_target = "SEALED_EXIT_DOCK"

        drum.state = "DELIVERED"
        self.completed_drums.append({
            "drum_id": drum.spec.drum_id,
            "legal_grade": drum.spec.legal_grade,
            "route": drum.route,
            "delivered_target": drum.delivered_target,
            "exposed_to_open_air_while_contam": drum.exposed_to_open_air_while_contam,
        })

    def _dispatch_load_a_outfeed(self) -> None:
        """Move full Load A pallet East across Lane B using 3s interlocked cross-transfer."""
        la = self.cfg["pallet_lanes"]["north_lane_a_short"]
        self.cross_transfer_interlock_remaining = float(la["cross_interlock_sec"])
        self.lane_b_feed_paused = True
        self.pallet_load_a.xy = tuple(la["outfeed_xy"])
        self.pallet_load_a.state = "AT_OUTFEED"
        self.outfeed_bay_a.append(self.pallet_load_a)
        self.pallet_load_a = self._spawn_pallet("2x2_clean", "A", tuple(la["load_xy"]))

    def _dispatch_load_b_outfeed(self) -> None:
        lb = self.cfg["pallet_lanes"]["north_lane_b"]
        self.pallet_load_b.xy = tuple(lb["outfeed_xy"])
        self.pallet_load_b.state = "AT_OUTFEED"
        self.outfeed_bay_b.append(self.pallet_load_b)
        if not self.lane_b_feed_paused:
            self.pallet_load_b = self._spawn_pallet("2x2_clean", "B", tuple(lb["load_xy"]))
        else:
            # New empty pallet waits at North tunnel until Bay A cross-transfer interlock clears
            self.pallet_load_b = self._spawn_pallet("2x2_clean", "B", tuple(lb["spawn_xy"]))
            self.pallet_load_b.state = "WAITING_CROSS_INTERLOCK"

    def step(self, dt: float) -> None:
        dt = max(0.0, float(dt))
        if self.doors.estop_active:
            self.doors.step(dt)
            return

        # Update Load A <-> Lane B cross-transfer interlock timer
        if self.cross_transfer_interlock_remaining > 0.0:
            self.cross_transfer_interlock_remaining = max(0.0, self.cross_transfer_interlock_remaining - dt)
            if self.cross_transfer_interlock_remaining <= 0.0:
                self.lane_b_feed_paused = False
                if self.pallet_load_b.state == "WAITING_CROSS_INTERLOCK":
                    self.pallet_load_b.xy = tuple(self.cfg["pallet_lanes"]["north_lane_b"]["load_xy"])
                    self.pallet_load_b.state = "LOADING"

        for drum in list(self.active_drums.values()):
            if drum.state == "DELIVERED":
                continue
            if drum.dwell_remaining > 0.0:
                drum.dwell_remaining = max(0.0, drum.dwell_remaining - dt)
                continue

            if drum.wp_index >= len(drum.waypoints):
                self._on_drum_arrived(drum)
                continue

            tx, ty = drum.waypoints[drum.wp_index]
            dx, dy = tx - drum.xy[0], ty - drum.xy[1]
            dist = math.hypot(dx, dy)
            step_d = self.belt_speed_mps * dt

            # Shutter handshakes at enclosure boundaries
            if dist <= step_d + 1e-6:
                drum.xy = (tx, ty)
                # Trigger appropriate booth/hot-cell shutter briefly
                if (round(tx, 2), round(ty, 2)) == (5.05, 8.50):
                    self.doors.request_open("decon_intake_shutter", drum.spec.drum_id)
                elif (round(tx, 2), round(ty, 2)) == (5.55, 5.80):
                    self.doors.request_close("decon_intake_shutter", drum.spec.drum_id)
                    drum.dwell_remaining = 0.5  # Simulated In-Booth decon + sensor scan
                elif (round(tx, 2), round(ty, 2)) == (6.45, 8.50) and drum.route == "DECON_PASS":
                    self.doors.request_close("decon_intake_shutter", drum.spec.drum_id)
                    self.doors.step(2.0)
                    self.doors.request_open("decon_pass_shutter", drum.spec.drum_id, decon_pass=True)
                elif (round(tx, 2), round(ty, 2)) == (6.45, 14.55) and drum.route == "DECON_PASS":
                    self.doors.request_close("decon_pass_shutter", drum.spec.drum_id)
                elif (round(tx, 2), round(ty, 2)) == (7.20, 5.60) and drum.route == "DECON_FAIL":
                    self.doors.request_open("decon_fail_shutter", drum.spec.drum_id, decon_fail=True)
                elif (round(tx, 2), round(ty, 2)) == (7.20, 2.50) and drum.route == "HIGH_DOSE_BYPASS":
                    self.doors.request_open("bypass_entry_shutter", drum.spec.drum_id)

                drum.wp_index += 1
                if drum.wp_index >= len(drum.waypoints):
                    if drum.route == "HIGH_DOSE_BYPASS":
                        self.doors.request_close("bypass_entry_shutter", drum.spec.drum_id)
                    self._on_drum_arrived(drum)
            else:
                drum.xy = (drum.xy[0] + dx / dist * step_d, drum.xy[1] + dy / dist * step_d)

        self.doors.step(dt)

    def get_status_dict(self) -> Dict:
        return {
            "route_counts": dict(self.route_counts),
            "active_drums": [
                {
                    "drum_id": d.spec.drum_id,
                    "route": d.route,
                    "legal_grade": d.spec.legal_grade,
                    "xy": [round(d.xy[0], 2), round(d.xy[1], 2)],
                    "state": d.state,
                }
                for d in self.active_drums.values()
                if d.state != "DELIVERED"
            ],
            "completed_count": len(self.completed_drums),
            "cross_transfer_interlock_sec": round(self.cross_transfer_interlock_remaining, 2),
            "lane_b_feed_paused": self.lane_b_feed_paused,
            "pallets": {
                "load_a": self.pallet_load_a.to_dict(),
                "load_b": self.pallet_load_b.to_dict(),
                "overpack_in_cell": self.pallet_overpack.to_dict(),
                "outfeed_bay_a_count": len(self.outfeed_bay_a),
                "outfeed_bay_b_count": len(self.outfeed_bay_b),
                "outfeed_sealed_320l_count": len(self.outfeed_sealed_320l),
            },
            "lid_magazine": self.lid_magazine.to_dict(),
        }
