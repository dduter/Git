"""3-Branch Radiation-Ordered Conveyor Router & Single-Forklift 3-Step Clean Pallet Exchange.

Pure Python (zero ROS 2 / zero Isaac Sim pxr imports).
Matches the realistic mid-scale 36.0m x 20.0m facility (Option B):
- Intake ordering along +X (HIGHEST -> LOWEST):
  [1] Diverter #1 (>2.0 mSv/h or Damaged) -> Enclosed Shielded Bypass -> Hot Cell
  [2] Diverter #2 (>4.0 Bq/cm^2) -> Decon Booth (In-Booth Sensor)
      - PASS (<=4.0 Bq/cm^2) -> Clean PASS Auto Shutter -> Clean Return Belt -> [3] Clean Pickup -> Original Grade (A or B)
      - FAIL (>4.0 Bq/cm^2)  -> Sealed Direct FAIL Shutter -> Hot Cell (Zero Open-Air Exposure!)
  [3] Clean Direct (MID A / LOW B) -> [3] Clean Pickup (10.85, 15.55) -> ARM #1 (12.70, 15.55)
      -> 7 o'clock Load A (11.60, 13.70) or 5 o'clock Load B (13.80, 13.70)
- Single-Forklift 3-Step Clean Pallet Exchange (replaces North pallet tunnels & outfeed rails):
  Step 1: Full 4-drum pallet reverses 0.70m straight South -> Buffer A (11.60, 11.70) / Buffer B (13.80, 11.70)
  Step 2: Empty pallet from NE Empty Stack (17.60, 17.60) refills Load A (from West) / Load B (from East) FIRST
  Step 3: Full 4-drum pallet at Buffer A/B is picked up & delivered via Clean Auto-Door -> Bay A / Bay B
- South Empty 320L Overpack + 1x1 Pallet Auto-Supply + Internal 320L Lid Magazine + Sealed Exit Airlock
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import sys
from typing import Dict, List, Optional, Tuple

_SCENE_DIR = Path(__file__).resolve().parents[1]
if str(_SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(_SCENE_DIR))

from facility.auto_door_controller import AutoDoorController  # noqa: E402
from facility.layout_spec import load_facility_config  # noqa: E402
from facility.mockup_pallet_factory import LidMagazineState, MockupPalletState  # noqa: E402


KORAD_DOSE_LIMIT_MSVH = 2.0
KORAD_SURFACE_LIMIT_BQ_CM2 = 4.0


@dataclass
class DrumSpecInput:
    drum_id: str
    legal_grade: str               # "A" (MID / ILW) or "B" (LOW / LLW)
    dose_msvh: float               # >2.0 -> [1] High-Dose Bypass
    surface_bq_cm2: float = 0.5    # >4.0 -> [2] Decon Booth
    damaged: bool = False          # True -> [1] High-Dose/Damaged Bypass
    post_decon_bq_cm2: float = 1.2 # In-Booth Sensor reading after wet decon


@dataclass
class ActiveDrum:
    spec: DrumSpecInput
    route: str                     # HIGH_DOSE_BYPASS | DECON_PASS | DECON_FAIL | CLEAN_DIRECT
    waypoints: List[Tuple[float, float]]
    wp_index: int = 0
    xy: Tuple[float, float] = (-1.20, 15.55)
    z: float = 0.65
    state: str = "MOVING"          # MOVING | DECON_PROCESSING | DELIVERED
    dwell_remaining: float = 0.0
    exposed_to_open_air_while_contam: bool = False
    delivered_target: Optional[str] = None  # "LOAD_A" | "LOAD_B" | "SEALED_EXIT_DOCK"


@dataclass
class ForkliftExchangeTask:
    grade: str                     # "A" or "B"
    full_pallet: MockupPalletState
    stage: str = "STEP1_TO_BUFFER" # STEP1_TO_BUFFER -> STEP2_REFILL_EMPTY -> STEP3_DELIVER_BAY -> DONE
    timer_remaining: float = 1.5


class FacilityConveyorRouter:
    """Kinematic conveyor + floor-marked Load A/B + South Buffer 3-step Forklift exchange."""

    def __init__(self, cfg: Optional[Dict] = None, door_ctrl: Optional[AutoDoorController] = None):
        self.cfg = cfg if cfg is not None else load_facility_config()
        self.doors = door_ctrl if door_ctrl is not None else AutoDoorController(self.cfg)
        self.belt_speed_mps = float(self.cfg["conveyors"]["speed_mps"])
        self.belt_z = float(self.cfg["conveyors"]["surface_z_m"])
        self.overpack_z = float(self.cfg["pallet_lanes"]["pallet_surface_z_m"])
        self.floor_z = float(self.cfg["pallet_zones"]["floor_z_m"])

        self.active_drums: Dict[str, ActiveDrum] = {}
        self.completed_drums: List[Dict] = []

        # Pallet zones & single-Forklift 3-step exchange queue
        pz = self.cfg["pallet_zones"]
        pl = self.cfg["pallet_lanes"]
        hc = self.cfg["enclosures"]["overpack_hot_cell"]
        self._pallet_seq = 0
        self.pallet_load_a = self._spawn_pallet("2x2_clean", "A", tuple(pz["load_a"]["center_xy"]), z=self.floor_z)
        self.pallet_load_b = self._spawn_pallet("2x2_clean", "B", tuple(pz["load_b"]["center_xy"]), z=self.floor_z)
        self.buffer_a_pallet: Optional[MockupPalletState] = None
        self.buffer_b_pallet: Optional[MockupPalletState] = None
        self.empty_stack_remaining: int = int(pz["empty_pallet_stack"].get("initial_count", 8))

        self.exchange_queue: List[ForkliftExchangeTask] = []
        self.active_exchange: Optional[ForkliftExchangeTask] = None
        self.exchange_history: List[Dict] = []

        self.pallet_overpack = self._spawn_pallet(
            "1x1_overpack", "OVERPACK", tuple(pl["south_overpack_lane"]["load_xy"]), z=self.overpack_z
        )
        self.delivered_bay_a: List[MockupPalletState] = []
        self.delivered_bay_b: List[MockupPalletState] = []
        self.outfeed_sealed_320l: List[MockupPalletState] = []
        self.lid_magazine = LidMagazineState(xy=tuple(hc["lid_magazine_xy"]), max_lids=8, remaining_lids=8)

        self.route_counts = {
            "HIGH_DOSE_BYPASS": 0,
            "DECON_PASS": 0,
            "DECON_FAIL": 0,
            "CLEAN_DIRECT": 0,
        }

        gates = self.cfg["gates"]
        im = self.cfg["conveyors"]["intake_mainline"]
        self._xy_decon_intake = (round(float(gates["decon_intake_shutter"]["center_xy"][0]), 2), round(float(gates["decon_intake_shutter"]["center_xy"][1]), 2))
        self._xy_turntable = (round(float(self.cfg["enclosures"]["decon_booth"]["turntable_xy"][0]), 2), round(float(self.cfg["enclosures"]["decon_booth"]["turntable_xy"][1]), 2))
        self._xy_decon_pass = (round(float(gates["decon_pass_shutter"]["center_xy"][0]), 2), round(float(gates["decon_pass_shutter"]["center_xy"][1]), 2))
        self._xy_return_merge = (round(float(im["return_merge_xy"][0]), 2), round(float(im["return_merge_xy"][1]), 2))
        self._xy_decon_fail = (round(float(gates["decon_fail_shutter"]["center_xy"][0]), 2), round(float(gates["decon_fail_shutter"]["center_xy"][1]), 2))
        self._xy_bypass_shutter = (round(float(gates["bypass_entry_shutter"]["center_xy"][0]), 2), round(float(gates["bypass_entry_shutter"]["center_xy"][1]), 2))

    def _spawn_pallet(self, kind: str, lane: str, xy: Tuple[float, float], z: float) -> MockupPalletState:
        self._pallet_seq += 1
        return MockupPalletState(
            pallet_id=f"PAL_{lane}_{self._pallet_seq:03d}",
            kind=kind,
            lane=lane,
            xy=(float(xy[0]), float(xy[1])),
            z=float(z),
            state="LOADING",
        )

    def classify_route(self, spec: DrumSpecInput) -> str:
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

    def _enqueue_clean_exchange(self, grade: str) -> None:
        g = grade.upper()
        full_pal = self.pallet_load_a if g == "A" else self.pallet_load_b
        full_pal.state = "FULL_WAITING_FORKLIFT"
        self.exchange_queue.append(ForkliftExchangeTask(grade=g, full_pallet=full_pal, stage="STEP1_TO_BUFFER", timer_remaining=0.8))

    def _step_forklift_exchange(self, dt: float) -> None:
        if self.active_exchange is None and self.exchange_queue:
            self.active_exchange = self.exchange_queue.pop(0)
        task = self.active_exchange
        if task is None:
            return

        task.timer_remaining = max(0.0, task.timer_remaining - dt)
        if task.timer_remaining > 0.0:
            return

        pz = self.cfg["pallet_zones"]
        g = task.grade
        load_key = "load_a" if g == "A" else "load_b"
        buf_key = "buffer_a" if g == "A" else "buffer_b"

        if task.stage == "STEP1_TO_BUFFER":
            # Step 1: Reverse 0.70m straight South from Load A/B -> Buffer A/B
            task.full_pallet.xy = tuple(pz[buf_key]["center_xy"])
            task.full_pallet.state = "AT_SOUTH_BUFFER"
            if g == "A":
                self.buffer_a_pallet = task.full_pallet
            else:
                self.buffer_b_pallet = task.full_pallet
            self.exchange_history.append({"grade": g, "pallet_id": task.full_pallet.pallet_id, "step": "STEP1_TO_BUFFER"})
            task.stage = "STEP2_REFILL_EMPTY"
            task.timer_remaining = 0.8

        elif task.stage == "STEP2_REFILL_EMPTY":
            # Step 2: Refill empty pallet from NE Empty Stack into Load A/B BEFORE delivering full pallet!
            if self.empty_stack_remaining > 0:
                self.empty_stack_remaining -= 1
            new_pal = self._spawn_pallet("2x2_clean", g, tuple(pz[load_key]["center_xy"]), z=self.floor_z)
            if g == "A":
                self.pallet_load_a = new_pal
            else:
                self.pallet_load_b = new_pal
            self.exchange_history.append({
                "grade": g,
                "pallet_id": new_pal.pallet_id,
                "step": "STEP2_REFILL_EMPTY",
                "approach_dir": pz[load_key]["refill_approach_dir"],
            })
            task.stage = "STEP3_DELIVER_BAY"
            task.timer_remaining = 1.0

        elif task.stage == "STEP3_DELIVER_BAY":
            # Step 3: Pick up full 4-drum pallet from South Buffer -> Clean Auto-Door -> Bay A/B
            bay_entry = tuple(self.cfg["storage_zones"][g]["entry_xy"])
            task.full_pallet.xy = bay_entry
            task.full_pallet.state = f"DELIVERED_BAY_{g}"
            if g == "A":
                self.buffer_a_pallet = None
                self.delivered_bay_a.append(task.full_pallet)
            else:
                self.buffer_b_pallet = None
                self.delivered_bay_b.append(task.full_pallet)
            self.exchange_history.append({"grade": g, "pallet_id": task.full_pallet.pallet_id, "step": "STEP3_DELIVER_BAY"})
            task.stage = "DONE"
            self.active_exchange = None

    def _on_drum_arrived(self, drum: ActiveDrum) -> None:
        pl = self.cfg["pallet_lanes"]
        if drum.route in ("CLEAN_DIRECT", "DECON_PASS"):
            if drum.spec.legal_grade.upper() == "A":
                self.pallet_load_a.add_drum(drum.spec.drum_id)
                drum.delivered_target = "LOAD_A"
                if self.pallet_load_a.is_full:
                    self._enqueue_clean_exchange("A")
            else:
                self.pallet_load_b.add_drum(drum.spec.drum_id)
                drum.delivered_target = "LOAD_B"
                if self.pallet_load_b.is_full:
                    self._enqueue_clean_exchange("B")
        else:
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
                self.pallet_overpack = self._spawn_pallet(
                    "1x1_overpack", "OVERPACK", tuple(pl["south_overpack_lane"]["load_xy"]), z=self.overpack_z
                )
            drum.delivered_target = "SEALED_EXIT_DOCK"

        drum.state = "DELIVERED"
        self.completed_drums.append({
            "drum_id": drum.spec.drum_id,
            "legal_grade": drum.spec.legal_grade,
            "route": drum.route,
            "delivered_target": drum.delivered_target,
            "exposed_to_open_air_while_contam": drum.exposed_to_open_air_while_contam,
        })

    def step(self, dt: float) -> None:
        dt = max(0.0, float(dt))
        if self.doors.estop_active:
            self.doors.step(dt)
            return

        self._step_forklift_exchange(dt)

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

            if dist <= step_d + 1e-6:
                drum.xy = (tx, ty)
                rxy = (round(tx, 2), round(ty, 2))
                if rxy == self._xy_decon_intake:
                    self.doors.request_open("decon_intake_shutter", drum.spec.drum_id)
                elif rxy == self._xy_turntable:
                    self.doors.request_close("decon_intake_shutter", drum.spec.drum_id)
                    drum.dwell_remaining = 0.5
                elif rxy == self._xy_decon_pass and drum.route == "DECON_PASS":
                    self.doors.request_close("decon_intake_shutter", drum.spec.drum_id)
                    self.doors.step(2.0)
                    self.doors.request_open("decon_pass_shutter", drum.spec.drum_id, decon_pass=True)
                elif rxy == self._xy_return_merge and drum.route == "DECON_PASS":
                    self.doors.request_close("decon_pass_shutter", drum.spec.drum_id)
                elif rxy == self._xy_decon_fail and drum.route == "DECON_FAIL":
                    self.doors.request_open("decon_fail_shutter", drum.spec.drum_id, decon_fail=True)
                elif rxy == self._xy_bypass_shutter and drum.route == "HIGH_DOSE_BYPASS":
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
            "active_forklift_exchange": (
                {"grade": self.active_exchange.grade, "stage": self.active_exchange.stage}
                if self.active_exchange is not None
                else None
            ),
            "empty_stack_remaining": self.empty_stack_remaining,
            "pallets": {
                "load_a": self.pallet_load_a.to_dict(),
                "load_b": self.pallet_load_b.to_dict(),
                "buffer_a": self.buffer_a_pallet.to_dict() if self.buffer_a_pallet else None,
                "buffer_b": self.buffer_b_pallet.to_dict() if self.buffer_b_pallet else None,
                "overpack_in_cell": self.pallet_overpack.to_dict(),
                "delivered_bay_a_count": len(self.delivered_bay_a),
                "delivered_bay_b_count": len(self.delivered_bay_b),
                "outfeed_sealed_320l_count": len(self.outfeed_sealed_320l),
            },
            "lid_magazine": self.lid_magazine.to_dict(),
        }
