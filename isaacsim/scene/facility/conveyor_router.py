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
  Step 1: Full 4-drum pallet reverses 0.70m straight South -> Buffer B (grade B only)
  Step 2: Empty pallet from NE Empty Stack (17.60, 17.60) refills Load A (from West) / Load B (from East) FIRST
  Step 3: Full 4-drum pallet is delivered via Clean Auto-Door -> Bay A / Bay B
- South Empty 320L Overpack + 1x1 Pallet Auto-Supply + Internal 320L Lid Magazine + Sealed Exit Airlock
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from pathlib import Path
import random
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
    damaged: bool = False          # True -> [1] High-Dose/Damaged Bypass (`drum_dent.dent_drum`)
    post_decon_bq_cm2: float = 1.2 # In-Booth Sensor reading after decon
    mass_kg: float = 240.0         # 100.0 ~ 380.0 kg (`drum_overpack_band` spec)
    dent_seed: int = 0             # Seed for `drum_dent.dent_drum` when `damaged=True`
    serial: str = ""               # 10-digit Code128 barcode serial (e.g. "2026000101")

    @property
    def label_variant(self) -> str:
        """Return `assets_drums_packs.usd` variant (`'low'` for LLW A, `'intermediate'` for ILW B)."""
        return "low" if str(self.legal_grade).upper() == "A" else "intermediate"


def generate_random_intake_drum(seq: int, rng: Optional[random.Random] = None, serial_base: int = 2026000000) -> DrumSpecInput:
    """Sample a random incoming 200L waste drum matching v3 `drum_overpack_band` (Low, Intermediate, or Damaged + 10-digit Code128 serial)."""
    r = rng if rng is not None else random
    serial_str = f"{int(serial_base) + int(seq):010d}"
    roll = r.random()
    if roll < 0.25:
        # 1) Damaged / Dented Drum (~25%): random LLW or ILW label + Code128 serial + `drum_dent.dent_drum` -> Bypass to Hot Cell
        grade = "A" if r.random() < 0.5 else "B"
        dose = round(r.uniform(0.12, 0.48) if grade == "A" else r.uniform(0.60, 1.85), 2)
        return DrumSpecInput(
            drum_id=f"DRUM_RND_{seq:04d}_DMG",
            legal_grade=grade,
            dose_msvh=dose,
            surface_bq_cm2=round(r.uniform(0.3, 2.2), 2),
            damaged=True,
            mass_kg=round(r.uniform(140.0, 340.0), 1),
            dent_seed=r.randint(1, 9999),
            serial=serial_str,
        )
    if roll < 0.65:
        # 2) Low-Level Drum (LLW Grade A, `label="low"` + Code128 serial, ~40%)
        contam = r.random() < 0.22
        surf = round(r.uniform(6.0, 14.0), 2) if contam else round(r.uniform(0.2, 1.4), 2)
        post = round(r.uniform(0.8, 2.5) if r.random() < 0.8 else r.uniform(5.2, 8.5), 2)
        return DrumSpecInput(
            drum_id=f"DRUM_RND_{seq:04d}_LLW",
            legal_grade="A",
            dose_msvh=round(r.uniform(0.06, 0.46), 2),
            surface_bq_cm2=surf,
            damaged=False,
            post_decon_bq_cm2=post,
            mass_kg=round(r.uniform(110.0, 260.0), 1),
            serial=serial_str,
        )
    # 3) Intermediate-Level Drum (ILW Grade B, `label="intermediate"` + Code128 serial, ~35%)
    high_dose = r.random() < 0.20
    dose = round(r.uniform(2.25, 3.80) if high_dose else r.uniform(0.58, 1.92), 2)
    contam = (not high_dose) and (r.random() < 0.20)
    surf = round(r.uniform(6.0, 14.0), 2) if contam else round(r.uniform(0.2, 1.6), 2)
    post = round(r.uniform(0.9, 2.6), 2)
    return DrumSpecInput(
        drum_id=f"DRUM_RND_{seq:04d}_ILW",
        legal_grade="B",
        dose_msvh=dose,
        surface_bq_cm2=surf,
        damaged=False,
        post_decon_bq_cm2=post,
        mass_kg=round(r.uniform(170.0, 365.0), 1),
        serial=serial_str,
    )


@dataclass
class ActiveDrum:
    spec: DrumSpecInput
    route: str                     # PENDING_SCAN | HIGH_DOSE_BYPASS | DECON_PASS | DECON_FAIL | CLEAN_DIRECT
    waypoints: List[Tuple[float, float]]
    wp_index: int = 0
    xy: Tuple[float, float] = (-1.20, 20.00)
    z: float = 0.65
    state: str = "MOVING_TO_SCANNER"  # MOVING_TO_SCANNER | AT_SCANNER_WAIT_SIGNAL | MOVING | AT_CLEAN_PICKUP_WAIT_ARM1 | AT_BYPASS_WAIT_ARM2 | CLAIMED_BY_ARM1 | CLAIMED_BY_ARM2 | WAITING_OVERPACK | DELIVERED
    dwell_remaining: float = 0.0
    exposed_to_open_air_while_contam: bool = False
    delivered_target: Optional[str] = None  # "LOAD_A" | "LOAD_B" | "SEALED_EXIT_DOCK"
    scanner_verdict_received: bool = False
    zpa_blocked: bool = False
    current_speed_mps: float = 0.0


@dataclass
class ForkliftExchangeTask:
    grade: str                     # "A" or "B"
    full_pallet: MockupPalletState
    stage: str = "PICK_FULL_PALLET"
    timer_remaining: float = 1.5


class FacilityConveyorRouter:
    """Signal-driven conveyor router (decon OFF by default) + ARM #1/#2 handoff + 3-step Forklift exchange."""

    SENSOR_IDS: Tuple[str, ...] = (
        "pe1_intake_entry",
        "pe2_cam1_scanner",
        "pe3_bypass_buffer",
        "pe4_decon_booth",
        "pe5_merge_yield",
        "pe6_clean_buffer",
        "pe7_clean_pickup",
    )

    def __init__(
        self,
        cfg: Optional[Dict] = None,
        door_ctrl: Optional[AutoDoorController] = None,
        *,
        decon_enabled: Optional[bool] = None,
        signal_driven: Optional[bool] = None,
        scanner_auto_verdict: bool = True,
        external_arm_handoff: bool = False,
    ):
        self.cfg = cfg if cfg is not None else load_facility_config()
        self.doors = door_ctrl if door_ctrl is not None else AutoDoorController(self.cfg)
        conv_cfg = self.cfg["conveyors"]
        self.belt_speed_mps = float(conv_cfg["speed_mps"])
        self.belt_accel_mps2 = float(conv_cfg.get("accel_mps2", 0.36))
        self.belt_decel_mps2 = float(conv_cfg.get("decel_mps2", 0.40))
        self.belt_z = float(conv_cfg["surface_z_m"])
        self.overpack_z = float(self.cfg["pallet_lanes"]["pallet_surface_z_m"])
        self.floor_z = float(self.cfg["pallet_zones"]["floor_z_m"])

        self.decon_enabled: bool = (
            bool(decon_enabled) if decon_enabled is not None else bool(conv_cfg.get("decon_enabled", False))
        )
        self.signal_driven: bool = (
            bool(signal_driven) if signal_driven is not None else bool(conv_cfg.get("signal_driven_routing", True))
        )
        self.scanner_dwell_sec: float = float(conv_cfg.get("scanner_dwell_sec", 0.80))
        self.scanner_auto_verdict: bool = bool(scanner_auto_verdict)
        self.external_arm_handoff: bool = bool(external_arm_handoff)
        self.belt_hold: bool = False
        zpa_cfg = conv_cfg.get("zpa_photo_sensors", {})
        self.min_drum_spacing_m: float = float(zpa_cfg.get("min_drum_spacing_m", 1.08))
        self.diverter_1_state: str = "IDLE"        # IDLE | STRAIGHT_CLEAN | DIVERT_BYPASS
        self.diverter_2_state: str = "LOCKED_OFF" if not self.decon_enabled else "IDLE"
        self.scanner_active_drum_id: Optional[str] = None
        self.scanner_signal_history: List[Dict] = []

        self.active_drums: Dict[str, ActiveDrum] = {}
        self.completed_drums: List[Dict] = []

        # Pallet zones & single-Forklift 3-step exchange queue
        pz = self.cfg["pallet_zones"]
        pl = self.cfg["pallet_lanes"]
        hc = self.cfg["enclosures"]["overpack_hot_cell"]
        self._pallet_seq = 0
        self.pallet_load_a = self._spawn_pallet("2x2_clean", "A", tuple(pz["load_a"]["center_xy"]), z=self.floor_z)
        self.pallet_load_b = self._spawn_pallet("2x2_clean", "B", tuple(pz["load_b"]["center_xy"]), z=self.floor_z)
        self.pallet_seating_sensors: Dict[str, bool] = {"A": True, "B": True}
        self.buffer_b_pallet: Optional[MockupPalletState] = None
        self.empty_stack_remaining: int = int(pz["empty_pallet_stack"].get("initial_count", 8))

        self.exchange_queue: List[ForkliftExchangeTask] = []
        self.active_exchange: Optional[ForkliftExchangeTask] = None
        self.exchange_history: List[Dict] = []
        self.forklift_dispatch_events: List[Dict] = []

        self._overpack_spawn_xy: Tuple[float, float] = tuple(map(float, pl["south_overpack_lane"]["spawn_xy"]))
        self._overpack_load_xy: Tuple[float, float] = tuple(map(float, pl["south_overpack_lane"]["load_xy"]))
        self._overpack_exit_xy: Tuple[float, float] = tuple(map(float, pl["south_overpack_lane"]["exit_dock_xy"]))
        self.overpack_lane_speed_mps: float = max(1.10, float(pl.get("speed_mps", 0.45)) * 2.5)

        self.pallet_overpack = self._spawn_pallet(
            "1x1_overpack", "OVERPACK", self._overpack_load_xy, z=self.overpack_z
        )
        self.exiting_overpack_pallet: Optional[MockupPalletState] = None
        self._exiting_overpack_drum: Optional[ActiveDrum] = None
        self.overpack_auto_supplied_count: int = 1
        self.newly_spawned_overpacks: List[MockupPalletState] = [self.pallet_overpack]
        self._arm3_lid_seal_timer: float = 0.0
        self.arm2_encapsulated_count: int = 0
        self.arm3_lid_sealed_count: int = 0
        self.hotcell_stage: str = "IDLE"  # IDLE | ARM3_KAWASAKI_LID_SEALING | OUTFEED_AIRLOCK

        # Random incoming waste drum generator state (Low-Level / Intermediate-Level / Damaged)
        self.random_intake_enabled: bool = False
        self.random_intake_interval_sec: float = 6.5
        self.random_intake_max_active: int = 4
        self._random_intake_timer: float = 0.6
        self._random_drum_seq: int = 0
        self._serial_seq: int = 0
        self._rng: random.Random = random.Random()
        self.newly_spawned_drums: List[ActiveDrum] = []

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
        self._mainline_y = float(im["clean_pickup_xy"][1])
        self._xy_scanner = (round(float(im["scanner_xy"][0]), 2), round(float(im["scanner_xy"][1]), 2))
        self._xy_diverter1 = (round(float(im["diverter_1_high_dose_xy"][0]), 2), round(float(im["diverter_1_high_dose_xy"][1]), 2))
        self._xy_decon_intake = (round(float(gates["decon_intake_shutter"]["center_xy"][0]), 2), round(float(gates["decon_intake_shutter"]["center_xy"][1]), 2))
        self._xy_turntable = (round(float(self.cfg["enclosures"]["decon_booth"]["turntable_xy"][0]), 2), round(float(self.cfg["enclosures"]["decon_booth"]["turntable_xy"][1]), 2))
        self._xy_decon_pass = (round(float(gates["decon_pass_shutter"]["center_xy"][0]), 2), round(float(gates["decon_pass_shutter"]["center_xy"][1]), 2))
        self._xy_return_merge = (round(float(im["return_merge_xy"][0]), 2), round(float(im["return_merge_xy"][1]), 2))
        self._xy_decon_fail = (round(float(gates["decon_fail_shutter"]["center_xy"][0]), 2), round(float(gates["decon_fail_shutter"]["center_xy"][1]), 2))
        self._xy_bypass_shutter = (round(float(gates["bypass_entry_shutter"]["center_xy"][0]), 2), round(float(gates["bypass_entry_shutter"]["center_xy"][1]), 2))

        st_cfg = zpa_cfg.get("stations", {})
        self._sensor_coords: Dict[str, Tuple[float, float]] = {
            "pe1_intake_entry": tuple(map(float, st_cfg.get("pe1_intake_entry", {}).get("xy", [0.95, 20.00]))),
            "pe2_cam1_scanner": tuple(map(float, st_cfg.get("pe2_cam1_scanner", {}).get("xy", im["scanner_xy"]))),
            "pe3_bypass_buffer": tuple(map(float, st_cfg.get("pe3_bypass_buffer", {}).get("xy", [5.60, 4.00]))),
            "pe4_decon_booth": tuple(map(float, st_cfg.get("pe4_decon_booth", {}).get("xy", self.cfg["enclosures"]["decon_booth"]["turntable_xy"]))),
            "pe5_merge_yield": tuple(map(float, st_cfg.get("pe5_merge_yield", {}).get("xy", [6.35, 14.30]))),
            "pe6_clean_buffer": tuple(map(float, st_cfg.get("pe6_clean_buffer", {}).get("xy", [9.80, 20.00]))),
            "pe7_clean_pickup": tuple(map(float, st_cfg.get("pe7_clean_pickup", {}).get("xy", im["clean_pickup_xy"]))),
        }
        self.sensor_states: Dict[str, str] = {
            sid: ("OFF" if ((not self.decon_enabled) and sid in ("pe4_decon_booth", "pe5_merge_yield")) else "CLEAR")
            for sid in self.SENSOR_IDS
        }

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
            # When Decon conveyor branch is OFF (`decon_enabled=False`), NEVER route drums to decon!
            # Contaminated drums bypass directly into the negative-pressure Hot Cell for 320L overpack sealing.
            if not self.decon_enabled:
                return "HIGH_DOSE_BYPASS"
            if spec.post_decon_bq_cm2 <= KORAD_SURFACE_LIMIT_BQ_CM2:
                return "DECON_PASS"
            return "DECON_FAIL"
        return "CLEAN_DIRECT"

    def build_post_scanner_waypoints(self, route: str) -> List[Tuple[float, float]]:
        c = self.cfg["conveyors"]
        im = c["intake_mainline"]
        d1 = tuple(im["diverter_1_high_dose_xy"])
        d2 = tuple(im["diverter_2_surface_decon_xy"])
        pickup = tuple(im["clean_pickup_xy"])

        if route == "HIGH_DOSE_BYPASS":
            return [tuple(p) for p in c["enclosed_bypass_tunnel"]["waypoints_xy"]]
        if route == "DECON_PASS" and self.decon_enabled:
            return (
                [d1]
                + [tuple(p) for p in c["decon_intake_branch"]["waypoints_xy"]]
                + [tuple(p) for p in c["decon_pass_return_branch"]["waypoints_xy"][1:]]
            )
        if route == "DECON_FAIL" and self.decon_enabled:
            return (
                [d1]
                + [tuple(p) for p in c["decon_intake_branch"]["waypoints_xy"]]
                + [tuple(p) for p in c["decon_fail_direct_branch"]["waypoints_xy"][1:]]
            )
        return [d1, d2, pickup]

    def build_route_waypoints(self, route: str) -> List[Tuple[float, float]]:
        im = self.cfg["conveyors"]["intake_mainline"]
        self._mainline_y = float(im["clean_pickup_xy"][1])
        spawn = tuple(im["spawn_xy"])
        scanner = tuple(im["scanner_xy"])
        return [spawn, scanner] + self.build_post_scanner_waypoints(route)

    def inject_drum(self, spec: DrumSpecInput) -> ActiveDrum:
        self._serial_seq += 1
        if not spec.serial:
            spec.serial = f"{2026000000 + self._serial_seq:010d}"
        im = self.cfg["conveyors"]["intake_mainline"]
        self._mainline_y = float(im["clean_pickup_xy"][1])
        base_spawn = tuple(map(float, im["spawn_xy"]))
        scanner = tuple(map(float, im["scanner_xy"]))
        # Stagger West Tunnel entry when multiple drums are injected in a burst so pairwise spacing >= min_drum_spacing_m from t=0!
        spawn_x = float(base_spawn[0])
        q_step = self.min_drum_spacing_m + 0.08
        for d_existing in self.active_drums.values():
            if d_existing.state == "DELIVERED":
                continue
            if abs(d_existing.xy[1] - base_spawn[1]) < 0.35 and d_existing.xy[0] < base_spawn[0] + q_step:
                spawn_x = min(spawn_x, float(d_existing.xy[0]) - q_step)
        spawn = (round(spawn_x, 3), float(base_spawn[1]))
        if self.signal_driven:
            # True signal-driven flow: enter mainline without pre-committing route until scanner verdict signal arrives!
            drum = ActiveDrum(
                spec=spec,
                route="PENDING_SCAN",
                waypoints=[spawn, scanner],
                wp_index=1,
                xy=spawn,
                z=self.belt_z,
                state="MOVING_TO_SCANNER",
                scanner_verdict_received=False,
            )
        else:
            route = self.classify_route(spec)
            wps = [spawn, scanner] + self.build_post_scanner_waypoints(route)
            drum = ActiveDrum(
                spec=spec,
                route=route,
                waypoints=wps,
                wp_index=1,
                xy=spawn,
                z=self.belt_z,
                state="MOVING",
                scanner_verdict_received=True,
            )
            self.route_counts[route] += 1
        self.active_drums[spec.drum_id] = drum
        self.newly_spawned_drums.append(drum)
        return drum

    def inject_bypass_corner_drum(self, spec: DrumSpecInput) -> ActiveDrum:
        """Inject a post-diverter high-dose/damaged drum at the enclosed bypass tunnel L-corner.

        Used by `--intake-line` (`IntakeLineBridge.drain_bypass_exits`) to hand off physical
        `dv.BYPASS` exits into the downstream Hot Cell conveyor leg (`waypoints_xy[1:]`) so
        `bypass_entry_shutter`, `ARM #2`, `ARM #3`, and `ExitDock -> Forklift B -> Q1` run unchanged.
        """
        self._serial_seq += 1
        if not spec.serial:
            spec.serial = f"{2026000000 + self._serial_seq:010d}"
        bypass_wps = [
            tuple(map(float, p))
            for p in self.cfg["conveyors"]["enclosed_bypass_tunnel"]["waypoints_xy"]
        ]
        wps = bypass_wps[1:]
        corner_xy = wps[0]
        drum = ActiveDrum(
            spec=spec,
            route="HIGH_DOSE_BYPASS",
            waypoints=wps,
            wp_index=1,
            xy=corner_xy,
            z=self.belt_z,
            state="MOVING",
            scanner_verdict_received=True,
        )
        self.active_drums[spec.drum_id] = drum
        self.newly_spawned_drums.append(drum)
        self.route_counts["HIGH_DOSE_BYPASS"] += 1
        return drum

    def set_belt_hold(self, hold: bool) -> None:
        self.belt_hold = bool(hold)

    def _apply_scanner_verdict(self, drum: ActiveDrum, *, source: str = "AUTO_SCANNER") -> Dict:
        route = self.classify_route(drum.spec)
        drum.route = route
        drum.scanner_verdict_received = True
        drum.waypoints = list(drum.waypoints[: drum.wp_index]) + self.build_post_scanner_waypoints(route)
        drum.state = "MOVING"
        drum.dwell_remaining = 0.0
        self.route_counts[route] += 1
        self.diverter_1_state = "DIVERT_BYPASS" if route == "HIGH_DOSE_BYPASS" else "STRAIGHT_CLEAN"
        if self.scanner_active_drum_id == drum.spec.drum_id:
            self.scanner_active_drum_id = None
        record = {
            "drum_id": drum.spec.drum_id,
            "source": source,
            "route": route,
            "legal_grade": drum.spec.legal_grade,
            "dose_msvh": drum.spec.dose_msvh,
            "surface_bq_cm2": drum.spec.surface_bq_cm2,
            "damaged": drum.spec.damaged,
            "diverter_1": self.diverter_1_state,
            "decon_enabled": self.decon_enabled,
        }
        self.scanner_signal_history.append(record)
        return record

    def submit_scanner_signal(
        self,
        drum_id: Optional[str] = None,
        *,
        dose_msvh: Optional[float] = None,
        surface_bq_cm2: Optional[float] = None,
        damaged: Optional[bool] = None,
        legal_grade: Optional[str] = None,
        post_decon_bq_cm2: Optional[float] = None,
        source: str = "EXTERNAL_ROS2_SIGNAL",
    ) -> Dict:
        """Receive external scanner/vision verdict signal and actuate Diverter #1 for the waiting drum."""
        target_id = drum_id or self.scanner_active_drum_id
        if not target_id or target_id not in self.active_drums:
            return {"ok": False, "reason": "NO_DRUM_AT_SCANNER"}
        drum = self.active_drums[target_id]
        if drum.state != "AT_SCANNER_WAIT_SIGNAL":
            return {"ok": False, "reason": f"DRUM_NOT_WAITING_SCAN:{drum.state}"}
        if dose_msvh is not None:
            drum.spec.dose_msvh = float(dose_msvh)
        if surface_bq_cm2 is not None:
            drum.spec.surface_bq_cm2 = float(surface_bq_cm2)
        if damaged is not None:
            drum.spec.damaged = bool(damaged)
        if legal_grade is not None:
            drum.spec.legal_grade = str(legal_grade).upper()
        if post_decon_bq_cm2 is not None:
            drum.spec.post_decon_bq_cm2 = float(post_decon_bq_cm2)
        rec = self._apply_scanner_verdict(drum, source=source)
        return {"ok": True, **rec}

    def get_ready_clean_drum(self) -> Optional[ActiveDrum]:
        for d in self.active_drums.values():
            if d.state == "AT_CLEAN_PICKUP_WAIT_ARM1":
                return d
        return None

    def claim_clean_pickup_drum(self) -> Optional[ActiveDrum]:
        d = self.get_ready_clean_drum()
        if d is not None:
            d.state = "CLAIMED_BY_ARM1"
        return d

    def complete_clean_pickup_drum(self, drum_id: str) -> bool:
        d = self.active_drums.get(drum_id)
        if d is None:
            return False
        if d.spec.legal_grade.upper() == "A":
            self.pallet_load_a.add_drum(d.spec.drum_id)
            d.delivered_target = "LOAD_A"
            if self.pallet_load_a.is_full:
                if self.external_arm_handoff:
                    self.pallet_load_a.state = "FULL_WAITING_FORKLIFT"
                    self.forklift_dispatch_events.append({"grade": "A", "pallet_id": self.pallet_load_a.pallet_id})
                else:
                    self._enqueue_clean_exchange("A")
        else:
            self.pallet_load_b.add_drum(d.spec.drum_id)
            d.delivered_target = "LOAD_B"
            if self.pallet_load_b.is_full:
                if self.external_arm_handoff:
                    self.pallet_load_b.state = "FULL_WAITING_FORKLIFT"
                    self.forklift_dispatch_events.append({"grade": "B", "pallet_id": self.pallet_load_b.pallet_id})
                else:
                    self._enqueue_clean_exchange("B")
        self._complete_drum_record(d)
        return True

    def get_ready_hotcell_drum(self) -> Optional[ActiveDrum]:
        for d in self.active_drums.values():
            if d.state == "AT_BYPASS_WAIT_ARM2":
                return d
        return None

    def claim_hotcell_bypass_drum(self) -> Optional[ActiveDrum]:
        d = self.get_ready_hotcell_drum()
        if d is not None:
            d.state = "CLAIMED_BY_ARM2"
        return d

    def complete_hotcell_bypass_drum(self, drum_id: str) -> bool:
        d = self.active_drums.get(drum_id)
        if d is None:
            return False
        self.arm2_encapsulated_count += 1
        d.delivered_target = "SEALED_EXIT_DOCK"
        self._complete_drum_record(d)
        return True

    def configure_random_intake(
        self,
        *,
        enabled: bool = True,
        interval_sec: float = 6.5,
        max_active_drums: int = 4,
        seed: Optional[int] = None,
    ) -> None:
        """Enable/disable periodic random incoming waste drums (LLW / ILW / Damaged) at the West Intake Tunnel."""
        self.random_intake_enabled = bool(enabled)
        self.random_intake_interval_sec = max(1.5, float(interval_sec))
        self.random_intake_max_active = max(1, int(max_active_drums))
        if seed is not None:
            self._rng = random.Random(int(seed))
        self._random_intake_timer = 0.5

    def spawn_random_intake_drum(self) -> ActiveDrum:
        """Immediately sample and inject 1 random LLW / ILW / Damaged 200L band drum at `spawn_xy`."""
        self._random_drum_seq += 1
        spec = generate_random_intake_drum(self._random_drum_seq, self._rng)
        return self.inject_drum(spec)

    def _step_random_intake(self, dt: float) -> None:
        if not self.random_intake_enabled:
            return
        self._random_intake_timer = max(0.0, self._random_intake_timer - dt)
        if self._random_intake_timer > 0.0:
            return
        in_flight = [d for d in self.active_drums.values() if d.state != "DELIVERED"]
        if len(in_flight) >= self.random_intake_max_active:
            return
        spawn_xy = tuple(map(float, self.cfg["conveyors"]["intake_mainline"]["spawn_xy"]))
        if any(math.hypot(d.xy[0] - spawn_xy[0], d.xy[1] - spawn_xy[1]) < 1.55 for d in in_flight):
            return
        self.spawn_random_intake_drum()
        self._random_intake_timer = self.random_intake_interval_sec

    def _enqueue_clean_exchange(self, grade: str) -> None:
        g = grade.upper()
        full_pal = self.pallet_load_a if g == "A" else self.pallet_load_b
        full_pal.state = "FULL_WAITING_FORKLIFT"
        self.exchange_queue.append(ForkliftExchangeTask(grade=g, full_pallet=full_pal, timer_remaining=0.8))
        self.forklift_dispatch_events.append({"grade": g, "pallet_id": full_pal.pallet_id})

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

        if task.stage == "PICK_FULL_PALLET":
            self.pallet_seating_sensors[g] = False
            if g == "B":
                task.full_pallet.xy = tuple(pz["buffer_b"]["center_xy"])
                task.full_pallet.state = "AT_SOUTH_BUFFER"
                self.buffer_b_pallet = task.full_pallet
                self.exchange_history.append({"grade": g, "pallet_id": task.full_pallet.pallet_id, "step": "STEP1_TO_BUFFER"})
            else:
                task.full_pallet.state = "IN_TRANSIT"
                self.exchange_history.append({"grade": g, "pallet_id": task.full_pallet.pallet_id, "step": "PICK_FULL_PALLET"})
            task.stage = "STEP2_REFILL_EMPTY"
            task.timer_remaining = 0.8

        elif task.stage == "STEP2_REFILL_EMPTY":
            # Step 2: Refill empty pallet from NE Empty Stack into Load A/B L-bracket guide (seating sensor latches HIGH!)
            if self.empty_stack_remaining > 0:
                self.empty_stack_remaining -= 1
            new_pal = self._spawn_pallet("2x2_clean", g, tuple(pz[load_key]["center_xy"]), z=self.floor_z)
            self.pallet_seating_sensors[g] = True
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
            # Step 3: Deliver the full pallet through the Clean Auto-Door to its bay
            bay_entry = tuple(self.cfg["storage_zones"][g]["entry_xy"])
            task.full_pallet.xy = bay_entry
            task.full_pallet.state = f"DELIVERED_BAY_{g}"
            if g == "A":
                self.delivered_bay_a.append(task.full_pallet)
            else:
                self.buffer_b_pallet = None
                self.delivered_bay_b.append(task.full_pallet)
            self.exchange_history.append({"grade": g, "pallet_id": task.full_pallet.pallet_id, "step": "STEP3_DELIVER_BAY"})
            task.stage = "DONE"
            self.active_exchange = None

    def _complete_drum_record(self, drum: ActiveDrum) -> None:
        drum.state = "DELIVERED"
        self.completed_drums.append({
            "drum_id": drum.spec.drum_id,
            "serial": drum.spec.serial,
            "legal_grade": drum.spec.legal_grade,
            "label_variant": drum.spec.label_variant,
            "damaged": drum.spec.damaged,
            "route": drum.route,
            "delivered_target": drum.delivered_target,
            "exposed_to_open_air_while_contam": drum.exposed_to_open_air_while_contam,
        })

    def _step_overpack_auto_supply(self, dt: float) -> None:
        """Kinematic transfer: ARM #2 drum insert -> ARM #3 Kawasaki RS080N lid seat/seal -> ExitDock & auto-refill."""
        # 0a) ARM #3 (Kawasaki RS080N) lid pickup + seating + placeholder fastening stage after ARM #2 encapsulation
        if self.pallet_overpack.state == "ARM3_SEALING_LID":
            self._arm3_lid_seal_timer = max(0.0, self._arm3_lid_seal_timer - dt)
            if self._arm3_lid_seal_timer <= 0.0:
                lid_ok = self.lid_magazine.dispense_lid()
                self.pallet_overpack.lid_sealed = lid_ok
                if lid_ok:
                    self.arm3_lid_sealed_count += 1
                self.pallet_overpack.state = "SEALED_WAITING_AIRLOCK"
                self.hotcell_stage = "OUTFEED_AIRLOCK"

        # 0b) Once ARM #3 finishes sealing and entry shutters are closed, open `hotcell_exit_airlock`!
        if self.pallet_overpack.state == "SEALED_WAITING_AIRLOCK" and self.exiting_overpack_pallet is None:
            res = self.doors.request_open(
                "hotcell_exit_airlock", "arm3_kawasaki_lid_sealer", lid_sealed=self.pallet_overpack.lid_sealed
            )
            if res.approved:
                used_unit = self.pallet_overpack
                used_unit.state = "EXITING_TO_DOCK"
                self.exiting_overpack_pallet = used_unit

                fresh_unit = self._spawn_pallet(
                    "1x1_overpack", "OVERPACK", self._overpack_spawn_xy, z=self.overpack_z
                )
                fresh_unit.state = "AUTO_SUPPLYING"
                self.pallet_overpack = fresh_unit
                self.overpack_auto_supplied_count += 1
                self.newly_spawned_overpacks.append(fresh_unit)

        # 1) Advance exiting sealed 1x1 pallet + 320L overpack East through `hotcell_exit_airlock` -> `exit_dock_xy`
        if self.exiting_overpack_pallet is not None:
            ex = self.exiting_overpack_pallet
            tx, ty = self._overpack_exit_xy
            dx, dy = tx - ex.xy[0], ty - ex.xy[1]
            dist = math.hypot(dx, dy)
            step_d = self.overpack_lane_speed_mps * dt
            if dist <= step_d + 1e-6:
                ex.xy = (tx, ty)
                ex.state = "AT_OUTFEED"
                self.outfeed_sealed_320l.append(ex)
                self.doors.request_close("hotcell_exit_airlock", "arm3_kawasaki_lid_sealer")
                if self._exiting_overpack_drum is not None:
                    self._exiting_overpack_drum.delivered_target = "SEALED_EXIT_DOCK"
                    self._complete_drum_record(self._exiting_overpack_drum)
                    self._exiting_overpack_drum = None
                self.exiting_overpack_pallet = None
                if self.pallet_overpack.state == "LOADING":
                    self.hotcell_stage = "IDLE"
            else:
                ex.xy = (ex.xy[0] + dx / dist * step_d, ex.xy[1] + dy / dist * step_d)

        # 2) Advance newly auto-supplied [1x1 Pallet + Empty 320L Overpack] North from South Tunnel -> `load_xy`
        if self.pallet_overpack.state == "AUTO_SUPPLYING":
            sup = self.pallet_overpack
            tx, ty = self._overpack_load_xy
            dx, dy = tx - sup.xy[0], ty - sup.xy[1]
            dist = math.hypot(dx, dy)
            step_d = self.overpack_lane_speed_mps * dt
            if dist <= step_d + 1e-6:
                sup.xy = (tx, ty)
                sup.state = "LOADING"
                if self.exiting_overpack_pallet is None:
                    self.hotcell_stage = "IDLE"
            else:
                sup.xy = (sup.xy[0] + dx / dist * step_d, sup.xy[1] + dy / dist * step_d)

    def _on_drum_arrived(self, drum: ActiveDrum) -> None:
        if drum.route in ("CLEAN_DIRECT", "DECON_PASS"):
            if self.external_arm_handoff:
                # Hold physically on CleanPickup pocket until live ARM #1 claims & completes palletizing!
                drum.state = "AT_CLEAN_PICKUP_WAIT_ARM1"
                return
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
            self._complete_drum_record(drum)
            return

        # Hot Cell Overpack arrival (`HIGH_DOSE_BYPASS` or `DECON_FAIL`):
        self.doors.request_close("decon_fail_shutter", "conveyor_router")
        self.doors.request_close("bypass_entry_shutter", "conveyor_router")
        if self.external_arm_handoff:
            # Hold physically on Hot Cell Bypass stand until live ARM #2 claims & inserts into 320L Overpack!
            drum.state = "AT_BYPASS_WAIT_ARM2"
            return

        # Wait safely at handoff stand if previous overpack is sealing/exiting or fresh 1x1 pallet+overpack is gliding in
        if self.pallet_overpack.state != "LOADING" or self.pallet_overpack.is_full or self.exiting_overpack_pallet is not None:
            drum.state = "WAITING_OVERPACK"
            return

        self.pallet_overpack.add_drum(drum.spec.drum_id)
        self.arm2_encapsulated_count += 1
        # Hand off lid placement & fastening to ARM #3 (`Kawasaki RS080N`)!
        self.pallet_overpack.state = "ARM3_SEALING_LID"
        self.hotcell_stage = "ARM3_KAWASAKI_LID_SEALING"
        self._arm3_lid_seal_timer = 1.2
        self._exiting_overpack_drum = drum
        drum.state = "WAITING_OVERPACK"

    def _ahead_clearance_m(self, drum: ActiveDrum, ux: float, uy: float) -> float:
        """Return remaining clear distance (m) before the 2D Euclidean disk ZPA guard behind an ahead drum."""
        guard_r = self.min_drum_spacing_m + 0.01
        min_gap = 999.0
        for other in self.active_drums.values():
            if other is drum or other.state == "DELIVERED":
                continue
            rx = other.xy[0] - drum.xy[0]
            ry = other.xy[1] - drum.xy[1]
            proj = rx * ux + ry * uy
            perp = abs(-rx * uy + ry * ux)
            if proj > 0.0 and perp < guard_r:
                min_fwd = math.sqrt(max(0.0, guard_r ** 2 - perp ** 2))
                min_gap = min(min_gap, proj - min_fwd)
        return min_gap

    def _clamp_step_by_spacing(self, drum: ActiveDrum, ux: float, uy: float, desired_step: float) -> float:
        """Zero-overhead 2D Euclidean disk ZPA spacing guard across straightaways, 90-deg L-corners, and T-merges."""
        allowed = float(desired_step)
        guard_r = self.min_drum_spacing_m + 0.01

        # When Decon branch is enabled: single-booth entry interlock + PE5 T-junction mainline priority yield
        if self.decon_enabled:
            if drum.route in ("DECON_PASS", "DECON_FAIL") and abs(drum.xy[1] - self._mainline_y) < 0.05 and drum.xy[0] <= 5.10:
                for o in self.active_drums.values():
                    if o is drum:
                        break
                    if o.state != "DELIVERED" and o.route in ("DECON_PASS", "DECON_FAIL") and o.xy[0] >= 4.95:
                        if o.route == "DECON_PASS" and not (o.xy[1] >= 15.80 and o.xy[0] > 6.40):
                            if drum.xy[0] >= 3.80:
                                return 0.0
                        elif o.route == "DECON_FAIL" and o.xy[0] < 8.80 and drum.xy[0] >= 3.80:
                            return 0.0
            if drum.route == "DECON_PASS" and abs(drum.xy[0] - 6.35) < 0.08 and 13.80 <= drum.xy[1] <= 14.55 and uy > 0.5:
                for o in self.active_drums.values():
                    if o is drum or o.state == "DELIVERED" or o.route != "CLEAN_DIRECT" or o.zpa_blocked:
                        continue
                    if o.xy[1] >= 15.20 and 4.60 <= o.xy[0] <= 7.60:
                        return 0.0

        for other in self.active_drums.values():
            if other is drum or other.state == "DELIVERED":
                continue
            rx = other.xy[0] - drum.xy[0]
            ry = other.xy[1] - drum.xy[1]
            proj = rx * ux + ry * uy
            perp = abs(-rx * uy + ry * ux)
            if proj > 0.0 and proj < (guard_r + desired_step + 0.12) and perp < guard_r:
                min_fwd = math.sqrt(max(0.0, guard_r ** 2 - perp ** 2))
                gap = proj - min_fwd
                if gap < allowed:
                    allowed = max(0.0, gap)
        return allowed

    def _is_blocked_ahead(self, drum: ActiveDrum, ux: float, uy: float) -> bool:
        """Conveyor photo-eye anti-collision check (returns True when forward step is clamped to zero)."""
        return self._clamp_step_by_spacing(drum, ux, uy, 0.05) <= 1e-5

    def _update_zpa_sensor_leds(self) -> None:
        """Compute live zero-GPU `PE1..PE7` photo-eye signal LED states (`CLEAR` | `HOLD` | `OCCUPIED` | `OFF`)."""
        active_list = [d for d in self.active_drums.values() if d.state != "DELIVERED"]
        for pe_id, (px, py) in self._sensor_coords.items():
            if (not self.decon_enabled) and pe_id in ("pe4_decon_booth", "pe5_merge_yield"):
                self.sensor_states[pe_id] = "OFF"
                continue
            st = "CLEAR"
            for d in active_list:
                if math.hypot(d.xy[0] - px, d.xy[1] - py) <= 0.62:
                    if d.state in (
                        "AT_SCANNER_WAIT_SIGNAL",
                        "AT_CLEAN_PICKUP_WAIT_ARM1",
                        "AT_BYPASS_WAIT_ARM2",
                        "CLAIMED_BY_ARM1",
                        "CLAIMED_BY_ARM2",
                    ) or d.dwell_remaining > 0.0:
                        st = "OCCUPIED"
                    elif d.zpa_blocked or self.belt_hold or d.state == "WAITING_OVERPACK":
                        st = "HOLD"
                    else:
                        st = "OCCUPIED"
                    break
            if st == "CLEAR":
                if pe_id == "pe6_clean_buffer" and any(
                    d.zpa_blocked and abs(d.xy[1] - self._mainline_y) < 0.15 and 8.50 <= d.xy[0] <= 11.85 for d in active_list
                ):
                    st = "HOLD"
                elif pe_id == "pe3_bypass_buffer" and any(
                    (d.zpa_blocked or d.state == "WAITING_OVERPACK") and abs(d.xy[1] - 4.00) < 0.15 and 4.20 <= d.xy[0] <= 8.00
                    for d in active_list
                ):
                    st = "HOLD"
                elif pe_id == "pe1_intake_entry" and any(
                    d.zpa_blocked and abs(d.xy[1] - self._mainline_y) < 0.15 and 0.10 <= d.xy[0] <= 1.50 for d in active_list
                ):
                    st = "HOLD"
            self.sensor_states[pe_id] = st

    def step(self, dt: float) -> None:
        dt = max(0.0, float(dt))
        if self.doors.estop_active:
            self.doors.step(dt)
            return

        if not self.belt_hold:
            self._step_random_intake(dt)
        self._step_forklift_exchange(dt)
        if not self.external_arm_handoff:
            self._step_overpack_auto_supply(dt)

        for drum in list(self.active_drums.values()):
            if drum.state in (
                "DELIVERED",
                "AT_CLEAN_PICKUP_WAIT_ARM1",
                "AT_BYPASS_WAIT_ARM2",
                "CLAIMED_BY_ARM1",
                "CLAIMED_BY_ARM2",
            ):
                drum.current_speed_mps = 0.0
                continue
            if drum.state == "AT_SCANNER_WAIT_SIGNAL":
                drum.current_speed_mps = 0.0
                self.scanner_active_drum_id = drum.spec.drum_id
                if self.scanner_auto_verdict:
                    drum.dwell_remaining = max(0.0, drum.dwell_remaining - dt)
                    if drum.dwell_remaining <= 0.0:
                        self._apply_scanner_verdict(drum, source="AUTO_SCANNER")
                continue
            if drum.state == "WAITING_OVERPACK":
                drum.current_speed_mps = 0.0
                # Retry encapsulation as soon as fresh [1x1 Pallet + Empty 320L Overpack] arrives at `load_xy`
                if drum is not self._exiting_overpack_drum and self.pallet_overpack.state == "LOADING" and self.exiting_overpack_pallet is None:
                    self._on_drum_arrived(drum)
                continue
            if self.belt_hold:
                drum.current_speed_mps = 0.0
                continue
            if drum.dwell_remaining > 0.0:
                drum.current_speed_mps = 0.0
                drum.dwell_remaining = max(0.0, drum.dwell_remaining - dt)
                continue
            if drum.wp_index >= len(drum.waypoints):
                drum.current_speed_mps = 0.0
                self._on_drum_arrived(drum)
                continue

            tx, ty = drum.waypoints[drum.wp_index]
            dx, dy = tx - drum.xy[0], ty - drum.xy[1]
            dist = math.hypot(dx, dy)
            if dist <= 1e-6:
                drum.wp_index += 1
                if drum.wp_index >= len(drum.waypoints):
                    self._on_drum_arrived(drum)
                continue

            ux, uy = dx / dist, dy / dist
            rxy = (round(tx, 2), round(ty, 2))
            is_scanner_stop = self.signal_driven and (not drum.scanner_verdict_received) and (rxy == self._xy_scanner)
            is_final_stop = (drum.wp_index == len(drum.waypoints) - 1)
            ahead_gap = self._ahead_clearance_m(drum, ux, uy)
            if ahead_gap <= 0.015:
                drum.zpa_blocked = True
                drum.current_speed_mps = 0.0
                continue

            # Compute smooth braking distance to next mandatory stop (Scanner signal stop, Final pickup pocket, or Ahead ZPA photo-eye)
            stop_dist = ahead_gap
            if is_scanner_stop or is_final_stop:
                stop_dist = min(stop_dist, dist)

            # Smooth deceleration envelope v = sqrt(2 * a_dec * d) + gentle 0.035 m/s creep into final latch
            if stop_dist < 2.0:
                v_brake = max(0.035, math.sqrt(max(0.0, 2.0 * self.belt_decel_mps2 * stop_dist)))
            else:
                v_brake = self.belt_speed_mps
            # Gentle cornering cap around Diverter #1 & Bypass 90-deg turn
            is_corner_wp = (not is_final_stop) and (not is_scanner_stop) and (dist < 0.45)
            v_cap = min(self.belt_speed_mps, 0.22 if is_corner_wp else self.belt_speed_mps, v_brake)

            if drum.current_speed_mps < v_cap:
                drum.current_speed_mps = min(v_cap, drum.current_speed_mps + self.belt_accel_mps2 * dt)
            else:
                drum.current_speed_mps = max(v_cap, drum.current_speed_mps - self.belt_decel_mps2 * 1.35 * dt)

            desired_step = min(dist, drum.current_speed_mps * dt)
            step_d = self._clamp_step_by_spacing(drum, ux, uy, desired_step)
            if step_d <= 1e-6 and desired_step > 1e-6:
                drum.zpa_blocked = True
                drum.current_speed_mps = 0.0
                continue
            drum.zpa_blocked = False

            if step_d >= dist - 1e-6:
                drum.xy = (tx, ty)
                if is_scanner_stop:
                    # Arrived smoothly at Cam #1 / Radiation Portal Scanner: settle to 0 m/s & await verdict signal!
                    drum.current_speed_mps = 0.0
                    drum.wp_index += 1
                    drum.state = "AT_SCANNER_WAIT_SIGNAL"
                    drum.dwell_remaining = self.scanner_dwell_sec
                    self.scanner_active_drum_id = drum.spec.drum_id
                    continue

                if self.decon_enabled:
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
                if rxy == self._xy_bypass_shutter and drum.route == "HIGH_DOSE_BYPASS":
                    self.doors.request_open("bypass_entry_shutter", drum.spec.drum_id)

                drum.wp_index += 1
                if drum.wp_index >= len(drum.waypoints):
                    drum.current_speed_mps = 0.0
                    if drum.route == "HIGH_DOSE_BYPASS":
                        self.doors.request_close("bypass_entry_shutter", drum.spec.drum_id)
                    self._on_drum_arrived(drum)
            else:
                drum.xy = (drum.xy[0] + ux * step_d, drum.xy[1] + uy * step_d)

        self._update_zpa_sensor_leds()
        self.doors.step(dt)

    def get_status_dict(self) -> Dict:
        ready_clean = self.get_ready_clean_drum()
        ready_hc = self.get_ready_hotcell_drum()
        return {
            "decon_enabled": self.decon_enabled,
            "signal_driven": self.signal_driven,
            "belt_hold": self.belt_hold,
            "diverter_1_state": self.diverter_1_state,
            "diverter_2_state": self.diverter_2_state,
            "scanner_active_drum_id": self.scanner_active_drum_id,
            "ready_clean_drum_id": ready_clean.spec.drum_id if ready_clean else None,
            "ready_hotcell_drum_id": ready_hc.spec.drum_id if ready_hc else None,
            "zpa_photo_sensors": dict(self.sensor_states),
            "route_counts": dict(self.route_counts),
            "active_drums": [
                {
                    "drum_id": d.spec.drum_id,
                    "serial": d.spec.serial,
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
                "seating_sensors": dict(self.pallet_seating_sensors),
                "buffer_b": self.buffer_b_pallet.to_dict() if self.buffer_b_pallet else None,
                "overpack_in_cell": self.pallet_overpack.to_dict(),
                "exiting_overpack": self.exiting_overpack_pallet.to_dict() if self.exiting_overpack_pallet else None,
                "overpack_auto_supplied_count": self.overpack_auto_supplied_count,
                "delivered_bay_a_count": len(self.delivered_bay_a),
                "delivered_bay_b_count": len(self.delivered_bay_b),
                "outfeed_sealed_320l_count": len(self.outfeed_sealed_320l),
            },
            "lid_magazine": self.lid_magazine.to_dict(),
            "hotcell_handoff": {
                "stage": self.hotcell_stage,
                "arm2_encapsulated_count": self.arm2_encapsulated_count,
                "arm3_lid_sealed_count": self.arm3_lid_sealed_count,
            },
        }
