"""Pure-Python CPU unit tests for HANDOFF Revision 8 (`--intake-line` & `IntakeLineBridge`).

Zero Isaac Sim / `pxr` / `omni` dependencies.
"""

from __future__ import annotations

from dataclasses import dataclass
import inspect
from pathlib import Path
import sys
from types import SimpleNamespace
from typing import Dict, List, Optional

import numpy as np
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
ISAACSIM_ROOT = SCENE_DIR.parent
for _p in (SCENE_DIR, ISAACSIM_ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from conveyor_diverter import diverter as dv  # noqa: E402
from facility import sim_runner  # noqa: E402
from facility.auto_door_controller import AutoDoorController  # noqa: E402
from facility.conveyor_router import FacilityConveyorRouter  # noqa: E402
from facility.intake_line_bridge import IntakeLineBridge, IntakeLineConfig  # noqa: E402
from facility.layout_spec import load_facility_config  # noqa: E402
from fanuc_m900ib700e.facility_arm_controller import (  # noqa: E402
    Arm1ContactPick,
    DualFanucSafetyPlanner,
    FacilityDualArmRig,
)


@dataclass(frozen=True)
class _FakeEndStop:
    takeaway_after: float = 4.0


class _FakeRuntime:
    def __init__(
        self,
        stage,
        *,
        arm=None,
        inspection="off",
        seed=None,
        interval_sec=None,
        count=None,
        notify=None,
        takeaway_after=4.0,
    ):
        self.stage = stage
        self.arm = arm
        self.inspection_mode = inspection
        self.seed = seed
        self.interval_sec = interval_sec
        self.count = count
        self.notify = notify
        self.end_stop = _FakeEndStop(takeaway_after=takeaway_after)
        self.spec = SimpleNamespace(belt_z=0.65)
        self.time = 10.0
        self.spawned = 0
        self.active: List[Dict] = []
        self.finished: List[Dict] = []
        self.update_calls = 0
        self.close_calls = 0
        self.finish_calls: List[tuple] = []
        self._fail_updates = False

    def update(self) -> None:
        self.update_calls += 1
        if self._fail_updates:
            raise RuntimeError("synthetic runtime failure")

    def _finish(self, drum, exit_route, lost, taken_by=None) -> None:
        self.finish_calls.append((drum["index"], exit_route, lost, taken_by))
        if drum in self.active:
            self.active.remove(drum)

    def close(self) -> None:
        self.close_calls += 1


# ---------------------------------------------------------------------------
# 1. CLI & Default-Preservation Tests
# ---------------------------------------------------------------------------


def test_cli_defaults_preserve_legacy_behavior():
    args = sim_runner.parse_args([])
    assert args.intake_line is False
    assert args.intake_interval_sec == pytest.approx(6.5)
    assert args.intake_inspection == "auto"
    assert args.intake_line_interval_sec is None
    assert args.intake_count is None


def test_cli_intake_line_defaults_and_incompatibility():
    args = sim_runner.parse_args(["--intake-line"])
    assert args.intake_line is True
    assert args.intake_inspection == "auto"
    assert args.intake_line_interval_sec is None
    assert args.intake_count is None

    args_custom = sim_runner.parse_args(
        ["--intake-line", "--intake-inspection", "off", "--intake-count", "6", "--intake-line-interval-sec", "14.0"]
    )
    assert args_custom.intake_inspection == "off"
    assert args_custom.intake_count == 6
    assert args_custom.intake_line_interval_sec == pytest.approx(14.0)

    with pytest.raises(SystemExit):
        sim_runner.parse_args(["--intake-line", "--demo-conveyor-4cases"])


def test_facility_dual_arm_rig_backward_compatible_signature():
    sig = inspect.signature(FacilityDualArmRig.__init__)
    assert "spawn_clean_pickup_stand" in sig.parameters
    assert sig.parameters["spawn_clean_pickup_stand"].default is True


# ---------------------------------------------------------------------------
# 2. Stage Build Order & Zero-Double-ARM Tests
# ---------------------------------------------------------------------------


def test_attach_stage_exact_order_and_no_palletizer():
    events: List[str] = []
    cam_specs = {
        "cam1": SimpleNamespace(name="cam1"),
        "entrance": SimpleNamespace(name="entrance"),
    }
    bridge = IntakeLineBridge(IntakeLineConfig(enabled=True, inspection="auto"), notify=lambda _m: None)
    stage = SimpleNamespace(name="fake_stage")

    res = bridge.attach_stage(
        stage,
        load_camera_specs_fn=lambda: cam_specs,
        attach_gate_structure_fn=lambda st: events.append("gate_structure"),
        attach_gate_camera_fn=lambda st, cam: events.append(f"gate_camera({cam.name})"),
        load_diverter_specs_fn=lambda: ["spec_bypass", "spec_decon"],
        attach_line_fn=lambda st, specs: events.append(f"attach_line({len(specs)})"),
        set_physics_rate_fn=lambda st, hz: events.append(f"set_physics_rate({hz})"),
    )

    assert events == [
        "gate_structure",
        "gate_camera(cam1)",
        "gate_camera(entrance)",
        "attach_line(2)",
        "set_physics_rate(120)",
    ]
    assert not any("palletizer" in e.lower() or "script" in e.lower() for e in events)
    assert res["attached"] is True
    assert res["physics_hz"] == 120
    assert res["effective_inspection"] == "auto"


@pytest.mark.parametrize("mode", ["auto", "off"])
def test_attach_stage_camera_missing_degrades_for_auto_and_off(mode):
    events: List[str] = []
    bridge = IntakeLineBridge(IntakeLineConfig(enabled=True, inspection=mode), notify=lambda _m: None)

    def _fail_cam(_st, _cam):
        raise FileNotFoundError("missing D455 asset")

    res = bridge.attach_stage(
        object(),
        load_camera_specs_fn=lambda: {"cam1": SimpleNamespace(name="cam1")},
        attach_gate_structure_fn=lambda _st: events.append("gate_structure"),
        attach_gate_camera_fn=_fail_cam,
        load_diverter_specs_fn=lambda: ["s1"],
        attach_line_fn=lambda _st, _specs: events.append("attach_line"),
        set_physics_rate_fn=lambda _st, hz: events.append(f"rate({hz})"),
    )
    assert bridge.effective_inspection == "off"
    assert res["effective_inspection"] == "off"
    assert events == ["gate_structure", "attach_line", "rate(120)"]


@pytest.mark.parametrize("mode", ["live", "collect"])
def test_attach_stage_camera_missing_fail_fast_for_live_and_collect(mode):
    bridge = IntakeLineBridge(IntakeLineConfig(enabled=True, inspection=mode), notify=lambda _m: None)

    def _fail_cam(_st, _cam):
        raise FileNotFoundError("missing D455 asset")

    with pytest.raises(FileNotFoundError):
        bridge.attach_stage(
            object(),
            load_camera_specs_fn=lambda: {"cam1": SimpleNamespace(name="cam1")},
            attach_gate_structure_fn=lambda _st: None,
            attach_gate_camera_fn=_fail_cam,
            load_diverter_specs_fn=lambda: ["s1"],
            attach_line_fn=lambda _st, _specs: None,
            set_physics_rate_fn=lambda _st, _hz: None,
        )


def test_hide_static_pallet_mockups():
    class _FakePrim:
        def __init__(self, name, children=None):
            self._name = name
            self._children = children or []
            self.active = True

        def IsValid(self):
            return True

        def GetName(self):
            return self._name

        def GetChildren(self):
            return list(self._children)

        def SetActive(self, val):
            self.active = bool(val)

    d_a0 = _FakePrim("Drum_0")
    p_a = _FakePrim("PalletDeck")
    d_b0 = _FakePrim("Drum_1")
    prims = {
        "/World/Facility/Pallets/ActiveLoadA": _FakePrim("ActiveLoadA", [d_a0, p_a]),
        "/World/Facility/Pallets/ActiveLoadB": _FakePrim("ActiveLoadB", [d_b0]),
    }
    stage = SimpleNamespace(GetPrimAtPath=lambda p: prims.get(p))
    bridge = IntakeLineBridge(IntakeLineConfig(enabled=True), notify=lambda _m: None)

    hidden = bridge.hide_static_pallet_mockups(stage)
    assert hidden == 2
    assert d_a0.active is False
    assert d_b0.active is False
    assert p_a.active is True


# ---------------------------------------------------------------------------
# 3. Single ARM #1 Ownership & `end_stop` Override + Inspection Fallback
# ---------------------------------------------------------------------------


def test_start_single_arm1_end_stop_override():
    seen_kwargs: List[Dict] = []

    def _factory(stage, **kwargs):
        seen_kwargs.append(kwargs)
        return _FakeRuntime(stage, **kwargs)

    b_ext = IntakeLineBridge(IntakeLineConfig(enabled=True, inspection="off", seed=42, count=5), notify=lambda _m: None)
    rt_ext = b_ext.start(object(), external_arm1=True, runtime_factory=_factory)
    assert seen_kwargs[-1]["arm"] is False
    assert rt_ext.end_stop.takeaway_after == pytest.approx(0.0)

    b_no_arm = IntakeLineBridge(IntakeLineConfig(enabled=True, inspection="off"), notify=lambda _m: None)
    rt_no_arm = b_no_arm.start(object(), external_arm1=False, runtime_factory=_factory)
    assert seen_kwargs[-1]["arm"] is False
    assert rt_no_arm.end_stop.takeaway_after == pytest.approx(4.0)


def test_start_inspection_server_fallback_auto_vs_live():
    calls: List[str] = []

    def _factory(stage, **kwargs):
        calls.append(kwargs["inspection"])
        if kwargs["inspection"] in ("auto", "live"):
            raise ConnectionError("server unreachable")
        return _FakeRuntime(stage, **kwargs)

    b_auto = IntakeLineBridge(IntakeLineConfig(enabled=True, inspection="auto"), notify=lambda _m: None)
    rt = b_auto.start(object(), external_arm1=True, runtime_factory=_factory)
    assert calls == ["auto", "off"]
    assert b_auto.effective_inspection == "off"
    assert rt.inspection_mode == "off"

    b_live = IntakeLineBridge(IntakeLineConfig(enabled=True, inspection="live"), notify=lambda _m: None)
    with pytest.raises(ConnectionError):
        b_live.start(object(), external_arm1=True, runtime_factory=_factory)


# ---------------------------------------------------------------------------
# 4. Pickup Selection, Grade Routing & Failure Recovery Tests
# ---------------------------------------------------------------------------


def _make_drum(
    index: int,
    *,
    stopped_at: Optional[float] = 9.0,
    xy=(12.80, 15.85),
    z=0.65,
    tilt_deg=0.5,
    grade="A",
    verdict=None,
    mass_kg=240.0,
    dose_msvh=0.45,
):
    info = SimpleNamespace(
        index=index,
        grade=grade,
        mass_kg=mass_kg,
        dose_msvh=dose_msvh,
        dose_measured_msvh=dose_msvh,
        serial=f"202600{index:04d}",
    )
    return {
        "index": index,
        "path": f"/World/Facility/Conveyors/IntakeLine/Drums/Drum_{index:04d}",
        "info": info,
        "xy": xy,
        "z": z,
        "tilt_deg": tilt_deg,
        "stopped_at": stopped_at,
        "verdict": verdict,
    }


def test_poll_ready_pickup_gating_grade_idempotency_and_failure_recovery():
    bridge = IntakeLineBridge(
        IntakeLineConfig(enabled=True, inspection="off", settle_sec=0.6, pickup_tolerance_m=0.15, max_tilt_deg=10.0, max_pick_attempts=2),
        notify=lambda _m: None,
    )
    rt = bridge.start(object(), external_arm1=True, runtime_factory=_FakeRuntime)
    rt.time = 10.0
    nominal = (12.80, 15.85)
    slots = {"A": [0, 1], "B": [0, 1]}
    seating = {"A": True, "B": True}

    # Not settled yet (10.0 - 9.7 = 0.3 < 0.6)
    rt.active = [_make_drum(1, stopped_at=9.7)]
    assert bridge.poll_ready_pickup(slots, seating, nominal) is None

    # Too far from nominal pickup
    rt.active = [_make_drum(2, stopped_at=9.0, xy=(13.20, 15.85))]
    assert bridge.poll_ready_pickup(slots, seating, nominal) is None

    # Excessive tilt
    rt.active = [_make_drum(3, stopped_at=9.0, tilt_deg=12.0)]
    assert bridge.poll_ready_pickup(slots, seating, nominal) is None

    # Label verdict overrides preset grade ("intermediate" -> "B"), held when B pallet unseated or full
    d4 = _make_drum(4, stopped_at=9.0, grade="A", verdict={"label": {"kind": "intermediate"}})
    rt.active = [d4]
    assert bridge.poll_ready_pickup({"A": [0], "B": []}, seating, nominal) is None
    assert bridge.poll_ready_pickup(slots, {"A": True, "B": False}, nominal) is None

    cand = bridge.poll_ready_pickup(slots, seating, nominal)
    assert cand is not None
    assert cand.drum_index == 4
    assert cand.grade == "B"
    assert cand.prim_path.endswith("/Drum_0004")

    # Single-claim idempotency: second poll returns None while claimed
    assert bridge.poll_ready_pickup(slots, seating, nominal) is None

    # Failure attempt 1 allows retry; attempt 2 drops via stand_in
    assert bridge.mark_pick_failed(4, "ik fail 1") is False
    cand_retry = bridge.poll_ready_pickup(slots, seating, nominal)
    assert cand_retry is not None and cand_retry.drum_index == 4
    assert bridge.mark_pick_failed(4, "ik fail 2") is True
    assert bridge.dropped_pickup_count == 1
    assert rt.finish_calls == [(4, dv.STRAIGHT, None, "stand_in")]
    assert rt.active == []


# ---------------------------------------------------------------------------
# 5. Clean Pallet Accounting & Forklift B 4/4 Trigger Tests
# ---------------------------------------------------------------------------


def test_record_clean_placement_fills_pallet_and_triggers_forklift():
    cfg = load_facility_config()
    conv = FacilityConveyorRouter(cfg, door_ctrl=AutoDoorController(cfg), external_arm_handoff=True)
    bridge = IntakeLineBridge(IntakeLineConfig(enabled=True, inspection="off"), notify=lambda _m: None)

    for i in range(3):
        assert bridge.record_clean_placement(f"INTAKE_DRUM_{i:04d}", "A", conv) is False
    assert conv.pallet_load_a.is_full is False
    assert conv.forklift_dispatch_events == []

    assert bridge.record_clean_placement("INTAKE_DRUM_0003", "A", conv) is True
    assert conv.pallet_load_a.is_full is True
    assert conv.pallet_load_a.state == "FULL_WAITING_FORKLIFT"
    assert len(conv.forklift_dispatch_events) == 1
    assert conv.forklift_dispatch_events[0]["grade"] == "A"
    assert bridge.clean_placed_count == 4


@pytest.mark.parametrize("lifted", [False, True])
def test_contact_abort_releases_intake_ownership_before_or_after_handoff(lifted):
    removed = []
    stage = SimpleNamespace(RemovePrim=removed.append)
    bridge = IntakeLineBridge(IntakeLineConfig(inspection="off"), notify=lambda _m: None)
    rt = bridge.start(stage, external_arm1=True, runtime_factory=_FakeRuntime)
    drum = _make_drum(1, stopped_at=9.0)
    other = _make_drum(2, stopped_at=None)
    rt.active = [drum, other]
    nominal = tuple(drum["xy"])
    candidate = bridge.poll_ready_pickup({"A": [0]}, {"A": True}, nominal)
    bridge.begin_contact_pick(candidate.drum_index)

    seen = []
    rt.update = lambda: seen.extend(rt.active)
    assert bridge.step_runtime()
    assert seen == [other]
    assert rt.active == [drum, other]

    cfg = load_facility_config()
    conv = FacilityConveyorRouter(cfg, door_ctrl=AutoDoorController(cfg), external_arm_handoff=True)
    if lifted:
        bridge.confirm_contact_lift()
        bridge.confirm_contact_lift()
        assert rt.finish_calls == [(1, dv.STRAIGHT, None, "external")]
        rt.finished.append(dict(index=1, exit=dv.STRAIGHT, ok=True, lost=None))
    else:
        with pytest.raises(RuntimeError, match="verified intake handoff"):
            bridge.complete_contact_pick(candidate.drum_id, "A", conv, forklift_exchange=True)

    bridge.abort_contact_pick("simulated drop")
    bridge.abort_contact_pick("duplicate abort")
    assert rt.active == [other]
    assert not bridge.contact_lifted
    assert bridge.dropped_pickup_count == 1
    assert conv.pallet_load_a.drums == []
    assert conv.forklift_dispatch_events == []
    if lifted:
        assert removed == [candidate.prim_path]
        assert rt.finished[0]["lost"] == "simulated drop"
        assert not rt.finished[0]["ok"]
    else:
        assert rt.finish_calls == [(1, None, "simulated drop", "stand_in")]


def _observe_contact(pick, phase, z, *, ending=False, top_error=0.0, slip=0.0, hook_error=0.0):
    return pick.check(
        phase, ending, 1 / 60, xyz=(10.0, 5.0, z), tilt=0.0, top_error=top_error,
        relative_top=np.array([slip, 0.0, 0.2]), grip_error=0.0, open_error=hook_error,
    )


def test_verified_contact_handoff_can_fill_a_pallet_exactly_once():
    bridge = IntakeLineBridge(IntakeLineConfig(inspection="off"), notify=lambda _m: None)
    rt = bridge.start(object(), external_arm1=True, runtime_factory=_FakeRuntime)
    drum = _make_drum(1, stopped_at=9.0)
    rt.active = [drum]
    cfg = load_facility_config()
    conv = FacilityConveyorRouter(cfg, door_ctrl=AutoDoorController(cfg), external_arm_handoff=True)
    for i in range(3):
        conv.pallet_load_a.add_drum(f"existing_{i}")
    candidate = bridge.poll_ready_pickup({"A": [0]}, {"A": True}, tuple(drum["xy"]))
    bridge.begin_contact_pick(candidate.drum_index)
    bridge.confirm_contact_lift()
    assert bridge.complete_contact_pick(candidate.drum_id, "A", conv, forklift_exchange=True)
    with pytest.raises(RuntimeError, match="verified intake handoff"):
        bridge.complete_contact_pick(candidate.drum_id, "A", conv, forklift_exchange=True)
    assert conv.pallet_load_a.drums[-1] == candidate.drum_id
    assert bridge.clean_placed_count == 1
    assert len(conv.forklift_dispatch_events) == 1


def test_contact_checks_reject_a_phase_only_lift_and_detect_transfer_slip():
    pick = Arm1ContactPick("/Drum", 0.65, (10.0, 5.0, 0.31), 0.05, 0.08, 0.006)
    assert _observe_contact(pick, "TEST_LIFT_VERIFY", 0.65, ending=True).startswith("TEST_LIFT")
    assert not pick.lifted
    assert _observe_contact(pick, "TEST_LIFT_VERIFY", 0.74, ending=True) is None
    assert pick.lifted
    assert _observe_contact(pick, "SWING_TRANSFER", 0.80) is None
    assert _observe_contact(pick, "SWING_TRANSFER", 0.80, slip=0.007) == "DRUM_SLIP"


def test_contact_checks_require_touchdown_hooks_open_and_departure_without_relift():
    pick = Arm1ContactPick("/Drum", 0.65, (10.0, 5.0, 0.31), 0.05, 0.08, 0.006, lifted=True)
    assert _observe_contact(pick, "SETTLE_ON_DECK", 0.32, ending=True) == "DECK_NOT_REACHED"
    for z in (0.314, 0.3135, 0.313, 0.3125, 0.312, 0.3115):
        assert _observe_contact(pick, "DESCEND_PLACE_ZERO_DROP", z) is None
    assert _observe_contact(pick, "SETTLE_ON_DECK", 0.31, ending=True) is None
    assert _observe_contact(pick, "RELEASE_HOOKS", 0.31, ending=True, hook_error=0.002) == "RELEASE_NOT_SEATED"
    assert _observe_contact(pick, "RELEASE_HOOKS", 0.31, ending=True) is None
    assert _observe_contact(pick, "RETREAT_VERTICAL", 0.314) == "DRUM_MOVED_AFTER_RELEASE"
    assert not pick.seated
    assert _observe_contact(pick, "RETURN_STANDBY", 0.31, ending=True) is None
    assert pick.seated


# ---------------------------------------------------------------------------
# 6. Bypass-to-Hot-Cell Bridge Tests
# ---------------------------------------------------------------------------


def test_drain_bypass_exits_and_reaches_hotcell_arm2():
    cfg = load_facility_config()
    doors = AutoDoorController(cfg)
    conv = FacilityConveyorRouter(cfg, door_ctrl=doors, external_arm_handoff=True)
    bridge = IntakeLineBridge(IntakeLineConfig(enabled=True, inspection="off"), notify=lambda _m: None)
    rt = bridge.start(object(), external_arm1=True, runtime_factory=_FakeRuntime)

    rt.finished.extend([
        {"index": 1, "exit": dv.STRAIGHT, "lost": None, "grade": "A", "dose_measured_msvh": 0.3},
        {"index": 2, "exit": dv.DECON, "lost": None, "grade": "B", "dose_measured_msvh": 0.4},
        {"index": 3, "exit": dv.BYPASS, "lost": "fell off", "grade": "A", "dose_measured_msvh": 3.5},
        {"index": 4, "exit": dv.BYPASS, "lost": None, "grade": "A", "dose_measured_msvh": 3.6, "damage": True, "mass_kg": 255.0, "serial": "2026000004"},
    ])

    bridged = bridge.drain_bypass_exits(conv)
    assert len(bridged) == 1
    assert bridge.bridged_bypass_count == 1
    assert bridge.decon_exit_count == 1
    ad = bridged[0]
    expected_corner = tuple(map(float, cfg["conveyors"]["enclosed_bypass_tunnel"]["waypoints_xy"][1]))
    assert ad.xy == pytest.approx(expected_corner)
    assert ad.route == "HIGH_DOSE_BYPASS"
    assert ad.scanner_verdict_received is True

    # Calling again is a no-op (cursor advanced)
    assert bridge.drain_bypass_exits(conv) == []

    # Stepping conv_router advances the bridged drum through bypass_entry_shutter to AT_BYPASS_WAIT_ARM2
    for _ in range(400):
        conv.step(0.1)
        if ad.state == "AT_BYPASS_WAIT_ARM2":
            break
    assert ad.state == "AT_BYPASS_WAIT_ARM2"
    assert conv.get_ready_hotcell_drum() is ad


# ---------------------------------------------------------------------------
# 7. Circuit Breaker, Radiation Sources & Idempotent Teardown Tests
# ---------------------------------------------------------------------------


def test_circuit_breaker_radiation_sources_and_idempotent_close():
    bridge = IntakeLineBridge(
        IntakeLineConfig(enabled=True, inspection="off", max_consecutive_errors=3),
        notify=lambda _m: None,
    )
    rt = bridge.start(object(), external_arm1=True, runtime_factory=_FakeRuntime)
    rt.active = [
        _make_drum(1, xy=(2.0, 15.85), z=0.65, dose_msvh=1.8),
        _make_drum(2, xy=None, z=None, dose_msvh=0.5),
    ]
    assert bridge.active_radiation_sources() == [(2.0, 15.85, 0.65, 1.8)]

    assert bridge.step_runtime() is True
    assert rt.update_calls == 1

    rt._fail_updates = True
    assert bridge.step_runtime() is False
    assert bridge.faulted is False
    assert bridge.step_runtime() is False
    assert bridge.faulted is False
    assert bridge.step_runtime() is False
    assert bridge.faulted is True
    assert rt.close_calls == 1

    # Further steps are no-ops; close is idempotent; radiation sources empty after close
    assert bridge.step_runtime() is False
    assert bridge.active_radiation_sources() == []
    bridge.close()
    assert rt.close_calls == 1
    assert bridge.summary_brief()["faulted"] is True


# ---------------------------------------------------------------------------
# 8. Layout Preservation Check (Rev 7-1 geometry unchanged)
# ---------------------------------------------------------------------------


def test_rev7_1_layout_geometry_preserved():
    cfg = load_facility_config()
    planner = DualFanucSafetyPlanner(cfg)
    assert planner.arm1_yaw_deg == pytest.approx(-105.0)
    # 2026-12-16 북쪽 4 m 확장 맵: 본선 y 20 -> 24 와 함께 적재 자리 · 보충 스택도 4 m 북쪽 (본선과의 간격은 그대로)
    main_y = float(cfg["conveyors"]["intake_mainline"]["spawn_xy"][1])
    assert main_y == pytest.approx(24.0)
    assert planner.load_a_xy == pytest.approx((13.6, main_y - 1.55))
    assert planner.load_b_xy == pytest.approx((15.6, main_y - 1.55))
    assert list(cfg["pallet_zones"]["arm1_pallet_stack"]["center_xy"]) == pytest.approx([16.3, main_y + 0.15])


# ---------------------------------------------------------------------------
# 9. Rev 9 Follow-Up Regression Tests (I1 Placement, Slip/Timing, One-Shot)
# ---------------------------------------------------------------------------


def _make_integrated_contact_pick(place_tolerance_from_spec: float = 0.08) -> Arm1ContactPick:
    from fanuc_m900ib700e.facility_arm_controller import ArmPhaseSegment, ArmTaskExecutor, ArmTrajectoryPlan

    rig = object.__new__(FacilityDualArmRig)
    rig.stage = object()
    rig.grig = SimpleNamespace(
        prepare_contact_drum=lambda _stage, _path, _mass: None,
        TARGETS={"open": 0.16, "grip": 0.0},
        SPEC={"joints": {"velocity_m_s": 0.16}, "sizing": {"engagement_mm": 12.0}},
    )
    rig.exec_arm1 = ArmTaskExecutor("arm_1")
    seg = ArmPhaseSegment(
        name="TEST_LIFT_VERIFY",
        duration_sec=0.1,
        hook_target_m=0.0,
        times_sec=np.array([0.0, 0.1], dtype=float),
        joints_deg=np.zeros((2, 6), dtype=float),
    )
    plan = ArmTrajectoryPlan(
        arm_id="arm_1",
        task_type="PALLETIZE_CLEAN",
        source_name="INTAKE",
        target_name="LOAD_A_SLOT_0",
        pick_xy=(10.0, 5.0),
        place_xy=(10.0, 5.0),
        drum_mass_kg=240.0,
        release_mode="open",
        segments=[seg],
    )
    spec = SimpleNamespace(min_lift=0.05, place_tolerance=place_tolerance_from_spec)
    rig.start_arm1_contact_pick(plan, "/Drum", 0.65, (10.0, 5.0, 0.31), spec)
    return rig.arm1_contact_pick


def _run_seating_sequence(pick: Arm1ContactPick, *, x_offset_m: float, tilt_deg: float):
    pick.lifted = True
    x = 10.0 + x_offset_m
    rel = np.array([0.0, 0.0, 0.2])
    for z in (0.314, 0.3135, 0.313, 0.3125, 0.312, 0.3115):
        err = pick.check(
            "DESCEND_PLACE_ZERO_DROP", False, 1 / 60,
            xyz=(x, 5.0, z), tilt=tilt_deg, top_error=0.0, relative_top=rel, grip_error=0.0, open_error=0.0,
        )
        if err is not None:
            return err
    for phase in ("SETTLE_ON_DECK", "RELEASE_HOOKS", "RETURN_STANDBY"):
        err = pick.check(
            phase, True, 1 / 60,
            xyz=(x, 5.0, 0.31), tilt=tilt_deg, top_error=0.0, relative_top=rel, grip_error=0.0, open_error=0.0,
        )
        if err is not None:
            return err
    return None


def test_contact_placement_enforces_i1_limits_and_records_measurements():
    # Diverter spec has 80 mm tolerance; integrated ARM #1 path must clamp to I1 (<=15 mm, <=2 deg).
    pick_xy_bad = _make_integrated_contact_pick(place_tolerance_from_spec=0.08)
    assert pick_xy_bad.place_tolerance <= 0.015 + 1e-9
    err_xy = _run_seating_sequence(pick_xy_bad, x_offset_m=0.020, tilt_deg=0.0)
    assert err_xy is not None
    assert not pick_xy_bad.seated

    pick_tilt_bad = _make_integrated_contact_pick(place_tolerance_from_spec=0.08)
    err_tilt = _run_seating_sequence(pick_tilt_bad, x_offset_m=0.0, tilt_deg=2.5)
    assert err_tilt is not None
    assert not pick_tilt_bad.seated

    pick_ok = _make_integrated_contact_pick(place_tolerance_from_spec=0.08)
    err_ok = _run_seating_sequence(pick_ok, x_offset_m=0.014, tilt_deg=1.9)
    assert err_ok is None
    assert pick_ok.seated
    assert pick_ok.seated_xy_error_m == pytest.approx(0.014, abs=1e-6)
    assert pick_ok.seated_tilt_deg == pytest.approx(1.9, abs=1e-6)


def test_contact_slip_reference_captured_at_verified_lift_catches_ascend_and_transition_slip():
    # 1. Lateral slip during ASCEND_PICK_CLEAR must be detected.
    pick = Arm1ContactPick("/Drum", 0.65, (10.0, 5.0, 0.31), 0.05, 0.015, 0.006)
    assert _observe_contact(pick, "TEST_LIFT_VERIFY", 0.74, ending=True, slip=0.0) is None
    assert pick.lifted
    assert pick.carry_reference is not None
    assert _observe_contact(pick, "ASCEND_PICK_CLEAR", 0.90, slip=0.007) == "DRUM_SLIP"

    # 2. Cumulative lateral slip across ASCEND_PICK_CLEAR -> SWING_TRANSFER must not be absorbed.
    pick2 = Arm1ContactPick("/Drum", 0.65, (10.0, 5.0, 0.31), 0.05, 0.015, 0.006)
    assert _observe_contact(pick2, "TEST_LIFT_VERIFY", 0.74, ending=True, slip=0.0) is None
    assert _observe_contact(pick2, "ASCEND_PICK_CLEAR", 0.90, slip=0.004) is None
    assert _observe_contact(pick2, "SWING_TRANSFER", 0.90, slip=0.007) == "DRUM_SLIP"


def test_contact_phase_end_check_waits_for_physics_tick_after_endpoint_command():
    from fanuc_m900ib700e.facility_arm_controller import ArmPhaseSegment, ArmTaskExecutor, ArmTrajectoryPlan

    rig = object.__new__(FacilityDualArmRig)
    rig.stage = object()
    rig.planner = SimpleNamespace(drum_h=0.88, drum_top_tcp=0.10)
    rig.info1 = {"body": "/Tool"}
    rig._arm_handles = {"arm_1": {"hook_indices": [6, 7]}}
    rig.grig = SimpleNamespace(
        prepare_contact_drum=lambda _stage, _path, _mass: None,
        quat_axis_z=lambda _q: np.array([0.0, 0.0, 1.0]),
        TARGETS={"open": 0.16, "grip": 0.0},
        SPEC={"joints": {"velocity_m_s": 0.16}, "sizing": {"engagement_mm": 12.0}},
    )
    rig.exec_arm1 = ArmTaskExecutor("arm_1")
    rig.art1 = SimpleNamespace(get_joint_positions=lambda: np.zeros(8, dtype=float))

    # Drum starts on belt (z=0.65) and only rises to z=0.74 AFTER the endpoint command is executed.
    state = {"drum_z": 0.65, "tool_z": 0.65 + 0.88 + 0.10}

    def _get_rb(path):
        if path == "/Drum":
            return {"ret_val": True, "position": (10.0, 5.0, state["drum_z"]), "rotation": (0.0, 0.0, 0.0, 1.0)}
        return {"ret_val": True, "position": (10.0, 5.0, state["tool_z"]), "rotation": (0.0, 0.0, 0.0, 1.0)}

    rig._arm1_physx = SimpleNamespace(get_rigidbody_transformation=_get_rb)
    rig.abort_arm1_contact = lambda reason: setattr(rig.exec_arm1, "aborted_reason", reason) or setattr(rig.exec_arm1, "active_plan", None)

    lift_seg = ArmPhaseSegment(
        name="TEST_LIFT_VERIFY",
        duration_sec=0.02,
        hook_target_m=0.0,
        times_sec=np.array([0.0, 0.02], dtype=float),
        joints_deg=np.array([[0.0] * 6, [1.0] * 6], dtype=float),
    )
    ascend_seg = ArmPhaseSegment(
        name="ASCEND_PICK_CLEAR",
        duration_sec=0.04,
        hook_target_m=0.0,
        times_sec=np.array([0.0, 0.04], dtype=float),
        joints_deg=np.array([[1.0] * 6, [2.0] * 6], dtype=float),
    )
    plan = ArmTrajectoryPlan(
        arm_id="arm_1",
        task_type="PALLETIZE_CLEAN",
        source_name="INTAKE",
        target_name="LOAD_A_SLOT_0",
        pick_xy=(10.0, 5.0),
        place_xy=(10.0, 5.0),
        drum_mass_kg=240.0,
        release_mode="open",
        segments=[lift_seg, ascend_seg],
    )
    spec = SimpleNamespace(min_lift=0.05, place_tolerance=0.08)
    rig.start_arm1_contact_pick(plan, "/Drum", 0.65, (10.0, 5.0, 0.31), spec)

    dt = 0.01
    # Tick 1: commands midpoint (t=0.01); no prior command executed yet.
    rig._check_arm1_contact(dt, False)
    rig._step_arm1(dt, estop_active=False, forklift_in_dock_roi=False, pallet_seated_ok=True)
    assert rig.exec_arm1.aborted_reason == ""
    assert not rig.arm1_contact_pick.lifted

    # Tick 2: PhysX only executed midpoint (drum_z still 0.65). Now seg_elapsed + dt >= 0.02.
    # Must NOT fail TEST_LIFT yet; must command endpoint and stay on TEST_LIFT_VERIFY.
    rig._check_arm1_contact(dt, False)
    q_end, _, _ = rig._step_arm1(dt, estop_active=False, forklift_in_dock_roi=False, pallet_seated_ok=True)
    assert rig.exec_arm1.aborted_reason == ""
    assert not rig.arm1_contact_pick.lifted
    assert np.allclose(q_end, np.ones(6))
    assert rig.exec_arm1.active_plan.segments[rig.exec_arm1.seg_idx].name == "TEST_LIFT_VERIFY"

    # Simulate physics tick executing the endpoint command -> drum is now lifted!
    state["drum_z"] = 0.74
    state["tool_z"] = 0.74 + 0.88 + 0.10

    # Tick 3: Now endpoint feedback is checked -> lift verified and advances to ASCEND_PICK_CLEAR.
    rig._check_arm1_contact(dt, False)
    rig._step_arm1(dt, estop_active=False, forklift_in_dock_roi=False, pallet_seated_ok=True)
    assert rig.exec_arm1.aborted_reason == ""
    assert rig.arm1_contact_pick.lifted
    assert rig.exec_arm1.active_plan.segments[rig.exec_arm1.seg_idx].name == "ASCEND_PICK_CLEAR"


def test_cli_intake_one_shot_opt_in_and_requires_intake_line():
    args_default = sim_runner.parse_args([])
    assert args_default.intake_one_shot is False

    args_on = sim_runner.parse_args(["--intake-line", "--intake-one-shot"])
    assert args_on.intake_line is True
    assert args_on.intake_one_shot is True

    with pytest.raises(SystemExit):
        sim_runner.parse_args(["--intake-one-shot"])


def test_one_shot_planning_exception_is_terminal_with_no_retry_and_carries_reason():
    bridge = IntakeLineBridge(
        IntakeLineConfig(enabled=True, inspection="off", max_pick_attempts=3, one_shot=True),
        notify=lambda _m: None,
    )
    rt = bridge.start(object(), external_arm1=True, runtime_factory=_FakeRuntime)
    drum1 = _make_drum(1, stopped_at=9.0)
    drum2 = _make_drum(2, stopped_at=9.0)
    rt.active = [drum1, drum2]
    nominal = tuple(drum1["xy"])
    slots = {"A": [0, 1], "B": [0, 1]}
    seating = {"A": True, "B": True}

    cand = bridge.poll_ready_pickup(slots, seating, nominal)
    assert cand is not None and cand.drum_index == 1

    # Planning/setup exception: must be terminal immediately with no retry and carry failure reason.
    assert bridge.mark_pick_failed(1, "IK planning failed") is True
    assert bridge.one_shot_finished is True
    assert bridge.one_shot_outcome["status"] == "failed"
    assert bridge.one_shot_outcome["reason"] == "IK planning failed"
    assert bridge.dropped_pickup_count == 1
    assert rt.finish_calls == [(1, None, "IK planning failed", "stand_in")]

    # No second dispatch (neither same drum nor another drum).
    assert bridge.poll_ready_pickup(slots, seating, nominal) is None


def test_one_shot_failed_contact_pick_is_terminal_with_reason():
    removed = []
    stage = SimpleNamespace(RemovePrim=removed.append)
    bridge = IntakeLineBridge(
        IntakeLineConfig(enabled=True, inspection="off", one_shot=True),
        notify=lambda _m: None,
    )
    rt = bridge.start(stage, external_arm1=True, runtime_factory=_FakeRuntime)
    drum1 = _make_drum(1, stopped_at=9.0)
    drum2 = _make_drum(2, stopped_at=9.0)
    rt.active = [drum1, drum2]
    nominal = tuple(drum1["xy"])
    slots = {"A": [0, 1], "B": [0, 1]}
    seating = {"A": True, "B": True}

    cand = bridge.poll_ready_pickup(slots, seating, nominal)
    assert cand is not None and cand.drum_index == 1
    bridge.begin_contact_pick(1)
    bridge.confirm_contact_lift()
    rt.finished.append(dict(index=1, exit=dv.STRAIGHT, ok=True, lost=None))
    bridge.abort_contact_pick("DRUM_SLIP")

    assert bridge.one_shot_finished is True
    assert bridge.one_shot_outcome["status"] == "failed"
    assert bridge.one_shot_outcome["reason"] == "DRUM_SLIP"
    assert rt.finished[0]["lost"] == "DRUM_SLIP"
    assert not rt.finished[0]["ok"]
    assert bridge.poll_ready_pickup(slots, seating, nominal) is None


def test_one_shot_success_is_terminal_after_first_placement():
    bridge = IntakeLineBridge(
        IntakeLineConfig(enabled=True, inspection="off", one_shot=True),
        notify=lambda _m: None,
    )
    rt = bridge.start(object(), external_arm1=True, runtime_factory=_FakeRuntime)
    drum1 = _make_drum(1, stopped_at=9.0)
    drum2 = _make_drum(2, stopped_at=9.0)
    rt.active = [drum1, drum2]
    nominal = tuple(drum1["xy"])
    slots = {"A": [0, 1], "B": [0, 1]}
    seating = {"A": True, "B": True}
    cfg = load_facility_config()
    conv = FacilityConveyorRouter(cfg, door_ctrl=AutoDoorController(cfg), external_arm_handoff=True)

    cand = bridge.poll_ready_pickup(slots, seating, nominal)
    assert cand is not None and cand.drum_index == 1
    bridge.begin_contact_pick(1)
    bridge.confirm_contact_lift()
    bridge.complete_contact_pick(cand.drum_id, "A", conv, forklift_exchange=True)

    assert bridge.one_shot_finished is True
    assert bridge.one_shot_outcome["status"] == "placed"
    assert bridge.clean_placed_count == 1
    assert bridge.poll_ready_pickup(slots, seating, nominal) is None


def _install_mock_usd_stage(monkeypatch):
    """Build a mock pxr/Usd stage enforcing real OpenUSD instance-proxy rules."""
    import types

    class _MockPath:
        def __init__(self, path_str: str):
            self.pathString = path_str

        def __str__(self):
            return self.pathString

        def __repr__(self):
            return f"_MockPath({self.pathString!r})"

        def __eq__(self, other):
            return str(self) == str(other)

        def __hash__(self):
            return hash(self.pathString)

    class _MockAttr:
        def __init__(self, prim, name: str):
            self._prim = prim
            self._name = name

        def Get(self):
            return self._prim._attrs.get(self._name)

        def Set(self, value):
            if self._prim.IsInstanceProxy():
                raise RuntimeError(
                    f"Cannot author attribute {self._name!r} on instance proxy {self._prim.GetPath()}"
                )
            self._prim._attrs[self._name] = value
            return True

    class _MockPrim:
        def __init__(
            self,
            stage,
            path: str,
            *,
            apis=(),
            attrs=None,
            instanceable: bool = False,
            parent=None,
        ):
            self._stage = stage
            self._path = _MockPath(path)
            self._apis = set(apis)
            self._attrs = dict(attrs or {})
            self._instanceable = bool(instanceable)
            self._parent = parent
            self._children: List[_MockPrim] = []
            if parent is not None:
                parent._children.append(self)
            stage._prims[path] = self

        def GetPath(self):
            return self._path

        def GetName(self):
            return self._path.pathString.rsplit("/", 1)[-1]

        def GetParent(self):
            return self._parent

        def GetStage(self):
            return self._stage

        def IsValid(self):
            return True

        def HasAPI(self, api):
            return api in self._apis

        def IsInstance(self):
            return self._instanceable

        def SetInstanceable(self, value: bool):
            self._instanceable = bool(value)

        def IsInstanceProxy(self):
            anc = self._parent
            while anc is not None:
                if anc._instanceable:
                    return True
                anc = anc._parent
            return False

    class _MockStage:
        def __init__(self):
            self._prims: Dict[str, _MockPrim] = {}

        def GetPrimAtPath(self, path):
            return self._prims[str(path)]

    _TRAVERSE_PROXIES = object()

    def _prim_range(root, predicate=None):
        include_proxies = predicate is _TRAVERSE_PROXIES
        out = []

        def _walk(node):
            out.append(node)
            if node.IsInstance() and not include_proxies:
                return
            for ch in node._children:
                _walk(ch)

        _walk(root)
        return out

    class _CollisionAPI:
        def __init__(self, prim):
            self._prim = prim

        def GetCollisionEnabledAttr(self):
            return _MockAttr(self._prim, "physics:collisionEnabled")

        def CreateCollisionEnabledAttr(self):
            return _MockAttr(self._prim, "physics:collisionEnabled")

    class _RigidBodyAPI:
        def __init__(self, prim):
            self._prim = prim

        def CreateRigidBodyEnabledAttr(self):
            return _MockAttr(self._prim, "physics:rigidBodyEnabled")

        def CreateKinematicEnabledAttr(self):
            return _MockAttr(self._prim, "physics:kinematicEnabled")

    class _MassAPI:
        def __init__(self, prim):
            self._prim = prim

        @classmethod
        def Apply(cls, prim):
            prim._apis.add(cls)
            return cls(prim)

        def CreateMassAttr(self, val=None):
            attr = _MockAttr(self._prim, "physics:mass")
            if val is not None:
                attr.Set(val)
            return attr

    class _PhysxRigidBodyAPI:
        def __init__(self, prim):
            self._prim = prim

        @classmethod
        def Apply(cls, prim):
            prim._apis.add(cls)
            return cls(prim)

        def CreateSleepThresholdAttr(self, val=None):
            attr = _MockAttr(self._prim, "physxRigidBody:sleepThreshold")
            if val is not None:
                attr.Set(val)
            return attr

    mock_pxr = types.ModuleType("pxr")
    mock_pxr.Usd = types.SimpleNamespace(
        PrimRange=_prim_range,
        TraverseInstanceProxies=lambda *_a: _TRAVERSE_PROXIES,
    )
    mock_pxr.UsdPhysics = types.SimpleNamespace(
        CollisionAPI=_CollisionAPI,
        RigidBodyAPI=_RigidBodyAPI,
        MassAPI=_MassAPI,
    )
    mock_pxr.PhysxSchema = types.SimpleNamespace(
        PhysxRigidBodyAPI=_PhysxRigidBodyAPI,
    )
    monkeypatch.setitem(sys.modules, "pxr", mock_pxr)
    return _MockStage(), _MockPrim, mock_pxr


def test_enable_contact_colliders_traverses_instanceable_hook_colliders(monkeypatch):
    """Reproduces rev9-live-r1 failure: URDF-imported hook_1..hook_4 have instanceable `collisions`."""
    from fanuc_m900ib700e.sim import gripper_rig

    stage, MockPrim, mock_pxr = _install_mock_usd_stage(monkeypatch)
    root = MockPrim(stage, "/World/Robots/ARM1_RadialGripper")
    hooks = []
    for idx in range(1, 5):
        hook = MockPrim(
            stage,
            f"/World/Robots/ARM1_RadialGripper/hook_{idx}",
            apis=(mock_pxr.UsdPhysics.RigidBodyAPI,),
            parent=root,
        )
        # Matches radial_gripper[_v2]_physics.usd: hook_i/collisions has instanceable=True
        # and references /colliders/hook_i containing mesh_0/box..mesh_16/box with CollisionAPI.
        coll = MockPrim(
            stage,
            f"/World/Robots/ARM1_RadialGripper/hook_{idx}/collisions",
            instanceable=True,
            parent=hook,
        )
        for m in range(3):
            mesh = MockPrim(
                stage,
                f"/World/Robots/ARM1_RadialGripper/hook_{idx}/collisions/mesh_{m}",
                parent=coll,
            )
            MockPrim(
                stage,
                f"/World/Robots/ARM1_RadialGripper/hook_{idx}/collisions/mesh_{m}/box",
                apis=(mock_pxr.UsdPhysics.CollisionAPI,),
                parent=mesh,
            )
        hooks.append(hook)

    # All 4 hooks must succeed without raising LookupError or authoring on instance proxies.
    for hook in hooks:
        count = gripper_rig.enable_contact_colliders(hook)
        assert count == 3
        coll_prim = stage.GetPrimAtPath(f"{hook.GetPath()}/collisions")
        assert coll_prim.IsInstance() is True


def test_enable_contact_colliders_uninstances_and_enables_disabled_instance_proxy(monkeypatch):
    """If an instance-proxy collider is explicitly disabled, uninstance its owner before enabling."""
    from fanuc_m900ib700e.sim import gripper_rig

    stage, MockPrim, mock_pxr = _install_mock_usd_stage(monkeypatch)
    hook = MockPrim(
        stage,
        "/World/Robots/ARM1_RadialGripper/hook_1",
        apis=(mock_pxr.UsdPhysics.RigidBodyAPI,),
    )
    coll = MockPrim(
        stage,
        "/World/Robots/ARM1_RadialGripper/hook_1/collisions",
        instanceable=True,
        parent=hook,
    )
    box = MockPrim(
        stage,
        "/World/Robots/ARM1_RadialGripper/hook_1/collisions/mesh_0/box",
        apis=(mock_pxr.UsdPhysics.CollisionAPI,),
        attrs={"physics:collisionEnabled": False},
        parent=coll,
    )

    count = gripper_rig.enable_contact_colliders(hook)
    assert count == 1
    assert coll.IsInstance() is False
    assert box.IsInstanceProxy() is False
    assert box._attrs["physics:collisionEnabled"] is True


def test_enable_contact_colliders_raises_when_no_collision_shapes_exist(monkeypatch):
    """Must still fail loudly when a hook truly has zero CollisionAPI shapes."""
    from fanuc_m900ib700e.sim import gripper_rig

    stage, MockPrim, mock_pxr = _install_mock_usd_stage(monkeypatch)
    hook = MockPrim(
        stage,
        "/World/Robots/ARM1_RadialGripper/hook_1",
        apis=(mock_pxr.UsdPhysics.RigidBodyAPI,),
    )
    MockPrim(
        stage,
        "/World/Robots/ARM1_RadialGripper/hook_1/collisions",
        instanceable=True,
        parent=hook,
    )

    with pytest.raises(LookupError, match="No G11 collision shapes under /World/Robots/ARM1_RadialGripper/hook_1"):
        gripper_rig.enable_contact_colliders(hook)


def test_prepare_contact_drum_enables_dynamic_non_kinematic_colliders(monkeypatch):
    """Drum real-contact gate: dynamic RigidBody, non-kinematic, mass set, all colliders enabled."""
    from fanuc_m900ib700e.sim import gripper_rig

    stage, MockPrim, mock_pxr = _install_mock_usd_stage(monkeypatch)
    drum_path = "/World/IntakeLine/Drums/Drum_0001"
    drum = MockPrim(stage, drum_path, apis=(mock_pxr.UsdPhysics.RigidBodyAPI,))
    coll_scope = MockPrim(stage, f"{drum_path}/Collision", parent=drum)
    shapes = [
        MockPrim(stage, f"{drum_path}/Collision/{name}", apis=(mock_pxr.UsdPhysics.CollisionAPI,), parent=coll_scope)
        for name in ("Body", "TopBand", "Chime", "Ring")
    ]

    gripper_rig.prepare_contact_drum(stage, drum_path, 240.0)
    assert drum._attrs["physics:mass"] == 240.0
    assert drum._attrs["physxRigidBody:sleepThreshold"] == 0.0
    assert drum._attrs["physics:rigidBodyEnabled"] is True
    assert drum._attrs["physics:kinematicEnabled"] is False
    assert all(s._attrs.get("physics:collisionEnabled") is True for s in shapes)
