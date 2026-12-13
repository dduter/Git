"""Standalone CPU unit tests for `isaacsim/kawasaki_rs080n` (`ARM #3` V-band lever fastener + wrist vision)."""

from __future__ import annotations

import math
from pathlib import Path
import sys

import numpy as np
import pytest

KAWASAKI_DIR = Path(__file__).resolve().parent
ISAACSIM_ROOT = KAWASAKI_DIR.parent
SCENE_DIR = ISAACSIM_ROOT / "scene"
for _p in (ISAACSIM_ROOT, SCENE_DIR):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from facility.auto_door_controller import AutoDoorController  # noqa: E402
from facility.layout_spec import load_facility_config  # noqa: E402
from facility.overpack_lid_asset import (  # noqa: E402
    VBAND_LEVER_ANGLE_DEG,
    collar_top_z_from_lid_bottom,
    lid_bottom_z_on_overpack,
    vband_lever_pivot_xy,
)
from fanuc_m900ib700e.facility_arm_controller import ArmTaskExecutor, DualFanucSafetyPlanner  # noqa: E402
from kawasaki_rs080n.kawasaki_fastener_controller import (  # noqa: E402
    FASTENER_TOOL_MASS_KG,
    KAWASAKI_JOINT_NAMES,
    LEVER_PIVOT_ANGLE_WORLD_DEG,
    ROLLER_ARC_END_DEG,
    ROLLER_ARC_START_DEG,
    KawasakiFastenerExecutor,
    KawasakiFastenerPlanner,
    LidSeatingObservation,
    LidSeatingVerifier,
    fk_rs080n,
    ik_down_rs080n,
    load_rs080n_chain,
)


def _good_obs() -> LidSeatingObservation:
    return LidSeatingObservation((11.95, 5.20), (11.95, 5.20), 1.349, 1.348, 0.1)


def test_rs080n_fk_reference_and_vband_station_ik():
    cfg = load_facility_config()
    planner = KawasakiFastenerPlanner(cfg)
    chain0 = load_rs080n_chain(tcp_offset_z_m=0.0)
    T_zero = fk_rs080n(chain0, {})
    assert np.allclose(T_zero[:3, 3], [0.15, 0.0, 2.795], atol=1e-4)  # official NVIDIA link6 flange pose

    # Closure geometry must match the lid asset (+120 deg NW) and stay inside the 2.10 m reach
    assert LEVER_PIVOT_ANGLE_WORLD_DEG == VBAND_LEVER_ANGLE_DEG
    lev = vband_lever_pivot_xy(planner.overpack_load_xy)
    assert math.hypot(lev[0] - planner.lever_frame()[0][0], lev[1] - planner.lever_frame()[0][1]) < 1e-6
    z_eng = planner.band_z_m()
    for th in (ROLLER_ARC_START_DEG, -60.0, ROLLER_ARC_END_DEG):
        xy = planner.roller_arc_xy(th)
        r_from_op = math.hypot(xy[0] - planner.overpack_load_xy[0], xy[1] - planner.overpack_load_xy[1])
        assert r_from_op > 0.37, "cam roller must stay outside the 356.5 mm V-band (never touches the lid top)"
        q = ik_down_rs080n(planner.chain, (xy[0], xy[1], z_eng), base_xyz=planner.base_xyz, base_yaw_deg=planner.base_yaw_deg)
        T = fk_rs080n(planner.chain, q, base_xyz=planner.base_xyz, base_yaw_deg=planner.base_yaw_deg)
        assert np.linalg.norm(T[:3, 3] - np.array([xy[0], xy[1], z_eng])) < 1e-4
        for j in planner.chain["joints"]:
            assert j["lower_deg"] + 0.5 <= q[j["name"]] <= j["upper_deg"] - 0.5


def test_compact_fastener_payload_and_plan_phases():
    cfg = load_facility_config()
    planner = KawasakiFastenerPlanner(cfg)
    ok, reason, rep = planner.validate_tool_payload()
    assert ok and reason == "OK" and rep["tool_mass_kg"] == FASTENER_TOOL_MASS_KG and rep["worst_pct"] < 25.0
    bad_ok, bad_reason, _ = planner.validate_tool_payload(tool_mass_kg=70.0)
    assert bad_ok is False and "OVER_80PCT" in bad_reason

    plan = planner.plan_vband_fasten()
    names = [s.name for s in plan.segments]
    assert names == [
        "APPROACH_VBAND_HOVER",
        "DESCEND_TO_LEVER",
        "VISION_VERIFY_LID_SEATED",
        "FASTEN_LEVER_OVER_CENTER_CLOSE",
        "FASTEN_LEVER_LATCH_VERIFY",
        "RETRACT_ABOVE_SEALED_OVERPACK",
        "RETURN_NE_SAFE_HOME",
    ]
    assert "PICK" not in " ".join(names), "ARM #3 must no longer pick or carry the lid"
    assert 6.0 < plan.total_duration_sec < 20.0
    for seg in plan.segments:
        assert seg.joints_deg.shape[1] == len(KAWASAKI_JOINT_NAMES)


def test_lid_seating_verifier_fake_and_callable_backends():
    v = LidSeatingVerifier("fake")
    assert v.verify(_good_obs())["pass"] is True
    assert v.verify(None)["pass"] is False
    off = v.verify(LidSeatingObservation((11.958, 5.20), (11.95, 5.20), 1.349, 1.348, 0.1))
    assert off["pass"] is False and "CENTER_OFFSET" in off["reason"]
    gap = v.verify(LidSeatingObservation((11.95, 5.20), (11.95, 5.20), 1.356, 1.348, 0.1))
    assert gap["pass"] is False and "SEAT_GAP" in gap["reason"]
    tilt = v.verify(LidSeatingObservation((11.95, 5.20), (11.95, 5.20), 1.349, 1.348, 2.0))
    assert tilt["pass"] is False and "TILT" in tilt["reason"]
    missing = v.verify(LidSeatingObservation((0, 0), (0, 0), 0, 0, 0, lid_present=False))
    assert missing["pass"] is False and missing["reason"] == "LID_NOT_PRESENT"

    seen = {}

    def model(obs):
        seen["img"] = obs.image_rgb.shape
        return {"pass": True, "reason": "MODEL_OK"}

    cv = LidSeatingVerifier("callable", image_fn=model)
    obs = _good_obs()
    obs.image_rgb = np.zeros((48, 64, 3), dtype=np.uint8)
    assert cv.verify(obs) == {"pass": True, "reason": "MODEL_OK", "backend": "callable"} and seen["img"] == (48, 64, 3)
    with pytest.raises(ValueError):
        LidSeatingVerifier("callable")


def test_arm2_places_lid_then_arm3_verifies_and_locks_vband():
    """Full hot-cell handshake with the redesigned division of labour."""
    cfg = load_facility_config()
    fanuc = DualFanucSafetyPlanner(cfg)
    kawa = KawasakiFastenerPlanner(cfg)
    doors = AutoDoorController(cfg)
    ex2 = ArmTaskExecutor("arm_2")
    ex3 = KawasakiFastenerExecutor(kawa)

    seat_collar = collar_top_z_from_lid_bottom(lid_bottom_z_on_overpack(0.25 + 0.15))
    ex2.start_plan(fanuc.plan_arm2_overpack("BYPASS", drum_mass_kg=260.0))
    for _ in range(600):
        if not ex2.is_busy:
            break
        ex2.step(0.1)
    assert ex2.completed_by_task.get("OVERPACK_ENCAPSULATE") == 1

    lid_plan = fanuc.plan_arm2_lid_place(stand_collar_top_z_m=1.17, seated_collar_top_z_m=seat_collar)
    assert lid_plan.task_type == "PLACE_LID" and lid_plan.release_mode == "open"
    ex2.start_plan(lid_plan)
    ex3.start_plan(kawa.plan_vband_fasten())
    # ARM #3 must hold at NE park while ARM #2 owns the hot-cell zone (placing the lid)
    q_hold, mv = ex3.step(0.5, arm2_in_shared_zone=ex2.is_busy, lid_observation_fn=_good_obs)
    assert mv is False and ex3.paused_reason == "ISO10218_ARM2_HOTCELL_ZONE_INTERLOCK"
    assert np.allclose(q_hold, kawa.home_q_arr)
    for _ in range(800):
        if not ex2.is_busy:
            break
        ex2.step(0.1)
    assert ex2.completed_by_task.get("PLACE_LID") == 1
    assert not doors.request_open("hotcell_exit_airlock", "arm_3", lid_sealed=ex3.overpack_lid_sealed).approved

    lever_trace = []
    for _ in range(400):
        if not ex3.is_busy:
            break
        ex3.step(0.05, arm2_in_shared_zone=ex2.is_busy, lid_observation_fn=_good_obs)
        lever_trace.append(ex3.toggle_lever_angle_deg)
    assert ex3.completed_count == 1 and ex3.lid_seating_verified is True
    assert ex3.overpack_lid_sealed and ex3.lever_latch_verified and ex3.band_hoop_tension_n == pytest.approx(4200.0)
    assert lever_trace[0] == pytest.approx(105.0) and min(lever_trace) == pytest.approx(0.0, abs=1e-6)
    assert all(b <= a + 1e-9 for a, b in zip(lever_trace, lever_trace[1:])), "lever only folds closed (monotonic)"
    assert np.allclose(ex3.current_q_deg, kawa.home_q_arr, atol=1e-3)
    assert doors.request_open("hotcell_exit_airlock", "arm_3", lid_sealed=ex3.overpack_lid_sealed).approved


def test_vision_fail_aborts_fastening_and_never_seals():
    cfg = load_facility_config()
    kawa = KawasakiFastenerPlanner(cfg)
    ex3 = KawasakiFastenerExecutor(kawa)
    ex3.start_plan(kawa.plan_vband_fasten())
    tilted = lambda: LidSeatingObservation((11.95, 5.20), (11.95, 5.20), 1.349, 1.348, 3.0)  # noqa: E731
    phases = set()
    for _ in range(400):
        if not ex3.is_busy:
            break
        ex3.step(0.05, lid_observation_fn=tilted)
        phases.add(ex3.current_phase.split(":")[0])
    assert ex3.overpack_lid_sealed is False and ex3.completed_count == 0 and ex3.vision_fail_count == 1
    assert ex3.aborted_reason.startswith("LID_SEATING_VISION_FAIL") and "TILT" in ex3.aborted_reason
    assert "FASTEN_LEVER_OVER_CENTER_CLOSE" not in phases and "ABORT_RETRACT_VISION_FAIL" in phases
    assert ex3.toggle_lever_angle_deg == pytest.approx(105.0)
    assert np.allclose(ex3.current_q_deg, kawa.home_q_arr, atol=1e-3)


def test_estop_and_containment_breach_hold_arm3():
    cfg = load_facility_config()
    kawa = KawasakiFastenerPlanner(cfg)
    ex3 = KawasakiFastenerExecutor(kawa)
    ex3.start_plan(kawa.plan_vband_fasten())
    _, mv = ex3.step(0.5, estop_active=True)
    assert mv is False and ex3.paused_reason == "GLOBAL_ESTOP_SELF_LOCK_HOLD"
    _, mv = ex3.step(0.5, hotcell_containment_breach=True)
    assert mv is False and ex3.paused_reason == "HOTCELL_NEGATIVE_PRESSURE_INTERLOCK"
