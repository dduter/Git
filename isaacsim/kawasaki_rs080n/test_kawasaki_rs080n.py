"""Standalone CPU unit tests for `isaacsim/kawasaki_rs080n` (`ARM #3` Overpack Lid Placement & Fastening)."""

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
from fanuc_m900ib700e.facility_arm_controller import ArmTaskExecutor, DualFanucSafetyPlanner  # noqa: E402
from kawasaki_rs080n.kawasaki_lid_controller import (  # noqa: E402
    FASTENING_MODES,
    KAWASAKI_JOINT_NAMES,
    KawasakiLidExecutor,
    KawasakiLidPlanner,
    fk_rs080n,
    ik_down_rs080n,
    load_rs080n_chain,
)


def test_kawasaki_rs080n_chain_fk_and_hotcell_station_ik():
    cfg = load_facility_config()
    planner = KawasakiLidPlanner(cfg)
    chain = load_rs080n_chain(tcp_offset_z_m=0.0)

    # 1. Verify q=0 FK matches official NVIDIA `rs080n_onrobot_rg2.usd` link6 flange pose (0.15, 0.0, 2.795)
    T_zero = fk_rs080n(chain, {})
    assert np.allclose(T_zero[:3, 3], [0.15, 0.0, 2.795], atol=1e-4)
    assert np.allclose(T_zero[:3, 2], [0.0, 0.0, 1.0], atol=1e-4)

    # 2. Verify Hot Cell geometry: diagonal separation from ARM #2 and sub-millimeter IK at LidMagazine & OverpackLoad
    arm2_xy = cfg["enclosures"]["overpack_hot_cell"]["arm2_base_xyz"][:2]
    d_arm2_arm3 = math.hypot(planner.base_xyz[0] - arm2_xy[0], planner.base_xyz[1] - arm2_xy[1])
    d_lid = math.hypot(planner.lid_magazine_xy[0] - planner.base_xyz[0], planner.lid_magazine_xy[1] - planner.base_xyz[1])
    d_op = math.hypot(planner.overpack_load_xy[0] - planner.base_xyz[0], planner.overpack_load_xy[1] - planner.base_xyz[1])
    assert d_arm2_arm3 >= 3.00, f"ARM #2 and ARM #3 bases must be well separated (got {d_arm2_arm3:.2f}m)"
    assert 1.10 <= d_lid <= 1.85 and 1.20 <= d_op <= 1.90

    for target_xyz in (
        (planner.lid_magazine_xy[0], planner.lid_magazine_xy[1], 1.720),
        (planner.lid_magazine_xy[0], planner.lid_magazine_xy[1], 0.842),
        (planner.lid_magazine_xy[0], planner.lid_magazine_xy[1], 0.507),
        (planner.overpack_load_xy[0], planner.overpack_load_xy[1], 1.720),
        (planner.overpack_load_xy[0], planner.overpack_load_xy[1], 1.355),
    ):
        q_sol = ik_down_rs080n(planner.chain, target_xyz, base_xyz=planner.base_xyz, base_yaw_deg=planner.base_yaw_deg)
        T_fk = fk_rs080n(planner.chain, q_sol, base_xyz=planner.base_xyz, base_yaw_deg=planner.base_yaw_deg)
        assert np.linalg.norm(T_fk[:3, 3] - np.asarray(target_xyz)) < 1e-4
        assert np.allclose(T_fk[:3, 2], [0.0, 0.0, -1.0], atol=1e-3)
        for j in planner.chain["joints"]:
            val = q_sol[j["name"]]
            assert j["lower_deg"] + 0.5 <= val <= j["upper_deg"] - 0.5


def test_modular_fastening_modes_and_payload_validator():
    cfg = load_facility_config()
    planner = KawasakiLidPlanner(cfg)

    # All candidate fastening tool masses (18 kg placeholder up to 45 kg servo C-gun + 6 kg lid = 51 kg <= 64 kg 80% budget)
    for tool_kg in (18.0, 22.0, 32.0, 35.0, 45.0):
        ok, reason, rep = planner.validate_lid_tool_payload(tool_mass_kg=tool_kg)
        assert ok is True and reason == "OK" and rep["worst_pct"] <= 80.0

    ok_over, reason_over, _ = planner.validate_lid_tool_payload(tool_mass_kg=70.0)
    assert ok_over is False and "OVER_80PCT_LIMIT" in reason_over
    with pytest.raises(ValueError):
        planner.plan_lid_pick_and_seal(tool_mass_kg=70.0)

    for mode in FASTENING_MODES:
        plan = planner.plan_lid_pick_and_seal(fastening_mode=mode)
        assert plan.fastening_mode == mode
        assert plan.total_duration_sec > 6.0
        for seg in plan.segments:
            assert seg.joints_deg.shape[1] == len(KAWASAKI_JOINT_NAMES)


def test_sequential_arm2_encapsulation_to_arm3_kawasaki_lid_seal_and_airlock_unlock():
    """Verify full upstream-to-downstream Hot Cell pipeline:
    1) ARM #2 inserts 200L drum into 320L Overpack & returns to West Home (lid NOT sealed yet -> Airlock stays LOCKED).
    2) While ARM #2 is busy, ARM #3 pauses on `ISO10218_ARM2_HOTCELL_ZONE_INTERLOCK`.
    3) Once ARM #2 clears, ARM #3 picks lid from NE LidMagazine -> seats on Overpack -> executes placeholder seal -> returns NE Home.
    4) Only after ARM #3 finishes does `hotcell_exit_airlock` approve outfeed!
    """
    cfg = load_facility_config()
    fanuc_planner = DualFanucSafetyPlanner(cfg)
    kawa_planner = KawasakiLidPlanner(cfg)
    door_ctrl = AutoDoorController(cfg)

    ex_arm2 = ArmTaskExecutor("arm_2")
    ex_arm3 = KawasakiLidExecutor(home_q_deg=kawa_planner.home_q_arr)

    ex_arm2.start_plan(fanuc_planner.plan_arm2_overpack("BYPASS", drum_mass_kg=260.0))
    ex_arm3.start_plan(kawa_planner.plan_lid_pick_and_seal(remaining_lids=6, fastening_mode="PLACEHOLDER_HOLD"))

    # While ARM #2 is encapsulating 200L drum, ARM #3 MUST hold at NE safe home!
    ex_arm2.step(0.5)
    q3_hold, grasped_hold, mv3_hold = ex_arm3.step(0.5, arm2_in_shared_zone=ex_arm2.is_busy)
    assert mv3_hold is False and grasped_hold is False
    assert ex_arm3.paused_reason == "ISO10218_ARM2_HOTCELL_ZONE_INTERLOCK"
    assert np.allclose(q3_hold, kawa_planner.home_q_arr)

    # Complete ARM #2 encapsulation cycle -> drum is inside overpack, ARM #2 is back at West Home, lid NOT yet sealed!
    for _ in range(400):
        if not ex_arm2.is_busy:
            break
        ex_arm2.step(0.1)
    assert not ex_arm2.is_busy and ex_arm2.completed_count == 1
    assert ex_arm2.overpack_lid_sealed is False
    assert not door_ctrl.request_open("hotcell_exit_airlock", "arm_3", lid_sealed=ex_arm3.overpack_lid_sealed).approved

    # Now ARM #2 is clear (`arm2_in_shared_zone=False`): ARM #3 runs Lid Pick -> Seat -> Placeholder Seal -> NE Home!
    saw_lid_grasped = False
    for _ in range(400):
        if not ex_arm3.is_busy:
            break
        _, g3, _ = ex_arm3.step(0.1, arm2_in_shared_zone=ex_arm2.is_busy)
        if g3:
            saw_lid_grasped = True

    assert saw_lid_grasped is True
    assert not ex_arm3.is_busy and ex_arm3.completed_count == 1
    assert ex_arm3.overpack_lid_seated is True and ex_arm3.overpack_lid_sealed is True
    assert np.allclose(ex_arm3.current_q_deg, kawa_planner.home_q_arr, atol=1e-3)
    assert door_ctrl.request_open("hotcell_exit_airlock", "arm_3", lid_sealed=ex_arm3.overpack_lid_sealed).approved


def test_lever_lock_vband_3jaw_spider_and_toggle_lever_closure():
    """Verify default Boltless 3-Jaw Rim-Clamping Spider + Over-Center Toggle Lever-Lock V-Band (`LEVER_LOCK_BAND`)."""
    cfg = load_facility_config()
    planner = KawasakiLidPlanner(cfg)
    assert planner.fastening_mode == "LEVER_LOCK_BAND"

    plan = planner.plan_lid_pick_and_seal(remaining_lids=6)
    assert plan.fastening_mode == "LEVER_LOCK_BAND"
    assert abs(plan.tool_plus_lid_mass_kg - 37.0) < 1e-3  # 31 kg 3-jaw spider+lever head + 6 kg lid = 46.25% of 80 kg
    seg_names = [s.name for s in plan.segments]
    for required in (
        "FASTEN_LEVER_HOLD_DOWN_PRESS",
        "FASTEN_LEVER_OVER_CENTER_CLOSE",
        "FASTEN_LEVER_LATCH_VERIFY_OPEN_JAWS",
    ):
        assert required in seg_names

    j_lims = [(float(j["lower_deg"]), float(j["upper_deg"])) for j in planner.chain["joints"]]
    for seg in plan.segments:
        for row in seg.joints_deg:
            for val, (lo, hi) in zip(row, j_lims):
                assert lo <= float(val) <= hi

    ex = KawasakiLidExecutor(home_q_deg=planner.home_q_arr)
    ex.start_plan(plan)
    max_jaw = 0.0
    max_hold = 0.0
    max_tension = 0.0
    min_lever_deg = 999.0
    for _ in range(700):
        if not ex.is_busy:
            break
        ex.step(0.05)
        max_jaw = max(max_jaw, ex.rim_jaw_stroke)
        max_hold = max(max_hold, ex.hold_down_force_n)
        max_tension = max(max_tension, ex.band_hoop_tension_n)
        min_lever_deg = min(min_lever_deg, ex.toggle_lever_angle_deg)

    assert not ex.is_busy and ex.completed_count == 1
    assert max_jaw >= 0.99
    assert max_hold >= 1050.0
    assert max_tension >= 4150.0
    assert min_lever_deg <= 0.1
    assert ex.lever_latch_verified is True
    assert ex.overpack_lid_sealed is True
    assert ex.rim_jaw_stroke == 0.0  # All 3 rim jaws opened cleanly before vertical retract!


def test_bayonet_twist_lock_and_dual_safety_lock_bolts():
    """Verify optional Hot-Cell Bayonet / Breech-Lock (+25 deg, 95 Nm) + 2x Anti-Rotation Safety Lock-Bolts (45 Nm)."""
    cfg = load_facility_config()
    planner = KawasakiLidPlanner(cfg)

    plan = planner.plan_lid_pick_and_seal(remaining_lids=6, fastening_mode="BAYONET_LOCK_BOLT")
    assert plan.fastening_mode == "BAYONET_LOCK_BOLT"
    assert abs(plan.tool_plus_lid_mass_kg - 40.0) < 1e-3  # 34 kg bayonet+nutrunner head + 6 kg lid = 50.0% of 80 kg
    seg_names = [s.name for s in plan.segments]
    for required in (
        "FASTEN_BAYONET_LUG_ALIGN",
        "FASTEN_BAYONET_PRELOAD",
        "FASTEN_BAYONET_TWIST_LOCK",
        "FASTEN_BOLT1_TORQUE",
        "FASTEN_BOLT2_TORQUE",
        "FASTEN_BOLT2_VERIFY_RETRACT",
    ):
        assert required in seg_names

    # Verify every single waypoint in every segment stays strictly within Kawasaki RS080N joint limits
    j_lims = [(float(j["lower_deg"]), float(j["upper_deg"])) for j in planner.chain["joints"]]
    for seg in plan.segments:
        for row in seg.joints_deg:
            for val, (lo, hi) in zip(row, j_lims):
                assert lo <= float(val) <= hi, f"Joint out of bounds in {seg.name}: {val} not in [{lo}, {hi}]"

    ex = KawasakiLidExecutor(home_q_deg=planner.home_q_arr)
    ex.start_plan(plan)
    max_preload = 0.0
    max_bay_torque = 0.0
    saw_spindle_ext = False
    for _ in range(900):
        if not ex.is_busy:
            break
        ex.step(0.05)
        max_preload = max(max_preload, ex.bayonet_preload_n)
        max_bay_torque = max(max_bay_torque, ex.bayonet_torque_nm)
        if ex.nutrunner_spindle_extended:
            saw_spindle_ext = True

    assert not ex.is_busy and ex.completed_count == 1
    assert abs(ex.bayonet_twist_deg - 25.0) < 1e-2
    assert max_preload >= 1150.0
    assert max_bay_torque >= 90.0
    assert saw_spindle_ext is True
    assert abs(ex.lock_bolt_1_nm - 45.0) < 1e-2
    assert abs(ex.lock_bolt_2_nm - 45.0) < 1e-2
    assert ex.bayonet_lock_verified is True
    assert ex.overpack_lid_sealed is True
    assert np.allclose(ex.current_q_deg, planner.home_q_arr, atol=1e-3)


def test_d_collet_crimp_3stage_fastening_and_lock_verification():
    """Verify optional Option D (32kg 8-Jaw Radial Collet Crimping Bell) full close -> 180 bar verify -> open cycle."""
    cfg = load_facility_config()
    planner = KawasakiLidPlanner(cfg)

    plan = planner.plan_lid_pick_and_seal(remaining_lids=6, fastening_mode="D_COLLET_CRIMP")
    assert plan.fastening_mode == "D_COLLET_CRIMP"
    assert abs(plan.tool_plus_lid_mass_kg - 38.0) < 1e-3  # 32 kg collet bell + 6 kg lid = 47.5% of 80 kg rating
    seg_names = [s.name for s in plan.segments]
    assert "FASTEN_D_COLLET_CLOSE" in seg_names
    assert "FASTEN_D_COLLET_VERIFY" in seg_names
    assert "FASTEN_D_COLLET_LOCK" in seg_names
    assert "FASTEN_D_COLLET_OPEN" in seg_names

    ex = KawasakiLidExecutor(home_q_deg=planner.home_q_arr)
    ex.start_plan(plan)
    max_stroke = 0.0
    max_bar = 0.0
    for _ in range(600):
        if not ex.is_busy:
            break
        ex.step(0.05)
        max_stroke = max(max_stroke, ex.collet_jaw_stroke)
        max_bar = max(max_bar, ex.collet_pressure_bar)
    assert not ex.is_busy and ex.completed_count == 1
    assert max_stroke >= 0.99
    assert max_bar >= 179.0
    assert ex.collet_lock_verified is True
    assert ex.overpack_lid_sealed is True
    assert ex.collet_jaw_stroke == 0.0  # Cleanly retracted outward before lift!
