"""CPU Unit & Kinematics Tests for Dual FANUC M-900iB/700E + 4-Hook Radial Gripper Facility Integration."""

from __future__ import annotations

from pathlib import Path
import sys

import numpy as np
import pytest

FANUC_DIR = Path(__file__).resolve().parent
ISAACSIM_DIR = FANUC_DIR.parent
SCENE_DIR = ISAACSIM_DIR / "scene"
for _p in (FANUC_DIR, ISAACSIM_DIR, SCENE_DIR, FANUC_DIR / "motion"):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

import kinematics as K  # noqa: E402
from facility.auto_door_controller import AutoDoorController  # noqa: E402
from facility.layout_spec import load_facility_config  # noqa: E402
from fanuc_m900ib700e.facility_arm_controller import (  # noqa: E402
    ARM_JOINT_NAMES,
    DRUM_BAND_DIR,
    HOOK_TARGETS_M,
    ArmTaskExecutor,
    DualFanucSafetyPlanner,
)


def test_required_fanuc_gripper_and_band_drum_usd_assets_present():
    assert (FANUC_DIR / "usd" / "m900ib700e" / "m900ib700e.usd").is_file()
    assert (FANUC_DIR / "usd" / "radial_gripper" / "radial_gripper.usd").is_file()
    assert (DRUM_BAND_DIR / "assets_drums_packs.usd").is_file()
    assert (DRUM_BAND_DIR / "overpack_320L.usd").is_file()
    assert (DRUM_BAND_DIR / "drum_dent.py").is_file()


def test_arm1_all_8_pallet_slots_converge_with_c7_diagonal_hook_alignment():
    cfg = load_facility_config()
    planner = DualFanucSafetyPlanner(cfg)
    tx_local = K.tool_x_axis(planner.chain)

    for grade in ("A", "B"):
        for slot_idx in range(4):
            plan = planner.plan_arm1_palletize(grade=grade, slot_index=slot_idx, drum_mass_kg=240.0)
            assert plan.release_mode == "open"
            assert plan.total_duration_sec >= 10.0

            # Verify final placement pose FK matches target slot XY within 0.5 mm
            # AND tool_x_axis points along world +X (1, 0, 0) so 4 hooks stay on 45-deg diagonals (+35 mm C7 clearance!)
            desc_seg = next(s for s in plan.segments if s.name == "DESCEND_PLACE_ZERO_DROP")
            q_end = {n: float(v) for n, v in zip(ARM_JOINT_NAMES, desc_seg.joints_deg[-1])}
            T_ee = K.fk(planner.chain, q_deg=q_end)
            ee_world = T_ee[:3, 3] + np.array(planner.arm1_base_xyz)
            assert ee_world[0] == pytest.approx(plan.place_xy[0], abs=5e-4)
            assert ee_world[1] == pytest.approx(plan.place_xy[1], abs=5e-4)

            world_tool_x = T_ee[:3, :3] @ tx_local
            assert world_tool_x[0] == pytest.approx(1.0, abs=2e-3)
            assert abs(world_tool_x[1]) < 2e-3


def test_arm2_hotcell_bypass_and_decon_fail_overpack_encapsulation():
    cfg = load_facility_config()
    planner = DualFanucSafetyPlanner(cfg)

    for src in ("BYPASS", "DECON_FAIL"):
        plan = planner.plan_arm2_overpack(source=src, drum_mass_kg=280.0)
        # CRITICAL SAFETY RULE: inside 320L Overpack, hooks MUST open only to 14.0 mm (`release_in_overpack`), NOT 29.6 mm!
        rel_seg = next(s for s in plan.segments if s.name == "RELEASE_HOOKS")
        assert rel_seg.hook_target_m == pytest.approx(HOOK_TARGETS_M["release_in_overpack"], abs=1e-6)
        assert rel_seg.hook_target_m < HOOK_TARGETS_M["open"]

        # Verify approach height above Overpack320L clears the Z=1.205m top rim (Z_ee >= 2.35m -> drum bottom >= 1.266m)
        desc_seg = next(s for s in plan.segments if s.name == "DESCEND_PLACE_ZERO_DROP")
        q_top = {n: float(v) for n, v in zip(ARM_JOINT_NAMES, desc_seg.joints_deg[0])}
        ee_top_z_world = float(K.fk(planner.chain, q_deg=q_top)[:3, 3][2]) + planner.arm2_base_xyz[2]
        drum_bottom_z_world = ee_top_z_world - planner.drum_top_tcp - planner.drum_h
        assert drum_bottom_z_world > 1.25  # > 1.205 m Overpack320L top rim!


def test_payload_guard_and_executor_safety_interlocks():
    cfg = load_facility_config()
    planner = DualFanucSafetyPlanner(cfg)
    door_ctrl = AutoDoorController(cfg)

    ok_380, _, rep_380 = planner.validate_drum_payload(380.0)
    assert ok_380 is True and rep_380["worst_pct"] <= 80.5
    ok_450, reason_450, _ = planner.validate_drum_payload(450.0)
    assert ok_450 is False and "PAYLOAD_EXCEEDS" in reason_450
    with pytest.raises(ValueError):
        planner.plan_arm1_palletize("A", 0, drum_mass_kg=450.0)

    # 1. ISO 10218-2 Forklift dock interlock pause & resume on ARM #1
    ex1 = ArmTaskExecutor("arm_1")
    ex1.start_plan(planner.plan_arm1_palletize("A", 3, drum_mass_kg=240.0))
    q_a, _, mv_a = ex1.step(0.5)
    assert mv_a is True and ex1.paused_reason == ""

    q_p, _, mv_p = ex1.step(1.0, forklift_in_dock_roi=True)
    assert mv_p is False and ex1.paused_reason == "ISO10218_FORKLIFT_DOCK_INTERLOCK"
    assert np.allclose(q_p, q_a)

    # 2. Global E-Stop self-locking lead-screw hold
    q_e, _, mv_e = ex1.step(1.0, estop_active=True)
    assert mv_e is False and ex1.paused_reason == "GLOBAL_ESTOP_SELF_LOCK_HOLD"
    assert np.allclose(q_e, q_a)

    # 3. Test-Lift Lug-Snag / Excessive Tilt Abort
    ex_snag = ArmTaskExecutor("arm_1")
    ex_snag.start_plan(planner.plan_arm1_palletize("A", 3, drum_mass_kg=240.0))
    # Advance until TEST_LIFT_VERIFY segment
    for _ in range(120):
        if ex_snag.active_plan and ex_snag.active_plan.segments[ex_snag.seg_idx].is_test_lift_check:
            break
        ex_snag.step(0.1)
    assert ex_snag.active_plan is not None
    ex_snag.step(0.1, live_test_lift_feedback=(2.4, 0.018))  # 2.4 deg tilt > 1.5 deg limit!
    assert not ex_snag.is_busy and "LUG_SNAG_OR_TILT" in ex_snag.aborted_reason

    # 4. Full ARM #2 Overpack cycle -> latches `overpack_lid_sealed = True` -> unlocks `hotcell_exit_airlock`
    ex2 = ArmTaskExecutor("arm_2")
    ex2.start_plan(planner.plan_arm2_overpack("BYPASS", drum_mass_kg=260.0))
    assert not door_ctrl.request_open("hotcell_exit_airlock", "forklift_b", lid_sealed=ex2.overpack_lid_sealed).approved
    for _ in range(400):
        if not ex2.is_busy:
            break
        ex2.step(0.1)
    assert not ex2.is_busy and ex2.completed_count == 1
    assert ex2.overpack_lid_sealed is True
    assert door_ctrl.request_open("hotcell_exit_airlock", "forklift_b", lid_sealed=ex2.overpack_lid_sealed).approved
