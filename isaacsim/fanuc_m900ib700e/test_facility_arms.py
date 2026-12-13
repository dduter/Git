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
    FANUC_ARM_YELLOW_RGB,
    FANUC_JOINT_BLACK_RGB,
    HIGH_CLEARANCE_EE_Z_WORLD_M,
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
    assert (DRUM_BAND_DIR / "label_tex.py").is_file()
    assert (DRUM_BAND_DIR / "textures" / "label_base_intermediate.png").is_file()
    assert (DRUM_BAND_DIR / "textures" / "label_base_low.png").is_file()
    assert (DRUM_BAND_DIR / "textures" / "label_digits.png").is_file()
    assert (DRUM_BAND_DIR / "textures" / "op320_sticker_albedo.png").is_file()

    # Verify v3 Code128C 10-digit serial barcode label composition works font-free on CPU
    if str(DRUM_BAND_DIR) not in sys.path:
        sys.path.insert(0, str(DRUM_BAND_DIR))
    import label_tex

    img_ilw = label_tex.compose_label("intermediate", "2026000101", str(DRUM_BAND_DIR / "textures"))
    img_llw = label_tex.compose_label("low", "2026000102", str(DRUM_BAND_DIR / "textures"))
    assert img_ilw.size == (1440, 960) and img_llw.size == (1440, 960)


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

            # Verify high-clearance obstacle-free arch across ALL swing waypoints:
            # Suspended drum bottom must stay above standing palletized drums (Z = 1.194 m) and conveyor rails (Z = 0.65 m)!
            swing_segs = [s for s in plan.segments if s.name.startswith("SWING_TRANSFER")]
            assert len(swing_segs) >= 1
            for s_seg in swing_segs:
                for q_row in s_seg.joints_deg:
                    q_sample = {n: float(v) for n, v in zip(ARM_JOINT_NAMES, q_row)}
                    T_s = K.fk(planner.chain, q_deg=q_sample)
                    ee_s = T_s[:3, 3] + np.array(planner.arm1_base_xyz)
                    drum_bottom_z = float(ee_s[2]) - planner.drum_top_tcp - planner.drum_h
                    assert drum_bottom_z >= 1.24, f"Swing arc dipped too low ({drum_bottom_z:.3f}m < 1.24m standing drum clearance)"
                    # Never overfly north of the intake conveyor center + margin (J1 stays monotonically Southward!)
                    assert float(ee_s[1]) <= 16.05


def test_gripper_urdf_colors_match_fanuc_yellow_and_joint_black():
    urdf_text = (FANUC_DIR / "assets" / "radial_gripper" / "radial_gripper.urdf").read_text(encoding="utf-8")
    y_str = f"{FANUC_ARM_YELLOW_RGB[0]:.2f} {FANUC_ARM_YELLOW_RGB[1]:.2f} {FANUC_ARM_YELLOW_RGB[2]:.2f} 1"
    b_str = f"{FANUC_JOINT_BLACK_RGB[0]:.2f} {FANUC_JOINT_BLACK_RGB[1]:.2f} {FANUC_JOINT_BLACK_RGB[2]:.2f} 1"
    assert y_str in urdf_text
    assert b_str in urdf_text
    assert HIGH_CLEARANCE_EE_Z_WORLD_M >= 2.36


def test_arm2_hotcell_bypass_and_decon_fail_overpack_encapsulation():
    cfg = load_facility_config()
    planner = DualFanucSafetyPlanner(cfg)

    for src in ("BYPASS", "DECON_FAIL"):
        plan = planner.plan_arm2_overpack(source=src, drum_mass_kg=280.0)
        # CRITICAL SAFETY RULE: inside 320L Overpack, hooks MUST open only to 14.0 mm (`release_in_overpack`), NOT 29.6 mm!
        rel_seg = next(s for s in plan.segments if s.name == "RELEASE_HOOKS")
        assert rel_seg.hook_target_m == pytest.approx(HOOK_TARGETS_M["release_in_overpack"], abs=1e-6)
        assert rel_seg.hook_target_m < HOOK_TARGETS_M["open"]

        # Verify approach height above [1x1 Pallet (0.15m) + Overpack320L (0.948m) on Z=0.25m roller = Z=1.348m rim]
        desc_seg = next(s for s in plan.segments if s.name == "DESCEND_PLACE_ZERO_DROP")
        q_top = {n: float(v) for n, v in zip(ARM_JOINT_NAMES, desc_seg.joints_deg[0])}
        ee_top_z_world = float(K.fk(planner.chain, q_deg=q_top)[:3, 3][2]) + planner.arm2_base_xyz[2]
        drum_bottom_z_world = ee_top_z_world - planner.drum_top_tcp - planner.drum_h
        assert drum_bottom_z_world > 1.38  # > 1.348 m Overpack320L top rim mounted on 0.15m 1x1 pallet!

        # Hold the gripped payload at its pickup orientation through the overhead arc and set-down.
        def tool_rotation(joints):
            return K.fk(planner.chain, q_deg=dict(zip(ARM_JOINT_NAMES, joints)))[:3, :3]

        pickup_rotation = tool_rotation(next(s for s in plan.segments if s.name == "CLOSE_HOOKS").joints_deg[0])
        for segment in plan.segments:
            if segment.name.startswith("SWING_TRANSFER") or segment is desc_seg:
                for joints in segment.joints_deg:
                    relative = tool_rotation(joints) @ pickup_rotation.T
                    assert np.trace(relative) > 1 + 2 * np.cos(np.deg2rad(1.0))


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

    # 1b. Option 2-Plus Pallet Seating Sensor Interlock: pause ARM #1 if empty pallet is not yet seated in L-guide!
    q_s, _, mv_s = ex1.step(1.0, pallet_seated_ok=False)
    assert mv_s is False and ex1.paused_reason == "PALLET_SEATING_SENSOR_MISSING_INTERLOCK"
    assert np.allclose(q_s, q_a)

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

    # 4. Full ARM #2 Overpack encapsulation -> hands off lid sealing to ARM #3 (`Kawasaki RS080N`),
    #    keeping `hotcell_exit_airlock` locked until ARM #3 finishes seating & fastening the 320L lid!
    ex2 = ArmTaskExecutor("arm_2")
    ex2.start_plan(planner.plan_arm2_overpack("BYPASS", drum_mass_kg=260.0))
    # Verify mutual zone interlock: if ARM #3 is currently over OverpackLoad, ARM #2 pauses safely!
    _, _, mv_zone = ex2.step(0.2, arm3_in_shared_zone=True)
    assert mv_zone is False and ex2.paused_reason == "ISO10218_ARM3_HOTCELL_ZONE_INTERLOCK"
    for _ in range(400):
        if not ex2.is_busy:
            break
        ex2.step(0.1, arm3_in_shared_zone=False)
    assert not ex2.is_busy and ex2.completed_count == 1
    assert ex2.overpack_lid_sealed is False
    assert not door_ctrl.request_open("hotcell_exit_airlock", "forklift_b", lid_sealed=ex2.overpack_lid_sealed).approved


def test_v3_drum_assets_label_tex_and_quatd_orient(monkeypatch):
    """Verify v3 `drum_overpack_band` pure asset folder, Code128 label composer, and native Quatd orientation."""
    import math
    import types
    from fanuc_m900ib700e.facility_arm_controller import DRUM_BAND_DIR, spawn_team_band_drum

    # Ensure offline Replicator / YOLOv8 training scripts are NOT mixed inside the pure drum asset folder
    for removed_script in ("replicator_drums.py", "rep_scene.py", "convert_to_yolo.py", "train_yolo.py", "README_replicator.md"):
        assert not (DRUM_BAND_DIR / removed_script).exists(), f"{removed_script} must stay removed from asset folder"

    if str(DRUM_BAND_DIR) not in sys.path:
        sys.path.insert(0, str(DRUM_BAND_DIR))

    import label_tex

    # 1. Font-free runtime Code128C 10-digit serial label composition (`label_base_*.png` + `label_digits.png`)
    tex_dir = str(DRUM_BAND_DIR / "textures")
    img_mid = label_tex.compose_label("intermediate", "2026000101", tex_dir)
    img_low = label_tex.compose_label("low", "2026000102", tex_dir)
    assert img_mid.size == (1440, 960) and img_low.size == (1440, 960)
    assert len(label_tex.code128c("2026000101")) > 30

    # 2. Verify `spawn_team_band_drum(..., yaw_deg=90.0)` sets native `xformOp:translate` + `xformOp:orient` (`Quatd`)
    recorded = {}

    class _MockAttr:
        def __init__(self, key):
            self.key = key

        def IsValid(self):
            return True

        def Set(self, val):
            recorded[self.key] = val
            return True

    class _MockPrim:
        def GetAttribute(self, name):
            if name in ("xformOp:translate", "xformOp:orient"):
                return _MockAttr(name)
            return None

        def GetVariantSets(self):
            return types.SimpleNamespace(HasVariantSet=lambda _n: False)

        def HasAPI(self, _api):
            return False

        def GetPath(self):
            return types.SimpleNamespace(pathString="/World/TestDrum")

    mock_pxr = types.ModuleType("pxr")
    mock_pxr.Gf = types.SimpleNamespace(Vec3d=lambda *a: a, Vec3f=lambda *a: a, Quatd=lambda *a: a)
    mock_pxr.PhysxSchema = types.SimpleNamespace(PhysxRigidBodyAPI=types.SimpleNamespace(Apply=lambda _p: None))
    mock_pxr.Usd = types.SimpleNamespace(PrimRange=lambda p: [p])
    mock_pxr.UsdGeom = types.SimpleNamespace(XformCommonAPI=lambda _p: None, Xformable=lambda _p: None)
    mock_pxr.UsdPhysics = types.SimpleNamespace(RigidBodyAPI=object, MassAPI=object)

    mock_isaac_stage = types.ModuleType("isaacsim.core.utils.stage")
    mock_isaac_stage.add_reference_to_stage = lambda *_a: None
    monkeypatch.setitem(sys.modules, "pxr", mock_pxr)
    monkeypatch.setitem(sys.modules, "isaacsim", types.ModuleType("isaacsim"))
    monkeypatch.setitem(sys.modules, "isaacsim.core", types.ModuleType("isaacsim.core"))
    monkeypatch.setitem(sys.modules, "isaacsim.core.utils", types.ModuleType("isaacsim.core.utils"))
    monkeypatch.setitem(sys.modules, "isaacsim.core.utils.stage", mock_isaac_stage)

    stg = types.SimpleNamespace(GetPrimAtPath=lambda _p: _MockPrim())
    rb_out = spawn_team_band_drum(stg, "/World/TestDrum", (2.05, 15.85, 0.652), yaw_deg=90.0, serial=None, dented=False)
    assert rb_out == "/World/TestDrum"
    assert recorded["xformOp:translate"] == (2.05, 15.85, 0.652)
    qw, qx, qy, qz = recorded["xformOp:orient"]
    assert abs(qw - math.cos(math.pi / 4.0)) < 1e-6 and abs(qz - math.sin(math.pi / 4.0)) < 1e-6 and qx == 0.0 and qy == 0.0

