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
from facility.layout_spec import compute_facility_walls, load_facility_config  # noqa: E402
from fanuc_m900ib700e.facility_arm_controller import (  # noqa: E402
    ARM_JOINT_NAMES,
    DRUM_BAND_DIR,
    FANUC_ARM_YELLOW_RGB,
    FANUC_JOINT_BLACK_RGB,
    GRIPPER_URDF_PATH,
    GRIPPER_USD_PATH,
    GRIPPER_VERSION,
    HIGH_CLEARANCE_EE_Z_WORLD_M,
    HOOK_TARGETS_M,
    ArmTaskExecutor,
    DualFanucSafetyPlanner,
)


def test_required_fanuc_gripper_and_band_drum_usd_assets_present():
    assert (FANUC_DIR / "usd" / "m900ib700e" / "m900ib700e.usd").is_file()
    assert GRIPPER_USD_PATH.is_file()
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
            ee_world = planner.arm1_rotation @ T_ee[:3, 3] + planner.arm1_base_xyz
            assert ee_world[0] == pytest.approx(plan.place_xy[0], abs=5e-4)
            assert ee_world[1] == pytest.approx(plan.place_xy[1], abs=5e-4)

            world_tool_x = planner.arm1_rotation @ T_ee[:3, :3] @ tx_local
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
                    ee_s = planner.arm1_rotation @ T_s[:3, 3] + planner.arm1_base_xyz
                    drum_bottom_z = float(ee_s[2]) - planner.drum_top_tcp - planner.drum_h
                    assert drum_bottom_z >= 1.24, f"Swing arc dipped too low ({drum_bottom_z:.3f}m < 1.24m standing drum clearance)"
                    # Never overfly north of the intake conveyor center + margin (J1 stays monotonically Southward!)
                    assert float(ee_s[1]) <= float(cfg["cells"]["kuka_1_sorter"]["pickup_xy"][1]) + 0.20


def test_arm1_mounted_yaw_carry_tool_world_xyz():
    cfg = load_facility_config()
    mount = cfg["cells"]["kuka_1_sorter"]
    mount["yaw_deg"] = -105.0
    planner = DualFanucSafetyPlanner(cfg)
    pickup_surface_z = 0.65
    pallet_surface_z = 0.31
    grade, slot_idx = "A", 3
    plan = planner.plan_arm1_palletize(
        grade, slot_idx,
        pickup_surface_z_m=pickup_surface_z,
        pallet_surface_z_m=pallet_surface_z,
    )

    pick = next(s for s in plan.segments if s.name == "DESCEND_PICK")
    place = next(s for s in plan.segments if s.name == "DESCEND_PLACE_ZERO_DROP")
    tool_above_surface = planner.drum_h + planner.drum_top_tcp
    pickup_xyz = (*mount["pickup_xy"], pickup_surface_z + tool_above_surface - planner.seat_drop)
    slot_xy = planner.pallet_slot_world_xy(grade, slot_idx)
    # The final placement joint pose includes 5 mm of hook-unloading overtravel.
    place_xyz = (*slot_xy, pallet_surface_z + tool_above_surface - 0.005)

    assert np.linalg.norm(planner.tool_world_xyz("arm_1", pick.joints_deg[-1]) - np.asarray(pickup_xyz)) <= 0.005
    assert np.linalg.norm(planner.tool_world_xyz("arm_1", place.joints_deg[-1]) - np.asarray(place_xyz)) <= 0.005


def test_gripper_urdf_colors_match_fanuc_yellow_and_joint_black():
    urdf_text = GRIPPER_URDF_PATH.read_text(encoding="utf-8")
    if GRIPPER_VERSION == "v1":
        y_str = f"{FANUC_ARM_YELLOW_RGB[0]:.2f} {FANUC_ARM_YELLOW_RGB[1]:.2f} {FANUC_ARM_YELLOW_RGB[2]:.2f} 1"
        b_str = f"{FANUC_JOINT_BLACK_RGB[0]:.2f} {FANUC_JOINT_BLACK_RGB[1]:.2f} {FANUC_JOINT_BLACK_RGB[2]:.2f} 1"
        assert y_str in urdf_text
        assert b_str in urdf_text
    else:
        # v2 uses the robot asset's materials; sync_gripper_colors_to_fanuc_arm() recolors shaders named *yellow* / *black*
        assert 'material name="fanuc_yellow"' in urdf_text
        assert 'material name="fanuc_black"' in urdf_text
    assert HIGH_CLEARANCE_EE_Z_WORLD_M >= 2.36


def test_arm2_hotcell_bypass_and_decon_fail_overpack_encapsulation():
    cfg = load_facility_config()
    planner = DualFanucSafetyPlanner(cfg)

    for src in ("BYPASS", "DECON_FAIL"):
        plan = planner.plan_arm2_overpack(source=src, drum_mass_kg=280.0)
        # CRITICAL SAFETY RULE: inside 320L Overpack, hooks MUST open only to `release_in_overpack` (v2 15.9 mm / v1 14.0 mm), NOT full `open`!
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


def test_protective_stop_is_controlled_category_2_and_estop_is_immediate():
    """[한글] 라이트 커튼 · 지게차 인터록 = 제어 정지 (IEC 60204-1 Stop Category 2): 궤적을 따라 PROTECTIVE_STOP_RAMP_SEC 동안
    감속해 멈추고 (한 스텝에 0 이 되지 않음), 풀리면 같은 시간 동안 다시 가속한다. 비상정지는 그 스텝에 바로 멈춘다."""
    from fanuc_m900ib700e.facility_arm_controller import PROTECTIVE_STOP_RAMP_SEC

    planner = DualFanucSafetyPlanner(load_facility_config())
    plan = planner.plan_arm1_palletize("B", 3, drum_mass_kg=360.0, transfer_sec=1.5)
    dt = 1.0 / 60.0
    ex = ArmTaskExecutor("arm_1")
    ex.start_plan(plan)
    while not ex.current_phase.startswith("SWING_TRANSFER"):                # 드럼을 든 선회 한가운데쯤까지
        ex.step(dt)
    for _ in range(40):
        q_prev, _, _ = ex.step(dt)
    speeds, q_last = [], q_prev
    for _ in range(int(round(PROTECTIVE_STOP_RAMP_SEC / dt)) + 10):
        q, _, moving = ex.step(dt, forklift_in_dock_roi=True)
        speeds.append(float(np.abs(q - q_last).max()) / dt)
        q_last = q
    assert speeds[0] > 5.0                                                     # 첫 스텝에 멈추지 않음 (감속 중)
    assert ex.paused_reason == "ISO10218_FORKLIFT_DOCK_INTERLOCK" and moving is False and speeds[-1] == 0.0
    stop_steps = next(i for i, v in enumerate(speeds) if v == 0.0)
    assert stop_steps * dt == pytest.approx(PROTECTIVE_STOP_RAMP_SEC, abs=2 * dt)
    assert np.abs(q_last[0] - q_prev[0]) < 15.0                                # 멈출 때까지 J1 이 더 도는 양 (45 도/s x 0.2 s 정도)
    resume = []
    for _ in range(int(round(PROTECTIVE_STOP_RAMP_SEC / dt))):
        q, _, _ = ex.step(dt)
        resume.append(float(np.abs(q - q_last).max()) / dt)
        q_last = q
    assert ex.paused_reason == "" and resume[0] < resume[-1]                  # 풀리면 천천히 다시 가속
    q_e, _, mv_e = ex.step(dt, estop_active=True)
    assert mv_e is False and np.allclose(q_e, q_last)                          # 비상정지는 즉시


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



def _box_gap(a, b):
    """Largest separating interval of two world-aligned boxes."""
    return float(np.max(np.maximum(a[0] - b[1], b[0] - a[1])))


def _arm1_envelopes(planner, q):
    base = np.array(planner.arm1_base_xyz)
    _, joints, rotation, tcp = K._joint_frames(planner.chain, np.deg2rad(q))
    joints = joints @ planner.arm1_rotation.T + base
    tcp = planner.arm1_rotation @ tcp + base
    rotation = planner.arm1_rotation @ rotation
    # Coarse link bounds along the FK chain. Keep the low pedestal separate
    # from the shoulder, upper arm, elbow, forearm and wrist.
    starts = np.vstack((base, joints[[0, 1, 2, 3, 4]]))
    ends = np.vstack((joints[[0, 1, 2, 3, 4]], tcp))
    for start, end, radius in zip(starts, ends, (0.47, 0.26, 0.30, 0.29, 0.27, 0.20)):
        points = np.linspace(start, end, 9)
        for a, b in zip(points, points[1:]):
            yield np.minimum(a, b) - radius, np.maximum(a, b) + radius

    # URDF envelope over the v1 and v2 flange adapters, rails and open jaws.
    # Use the local tool frame: its +z points out of the flange.
    tool_z = rotation @ K.out_axis(planner.chain)
    tool_x = rotation @ K.tool_x_axis(planner.chain)
    tool_y = np.cross(tool_z, tool_x)
    radial_extent = 0.43 * np.hypot(tool_x, tool_y)
    tip = tcp + 0.25 * tool_z
    yield np.minimum(tcp, tip) - radial_extent, np.maximum(tcp, tip) + radial_extent


@pytest.mark.parametrize("grade", ["A", "B"])
def test_arm1_standby_and_all_returns_clear_cam2_and_workcell(grade):
    from facility.mockup_pallet_factory import PALLET_2X2_SIZE

    cfg = load_facility_config()
    planner = DualFanucSafetyPlanner(cfg)
    q_idle = planner.arm1_standby_joints()
    base = np.array(planner.arm1_base_xyz)
    px, py = planner.clean_pickup_xy
    pose = K.fk(planner.chain, dict(zip(ARM_JOINT_NAMES, q_idle)))
    tcp = planner.arm1_rotation @ pose[:3, 3] + base
    assert planner.arm1_rotation @ pose[:3, :3] @ K.out_axis(planner.chain) == pytest.approx([0, 0, -1], abs=2e-3)
    assert tcp[2] == pytest.approx(HIGH_CLEARANCE_EE_Z_WORLD_M, abs=1e-3)
    azimuth = np.deg2rad(q_idle[0] + planner.arm1_yaw_deg)
    shoulder_forward = np.array([np.cos(azimuth), np.sin(azimuth)])
    pickup_direction = np.array([px, py]) - base[:2]
    assert shoulder_forward @ (pickup_direction / np.linalg.norm(pickup_direction)) > 0.95

    def box(x0, y0, z0, x1, y1, z1):
        return np.array([[x0, y0, z0], [x1, y1, z1]])

    def pallet_box(zone, height):
        x, y = zone["center_xy"]
        z = zone.get("floor_z_m", 0.0)
        w, d = np.array(cfg["pallet_zones"]["pallet_size_m"]) / 2
        return box(x - w, y - d - 0.01, z, x + w, y + d, z + height)

    surface = cfg["conveyors"]["surface_z_m"]
    half_belt = cfg["conveyors"]["belt_width_m"] / 2
    # Pickup pocket ends at x + 0.41 in the builder. Include the full drum
    # sweep from its entrance, including the band and both drum edges.
    belt = box(px - 2.0, py - half_belt, 0, px + 0.41, py + half_belt, surface + 0.08)
    drum_r = planner.spec["body_radius"] + 0.015
    arrival = box(px - 0.45 - drum_r, py - drum_r, surface,
                  px + drum_r, py + drum_r, surface + planner.drum_h + 0.01)
    assert tcp[0] > arrival[1, 0]

    pz = cfg["pallet_zones"]
    stack = pallet_box(pz["arm1_pallet_stack"], pz["arm1_pallet_stack"]["initial_count"] * PALLET_2X2_SIZE[2] + 0.036)
    docks = [pallet_box(pz[key], PALLET_2X2_SIZE[2]) for key in ("load_a", "load_b", "buffer_b", "empty_pallet_stack")]
    drums = []
    for pallet_grade in ("A", "B"):
        for slot in range(4):
            x, y = planner.pallet_slot_world_xy(pallet_grade, slot)
            # Include the raised loaded-pallet surface used by the trajectory.
            drums.append(box(x - drum_r, y - drum_r, 0.15,
                             x + drum_r, y + drum_r, 0.31 + planner.drum_h))
    plinth = box(base[0] - 0.58, base[1] - 0.58, 0,
                 base[0] + 0.58, base[1] + 0.58, base[2])
    obstacles = [belt, arrival, *docks, *drums]
    assert min(_box_gap(stack, obstacle) for obstacle in [*obstacles, plinth]) > 0.05
    for wall in compute_facility_walls(cfg):
        wall_box = box(wall.cx - wall.sx / 2, wall.cy - wall.sy / 2, 0,
                       wall.cx + wall.sx / 2, wall.cy + wall.sy / 2, stack[1, 2])
        assert _box_gap(stack, wall_box) > 0.05, wall.name
    obstacles.append(stack)
    obstacles = np.array(obstacles)

    cam = cfg["vision_cameras"]["cam_2_clean_pickup"]
    eye = np.array(cam["position_xyz"])
    toward = np.array(cam["look_at_xyz"]) - eye
    assert 1.20 < np.linalg.norm(toward) < 1.30
    toward /= np.linalg.norm(toward)
    right = np.cross(toward, [0, 0, 1])
    right /= np.linalg.norm(right)
    up = np.cross(right, toward)
    hfov_slope = cam["horizontal_aperture_mm"] / (2 * cam["focal_length_mm"])
    vfov_slope = hfov_slope * cam["resolution"][1] / cam["resolution"][0]
    normals = np.array([right - hfov_slope * toward, -right - hfov_slope * toward,
                        up - vfov_slope * toward, -up - vfov_slope * toward, toward, -toward])
    # Stop the camera frustum at the back of the arrival volume.
    far_depth = np.where(toward >= 0, arrival[1] - eye, arrival[0] - eye) @ toward
    plane_offsets = np.array([0, 0, 0, 0, far_depth, 0.10])

    sight_bounds = (np.minimum(eye, arrival[0]), np.maximum(eye, arrival[1]))
    normal_lengths = np.linalg.norm(normals, axis=1)

    def camera_gap(bounds):
        closest = np.where(normals >= 0, bounds[0] - eye, bounds[1] - eye)
        plane_gap = float(np.max((np.sum(closest * normals, axis=1) - plane_offsets) / normal_lengths))
        # Every camera ray to the arrival volume is also inside this box.
        return max(plane_gap, _box_gap(bounds, sight_bounds))

    assert np.all(normals @ (np.array(cam["look_at_xyz"]) - eye) < plane_offsets)
    assert np.all(arrival[0] < cam["look_at_xyz"]) and np.all(cam["look_at_xyz"] < arrival[1])
    assert camera_gap(stack) > 0.02
    assert _box_gap(stack, box(*(eye - [0.08, 0.11, eye[2]]), *(eye + [0.08, 0.11, 0.11]))) > 0.05

    closest_obstacle = float("inf")
    closest_visibility = float("inf")
    order = planner.ordered_pallet_slots_far_to_near(grade)
    distances = [np.linalg.norm(np.array(planner.pallet_slot_world_xy(grade, slot)) - base[:2]) for slot in order]
    assert sorted(order) == list(range(4))
    assert distances == sorted(distances, reverse=True)
    for slot in order:
        plan = planner.plan_arm1_palletize(grade, slot)
        approach, return_segment = plan.segments[0], plan.segments[-1]
        assert approach.name == "APPROACH_PICK"
        assert return_segment.name == "RETURN_STANDBY"
        np.testing.assert_array_equal(approach.joints_deg[0], q_idle)
        np.testing.assert_allclose(return_segment.joints_deg[-1], q_idle, rtol=0, atol=1e-10)

        # Bound between-sample motion using downstream link lengths and the
        # extra 0.50 m enclosing each FK segment's link or gripper envelope.
        rows = return_segment.joints_deg
        joint_lengths = [np.linalg.norm(joint["local_pos0"]) for joint in planner.chain["joints"]]
        flange_length = np.linalg.norm(planner.chain["ee_in_j6"]["pos"])
        lever_arms = [sum(joint_lengths[i + 1:]) + flange_length + 0.50 for i in range(len(joint_lengths))]
        travel_bounds = np.deg2rad(np.abs(np.diff(rows, axis=0))) @ lever_arms
        samples = [rows[-1]]
        for a, b, travel in zip(rows, rows[1:], travel_bounds):
            # The nearest checked pose is within half of one subdivision.
            subdivisions = max(1, int(np.ceil(travel / 0.040)))
            samples.extend(np.linspace(a, b, subdivisions, endpoint=False))
        for q in samples:
            for joint, angle in zip(planner.chain["joints"], q):
                if joint["name"] in ("J2", "J3", "J5"):
                    assert min(angle - joint["lower_deg"], joint["upper_deg"] - angle) >= 5
            for bounds in _arm1_envelopes(planner, q):
                gap = float(np.min(np.max(np.maximum(
                    bounds[0] - obstacles[:, 1], obstacles[:, 0] - bounds[1],
                ), axis=1)))
                visibility = camera_gap(bounds)
                closest_obstacle = min(closest_obstacle, gap)
                closest_visibility = min(closest_visibility, visibility)
                assert gap > 0.02, (grade, slot, q, bounds, gap)
                assert visibility > 0.02, (grade, slot, q, bounds, visibility)
    print(f"Load {grade}: Cam #2 separation {closest_visibility:.3f} m, workcell separation {closest_obstacle:.3f} m")


def test_arm1_mounted_yaw_keeps_j1_swing_continuous_and_under_speed_limit():
    cfg = load_facility_config()
    planner = DualFanucSafetyPlanner(cfg)
    mount = cfg["cells"]["kuka_1_sorter"]
    joints = planner.chain["joints"]
    for grade in ("A", "B"):
        for slot_idx in range(4):
            plan = planner.plan_arm1_palletize(grade, slot_idx)
            pick = next(segment for segment in plan.segments if segment.name == "DESCEND_PICK")
            azimuth = np.degrees(np.arctan2(
                plan.pick_xy[1] - mount["base_xyz"][1],
                plan.pick_xy[0] - mount["base_xyz"][0],
            ))
            assert pick.joints_deg[0, 0] + mount["yaw_deg"] == pytest.approx(azimuth, abs=0.01)

            smooth_moves = [segment for segment in plan.segments
                            if segment.name.startswith("SWING_TRANSFER")
                            or segment.name in ("APPROACH_PICK", "RETURN_STANDBY")]
            for segment in smooth_moves:
                j1 = segment.joints_deg[:, 0]
                assert min(j1) >= joints[0]["lower_deg"] + 5.0
                assert max(j1) <= joints[0]["upper_deg"] - 5.0
                assert 1.5 * abs(j1[-1] - j1[0]) / segment.duration_sec <= 64.0 + 1e-9


def test_arm1_rev7_j1_rotation_fill_order_pinned():
    """Revision 7 item 1: pin planner-derived J1-rotation fill order and exact metrics per pallet."""
    cfg = load_facility_config()
    planner = DualFanucSafetyPlanner(cfg)

    expected = {
        "A": [
            {"slot": 1, "j1_rotation_deg": 69.0752, "drums_under_path": 0, "pickup_distance_m": 2.1695},
            {"slot": 3, "j1_rotation_deg": 60.5625, "drums_under_path": 0, "pickup_distance_m": 1.6641},
            {"slot": 0, "j1_rotation_deg": 54.2991, "drums_under_path": 0, "pickup_distance_m": 1.9252},
            {"slot": 2, "j1_rotation_deg": 43.0398, "drums_under_path": 0, "pickup_distance_m": 1.3301},
        ],
        "B": [
            {"slot": 3, "j1_rotation_deg": 135.0393, "drums_under_path": 0, "pickup_distance_m": 3.3495},
            {"slot": 1, "j1_rotation_deg": 123.7834, "drums_under_path": 0, "pickup_distance_m": 3.6272},
            {"slot": 2, "j1_rotation_deg": 117.5156, "drums_under_path": 0, "pickup_distance_m": 2.7783},
            {"slot": 0, "j1_rotation_deg": 109.0042, "drums_under_path": 0, "pickup_distance_m": 3.1075},
        ],
    }

    for grade, exp_rows in expected.items():
        actual = planner.pallet_fill_order_metrics(grade)
        assert planner.ordered_pallet_slots_by_j1_rotation(grade) == [r["slot"] for r in exp_rows]
        assert len(actual) == len(exp_rows)
        j1_vals = [r["j1_rotation_deg"] for r in actual]
        assert j1_vals == sorted(j1_vals, reverse=True)
        for got, exp in zip(actual, exp_rows):
            assert got["slot"] == exp["slot"]
            assert got["drums_under_path"] == exp["drums_under_path"]
            assert got["j1_rotation_deg"] == pytest.approx(exp["j1_rotation_deg"], abs=0.05)
            assert got["pickup_distance_m"] == pytest.approx(exp["pickup_distance_m"], abs=0.005)
        # Keep legacy helper contract intact for conveyor_diverter tests
        assert sorted(planner.ordered_pallet_slots_far_to_near(grade)) == [0, 1, 2, 3]
