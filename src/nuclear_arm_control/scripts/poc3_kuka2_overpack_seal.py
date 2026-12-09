"""[Priority #1 PoC 3] KUKA KR210 #2 Mechanical Top Rim Clamp -> Zero-Drop 320L Overpack + Lid Sealing

실행 (GPU PC A / 데스크탑 — 다른 팀원 씬 없이 완전 독립 실행):
    cd ~/rokey_project_b1_pjt3
    isaac_python src/nuclear_arm_control/scripts/poc3_kuka2_overpack_seal.py
    # 최대 하중 180kg 스트레스 테스트 시:
    isaac_python src/nuclear_arm_control/scripts/poc3_kuka2_overpack_seal.py --mass 180

검증 항목:
1. 공식 내장 KUKA KR210 L150 로드, 관절/링크명 자동 탐지 및 플랜지 축 자동 보정
2. 150~180kg 200L 드럼 상단 림 클램프(UsdPhysics.FixedJoint) 파지 시 미끄러짐·처짐 없음 확인
3. 좌우 여유 40mm 320L 오버팩 내부로 0.05 m/s 저속 바닥 안착(낙하 0 mm) + 5kg 뚜껑 밀봉
4. 모든 단계 전환·오차·충돌 경고를 logs/system_debug.log 및 logs/collision_error.jsonl에 자동 기록
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import sys
import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "src" / "nuclear_arm_control"))
sys.path.insert(0, str(ROOT / "src" / "nuclear_manager"))

parser = argparse.ArgumentParser(description="KUKA KR210 #2 zero-drop 320L overpack + lid seal test")
parser.add_argument("--mass", type=float, default=150.0, help="200L drum mass in kg (valid: 105~180kg)")
parser.add_argument("--headless", action="store_true", help="Run without GUI window")
args, _unknown = parser.parse_known_args()

from isaacsim import SimulationApp

simulation_app = SimulationApp({"headless": args.headless})

import numpy as np
import omni.kit.commands
from isaacsim.core.api import World
from isaacsim.core.api.objects import DynamicCylinder, FixedCuboid
from isaacsim.core.prims import SingleArticulation, SingleXFormPrim
from isaacsim.core.utils.stage import add_reference_to_stage
from isaacsim.core.utils.types import ArticulationAction
from isaacsim.storage.native import get_assets_root_path
from pxr import Gf, Sdf, UsdGeom, UsdPhysics

from nuclear_arm_control.dls_ik import (
    compute_dls_joint_step,
    compute_downward_target_rot,
    detect_local_approach_axis,
    orientation_error_rotvec,
    quat_wxyz_to_rotmat,
)
from nuclear_arm_control.overpack_planner import (
    OverpackCellGeometry,
    OverpackSequencePlanner,
    interpolate_cartesian_target,
)
from nuclear_manager.debug_logger import SystemDebugLogger

DRUM_CFG = yaml.safe_load((ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))
CLAMP_JOINT_PATH = "/World/DynamicClamps/rim_clamp_fixed_joint"


def build_hollow_overpack(stage, root_path: str, center_xy: tuple[float, float], base_z: float) -> None:
    """Build hollow 320L overpack (floor + 12 wall segments) to avoid Convex Hull cap."""
    op = DRUM_CFG["containers"]["overpack_320l"]
    inner_r = op["inner_diameter_m"] / 2.0
    wall_t = op["wall_thickness_m"]
    height = op["height_m"]
    n_seg = int(op["wall_segments"])
    cx, cy = center_xy

    UsdGeom.Xform.Define(stage, root_path)
    floor_h = 0.03
    FixedCuboid(
        prim_path=f"{root_path}/floor",
        name="overpack_floor",
        position=np.array([cx, cy, base_z + floor_h / 2.0]),
        scale=np.array([op["outer_diameter_m"], op["outer_diameter_m"], floor_h]),
        size=1.0,
        color=np.array([0.85, 0.35, 0.05]),
    )

    ring_r = inner_r + wall_t / 2.0
    seg_w = 2.0 * ring_r * math.tan(math.pi / n_seg) * 1.04
    for i in range(n_seg):
        theta = 2.0 * math.pi * i / n_seg
        wx = cx + ring_r * math.cos(theta)
        wy = cy + ring_r * math.sin(theta)
        wz = base_z + floor_h + height / 2.0
        half = theta / 2.0
        quat = np.array([math.cos(half), 0.0, 0.0, math.sin(half)])
        FixedCuboid(
            prim_path=f"{root_path}/wall_{i:02d}",
            name=f"overpack_wall_{i:02d}",
            position=np.array([wx, wy, wz]),
            orientation=quat,
            scale=np.array([wall_t, seg_w, height]),
            size=1.0,
            color=np.array([0.90, 0.40, 0.08]),
        )


def tune_heavy_payload_drives(stage, robot_root: str) -> int:
    """Ensure KUKA KR210 revolute drives have sufficient stiffness/force for 180 kg drums."""
    tuned = 0
    root_prim = stage.GetPrimAtPath(robot_root)
    if not root_prim.IsValid():
        return 0
    for prim in stage.Traverse():
        if not str(prim.GetPath()).startswith(robot_root):
            continue
        if prim.IsA(UsdPhysics.RevoluteJoint):
            drive = UsdPhysics.DriveAPI.Get(prim, "angular")
            if not drive:
                drive = UsdPhysics.DriveAPI.Apply(prim, "angular")
            # Heavy industrial arm gains (prevents gravitational sag under 180 kg)
            drive.GetStiffnessAttr().Set(2.0e6)
            drive.GetDampingAttr().Set(1.5e5)
            drive.GetMaxForceAttr().Set(5.0e5)
            tuned += 1
    return tuned


def find_body_prim_path(stage, robot_root: str, body_name: str) -> str:
    """Locate the full USD prim path matching a PhysX articulation body name."""
    for prim in stage.Traverse():
        pstr = str(prim.GetPath())
        if pstr.startswith(robot_root) and prim.GetName() == body_name:
            return pstr
    return f"{robot_root}/{body_name}"


def lock_rim_clamp(stage, flange_prim_path: str, target_prim_path: str) -> None:
    """Create a UsdPhysics.FixedJoint preserving exact current relative pose (zero snap)."""
    if stage.GetPrimAtPath(CLAMP_JOINT_PATH).IsValid():
        stage.RemovePrim(CLAMP_JOINT_PATH)

    UsdGeom.Xform.Define(stage, "/World/DynamicClamps")
    cache = UsdGeom.XformCache()
    t_flange = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(flange_prim_path))
    t_target = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(target_prim_path))
    # Relative transform of target expressed in flange frame: T_rel = T_target * inv(T_flange)
    # Note: USD uses row-vector multiplication (p_world = p_local * T)
    t_rel = t_target * t_flange.GetInverse()
    rel_pos = t_rel.ExtractTranslation()
    rel_rot = t_rel.ExtractRotationQuat()

    joint = UsdPhysics.FixedJoint.Define(stage, CLAMP_JOINT_PATH)
    joint.CreateBody0Rel().SetTargets([Sdf.Path(flange_prim_path)])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(target_prim_path)])
    joint.CreateLocalPos0Attr().Set(Gf.Vec3f(float(rel_pos[0]), float(rel_pos[1]), float(rel_pos[2])))
    joint.CreateLocalRot0Attr().Set(
        Gf.Quatf(
            float(rel_rot.GetReal()),
            Gf.Vec3f(float(rel_rot.GetImaginary()[0]), float(rel_rot.GetImaginary()[1]), float(rel_rot.GetImaginary()[2])),
        )
    )
    joint.CreateLocalPos1Attr().Set(Gf.Vec3f(0.0, 0.0, 0.0))
    joint.CreateLocalRot1Attr().Set(Gf.Quatf(1.0, Gf.Vec3f(0.0, 0.0, 0.0)))


def release_rim_clamp(stage) -> None:
    if stage.GetPrimAtPath(CLAMP_JOINT_PATH).IsValid():
        stage.RemovePrim(CLAMP_JOINT_PATH)


def main() -> None:
    dbg = SystemDebugLogger(ROOT / "logs", "poc3_kuka2_overpack_seal")
    geom = OverpackCellGeometry()
    planner = OverpackSequencePlanner(DRUM_CFG, geom)

    ok, msg = planner.check_preconditions(drum_mass_kg=args.mass, forklift_in_overpack_dock=False)
    if not ok:
        dbg.log_debug("ERROR", msg, robot_id="kuka_overpack", state_phase="PRECHECK")
        dbg.log_event("OVERLOAD", "kuka_overpack", detail=msg)
        print(f"[PoC 3] ABORTED: {msg}")
        simulation_app.close()
        return

    physics_dt = 1.0 / 120.0
    world = World(stage_units_in_meters=1.0, physics_dt=physics_dt, rendering_dt=1.0 / 60.0)
    world.scene.add_default_ground_plane()
    omni.kit.commands.execute("SetLightingMenuModeCommand", lighting_mode="Default")

    assets_root = get_assets_root_path()
    if assets_root is None:
        raise RuntimeError("Isaac Sim assets root path not found.")

    robot_root = "/World/Robots/KukaOverpack"
    kuka_usd = f"{assets_root}/Isaac/Robots/Kuka/KR210_L150/kr210_l150.usd"
    add_reference_to_stage(usd_path=kuka_usd, prim_path=robot_root)
    tuned = tune_heavy_payload_drives(world.stage, robot_root)
    kuka = world.scene.add(SingleArticulation(prim_path=robot_root, name="kuka_overpack"))

    # 1. Transfer stand + 200L drum (150~180kg)
    d200 = DRUM_CFG["containers"]["drum_200l"]
    FixedCuboid(
        prim_path="/World/Cell/drum_transfer_stand",
        name="drum_transfer_stand",
        position=np.array([geom.drum_pickup_xy[0], geom.drum_pickup_xy[1], geom.drum_pickup_base_z / 2.0]),
        scale=np.array([0.85, 0.85, geom.drum_pickup_base_z]),
        size=1.0,
        color=np.array([0.38, 0.40, 0.44]),
    )
    drum_prim_path = "/World/Drums/drum_fail_0001"
    drum = world.scene.add(
        DynamicCylinder(
            prim_path=drum_prim_path,
            name="drum_fail_0001",
            position=np.array([
                geom.drum_pickup_xy[0],
                geom.drum_pickup_xy[1],
                geom.drum_pickup_base_z + d200["height_m"] / 2.0,
            ]),
            radius=d200["outer_diameter_m"] / 2.0,
            height=d200["height_m"],
            mass=float(args.mass),
            color=np.array([0.92, 0.20, 0.15]),  # Red damaged/high-dose drum
        )
    )

    # 2. Quarantine pallet + hollow 320L overpack (pre-mounted via Overpack Dispenser Tunnel)
    pal = DRUM_CFG["containers"]["pallet"]
    FixedCuboid(
        prim_path="/World/Pallets/quarantine_pallet_0001",
        name="quarantine_pallet_0001",
        position=np.array([geom.overpack_xy[0], geom.overpack_xy[1], geom.pallet_height_m / 2.0]),
        scale=np.array([pal["length_m"], pal["width_m"], geom.pallet_height_m]),
        size=1.0,
        color=np.array([0.55, 0.42, 0.28]),
    )
    build_hollow_overpack(world.stage, "/World/Overpacks/overpack_0001", geom.overpack_xy, geom.pallet_height_m)

    # 3. Lid stand + 5 kg shielded 320L lid
    op320 = DRUM_CFG["containers"]["overpack_320l"]
    FixedCuboid(
        prim_path="/World/Cell/lid_stand",
        name="lid_stand",
        position=np.array([geom.lid_stand_xy[0], geom.lid_stand_xy[1], geom.lid_stand_top_z / 2.0]),
        scale=np.array([0.85, 0.85, geom.lid_stand_top_z]),
        size=1.0,
        color=np.array([0.32, 0.34, 0.38]),
    )
    lid_prim_path = "/World/Overpacks/overpack_0001_lid"
    lid = world.scene.add(
        DynamicCylinder(
            prim_path=lid_prim_path,
            name="overpack_0001_lid",
            position=np.array([
                geom.lid_stand_xy[0],
                geom.lid_stand_xy[1],
                geom.lid_stand_top_z + geom.lid_thickness_m / 2.0,
            ]),
            radius=op320["outer_diameter_m"] / 2.0,
            height=geom.lid_thickness_m,
            mass=float(op320.get("lid_mass_kg", 5.0)),
            color=np.array([0.75, 0.30, 0.05]),
        )
    )

    world.reset()
    # Let physics settle for 10 steps before inspecting initial transforms
    for _ in range(10):
        world.step(render=False)

    view = kuka._articulation_view
    body_names = list(view.body_names)
    ee_body_idx = len(body_names) - 1
    wrist_body_idx = max(0, ee_body_idx - 1)
    ee_body_name = body_names[ee_body_idx]
    wrist_body_name = body_names[wrist_body_idx]
    flange_prim_path = find_body_prim_path(world.stage, robot_root, ee_body_name)
    wrist_prim_path = find_body_prim_path(world.stage, robot_root, wrist_body_name)
    flange_xform = SingleXFormPrim(prim_path=flange_prim_path, name="kuka_flange_xform")
    wrist_xform = SingleXFormPrim(prim_path=wrist_prim_path, name="kuka_wrist_xform")

    ee_pos_raw, ee_quat_raw = flange_xform.get_world_pose()
    wrist_pos_raw, _ = wrist_xform.get_world_pose()
    ee_pos_init = np.array(ee_pos_raw, dtype=np.float64)
    wrist_pos_init = np.array(wrist_pos_raw, dtype=np.float64)
    ee_rot_init = quat_wxyz_to_rotmat(ee_quat_raw)
    local_approach_axis = detect_local_approach_axis(wrist_pos_init, ee_pos_init, ee_rot_init)
    target_down_rot = compute_downward_target_rot(local_approach_axis)

    info_msg = (
        f"KUKA ready | mass={args.mass:.1f}kg | tuned_drives={tuned} | "
        f"DOFs={kuka.dof_names} | bodies={body_names} | ee={ee_body_name} ({flange_prim_path}) | "
        f"detected_axis={local_approach_axis.tolist()}"
    )
    print(f"[PoC 3] {info_msg}")
    dbg.log_debug("INFO", info_msg, robot_id="kuka_overpack", state_phase="INIT")

    # Export clean cell USD using root layer export (preserves World._scene)
    out_usd = ROOT / "scene" / "cell_overpack_kuka2_poc.usd"
    out_usd.parent.mkdir(parents=True, exist_ok=True)
    world.stage.GetRootLayer().Export(str(out_usd))

    sequence = planner.build_sequence()
    step_idx = 0
    ref_pos = ee_pos_init.copy()
    dwell_remaining = 0.0
    clamp_executed = False
    max_descent_radial_err = 0.0
    frame = 0

    while simulation_app.is_running():
        world.step(render=not args.headless)
        frame += 1

        if step_idx >= len(sequence):
            if frame % 120 == 0:
                print("[PoC 3] Sequence COMPLETE. Close window to exit.")
            continue

        cur_step = sequence[step_idx]
        ee_pos_raw, ee_quat_raw = flange_xform.get_world_pose()
        ee_pos = np.array(ee_pos_raw, dtype=np.float64)
        ee_rot = quat_wxyz_to_rotmat(ee_quat_raw)
        q_curr = np.array(kuka.get_joint_positions(), dtype=np.float64)

        # Advance Cartesian reference at <= cur_step.max_speed_mps (0.05 m/s during slow descent!)
        ref_pos, ref_reached = interpolate_cartesian_target(
            ref_pos, cur_step.target_flange_xyz, cur_step.max_speed_mps, physics_dt
        )

        # Compute live PhysX Jacobian (handles fixed-base root offset automatically)
        jac_all = view.get_jacobians()
        jac_body_idx = ee_body_idx - 1 if jac_all.shape[1] == len(body_names) - 1 else ee_body_idx
        J = np.array(jac_all[0, jac_body_idx, :, : kuka.num_dof], dtype=np.float64)

        pos_err = ref_pos - ee_pos
        rot_err = orientation_error_rotvec(ee_rot, target_down_rot)
        dq = compute_dls_joint_step(J, pos_err, rot_err, damping=0.08, pos_gain=1.2, rot_gain=0.5, max_joint_step_rad=0.03)
        kuka.apply_action(ArticulationAction(joint_positions=q_curr + dq))

        # Safety telemetry during slow descent into 40 mm clearance overpack
        if cur_step.phase == "SLOW_DESCENT_SEAT" and frame % 15 == 0:
            d_pos, _ = drum.get_world_pose()
            safe_r, rad_err = planner.check_overpack_radial_clearance((d_pos[0], d_pos[1]))
            max_descent_radial_err = max(max_descent_radial_err, rad_err)
            if not safe_r:
                dbg.log_event(
                    event_type="COLLISION",
                    robot_id="kuka_overpack",
                    object_pair="drum_fail_0001 <-> overpack_0001_wall",
                    pose_world=d_pos.tolist(),
                    joint_positions=q_curr.tolist(),
                    detail=f"Radial offset {rad_err*1000:.1f}mm approached 40mm overpack clearance",
                )

        # Check waypoint arrival
        goal_dist = float(np.linalg.norm(cur_step.target_flange_xyz - ee_pos))
        if ref_reached and goal_dist < 0.035:
            if not clamp_executed and cur_step.clamp_cmd != "NONE":
                if cur_step.clamp_cmd == "LOCK_DRUM":
                    lock_rim_clamp(world.stage, flange_prim_path, drum_prim_path)
                elif cur_step.clamp_cmd == "RELEASE_DRUM":
                    release_rim_clamp(world.stage)
                elif cur_step.clamp_cmd == "LOCK_LID":
                    lock_rim_clamp(world.stage, flange_prim_path, lid_prim_path)
                elif cur_step.clamp_cmd == "RELEASE_LID":
                    release_rim_clamp(world.stage)
                clamp_executed = True
                dwell_remaining = cur_step.dwell_sec
                dbg.log_debug(
                    "INFO",
                    f"Clamp action {cur_step.clamp_cmd} executed (ee_err={goal_dist*1000:.1f}mm)",
                    robot_id="kuka_overpack",
                    state_phase=cur_step.phase,
                )

            if dwell_remaining > 0.0:
                dwell_remaining -= physics_dt
                continue

            print(f"[Frame {frame:5d}] Phase DONE: {cur_step.phase:22s} | ee_err={goal_dist*1000:4.1f} mm")
            dbg.log_debug(
                "INFO",
                f"Phase complete (ee_err={goal_dist*1000:.1f}mm)",
                robot_id="kuka_overpack",
                state_phase=cur_step.phase,
            )
            step_idx += 1
            clamp_executed = False
            dwell_remaining = 0.0

            if step_idx == len(sequence):
                d_pos, _ = drum.get_world_pose()
                l_pos, _ = lid.get_world_pose()
                _, final_rad_err = planner.check_overpack_radial_clearance((d_pos[0], d_pos[1]))
                summary = (
                    f"OVERPACK SEAL COMPLETE | drum_Z={d_pos[2]:.3f}m (expected {planner.drum_seated_center_z:.3f}m) | "
                    f"drum_radial_err={final_rad_err*1000:.1f}mm (max_descent={max_descent_radial_err*1000:.1f}mm) | "
                    f"lid_Z={l_pos[2]:.3f}m (expected {planner.overpack_rim_top_z + geom.lid_thickness_m/2:.3f}m)"
                )
                print(f"[PoC 3] {summary}")
                dbg.log_debug("INFO", summary, robot_id="kuka_overpack", state_phase="DONE")
                if args.headless:
                    break

    simulation_app.close()


if __name__ == "__main__":
    main()
