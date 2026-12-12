#!/usr/bin/env python3
"""Isaac Sim 5.1.0 Live Simulator & Optional ROS 2 Bridge for 36.0m x 20.0m Nuclear Waste Facility.

Strictly separated from `src/` ROS 2 packages:
- Standalone rendering & FPS mode (`--no-ros2`): zero rclpy / ROS 2 imports required.
- Live ROS 2 bridged mode (`--enable-ros2`): bridges `/facility/gate/*`, `/facility/conveyor/*`, `/nova_carter/snapshot_*`.
- Digital-Twin 3-Stage Decon Time-Scaling (`--decon-time-scale 15.0` -> 60s real plant cycle in 4.0s demo wall time;
  `--decon-time-scale 1.0` -> 1:1 60.0s real-time cycle).

Run on GPU PC:
  # 1) Pure Isaac Sim 3D rendering & FPS check (zero ROS 2 dependency):
  env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
    ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2

  # 2) Headless 3D view & Cam2 overhead capture:
  env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH \
    ~/isaacsim/python.sh isaacsim/scene/facility/sim_runner.py --no-ros2 --headless --capture-views /tmp/facility_views
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
from pathlib import Path
import sys
import time
from typing import Dict, Optional


SCENE_DIR = Path(__file__).resolve().parents[1]
ISAACSIM_ROOT = SCENE_DIR.parent
for _p in (SCENE_DIR, ISAACSIM_ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="36.0m x 20.0m Nuclear Waste Facility Isaac Sim 5.1.0 Runner")
    ap.add_argument("--headless", action="store_true", help="Run Isaac Sim headless")
    ap.add_argument(
        "--fast-dev",
        action="store_true",
        help="Fast debug iteration mode: skip UV texture loads, decorative props, and background storage instancers",
    )
    ap.add_argument(
        "--only",
        type=str,
        default="",
        choices=["", "scene", "arms", "arm1", "arm2", "arm3", "forklift", "carter"],
        help="Isolate a single subsystem for rapid debugging (disables all other robots)",
    )
    ap.add_argument("--no-carter", action="store_true", help="Skip spawning Nova Carter (faster pure-facility test)")
    ap.add_argument("--no-arms", action="store_true", help="Skip spawning live articulated ARM #1, ARM #2 & ARM #3")
    ap.add_argument("--no-arm1", action="store_true", help="Skip spawning ARM #1 (FANUC Clean Palletizer)")
    ap.add_argument("--no-arm2", action="store_true", help="Skip spawning ARM #2 (FANUC Overpack Encapsulator)")
    ap.add_argument("--no-arm3", action="store_true", help="Skip spawning ARM #3 (Kawasaki RS080N Overpack Lid Robot)")
    ap.add_argument("--demo-arms", action="store_true", help="Run live ARM #1 palletize & ARM #2 -> ARM #3 overpack+lid cycles")
    ap.add_argument("--no-forklift", action="store_true", help="Skip spawning live articulated ForkliftB (use static mockup)")
    ap.add_argument("--no-forklift-pallets", action="store_true", help="Keep static dock pallets instead of 4-way dynamic pallets")
    ap.add_argument("--demo-forklift", action="store_true", help="Dispatch autonomous Forklift B corridor->bay transport demo")
    ap.add_argument("--no-storage-mockups", action="store_true", help="Skip East Storage 16-slot PointInstancer mockups")
    ap.add_argument("--no-decor", action="store_true", help="Skip non-essential bollards/HEPA decorative prims")
    ap.add_argument("--no-teammate-robots", action="store_true", help="Skip FANUC/ForkliftB visual placeholders")
    ap.add_argument("--export-usd", type=str, default="", help="Export built static facility USD to this path")
    ap.add_argument("--capture-views", type=str, default="", help="Directory to save 3D top/iso & Cam2/Carter PNGs")
    ap.add_argument("--capture-milestones", type=str, default="", help="Directory to save live step-by-step robot action PNGs")
    ap.add_argument("--demo-conveyor-4cases", action="store_true", help="Run 4-case conveyor + 3-step Forklift exchange demo")
    ap.add_argument(
        "--no-auto-intake",
        action="store_true",
        help="Disable automatic random incoming waste drums (LLW / ILW / Damaged) at West Intake Tunnel",
    )
    ap.add_argument(
        "--intake-interval-sec",
        type=float,
        default=6.5,
        help="Seconds between random incoming 200L waste drums (LLW / ILW / Damaged)",
    )
    ap.add_argument("--intake-seed", type=int, default=None, help="Optional RNG seed for deterministic random drum intake")
    ap.add_argument(
        "--decon-time-scale",
        type=float,
        default=15.0,
        help="3-stage 60s decon time compression factor (15.0 = 4.0s demo dwell; 1.0 = 60.0s real-time)",
    )
    ap.add_argument("--duration-sec", type=float, default=0.0, help="Auto-exit after N wall seconds (0 = run until Ctrl+C)")
    ap.add_argument("--enable-ros2", action="store_true", default=True, help="Enable ROS 2 bridge when available")
    ap.add_argument("--no-ros2", action="store_true", help="Disable ROS 2 bridge (standalone rendering/FPS mode)")
    return ap.parse_args()


def _create_camera_prim(stage, cam_path: str, pos, look_at, focal_length: float = 18.0):
    from pxr import Gf, UsdGeom

    cam = UsdGeom.Camera.Define(stage, cam_path)
    cam.GetFocalLengthAttr().Set(float(focal_length))
    cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.1, 200.0))

    eye = Gf.Vec3d(*pos)
    target = Gf.Vec3d(*look_at)
    up = Gf.Vec3d(0.0, 1.0, 0.0) if abs(eye[0] - target[0]) < 1e-3 and abs(eye[1] - target[1]) < 1e-3 else Gf.Vec3d(0.0, 0.0, 1.0)
    mat = Gf.Matrix4d().SetLookAt(eye, target, up).GetInverse()
    UsdGeom.Xformable(cam).AddTransformOp().Set(mat)
    return cam_path


def _capture_camera_png(sim_app, cam_path: str, out_png: Path, resolution=(1280, 720)) -> bool:
    """One-shot On-Demand 1-frame PNG capture using omni.replicator (destroyed immediately after -> 0% idle GPU)."""
    rp = None
    rgb_annot = None
    try:
        import numpy as np
        import omni.replicator.core as rep

        out_png.parent.mkdir(parents=True, exist_ok=True)
        rp = rep.create.render_product(cam_path, resolution)
        rgb_annot = rep.AnnotatorRegistry.get_annotator("rgb")
        rgb_annot.attach([rp])

        for _ in range(12):
            sim_app.update()

        data = rgb_annot.get_data()
        if data is None or getattr(data, "size", 0) == 0:
            print(f"[sim_runner] Snapshot empty buffer for {cam_path}", flush=True)
            return False
        arr = np.asarray(data)
        if arr.ndim == 3 and arr.shape[2] >= 3:
            rgb = arr[:, :, :3].astype(np.uint8)
            try:
                from PIL import Image

                Image.fromarray(rgb).save(str(out_png))
            except Exception:
                import imageio.v2 as imageio

                imageio.imwrite(str(out_png), rgb)
            return True
        return False
    except Exception as exc:
        print(f"[sim_runner] Snapshot capture warning ({cam_path}): {exc}", flush=True)
        return False
    finally:
        if rgb_annot is not None:
            try:
                rgb_annot.detach()
            except Exception:
                pass
        if rp is not None:
            try:
                rp.destroy()
            except Exception:
                pass
        for _ in range(2):
            sim_app.update()


def main() -> int:
    args = parse_args()
    use_ros2 = bool(args.enable_ros2) and not bool(args.no_ros2)

    from isaacsim import SimulationApp

    sim_app = SimulationApp({"headless": bool(args.headless), "renderer": "RayTracedLighting"})

    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.storage.native import get_assets_root_path
    from pxr import Gf, UsdGeom

    if use_ros2:
        try:
            enable_extension("isaacsim.ros2.bridge")
        except Exception as exc:
            print(f"[sim_runner] ROS 2 bridge extension unavailable ({exc}); continuing standalone.")
            use_ros2 = False
    sim_app.update()

    from facility.auto_door_controller import AutoDoorController
    from facility.conveyor_router import DrumSpecInput, FacilityConveyorRouter
    from facility.facility_builder import (
        apply_door_open_fractions,
        build_facility_scene,
    )
    from facility.layout_spec import load_facility_config
    from facility.mockup_pallet_factory import spawn_200l_drum
    from fanuc_m900ib700e.facility_arm_controller import (
        FacilityDualArmRig,
        spawn_overpack_on_1x1_pallet_unit,
        spawn_team_band_drum,
    )
    from forklift_b.forklift_rig import ForkliftRig
    from kawasaki_rs080n.kawasaki_lid_controller import KawasakiLidRig
    from nova_carter.carter_usd_setup import (
        configure_carter_ros2_namespace,
        configure_on_demand_snapshot_camera,
        prune_unused_carter_sensors,
    )

    cfg = load_facility_config()
    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    stage = omni.usd.get_context().get_stage()

    # Apply `--only` fast subsystem isolation filter for rapid debug cycles
    only_mode = str(args.only or "").strip().lower()
    enable_arm1 = (not args.no_arms) and (not args.no_arm1)
    enable_arm2 = (not args.no_arms) and (not args.no_arm2)
    enable_arm3 = (not args.no_arms) and (not args.no_arm3)
    enable_forklift = not args.no_forklift
    enable_carter = not args.no_carter
    if only_mode == "scene":
        enable_arm1 = enable_arm2 = enable_arm3 = enable_forklift = enable_carter = False
    elif only_mode == "arms":
        enable_forklift = enable_carter = False
    elif only_mode == "arm1":
        enable_arm2 = enable_arm3 = enable_forklift = enable_carter = False
    elif only_mode == "arm2":
        enable_arm1 = enable_arm3 = enable_forklift = enable_carter = False
    elif only_mode == "arm3":
        enable_arm1 = enable_arm2 = enable_forklift = enable_carter = False
    elif only_mode == "forklift":
        enable_arm1 = enable_arm2 = enable_arm3 = enable_carter = False
    elif only_mode == "carter":
        enable_arm1 = enable_arm2 = enable_arm3 = enable_forklift = False

    assets_root = get_assets_root_path()
    want_live_forklift = enable_forklift and bool(assets_root)
    include_storage = (not args.no_storage_mockups) and (not args.fast_dev)
    include_decor = (not args.no_decor) and (not args.fast_dev)

    built = build_facility_scene(
        stage,
        cfg=cfg,
        include_teammate_robots=(not args.no_teammate_robots) and (not enable_arm1) and (not enable_arm2),
        include_storage_mockups=include_storage,
        add_lighting=True,
        spawn_forklift_placeholder=not want_live_forklift,
        fast_dev=bool(args.fast_dev),
        include_decor=include_decor,
    )
    door_ops = built["door_ops"]
    print(
        f"[sim_runner] Built 36.0x20.0m Facility (fast_dev={args.fast_dev}, only={only_mode or 'all'}) | "
        f"Metrics: {built['metrics']} | Instancers: {built['instancer_stats']}"
    )

    if args.export_usd:
        export_path = Path(args.export_usd).resolve()
        export_path.parent.mkdir(parents=True, exist_ok=True)
        stage.Export(str(export_path))
        print(f"[sim_runner] Exported static USD: {export_path}")

    # Spawn live articulated FANUC M-900iB/700E + 4-Hook Radial Gripper on ARM #1 & ARM #2
    dual_arms: Optional[FacilityDualArmRig] = None
    if enable_arm1 or enable_arm2:
        try:
            dual_arms = FacilityDualArmRig(
                world,
                stage,
                cfg,
                spawn_workcell_drums=True,
                enable_arm1=enable_arm1,
                enable_arm2=enable_arm2,
            )
        except Exception as exc:
            print(f"[sim_runner] WARNING: Live FANUC ARM #1/#2 spawn skipped ({exc}); continuing without live arms")
            dual_arms = None

    # Spawn live articulated Kawasaki RS080N (`ARM #3`) for 320L Overpack lid pickup, seating & modular fastening
    arm3_rig: Optional[KawasakiLidRig] = None
    if enable_arm3:
        try:
            placeholder_arm3 = stage.GetPrimAtPath("/World/Facility/TeammateRobots/ARM3_KawasakiLidSealer")
            if placeholder_arm3 and placeholder_arm3.IsValid():
                placeholder_arm3.SetActive(False)
            arm3_rig = KawasakiLidRig(world, stage, cfg, enable_arm3=True)
        except Exception as exc:
            print(f"[sim_runner] WARNING: Live Kawasaki RS080N ARM #3 spawn skipped ({exc}); continuing without ARM #3")
            arm3_rig = None

    # Spawn autonomous-only ABB Flexley F702 Forklift B + zero-jitter realistic 4-way pallets (zero RTX sensors!)
    forklift_rig: Optional[ForkliftRig] = None
    if want_live_forklift:
        try:
            forklift_rig = ForkliftRig(
                world,
                stage,
                cfg,
                spawn_dynamic_facility_pallets=not args.no_forklift_pallets,
                log_dir=ISAACSIM_ROOT.parent / "logs",
            )
        except Exception as exc:
            print(f"[sim_runner] WARNING: Live ForkliftB spawn skipped ({exc}); continuing without live ForkliftB")
            forklift_rig = None

    # Spawn Nova Carter at HOME_SAFE (33.60, 13.20, yaw=180 deg) with single 2D LiDAR + pruned unused sensors
    carter_cam_path: Optional[str] = None
    carter_prim_path = "/World/Robots/NovaCarter"
    if enable_carter:
        if assets_root:
            carter_usd = f"{assets_root}/Isaac/Samples/ROS2/Robots/Nova_Carter_ROS.usd"
            carter_prim = carter_prim_path
            add_reference_to_stage(carter_usd, carter_prim)
            p_spawn = cfg["robots"]["patrol_carter"]["spawn_xyz"]
            c_prim = stage.GetPrimAtPath(carter_prim)
            if c_prim and c_prim.IsValid():
                xf = UsdGeom.Xformable(c_prim)
                xf.ClearXformOpOrder()
                xf.AddTranslateOp().Set(Gf.Vec3d(float(p_spawn[0]), float(p_spawn[1]), float(p_spawn[2])))
                xf.AddRotateZOp().Set(180.0)
            prune_unused_carter_sensors(stage, carter_prim, keep_front_left_camera=True)
            if use_ros2:
                configure_carter_ros2_namespace(stage, carter_prim, "/nova_carter")
            carter_cam_path = configure_on_demand_snapshot_camera(stage, carter_prim)
            print(f"[sim_runner] Spawned Nova Carter at HOME_SAFE {p_spawn} | On-Demand cam: {carter_cam_path}")
        else:
            print("[sim_runner] WARNING: Omniverse assets_root unavailable; continuing without Nova Carter USD")

    door_ctrl = AutoDoorController(cfg, decon_time_scale=args.decon_time_scale)
    conv_router = FacilityConveyorRouter(cfg, door_ctrl=door_ctrl)
    if not args.no_auto_intake and only_mode not in ("carter", "forklift"):
        conv_router.configure_random_intake(
            enabled=True,
            interval_sec=args.intake_interval_sec,
            max_active_drums=4,
            seed=args.intake_seed,
        )
    drum_ops: Dict[str, object] = {}
    overpack_ops: Dict[str, object] = {}
    conv_router.newly_spawned_overpacks.clear()  # Initial static/rig overpack already placed on stage
    print(
        f"[sim_runner] 3-Stage Decon Protocol active: {door_ctrl.protocol_real_total_sec:.0f}s spec "
        f"@ {door_ctrl.decon_time_scale:.1f}x = {door_ctrl.protocol_real_total_sec / door_ctrl.decon_time_scale:.2f}s demo dwell"
    )

    ros_node = None
    gate_state_pub = None
    conv_state_pub = None
    snap_saved_pub = None
    forklift_odom_pub = None
    forklift_state_pub = None
    arm1_state_pub = None
    arm2_state_pub = None
    arm3_state_pub = None
    pending_snapshots = []

    def _spawn_conveyor_drum(
        drum_id: str,
        xy_z: tuple[float, float, float],
        route: str,
        legal_grade: str,
        damaged: bool,
        mass_kg: float = 240.0,
        dent_seed: int = 7,
        serial: str = "",
    ):
        prim_path = f"/World/Facility/ActiveDrums/{drum_id}"
        lbl = "low" if str(legal_grade).upper() == "B" else "intermediate"
        rb = spawn_team_band_drum(
            stage,
            prim_path,
            xy_z,
            mass_kg=float(mass_kg),
            label=lbl,
            dented=bool(damaged),
            dent_seed=int(dent_seed) if int(dent_seed) > 0 else 7,
            serial=serial or None,
            yaw_deg=90.0,  # Orient +X Code128 barcode & dent zone toward North low-elevation Cam #1 & Cam #2!
            kinematic=True,
        )
        if rb is not None:
            p = stage.GetPrimAtPath(prim_path)
            xf = UsdGeom.Xformable(p)
            ops = xf.GetOrderedXformOps()
            t_op = next((op for op in ops if op.GetOpType() == UsdGeom.XformOp.TypeTranslate), None)
            if t_op is None:
                xf.ClearXformOpOrder()
                t_op = xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
                t_op.Set(Gf.Vec3d(*xy_z))
            return t_op
        _, t_op = spawn_200l_drum(stage, prim_path, xy_z, route)
        return t_op

    if use_ros2:
        try:
            import math
            import rclpy
            from nav_msgs.msg import Odometry
            from std_msgs.msg import Bool, String

            if not rclpy.ok():
                rclpy.init()
            ros_node = rclpy.create_node("facility_sim_bridge")
            gate_state_pub = ros_node.create_publisher(String, "/facility/gate/state", 10)
            conv_state_pub = ros_node.create_publisher(String, "/facility/conveyor/state", 10)
            snap_saved_pub = ros_node.create_publisher(String, "/nova_carter/snapshot_saved", 10)
            forklift_odom_pub = ros_node.create_publisher(Odometry, "/forklift_b/odom", 10)
            forklift_state_pub = ros_node.create_publisher(String, "/forklift_b/state", 10)
            arm1_state_pub = ros_node.create_publisher(String, "/arm_1/state", 10)
            arm2_state_pub = ros_node.create_publisher(String, "/arm_2/state", 10)
            arm3_state_pub = ros_node.create_publisher(String, "/arm_3/state", 10)

            def _on_gate_cmd(msg: String):
                lid_is_sealed = bool(
                    (arm3_rig is not None and arm3_rig.executor.overpack_lid_sealed)
                    or (dual_arms is not None and dual_arms.exec_arm2.overpack_lid_sealed)
                )
                if lid_is_sealed:
                    try:
                        d_gate = json.loads(msg.data)
                        if d_gate.get("gate_id") == "hotcell_exit_airlock" and "lid_sealed" not in d_gate:
                            d_gate["lid_sealed"] = True
                            msg = String(data=json.dumps(d_gate))
                    except Exception:
                        pass
                res = door_ctrl.handle_json_command(msg.data)
                print(f"[sim_runner] Gate cmd -> {res}")

            def _on_conv_cmd(msg: String):
                try:
                    d = json.loads(msg.data)
                    spec = DrumSpecInput(
                        drum_id=str(d["drum_id"]),
                        legal_grade=str(d.get("legal_grade", "A")),
                        dose_msvh=float(d.get("dose_msvh", 0.3)),
                        surface_bq_cm2=float(d.get("surface_bq_cm2", 0.5)),
                        damaged=bool(d.get("damaged", False)),
                        post_decon_bq_cm2=float(d.get("post_decon_bq_cm2", 1.0)),
                        mass_kg=float(d.get("mass_kg", 240.0)),
                        dent_seed=int(d.get("dent_seed", 7)),
                        serial=str(d.get("serial", "")),
                    )
                    ad = conv_router.inject_drum(spec)
                    drum_ops[spec.drum_id] = _spawn_conveyor_drum(
                        spec.drum_id,
                        (ad.xy[0], ad.xy[1], ad.z),
                        ad.route,
                        spec.legal_grade,
                        spec.damaged,
                        mass_kg=spec.mass_kg,
                        dent_seed=spec.dent_seed,
                        serial=spec.serial,
                    )
                except Exception as exc:
                    print(f"[sim_runner] Conveyor cmd error: {exc}")

            def _on_snap_req(msg: String):
                pending_snapshots.append(msg.data)

            def _on_forklift_mission_cmd(msg: String):
                if forklift_rig is not None:
                    print(f"[sim_runner] Forklift autonomous mission -> {forklift_rig.handle_mission_json(msg.data)}")

            def _on_forklift_estop(msg: Bool):
                door_ctrl.set_estop(bool(msg.data))
                if forklift_rig is not None:
                    forklift_rig.set_estop(bool(msg.data))

            def _on_arm1_cmd(msg: String):
                if dual_arms is not None:
                    print(f"[sim_runner] ARM #1 cmd -> {dual_arms.handle_json_command('arm_1', msg.data)}")

            def _on_arm2_cmd(msg: String):
                if dual_arms is not None:
                    print(f"[sim_runner] ARM #2 cmd -> {dual_arms.handle_json_command('arm_2', msg.data)}")

            def _on_arm3_cmd(msg: String):
                if arm3_rig is not None:
                    print(f"[sim_runner] ARM #3 Kawasaki RS080N cmd -> {arm3_rig.handle_json_command(msg.data)}")

            ros_node.create_subscription(String, "/facility/gate/cmd", _on_gate_cmd, 10)
            ros_node.create_subscription(String, "/facility/conveyor/cmd", _on_conv_cmd, 10)
            ros_node.create_subscription(String, "/nova_carter/snapshot_request", _on_snap_req, 10)
            ros_node.create_subscription(String, "/forklift_b/mission_cmd", _on_forklift_mission_cmd, 10)
            ros_node.create_subscription(Bool, "/forklift_b/estop", _on_forklift_estop, 10)
            ros_node.create_subscription(String, "/arm_1/cmd", _on_arm1_cmd, 10)
            ros_node.create_subscription(String, "/arm_2/cmd", _on_arm2_cmd, 10)
            ros_node.create_subscription(String, "/arm_3/cmd", _on_arm3_cmd, 10)
            print(
                "[sim_runner] ROS 2 bridge node active (/facility/gate/*, /facility/conveyor/*, "
                "/arm_{1,2,3}/{cmd,state}, /forklift_b/{odom,state,mission_cmd,estop}, /nova_carter/snapshot_*)"
            )
        except Exception as exc:
            print(f"[sim_runner] ROS 2 init skipped: {exc}")
            ros_node = None

    top_cam = _create_camera_prim(
        stage, "/World/Facility/Cameras/TopOverview", (18.0, 10.0, 42.0), (18.0, 10.0, 0.0), focal_length=18.0
    )
    iso_cam = _create_camera_prim(
        stage, "/World/Facility/Cameras/IsoPerspective", (3.0, -16.5, 23.5), (18.5, 10.0, 1.0), focal_length=20.0
    )
    hotcell_cam = _create_camera_prim(
        stage, "/World/Facility/Cameras/HotCellCloseUp", (9.2, 8.8, 3.6), (12.3, 5.7, 1.35), focal_length=24.0
    )
    hall_cam = _create_camera_prim(
        stage, "/World/Facility/Cameras/HallActionCam", (16.5, 8.5, 6.2), (14.2, 14.5, 1.2), focal_length=22.0
    )

    world.reset()
    if dual_arms is not None:
        dual_arms.initialize_after_reset()
        if args.demo_arms:
            dual_arms.start_demo_cycles()
    if arm3_rig is not None:
        arm3_rig.initialize_after_reset()
        if args.demo_arms and only_mode == "arm3":
            arm3_rig.start_lid_cycle()
    if forklift_rig is not None:
        forklift_rig.initialize_after_reset()
        if args.demo_forklift:
            forklift_rig.auto_planner.plan_corridor_to_bay_mission("B", 0)
    for _ in range(15):
        world.step(render=True)

    if args.capture_views:
        vdir = Path(args.capture_views)
        vdir.mkdir(parents=True, exist_ok=True)
        door_ctrl.request_open("clean_auto_door", "visual_check")
        door_ctrl.request_open("patrol_airlock_north", "visual_check")
        door_ctrl.step(2.0)
        apply_door_open_fractions(door_ops, door_ctrl.get_open_fractions(), door_ctrl.get_decon_substages())
        world.step(render=True)

        ok_top = _capture_camera_png(sim_app, top_cam, vdir / "facility_3d_top.png", (1440, 960))
        ok_iso = _capture_camera_png(sim_app, iso_cam, vdir / "facility_3d_iso.png", (1440, 960))
        ok_cam1 = False
        cam1_path = cfg.get("vision_cameras", {}).get("cam_1_intake_scanner", {}).get("prim_path")
        if cam1_path:
            ok_cam1 = _capture_camera_png(sim_app, cam1_path, vdir / "cam1_intake_scanner.png", (1920, 1080))
        ok_cam2 = False
        cam2_path = cfg.get("vision_cameras", {}).get("cam_2_clean_pickup", {}).get("prim_path")
        if cam2_path:
            ok_cam2 = _capture_camera_png(sim_app, cam2_path, vdir / "cam2_clean_pickup.png", (1920, 1080))
        ok_snap = False
        if carter_cam_path:
            ok_snap = _capture_camera_png(sim_app, carter_cam_path, vdir / "nova_carter_snapshot.png", (960, 540))
        print(
            f"[sim_runner] Captured views: top={ok_top}, iso={ok_iso}, cam1={ok_cam1}, cam2={ok_cam2}, carter_snapshot={ok_snap} -> {vdir}"
        )
        door_ctrl.request_close("clean_auto_door", "visual_check")
        door_ctrl.request_close("patrol_airlock_north", "visual_check")
        door_ctrl.step(3.0)
        apply_door_open_fractions(door_ops, door_ctrl.get_open_fractions(), door_ctrl.get_decon_substages())

    if args.demo_conveyor_4cases:
        test_drums = [
            DrumSpecInput("DRUM_HIGH_01", legal_grade="A", dose_msvh=3.4, surface_bq_cm2=1.0, damaged=False),
            DrumSpecInput("DRUM_PASS_02", legal_grade="A", dose_msvh=0.8, surface_bq_cm2=12.5, post_decon_bq_cm2=1.1),
            DrumSpecInput("DRUM_FAIL_03", legal_grade="B", dose_msvh=0.6, surface_bq_cm2=18.0, post_decon_bq_cm2=6.4),
            DrumSpecInput("DRUM_CLEAN_04", legal_grade="B", dose_msvh=0.2, surface_bq_cm2=0.4),
        ]
        for sp in test_drums:
            ad = conv_router.inject_drum(sp)
            drum_ops[sp.drum_id] = _spawn_conveyor_drum(
                sp.drum_id, (ad.xy[0], ad.xy[1], ad.z), ad.route, sp.legal_grade, sp.damaged
            )
        for _ in range(900):
            conv_router.step(0.1)
            for did, ad in conv_router.active_drums.items():
                if did in drum_ops:
                    drum_ops[did].Set(Gf.Vec3d(ad.xy[0], ad.xy[1], ad.z))
            apply_door_open_fractions(door_ops, door_ctrl.get_open_fractions(), door_ctrl.get_decon_substages())
            assert door_ctrl.check_airlock_invariant(), "AIRLOCK INVARIANT VIOLATED!"
            if len(conv_router.completed_drums) == len(test_drums):
                break
        world.step(render=True)
        print(f"[sim_runner] 4-Case Live Conveyor Test: {json.dumps(conv_router.completed_drums)}")
        print(f"[sim_runner] Airlock Invariant OK: {door_ctrl.check_airlock_invariant()}")

    t_start = time.monotonic()
    last_pub = t_start
    last_odom_pub = t_start
    prev_step_t = t_start
    last_door_fracs: Dict[str, float] = {}
    last_decon_substages: Dict[str, str] = {}
    last_forklift_status: Optional[Dict] = None
    last_arm1_status: Optional[Dict] = None
    last_arm2_status: Optional[Dict] = None
    last_arm3_status: Optional[Dict] = None
    frame_count = 0
    fps_t0 = time.monotonic()
    snap_dir = ISAACSIM_ROOT.parent / "logs" / "snapshots"
    from pxr import Usd

    xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    milestone_dir = Path(args.capture_milestones) if args.capture_milestones else None
    if milestone_dir is not None:
        milestone_dir.mkdir(parents=True, exist_ok=True)
    captured_milestones: set[str] = set()

    def _maybe_capture_milestone(tag: str, cam_path: str, fname: str) -> None:
        if milestone_dir is None or tag in captured_milestones:
            return
        captured_milestones.add(tag)
        ok_m = _capture_camera_png(sim_app, cam_path, milestone_dir / fname, (1280, 720))
        print(f"[sim_runner] Milestone captured ({tag}): ok={ok_m} -> {milestone_dir / fname}", flush=True)

    def _query_carter_xy() -> Optional[tuple[float, float]]:
        if not enable_carter:
            return None
        for cand in (f"{carter_prim_path}/chassis_link", carter_prim_path):
            p = stage.GetPrimAtPath(cand)
            if p and p.IsValid():
                tr = xform_cache.GetLocalToWorldTransform(p).ExtractTranslation()
                return (float(tr[0]), float(tr[1]))
        return None

    try:
        while sim_app.is_running():
            world.step(render=True)
            frame_count += 1
            now = time.monotonic()
            dt_step = min(0.10, max(1.0 / 120.0, now - prev_step_t))
            prev_step_t = now
            xform_cache.Clear()

            if forklift_rig is not None and world.is_playing():
                _, last_forklift_status = forklift_rig.step(
                    dt_step,
                    door_ctrl=door_ctrl,
                    patrol_carter_xy=_query_carter_xy(),
                    frame_idx=frame_count,
                )

            if dual_arms is not None and world.is_playing():
                fk_lock_1 = bool(last_forklift_status and last_forklift_status.get("handoff_interlock_arm1", False))
                fk_lock_2 = bool(last_forklift_status and last_forklift_status.get("handoff_interlock_arm2", False))
                target_grade = "B" if (dual_arms.exec_arm1.active_plan and "LoadB" in dual_arms.exec_arm1.active_plan.target_name) else "A"
                pal_seated = bool(conv_router.pallet_seating_sensors.get(target_grade, True))
                arm3_active = bool(arm3_rig is not None and arm3_rig.enable_arm3)
                arm3_busy_now = bool(arm3_active and arm3_rig.executor.is_busy)
                last_arm1_status, last_arm2_status = dual_arms.step(
                    dt_step,
                    door_ctrl=door_ctrl,
                    forklift_handoff_arm1=fk_lock_1,
                    forklift_handoff_arm2=fk_lock_2,
                    pallet_seated_arm1=pal_seated,
                    arm3_in_shared_zone=arm3_busy_now,
                    delegate_lid_to_arm3=arm3_active,
                )
                # Automatic Hot Cell Handshake: once ARM #2 finishes 200L encapsulation and returns West clear,
                # dispatch ARM #3 (Kawasaki RS080N) to pick up, seat, and seal the 320L lid!
                if (
                    arm3_active
                    and dual_arms.pending_arm3_lid_seals > 0
                    and not dual_arms.exec_arm2.is_busy
                    and not arm3_rig.executor.is_busy
                ):
                    dual_arms.pending_arm3_lid_seals -= 1
                    arm3_rig.start_lid_cycle()

            if arm3_rig is not None and world.is_playing():
                arm2_busy_now = bool(dual_arms is not None and dual_arms.exec_arm2.is_busy)
                op_path = dual_arms.hotcell_overpack_prim_path if dual_arms is not None else "/World/Facility/Pallets/ActiveOverpackInCell"
                last_arm3_status, arm3_finished_clear = arm3_rig.step(
                    dt_step,
                    door_ctrl=door_ctrl,
                    arm2_busy=arm2_busy_now,
                    overpack_prim_path=op_path,
                )
                if milestone_dir is not None and last_arm3_status:
                    p3 = str(last_arm3_status.get("phase", ""))
                    if p3 == "ENGAGE_LID_PICKUP_PAD":
                        _maybe_capture_milestone("arm3_pick", hotcell_cam, "01_arm3_pick_lid.png")
                    elif p3 == "SWING_LID_TO_OVERPACK" and arm3_rig.executor.seg_elapsed > 1.2:
                        _maybe_capture_milestone("arm3_carry", hotcell_cam, "02_arm3_carry_lid.png")
                    elif p3 in ("FASTEN_D_COLLET_VERIFY", "FASTEN_D_COLLET_LOCK"):
                        _maybe_capture_milestone("arm3_crimp", hotcell_cam, "03_arm3_collet_crimp_180bar.png")
                    elif p3 == "RETRACT_ABOVE_SEALED_OVERPACK" and arm3_rig.executor.seg_elapsed > 0.6:
                        _maybe_capture_milestone("arm3_retract", hotcell_cam, "04_arm3_sealed_retract.png")
                if arm3_finished_clear and dual_arms is not None:
                    dual_arms.notify_arm3_lid_sealed_and_clear(door_ctrl=door_ctrl)
                if arm3_finished_clear:
                    _maybe_capture_milestone("arm3_done", hotcell_cam, "05_arm3_cycle_complete.png")

            if milestone_dir is not None:
                if last_arm1_status and last_arm1_status.get("busy") and "SWING" in str(last_arm1_status.get("phase", "")):
                    _maybe_capture_milestone("arm1_active", hall_cam, "06_arm1_palletizing.png")
                if last_arm2_status and last_arm2_status.get("busy") and "DESCEND" in str(last_arm2_status.get("phase", "")):
                    _maybe_capture_milestone("arm2_active", hotcell_cam, "07_arm2_overpack_insert.png")
                if last_forklift_status and forklift_rig is not None and (frame_count >= 120):
                    _maybe_capture_milestone("forklift_active", iso_cam, "08_forklift_transport.png")

            conv_router.step(dt_step)
            while conv_router.newly_spawned_drums:
                nd = conv_router.newly_spawned_drums.pop(0)
                if nd.spec.drum_id not in drum_ops:
                    drum_ops[nd.spec.drum_id] = _spawn_conveyor_drum(
                        nd.spec.drum_id,
                        (nd.xy[0], nd.xy[1], nd.z),
                        nd.route,
                        nd.spec.legal_grade,
                        nd.spec.damaged,
                        mass_kg=nd.spec.mass_kg,
                        dent_seed=nd.spec.dent_seed,
                        serial=nd.spec.serial,
                    )
            if dual_arms is None or not dual_arms.enable_arm2:
                # When live ARM #2 is disabled, still visually auto-supply [1x1 Pallet + 320L Overpack] from South Tunnel!
                while conv_router.newly_spawned_overpacks:
                    nop = conv_router.newly_spawned_overpacks.pop(0)
                    if nop.pallet_id not in overpack_ops:
                        t_op, _ = spawn_overpack_on_1x1_pallet_unit(
                            stage,
                            f"/World/Facility/ActiveOverpackUnits/{nop.pallet_id}",
                            (nop.xy[0], nop.xy[1], nop.z),
                            pallet_size_xy_m=1.14,
                            pallet_height_m=0.15,
                            lid_variant="none",
                        )
                        overpack_ops[nop.pallet_id] = t_op
                for pid, pop_t in list(overpack_ops.items()):
                    if conv_router.pallet_overpack.pallet_id == pid:
                        pop_t.Set(Gf.Vec3d(conv_router.pallet_overpack.xy[0], conv_router.pallet_overpack.xy[1], conv_router.pallet_overpack.z))
                    elif conv_router.exiting_overpack_pallet and conv_router.exiting_overpack_pallet.pallet_id == pid:
                        ex = conv_router.exiting_overpack_pallet
                        pop_t.Set(Gf.Vec3d(ex.xy[0], ex.xy[1], ex.z))
            else:
                conv_router.newly_spawned_overpacks.clear()

            for did, ad in conv_router.active_drums.items():
                if did in drum_ops:
                    if ad.state != "DELIVERED":
                        drum_ops[did].Set(Gf.Vec3d(ad.xy[0], ad.xy[1], ad.z))
                    else:
                        d_prim = stage.GetPrimAtPath(f"/World/Facility/ActiveDrums/{did}")
                        if d_prim and d_prim.IsValid():
                            UsdGeom.Imageable(d_prim).MakeInvisible()
                        drum_ops.pop(did, None)

            cur_fracs = door_ctrl.get_open_fractions()
            cur_substages = door_ctrl.get_decon_substages()
            if cur_fracs != last_door_fracs or cur_substages != last_decon_substages:
                for gid, sub in cur_substages.items():
                    if sub != last_decon_substages.get(gid) and sub != "IDLE":
                        print(f"[sim_runner][3-STAGE DECON] {gid} -> {door_ctrl.format_decon_progress(gid)}")
                apply_door_open_fractions(door_ops, cur_fracs, cur_substages)
                last_door_fracs = dict(cur_fracs)
                last_decon_substages = dict(cur_substages)

            if ros_node is not None:
                import math
                import rclpy
                from nav_msgs.msg import Odometry
                from std_msgs.msg import String

                rclpy.spin_once(ros_node, timeout_sec=0.0)

                if forklift_rig is not None and forklift_odom_pub is not None and (now - last_odom_pub) >= 0.05:
                    fxy, f_heading = forklift_rig.get_world_xy_and_heading()
                    odom_msg = Odometry()
                    odom_msg.header.stamp = ros_node.get_clock().now().to_msg()
                    odom_msg.header.frame_id = "map"
                    odom_msg.child_frame_id = "forklift_b/base_link"
                    odom_msg.pose.pose.position.x = float(fxy[0])
                    odom_msg.pose.pose.position.y = float(fxy[1])
                    odom_msg.pose.pose.position.z = 0.05
                    odom_msg.pose.pose.orientation.z = math.sin(f_heading * 0.5)
                    odom_msg.pose.pose.orientation.w = math.cos(f_heading * 0.5)
                    if last_forklift_status is not None:
                        odom_msg.twist.twist.linear.x = float(last_forklift_status.get("speed_mps", 0.0))
                    forklift_odom_pub.publish(odom_msg)
                    last_odom_pub = now

                if (now - last_pub) >= 0.5:
                    gate_state_pub.publish(String(data=json.dumps(door_ctrl.get_status_dict())))
                    conv_state_pub.publish(String(data=json.dumps(conv_router.get_status_dict())))
                    if last_forklift_status is not None and forklift_state_pub is not None:
                        forklift_state_pub.publish(String(data=json.dumps(last_forklift_status)))
                    if last_arm1_status is not None and arm1_state_pub is not None:
                        arm1_state_pub.publish(String(data=json.dumps(last_arm1_status)))
                    if last_arm2_status is not None and arm2_state_pub is not None:
                        arm2_state_pub.publish(String(data=json.dumps(last_arm2_status)))
                    if last_arm3_status is not None and arm3_state_pub is not None:
                        arm3_state_pub.publish(String(data=json.dumps(last_arm3_status)))
                    last_pub = now

                while pending_snapshots:
                    raw = pending_snapshots.pop(0)
                    try:
                        req = json.loads(raw)
                        reason = str(req.get("reason", "ALERT")).replace(" ", "_")
                    except Exception:
                        reason = "ALERT"
                    ts = datetime.now(timezone.utc).strftime("%Y%m%d_%H%M%S")
                    out_png = snap_dir / f"snap_{ts}_{reason}.png"
                    cam_to_use = carter_cam_path or iso_cam
                    ok = _capture_camera_png(sim_app, cam_to_use, out_png, (960, 540))
                    if ok:
                        snap_saved_pub.publish(String(data=json.dumps({"path": str(out_png), "reason": reason})))
                        print(f"[sim_runner] On-Demand snapshot saved: {out_png}")

            if args.duration_sec > 0.0 and (now - t_start) >= args.duration_sec:
                break
    finally:
        elapsed = max(1e-3, time.monotonic() - fps_t0)
        avg_fps = frame_count / elapsed
        print(f"[sim_runner] Measured steady-state FPS: {avg_fps:.1f} ({frame_count} frames in {elapsed:.1f}s)")
        print(
            f"[sim_runner] Final cycle summary: "
            f"arm1={last_arm1_status} | arm2={last_arm2_status} | arm3={last_arm3_status} | "
            f"forklift={last_forklift_status and {'zone': last_forklift_status.get('zone_id'), 'xy': last_forklift_status.get('position_xy')}} | "
            f"airlock_ok={door_ctrl.check_airlock_invariant()}"
        )
        if ros_node is not None:
            import rclpy

            ros_node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        sim_app.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
