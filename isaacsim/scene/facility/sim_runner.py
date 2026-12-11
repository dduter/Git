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
    ap.add_argument("--no-carter", action="store_true", help="Skip spawning Nova Carter (faster pure-facility test)")
    ap.add_argument("--no-arms", action="store_true", help="Skip spawning live articulated FANUC M-900iB/700E ARM #1 & ARM #2")
    ap.add_argument("--demo-arms", action="store_true", help="Run live ARM #1 2x2 palletize & ARM #2 320L overpack cycles")
    ap.add_argument("--no-forklift", action="store_true", help="Skip spawning live articulated ForkliftB (use static mockup)")
    ap.add_argument("--no-forklift-pallets", action="store_true", help="Keep static dock pallets instead of 4-way dynamic pallets")
    ap.add_argument("--no-forklift-teleop", action="store_true", help="Disable Forklift B keyboard teleop listener")
    ap.add_argument("--no-teammate-robots", action="store_true", help="Skip FANUC/ForkliftB visual placeholders")
    ap.add_argument("--export-usd", type=str, default="", help="Export built static facility USD to this path")
    ap.add_argument("--capture-views", type=str, default="", help="Directory to save 3D top/iso & Cam2/Carter PNGs")
    ap.add_argument("--demo-conveyor-4cases", action="store_true", help="Run 4-case conveyor + 3-step Forklift exchange demo")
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
    from fanuc_m900ib700e.facility_arm_controller import FacilityDualArmRig, spawn_team_band_drum
    from forklift_b.forklift_rig import ForkliftRig
    from nova_carter.carter_usd_setup import (
        configure_carter_ros2_namespace,
        configure_on_demand_snapshot_camera,
        prune_unused_carter_sensors,
    )

    cfg = load_facility_config()
    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    stage = omni.usd.get_context().get_stage()

    assets_root = get_assets_root_path()
    want_live_forklift = (not args.no_forklift) and bool(assets_root)

    built = build_facility_scene(
        stage,
        cfg=cfg,
        include_teammate_robots=not args.no_teammate_robots,
        include_storage_mockups=True,
        add_lighting=True,
        spawn_forklift_placeholder=not want_live_forklift,
    )
    door_ops = built["door_ops"]
    print(f"[sim_runner] Built 36.0x20.0m Facility | Metrics: {built['metrics']} | Instancers: {built['instancer_stats']}")

    if args.export_usd:
        export_path = Path(args.export_usd).resolve()
        export_path.parent.mkdir(parents=True, exist_ok=True)
        stage.Export(str(export_path))
        print(f"[sim_runner] Exported static USD: {export_path}")

    # Spawn live articulated FANUC M-900iB/700E + 4-Hook Radial Gripper on ARM #1 & ARM #2 (local USD in repo!)
    dual_arms: Optional[FacilityDualArmRig] = None
    if not args.no_arms:
        try:
            dual_arms = FacilityDualArmRig(
                world,
                stage,
                cfg,
                spawn_workcell_drums=True,
            )
        except Exception as exc:
            print(f"[sim_runner] WARNING: Live FANUC ARM #1/#2 spawn skipped ({exc}); continuing without live arms")
            dual_arms = None

    # Spawn live articulated ABB Flexley F702 Forklift B + 4-way dynamic pallets
    forklift_rig: Optional[ForkliftRig] = None
    if want_live_forklift:
        try:
            forklift_rig = ForkliftRig(
                world,
                stage,
                cfg,
                enable_keyboard=(not args.headless) and (not args.no_forklift_teleop),
                spawn_dynamic_facility_pallets=not args.no_forklift_pallets,
                log_dir=ISAACSIM_ROOT.parent / "logs",
            )
        except Exception as exc:
            print(f"[sim_runner] WARNING: Live ForkliftB spawn skipped ({exc}); continuing without live ForkliftB")
            forklift_rig = None

    # Spawn Nova Carter at HOME_SAFE (33.60, 13.20, yaw=180 deg) with pruned unused sensors for max FPS
    carter_cam_path: Optional[str] = None
    carter_prim_path = "/World/Robots/NovaCarter"
    if not args.no_carter:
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
    drum_ops: Dict[str, object] = {}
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
    pending_snapshots = []

    def _spawn_conveyor_drum(drum_id: str, xy_z: tuple[float, float, float], route: str, legal_grade: str, damaged: bool):
        prim_path = f"/World/Facility/ActiveDrums/{drum_id}"
        lbl = "low" if str(legal_grade).upper() == "B" else "intermediate"
        rb = spawn_team_band_drum(
            stage,
            prim_path,
            xy_z,
            mass_kg=240.0,
            label=lbl,
            dented=bool(damaged),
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
            from geometry_msgs.msg import Twist
            from nav_msgs.msg import Odometry
            from std_msgs.msg import Bool, Float32, String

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

            def _on_gate_cmd(msg: String):
                if dual_arms is not None and dual_arms.exec_arm2.overpack_lid_sealed:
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
                    )
                    ad = conv_router.inject_drum(spec)
                    drum_ops[spec.drum_id] = _spawn_conveyor_drum(
                        spec.drum_id, (ad.xy[0], ad.xy[1], ad.z), ad.route, spec.legal_grade, spec.damaged
                    )
                except Exception as exc:
                    print(f"[sim_runner] Conveyor cmd error: {exc}")

            def _on_snap_req(msg: String):
                pending_snapshots.append(msg.data)

            def _on_forklift_cmd_vel(msg: Twist):
                if forklift_rig is not None:
                    forklift_rig.set_ros_cmd_vel(msg.linear.x, msg.angular.z)

            def _on_forklift_lift_cmd(msg: Float32):
                if forklift_rig is not None:
                    forklift_rig.set_ros_lift_target(msg.data)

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

            ros_node.create_subscription(String, "/facility/gate/cmd", _on_gate_cmd, 10)
            ros_node.create_subscription(String, "/facility/conveyor/cmd", _on_conv_cmd, 10)
            ros_node.create_subscription(String, "/nova_carter/snapshot_request", _on_snap_req, 10)
            ros_node.create_subscription(Twist, "/forklift_b/cmd_vel", _on_forklift_cmd_vel, 10)
            ros_node.create_subscription(Float32, "/forklift_b/lift_cmd", _on_forklift_lift_cmd, 10)
            ros_node.create_subscription(Bool, "/forklift_b/estop", _on_forklift_estop, 10)
            ros_node.create_subscription(String, "/arm_1/cmd", _on_arm1_cmd, 10)
            ros_node.create_subscription(String, "/arm_2/cmd", _on_arm2_cmd, 10)
            print(
                "[sim_runner] ROS 2 bridge node active (/facility/gate/*, /facility/conveyor/*, "
                "/arm_{1,2}/{cmd,state}, /forklift_b/{odom,state,cmd_vel,lift_cmd,estop}, /nova_carter/snapshot_*)"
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

    world.reset()
    if dual_arms is not None:
        dual_arms.initialize_after_reset()
        if args.demo_arms:
            dual_arms.start_demo_cycles()
    if forklift_rig is not None:
        forklift_rig.initialize_after_reset()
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
        ok_cam2 = False
        cam2_path = cfg.get("vision_cameras", {}).get("cam_2_palletizing_overhead", {}).get("prim_path")
        if cam2_path:
            ok_cam2 = _capture_camera_png(sim_app, cam2_path, vdir / "cam2_palletizing_overhead.png", (960, 720))
        ok_snap = False
        if carter_cam_path:
            ok_snap = _capture_camera_png(sim_app, carter_cam_path, vdir / "nova_carter_snapshot.png", (960, 540))
        print(
            f"[sim_runner] Captured views: top={ok_top}, iso={ok_iso}, cam2={ok_cam2}, carter_snapshot={ok_snap} -> {vdir}"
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
    frame_count = 0
    fps_t0 = time.monotonic()
    snap_dir = ISAACSIM_ROOT.parent / "logs" / "snapshots"
    from pxr import Usd

    xform_cache = UsdGeom.XformCache(Usd.TimeCode.Default())

    def _query_carter_xy() -> Optional[tuple[float, float]]:
        if args.no_carter:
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
                last_arm1_status, last_arm2_status = dual_arms.step(
                    dt_step,
                    door_ctrl=door_ctrl,
                    forklift_handoff_arm1=fk_lock_1,
                    forklift_handoff_arm2=fk_lock_2,
                )

            conv_router.step(dt_step)
            for did, ad in conv_router.active_drums.items():
                if did in drum_ops and ad.state != "DELIVERED":
                    drum_ops[did].Set(Gf.Vec3d(ad.xy[0], ad.xy[1], ad.z))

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
        if ros_node is not None:
            import rclpy

            ros_node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        sim_app.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
