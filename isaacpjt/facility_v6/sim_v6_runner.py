#!/usr/bin/env python3
"""Isaac Sim 5.1.0 Live Simulator & ROS 2 Bridge for Nuclear Waste Facility v6.1.

Run with Isaac Sim Python (always unset ROS PYTHONPATH first):
    env -u PYTHONPATH ~/isaacsim/python.sh isaacpjt/facility_v6/sim_v6_runner.py --headless --capture-views /tmp/v6_views

Features:
- Builds full v6.1 3D facility (42 shielding walls, 4 ISO 13849 / Airlock auto-doors,
  4 booth/hot-cell shutters, 3-branch radiation-ordered conveyors, mockup 2x2 pallets,
  South 320L Overpack + internal Lid Magazine, teammate FANUC/ForkliftB placeholders).
- Spawns Nova_Carter_ROS.usd at HOME_SAFE (25.55, 12.20) with pruned unused sensors
  and On-Demand 1-frame PNG snapshot camera (0% idle GPU overhead).
- Bridges ROS 2 topics:
  - Sub: /facility/gate/cmd, /facility/conveyor/cmd, /nova_carter/snapshot_request
  - Pub: /facility/gate/state, /facility/conveyor/state, /nova_carter/snapshot_saved
- Supports `--export-usd`, `--capture-views`, `--demo-conveyor-4cases`, `--duration-sec`.
"""

from __future__ import annotations

import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import time
from typing import Dict, Optional


REPO_ROOT = Path(__file__).resolve().parents[2]
for p in (str(REPO_ROOT), str(REPO_ROOT / "src" / "nuclear_fleet_nav")):
    if p not in sys.path:
        sys.path.insert(0, p)


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Nuclear Waste Facility v6.1 Isaac Sim 5.1.0 Runner")
    ap.add_argument("--headless", action="store_true", help="Run Isaac Sim headless")
    ap.add_argument("--no-carter", action="store_true", help="Skip spawning Nova Carter (faster pure-facility test)")
    ap.add_argument("--no-teammate-robots", action="store_true", help="Skip FANUC/ForkliftB visual placeholders")
    ap.add_argument("--export-usd", type=str, default="", help="Export built static facility USD to this path")
    ap.add_argument("--capture-views", type=str, default="", help="Directory to save 3D top/iso & snapshot PNGs")
    ap.add_argument("--demo-conveyor-4cases", action="store_true", help="Run live 4-case conveyor routing test in 3D")
    ap.add_argument("--duration-sec", type=float, default=0.0, help="Auto-exit after N wall seconds (0 = run until Ctrl+C)")
    ap.add_argument("--enable-ros2", action="store_true", default=True, help="Enable ROS 2 bridge node")
    ap.add_argument("--no-ros2", action="store_true", help="Disable ROS 2 bridge node")
    return ap.parse_args()


def _create_camera_prim(stage, cam_path: str, pos, look_at, focal_length: float = 20.0):
    from pxr import Gf, UsdGeom

    cam = UsdGeom.Camera.Define(stage, cam_path)
    cam.GetFocalLengthAttr().Set(float(focal_length))
    cam.GetClippingRangeAttr().Set(Gf.Vec2f(0.1, 200.0))

    eye = Gf.Vec3d(*pos)
    target = Gf.Vec3d(*look_at)
    up = Gf.Vec3d(0.0, 1.0, 0.0) if abs(eye[0] - target[0]) < 1e-3 and abs(eye[1] - target[1]) < 1e-3 else Gf.Vec3d(0.0, 0.0, 1.0)
    mat = Gf.Matrix4d().SetLookAt(eye, target, up).GetInverse()
    xf = UsdGeom.Xformable(cam)
    xf.AddTransformOp().Set(mat)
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
            print(f"[sim_v6_runner] Snapshot empty buffer for {cam_path}", flush=True)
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
        print(f"[sim_v6_runner] Snapshot capture warning ({cam_path}): {exc}", flush=True)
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
    use_ros2 = args.enable_ros2 and not args.no_ros2

    from isaacsim import SimulationApp

    sim_app = SimulationApp({"headless": bool(args.headless), "renderer": "RayTracedLighting"})

    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.storage.native import get_assets_root_path
    from pxr import Gf, UsdGeom

    if use_ros2:
        enable_extension("isaacsim.ros2.bridge")
    sim_app.update()

    from isaacpjt.facility_v6.auto_door_controller import AutoDoorController
    from isaacpjt.facility_v6.conveyor_router import DrumSpecInput, FacilityConveyorRouter
    from isaacpjt.facility_v6.facility_v6_builder import (
        apply_door_open_fractions,
        build_facility_v6_scene,
    )
    from isaacpjt.facility_v6.layout_spec import load_v6_config
    from isaacpjt.facility_v6.mockup_pallet_factory import spawn_200l_drum
    from nuclear_fleet_nav.carter_usd_setup import (
        configure_carter_ros2_namespace,
        configure_on_demand_snapshot_camera,
        prune_unused_carter_sensors,
    )

    cfg = load_v6_config()
    world = World(stage_units_in_meters=1.0)
    world.scene.add_default_ground_plane()
    stage = omni.usd.get_context().get_stage()

    built = build_facility_v6_scene(
        stage,
        cfg=cfg,
        include_teammate_robots=not args.no_teammate_robots,
        include_storage_mockups=True,
        add_lighting=True,
    )
    door_ops = built["door_ops"]
    print(f"[sim_v6_runner] Built Facility v6.1 | Metrics: {built['metrics']}")

    if args.export_usd:
        export_path = Path(args.export_usd).resolve()
        export_path.parent.mkdir(parents=True, exist_ok=True)
        stage.Export(str(export_path))
        print(f"[sim_v6_runner] Exported static USD: {export_path}")

    # Spawn Nova Carter at HOME_SAFE (25.55, 12.20, yaw=180 deg) with On-Demand snapshot camera
    carter_cam_path: Optional[str] = None
    if not args.no_carter:
        assets_root = get_assets_root_path()
        if assets_root:
            carter_usd = f"{assets_root}/Isaac/Samples/ROS2/Robots/Nova_Carter_ROS.usd"
            carter_prim = "/World/Robots/NovaCarter"
            add_reference_to_stage(carter_usd, carter_prim)
            p_spawn = cfg["robots"]["patrol_carter"]["spawn_xyz"]
            c_prim = stage.GetPrimAtPath(carter_prim)
            if c_prim and c_prim.IsValid():
                xf = UsdGeom.Xformable(c_prim)
                xf.ClearXformOpOrder()
                xf.AddTranslateOp().Set(Gf.Vec3d(float(p_spawn[0]), float(p_spawn[1]), float(p_spawn[2])))
                xf.AddRotateZOp().Set(180.0)
            prune_unused_carter_sensors(stage, carter_prim, keep_front_left_camera=True)
            configure_carter_ros2_namespace(stage, carter_prim, "/nova_carter")
            carter_cam_path = configure_on_demand_snapshot_camera(stage, carter_prim)
            print(f"[sim_v6_runner] Spawned Nova Carter at HOME_SAFE {p_spawn} | On-Demand cam: {carter_cam_path}")
        else:
            print("[sim_v6_runner] WARNING: Omniverse assets_root unavailable; continuing without Nova Carter USD")

    door_ctrl = AutoDoorController(cfg)
    conv_router = FacilityConveyorRouter(cfg, door_ctrl=door_ctrl)
    drum_ops: Dict[str, object] = {}

    # Optional ROS 2 bridge node inside Isaac Sim process
    ros_node = None
    gate_state_pub = None
    conv_state_pub = None
    snap_saved_pub = None
    pending_snapshots = []

    if use_ros2:
        try:
            import rclpy
            from std_msgs.msg import String

            if not rclpy.ok():
                rclpy.init()
            ros_node = rclpy.create_node("facility_v6_sim_bridge")
            gate_state_pub = ros_node.create_publisher(String, "/facility/gate/state", 10)
            conv_state_pub = ros_node.create_publisher(String, "/facility/conveyor/state", 10)
            snap_saved_pub = ros_node.create_publisher(String, "/nova_carter/snapshot_saved", 10)

            def _on_gate_cmd(msg: String):
                res = door_ctrl.handle_json_command(msg.data)
                print(f"[sim_v6_runner] Gate cmd -> {res}")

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
                    _, t_op = spawn_200l_drum(stage, f"/World/FacilityV6/ActiveDrums/{spec.drum_id}", (ad.xy[0], ad.xy[1], ad.z), ad.route)
                    drum_ops[spec.drum_id] = t_op
                except Exception as exc:
                    print(f"[sim_v6_runner] Conveyor cmd error: {exc}")

            def _on_snap_req(msg: String):
                pending_snapshots.append(msg.data)

            ros_node.create_subscription(String, "/facility/gate/cmd", _on_gate_cmd, 10)
            ros_node.create_subscription(String, "/facility/conveyor/cmd", _on_conv_cmd, 10)
            ros_node.create_subscription(String, "/nova_carter/snapshot_request", _on_snap_req, 10)
            print("[sim_v6_runner] ROS 2 bridge node active (/facility/gate/*, /facility/conveyor/*, /nova_carter/snapshot_*)")
        except Exception as exc:
            print(f"[sim_v6_runner] ROS 2 init skipped: {exc}")
            ros_node = None

    # Create overview cameras for 3D screenshot capture
    top_cam = _create_camera_prim(stage, "/World/FacilityV6/Cameras/TopOverview", (13.75, 8.90, 34.0), (13.75, 8.90, 0.0), focal_length=18.0)
    iso_cam = _create_camera_prim(stage, "/World/FacilityV6/Cameras/IsoPerspective", (2.5, -13.5, 19.5), (14.5, 9.2, 1.0), focal_length=20.0)

    world.reset()
    for _ in range(15):
        world.step(render=True)

    # Capture 3D Top-Down, 3D Iso, and Nova Carter On-Demand 1-frame snapshot if requested
    if args.capture_views:
        vdir = Path(args.capture_views)
        vdir.mkdir(parents=True, exist_ok=True)
        # Open Clean Auto-Door & Patrol Airlock North partially for clear visual proof of sliding doors
        door_ctrl.request_open("clean_auto_door", "visual_check")
        door_ctrl.request_open("patrol_airlock_north", "visual_check")
        door_ctrl.step(2.0)
        apply_door_open_fractions(door_ops, door_ctrl.get_open_fractions())
        world.step(render=True)

        ok_top = _capture_camera_png(sim_app, top_cam, vdir / "facility_v6_3d_top.png", (1440, 960))
        ok_iso = _capture_camera_png(sim_app, iso_cam, vdir / "facility_v6_3d_iso.png", (1440, 960))
        ok_snap = False
        if carter_cam_path:
            ok_snap = _capture_camera_png(sim_app, carter_cam_path, vdir / "nova_carter_snapshot.png", (960, 540))
        print(f"[sim_v6_runner] Captured views: top={ok_top}, iso={ok_iso}, carter_snapshot={ok_snap} -> {vdir}")
        door_ctrl.request_close("clean_auto_door", "visual_check")
        door_ctrl.request_close("patrol_airlock_north", "visual_check")
        door_ctrl.step(3.0)
        apply_door_open_fractions(door_ops, door_ctrl.get_open_fractions())

    # Optional live 4-case conveyor verification inside Isaac Sim
    if args.demo_conveyor_4cases:
        test_drums = [
            DrumSpecInput("DRUM_HIGH_01", legal_grade="A", dose_msvh=3.4, surface_bq_cm2=1.0, damaged=False),
            DrumSpecInput("DRUM_PASS_02", legal_grade="A", dose_msvh=0.8, surface_bq_cm2=12.5, post_decon_bq_cm2=1.1),
            DrumSpecInput("DRUM_FAIL_03", legal_grade="B", dose_msvh=0.6, surface_bq_cm2=18.0, post_decon_bq_cm2=6.4),
            DrumSpecInput("DRUM_CLEAN_04", legal_grade="B", dose_msvh=0.2, surface_bq_cm2=0.4),
        ]
        for sp in test_drums:
            ad = conv_router.inject_drum(sp)
            _, t_op = spawn_200l_drum(stage, f"/World/FacilityV6/ActiveDrums/{sp.drum_id}", (ad.xy[0], ad.xy[1], ad.z), ad.route)
            drum_ops[sp.drum_id] = t_op
        for _ in range(900):
            conv_router.step(0.1)
            for did, ad in conv_router.active_drums.items():
                if did in drum_ops:
                    drum_ops[did].Set(Gf.Vec3d(ad.xy[0], ad.xy[1], ad.z))
            apply_door_open_fractions(door_ops, door_ctrl.get_open_fractions())
            assert door_ctrl.check_airlock_invariant(), "AIRLOCK INVARIANT VIOLATED!"
            if len(conv_router.completed_drums) == len(test_drums):
                break
        world.step(render=True)
        print(f"[sim_v6_runner] 4-Case Live Conveyor Test: {json.dumps(conv_router.completed_drums)}")
        print(f"[sim_v6_runner] Airlock Invariant OK: {door_ctrl.check_airlock_invariant()}")

    # Steady-state simulation & FPS benchmark loop
    t_start = time.monotonic()
    last_pub = t_start
    last_door_fracs: Dict[str, float] = {}
    frame_count = 0
    fps_t0 = time.monotonic()
    snap_dir = REPO_ROOT / "logs" / "snapshots"

    try:
        while sim_app.is_running():
            world.step(render=True)
            frame_count += 1
            now = time.monotonic()

            conv_router.step(1.0 / 30.0)
            for did, ad in conv_router.active_drums.items():
                if did in drum_ops and ad.state != "DELIVERED":
                    drum_ops[did].Set(Gf.Vec3d(ad.xy[0], ad.xy[1], ad.z))
            cur_fracs = door_ctrl.get_open_fractions()
            if cur_fracs != last_door_fracs:
                apply_door_open_fractions(door_ops, cur_fracs)
                last_door_fracs = dict(cur_fracs)

            if ros_node is not None:
                import rclpy
                from std_msgs.msg import String

                rclpy.spin_once(ros_node, timeout_sec=0.0)
                if (now - last_pub) >= 0.5:
                    gate_state_pub.publish(String(data=json.dumps(door_ctrl.get_status_dict())))
                    conv_state_pub.publish(String(data=json.dumps(conv_router.get_status_dict())))
                    last_pub = now

                # Process On-Demand 1-frame PNG snapshot requests (0% idle GPU!)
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
                        print(f"[sim_v6_runner] On-Demand snapshot saved: {out_png}")

            if args.duration_sec > 0.0 and (now - t_start) >= args.duration_sec:
                break
    finally:
        elapsed = max(1e-3, time.monotonic() - fps_t0)
        avg_fps = frame_count / elapsed
        print(f"[sim_v6_runner] Measured steady-state FPS: {avg_fps:.1f} ({frame_count} frames in {elapsed:.1f}s)")
        if ros_node is not None:
            import rclpy
            ros_node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        sim_app.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
