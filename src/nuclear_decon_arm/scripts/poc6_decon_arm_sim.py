#!/usr/bin/env python3
"""PoC 6 — Enclosed Pass-Through Glass Decon Booth with UR10 6-DOF Spray Arm in Isaac Sim 5.1.

Now backed by reusable `isaacpjt/decon_booth/decon_booth_builder.py` + live ROS 2 bridge (`--ros2`):
- Official Isaac Sim 5.1 built-in UR10 (1.30m reach, 10kg payload) driven by real 6-DOF IK
- Render-safe lightweight `cone` spray default (GPU `particles` / `fluid` selectable anytime)
- `--facility-pose`: places booth at `config/facility_zones.yaml` (`[-5.1, -3.6, 0.0]`)
- `--ros2`: live ROS 2 bridge (`/decon_arm/start_decon`, `/decon_arm/abort_decon`,
  `/decon_arm/command_json`, `/decon_arm/status_json`, `/nova_carter/estop`)

Usage on GPU PC:
  # 1) Standalone render-safe demo (auto-starts immediately):
  isaac_python src/nuclear_decon_arm/scripts/poc6_decon_arm_sim.py --spray-mode cone --hold-after-done

  # 2) Live ROS 2 bridged mode with nuclear_manager & HMI (waits for /decon_arm/start_decon):
  isaac_ros
  isaac_python src/nuclear_decon_arm/scripts/poc6_decon_arm_sim.py --ros2 --facility-pose --spray-mode cone

  # 3) GPU PhysX fluid/particle showcase:
  isaac_python src/nuclear_decon_arm/scripts/poc6_decon_arm_sim.py --spray-mode fluid --scenario spot --hold-after-done
"""

from __future__ import annotations

import argparse
from pathlib import Path
import sys
import time
import traceback
from typing import Optional

import numpy as np

PKG_ROOT = Path(__file__).resolve().parents[1]
REPO_ROOT = Path(__file__).resolve().parents[3]
for _p in (REPO_ROOT, PKG_ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from isaacpjt.decon_booth.decon_booth_builder import (  # noqa: E402
    DEFAULT_DRUM_BASE_Z,
    build_decon_booth,
    load_decon_booth_config,
    local_point_to_world,
    solve_ur10_planar_6dof_ik,
    update_decon_booth_visuals,
)
from nuclear_decon_arm.decon_engine import DeconProcessFSM  # noqa: E402


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="PoC 6: UR10 Enclosed Glass Decon Booth (Isaac Sim 5.1)")
    p.add_argument(
        "--spray-mode",
        choices=("fluid", "particles", "cone"),
        default="cone",
        help="cone (render-safe lightweight default), particles (GPU droplets), or fluid (GPU fluid + isosurface)",
    )
    p.add_argument(
        "--robot",
        choices=("ur10", "gantry"),
        default="ur10",
        help="ur10 (Isaac Sim official built-in UR10 6-DOF) or gantry (lightweight fallback)",
    )
    p.add_argument(
        "--scenario",
        choices=("loose", "spot", "fixed"),
        default="loose",
        help="loose (DECON_PASS), spot (triggers 1x adaptive SPOT_RESPRAY -> PASS), or fixed (DECON_FAIL_OVERPACK)",
    )
    p.add_argument("--chem-sec", type=float, default=8.0)
    p.add_argument("--rinse-sec", type=float, default=8.0)
    p.add_argument("--dry-sec", type=float, default=2.0)
    p.add_argument("--particle-count", type=int, default=1200)
    p.add_argument(
        "--facility-pose",
        action="store_true",
        help="Place booth at facility_zones.yaml turntable_center_xyz instead of (0,0,0)",
    )
    p.add_argument(
        "--ros2",
        action="store_true",
        help="Enable live ROS 2 bridge (/decon_arm/start_decon, /abort_decon, /status_json, /nova_carter/estop)",
    )
    p.add_argument(
        "--auto-start",
        action="store_true",
        help="Force immediate cycle start even when --ros2 is enabled",
    )
    p.add_argument(
        "--publish-clock",
        action="store_true",
        help="Publish Isaac Sim simulation clock on /clock (use with --ros2 when standalone)",
    )
    p.add_argument("--headless", action="store_true")
    p.add_argument("--hold-after-done", action="store_true")
    return p.parse_args()


def _setup_sim_clock_graph(graph_path: str = "/World/ROS2_DeconClock") -> None:
    import omni.graph.core as og

    keys = og.Controller.Keys
    og.Controller.edit(
        {"graph_path": graph_path, "evaluator_name": "execution"},
        {
            keys.CREATE_NODES: [
                ("OnPlaybackTick", "omni.graph.action.OnPlaybackTick"),
                ("ReadSimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
                ("Context", "isaacsim.ros2.bridge.ROS2Context"),
                ("PublishClock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ],
            keys.SET_VALUES: [
                ("PublishClock.inputs:topicName", "/clock"),
            ],
            keys.CONNECT: [
                ("OnPlaybackTick.outputs:tick", "PublishClock.inputs:execIn"),
                ("ReadSimTime.outputs:simulationTime", "PublishClock.inputs:timeStamp"),
                ("Context.outputs:context", "PublishClock.inputs:context"),
            ],
        },
    )


def main() -> int:
    args = parse_args()
    cfg = load_decon_booth_config()
    origin_xyz = cfg["turntable_center_xyz"] if args.facility_pose else (0.0, 0.0, 0.0)
    yaw_deg = cfg["yaw_deg"] if args.facility_pose else 0.0
    booth_root = cfg["booth_prim_path"] if args.facility_pose else "/World/DeconCell"

    from isaacsim import SimulationApp

    sim_app = SimulationApp({"headless": args.headless, "width": 1280, "height": 720})
    ros_bridge = None
    rclpy_mod = None

    try:
        import omni.usd
        from isaacsim.core.api import World
        from pxr import UsdLux

        if args.ros2:
            from isaacsim.core.utils.extensions import enable_extension

            enable_extension("isaacsim.ros2.bridge")
            sim_app.update()

        world = World(stage_units_in_meters=1.0, physics_dt=1.0 / 60.0, rendering_dt=1.0 / 60.0)
        if args.spray_mode in ("fluid", "particles"):
            physx_ctx = world.get_physics_context()
            physx_ctx.enable_gpu_dynamics(True)
            physx_ctx.set_broadphase_type("GPU")

        stage = omni.usd.get_context().get_stage()
        UsdLux.DomeLight.Define(stage, "/World/DomeLight").CreateIntensityAttr(900.0)
        world.scene.add_default_ground_plane()

        fsm = DeconProcessFSM(
            drum_center_xy=(0.0, 0.0),
            drum_base_z=DEFAULT_DRUM_BASE_Z,
            standoff_dist_m=0.30,
            chem_duration_sec=args.chem_sec,
            rinse_duration_sec=args.rinse_sec,
            dry_duration_sec=args.dry_sec,
        )
        should_auto_start = (not args.ros2) or args.auto_start
        if should_auto_start:
            fsm.start(drum_id="DRUM_UR10_POC6", scenario=args.scenario, seed=42)

        handles = build_decon_booth(
            stage=stage,
            root_path=booth_root,
            origin_xyz=origin_xyz,
            yaw_deg=yaw_deg,
            robot_mode=args.robot,
            spray_mode=args.spray_mode,
            particle_count=args.particle_count,
            world=world,
            fsm=fsm,
            enable_spray_pool=(args.spray_mode in ("fluid", "particles")),
        )

        if args.ros2:
            import rclpy as _rclpy
            from nuclear_decon_arm.decon_ros_bridge import DeconRosBridge

            rclpy_mod = _rclpy
            if not rclpy_mod.ok():
                rclpy_mod.init()
            ros_bridge = DeconRosBridge(
                fsm=fsm,
                default_scenario=args.scenario,
                node_name="decon_arm_sim_bridge",
                publish_hz=5.0,
            )
            if args.publish_clock:
                _setup_sim_clock_graph("/World/ROS2_DeconClock")

        if not args.headless:
            try:
                from isaacsim.core.utils.viewports import set_camera_view

                eye_world = local_point_to_world(origin_xyz, yaw_deg, (-2.4, -2.9, 2.2))
                tgt_world = local_point_to_world(origin_xyz, yaw_deg, (-0.2, 0.1, 0.65))
                set_camera_view(eye=np.array(eye_world), target=np.array(tgt_world))
            except Exception:
                pass

        try:
            world.reset()
        except Exception as exc:
            print(f"[WARN] world.reset() failed with UR10 articulation ({exc}); detaching UR10 articulation.")
            if handles.ur10_art is not None:
                try:
                    world.scene.remove_object("ur10_decon", registry_only=True)
                except Exception:
                    pass
                handles.ur10_art = None
            world.reset()

        if handles.ur10_art is not None:
            try:
                n_dof = handles.ur10_art.num_dof
                if not n_dof or n_dof < 6:
                    print(f"[WARN] UR10 articulation has {n_dof} DOFs (<6); disabling joint drive.")
                    handles.ur10_art = None
            except Exception as exc:
                print(f"[WARN] UR10 DOF query failed ({exc}); disabling joint drive.")
                handles.ur10_art = None

        print(
            f"[PoC 6 UR10 START] mode={args.spray_mode} | robot={args.robot} | "
            f"scenario={args.scenario} | ros2={args.ros2} | origin={origin_xyz}"
        )
        t_start = time.monotonic()
        last_log_t = t_start
        frame_count = 0
        dt = 1.0 / 60.0

        while sim_app.is_running():
            if ros_bridge is not None:
                ros_bridge.spin_once_nonblocking()
                with ros_bridge.lock:
                    des_pos, des_dir = fsm.compute_desired_nozzle_pose()
                    tel = fsm.step(dt, actual_nozzle_pos=des_pos, actual_nozzle_dir=des_dir)
                ros_bridge.publish_telemetry(tel)
            else:
                des_pos, des_dir = fsm.compute_desired_nozzle_pose()
                tel = fsm.step(dt, actual_nozzle_pos=des_pos, actual_nozzle_dir=des_dir)

            update_decon_booth_visuals(handles, tel, fsm, des_pos, des_dir)
            world.step(render=not args.headless)
            frame_count += 1

            now = time.monotonic()
            if now - last_log_t >= 2.0:
                fps = frame_count / max(1e-3, now - t_start)
                print(
                    f"[DECON] stage={tel.stage:12s} | clean={tel.clean_cells:2d}/36 ({tel.coverage_pct:5.1f}%) "
                    f"| max={tel.max_bq_cm2:5.2f} Bq/cm2 | respray={tel.spot_respray_count} "
                    f"| sump={tel.sump_level_pct:4.1f}% | shutters=N:{int(tel.north_shutter_open)}/E:{int(tel.east_shutter_open)} "
                    f"| {fps:4.1f} FPS"
                )
                last_log_t = now

            if (not args.ros2) and tel.stage == "DONE":
                fps = frame_count / max(1e-3, time.monotonic() - t_start)
                print(
                    f"[PoC 6 DONE] verdict={tel.verdict} | clean={tel.clean_cells}/36 "
                    f"| max_bq={tel.max_bq_cm2:.2f} Bq/cm2 | spot_resprays={tel.spot_respray_count} "
                    f"| drain={tel.drain_effluent_l:.2f}L | avg_fps={fps:.1f} | {tel.note}"
                )
                if not args.hold_after_done:
                    break
                for _ in range(180):
                    if not sim_app.is_running():
                        break
                    world.step(render=not args.headless)
                break
        return 0
    except Exception:
        traceback.print_exc()
        return 1
    finally:
        if ros_bridge is not None:
            try:
                ros_bridge.destroy_node()
            except Exception:
                pass
        if rclpy_mod is not None and rclpy_mod.ok():
            try:
                rclpy_mod.shutdown()
            except Exception:
                pass
        sim_app.close()


if __name__ == "__main__":
    raise SystemExit(main())
