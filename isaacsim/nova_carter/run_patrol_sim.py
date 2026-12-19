"""순찰로봇 전용 Isaac Sim 단독 실행기 (`isaacsim/nova_carter/run_patrol_sim.py`).

컨베이어·로봇팔·지게차 등 타 공정 로봇을 전혀 띄우지 않고,
시설 건물·보관 구역 드럼(1·2단 일련번호 라벨)·방사선 필드·순찰 에어록·Nova Carter 만 로드해
`PatrolRuntime` + `PatrolSimControlLink` (`/patrol/sim/*`) 로 구동합니다.

실행 예시 (ROS 2 연동):
  export ROS_DOMAIN_ID=129 ROS_DISTRO=jazzy RMW_IMPLEMENTATION=rmw_fastrtps_cpp
  export LD_LIBRARY_PATH="$HOME/isaacsim/exts/isaacsim.ros2.bridge/jazzy/lib"
  env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH \\
    isaac-safe ~/isaacsim/python.sh isaacsim/nova_carter/run_patrol_sim.py \\
    --zones-file facility_zones_patrol_demo.yaml --cutaway-roof --no-decor
"""

from __future__ import annotations

import argparse
import os
from pathlib import Path
import sys
import time
from typing import Optional

_HERE = Path(__file__).resolve().parent
_ISAACSIM_ROOT = _HERE.parent
_SCENE_ROOT = _ISAACSIM_ROOT / "scene"
for _p in (_ISAACSIM_ROOT, _SCENE_ROOT):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))


def _parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(description="Standalone Nova Carter Patrol Isaac Sim Runner (/patrol/sim/*)")
    ap.add_argument(
        "--zones-file",
        default="facility_zones.yaml",
        help="isaacsim/scene/facility/config/ 아래 배치 YAML 이름 (예: facility_zones_patrol_demo.yaml)",
    )
    ap.add_argument(
        "--control",
        default=None,
        help="ROS 2 에 넘길 제어 부분: local | ros(기본) | drive,cam,dose,gates (환경변수 PATROL_CONTROL)",
    )
    ap.add_argument("--no-ros2", action="store_true", help="ROS 2 브리지 없이 내장 순찰(StandalonePatrolRig)로만 실행")
    ap.add_argument("--headless", action="store_true", help="창 없이 헤드리스 모드로 실행")
    ap.add_argument("--cutaway-roof", action="store_true", help="천장·조명 기구 메쉬 숨김 (간접 조명은 유지)")
    ap.add_argument("--no-decor", action="store_true", help="장식 소품 생략 (빠른 로딩 및 FPS 확보)")
    ap.add_argument("--fast-dev", action="store_true", help="경량 개발 모드")
    ap.add_argument("--carter-view", action="store_true", help="노바카터 마스트 카메라 시점으로 뷰포트 시작")
    ap.add_argument("--patrol-follow-cam", action="store_true", help="청정·에어록·격리 구역 상공 CCTV 자동 전환")
    ap.add_argument("--duration-sec", type=float, default=0.0, help="지정 초(실시간) 후 자동 종료 (0=무제한)")
    ap.add_argument("--checkpoint", default="", help="로봇 위치/누적시간 이어달리기 체크포인트 JSON 경로")
    ap.add_argument("--reset-checkpoint", action="store_true", help="기존 체크포인트 파일을 지우고 HOME_SAFE 에서 새로 시작")
    ap.add_argument("--empty-storage", action="store_true", help="초기 고정 적재 드럼·팔레트 목업 없이 빈 창고로 시작")
    return ap.parse_args()


def _define_overhead_cam(stage, prim_path: str, eye_xyz, target_xyz) -> str:
    from pxr import Gf, UsdGeom

    cam = UsdGeom.Camera.Define(stage, prim_path)
    cam.CreateFocalLengthAttr(18.0)
    xf = UsdGeom.Xformable(cam.GetPrim())
    xf.ClearXformOpOrder()
    eye = Gf.Vec3d(*map(float, eye_xyz))
    target = Gf.Vec3d(*map(float, target_xyz))
    forward = (target - eye).GetNormalized()
    up_ref = Gf.Vec3d(0.0, 1.0, 0.0) if abs(forward[2]) > 0.95 else Gf.Vec3d(0.0, 0.0, 1.0)
    right = Gf.Cross(forward, up_ref).GetNormalized()
    true_up = Gf.Cross(right, forward).GetNormalized()
    mat = Gf.Matrix4d(
        right[0], right[1], right[2], 0.0,
        true_up[0], true_up[1], true_up[2], 0.0,
        -forward[0], -forward[1], -forward[2], 0.0,
        eye[0], eye[1], eye[2], 1.0,
    )
    xf.AddTransformOp().Set(mat)
    return prim_path


def main() -> None:
    args = _parse_args()
    use_ros2 = not bool(args.no_ros2)

    from isaacsim import SimulationApp

    sim_app = SimulationApp(
        {
            "headless": bool(args.headless),
            "width": 1600,
            "height": 900,
            "anti_aliasing": 1,
        }
    )

    import carb.settings
    import omni.usd
    from isaacsim.core.api import World
    from isaacsim.core.utils.extensions import enable_extension

    rtx_settings = carb.settings.get_settings()
    rtx_settings.set("/rtx/reflections/enabled", False)
    rtx_settings.set("/rtx/translucency/enabled", False)

    if use_ros2:
        try:
            if not enable_extension("isaacsim.ros2.bridge"):
                raise RuntimeError("enable_extension('isaacsim.ros2.bridge') returned False")
        except Exception as exc:
            print(
                f"[run_patrol_sim] ERROR: ROS 2 모드에서 isaacsim.ros2.bridge 활성화 실패 ({exc}); "
                "비상정지 구독 없는 단독 로컬 모드로 자동 전환하지 않고 종료합니다.",
                flush=True,
            )
            sim_app.close()
            raise SystemExit(1) from exc
    sim_app.update()

    from facility.auto_door_controller import AutoDoorController
    from facility.facility_builder import build_facility_scene
    from facility.layout_spec import load_facility_config
    from nova_carter.carter_usd_setup import create_ros2_clock_graph
    from nova_carter.patrol_runtime import (
        PatrolRuntime,
        load_patrol_checkpoint,
        save_patrol_checkpoint,
    )
    from nova_carter.ros_control import PatrolSimControlLink
    from nova_carter.standalone_patrol_driver import StandalonePatrolRig

    zones_path = _SCENE_ROOT / "facility" / "config" / args.zones_file
    cfg = load_facility_config(zones_path)

    physics_dt = 1.0 / 60.0
    rendering_dt = (1.0 / 30.0) if use_ros2 else (1.0 / 60.0)
    world = World(stage_units_in_meters=1.0, physics_dt=physics_dt, rendering_dt=rendering_dt)
    world.scene.add_default_ground_plane()
    stage = omni.usd.get_context().get_stage()

    # 타 공정 로봇(FANUC·Kawasaki·컨베이어·지게차) 없이 시설 건물·차폐벽·보관 드럼·에어록만 생성
    built = build_facility_scene(
        stage,
        cfg=cfg,
        include_teammate_robots=False,
        include_storage_mockups=(
            (not bool(args.fast_dev))
            and (not bool(args.empty_storage))
            and (os.environ.get("STORAGE_PREFILL_ENABLED", "1") != "0")
        ),
        add_lighting=True,
        show_roof=not bool(args.cutaway_roof),
        spawn_forklift_placeholder=False,
        fast_dev=bool(args.fast_dev),
        include_decor=(not bool(args.no_decor)) and (not bool(args.fast_dev)),
    )
    door_ctrl = AutoDoorController(cfg)
    door_ops = built["door_ops"]

    if use_ros2:
        create_ros2_clock_graph(stage)

    ckpt_raw = str(args.checkpoint or os.environ.get("PATROL_CHECKPOINT", "")).strip()
    ckpt_path = Path(ckpt_raw).expanduser() if ckpt_raw else None
    if args.reset_checkpoint and ckpt_path is not None and ckpt_path.is_file():
        ckpt_path.unlink()
    al_center = cfg.get("enclosures", {}).get("patrol_airlock", {}).get("center_xy")
    safe_wait = cfg.get("robots", {}).get("patrol_carter", {}).get("airlock_north_wait_xy")
    ckpt_data = (
        load_patrol_checkpoint(
            ckpt_path,
            cfg.get("facility", {}).get("bounds_m"),
            airlock_center_xy=al_center,
            safe_fallback_xy=safe_wait,
        )
        if ckpt_path
        else None
    )
    runtime = PatrolRuntime.spawn_in_stage(
        world,
        stage,
        cfg,
        use_ros2=use_ros2,
        attach_storage_labels=not bool(args.fast_dev),
        door_ctrl=door_ctrl,
        door_ops=door_ops,
        owns_doors=True,
        spawn_override_xyz=ckpt_data["xy"] if ckpt_data else None,
        spawn_override_yaw_deg=ckpt_data["yaw_deg"] if ckpt_data else 0.0,
    )

    control_spec = "local" if not use_ros2 else (args.control or os.environ.get("PATROL_CONTROL", "ros"))
    link = PatrolSimControlLink(
        control=control_spec,
        zones_file=args.zones_file,
        start_ros=use_ros2,
    )

    standalone_rig: Optional[StandalonePatrolRig] = None
    if "drive" not in link.control_parts:
        try:
            standalone_rig = StandalonePatrolRig(world, stage, cfg, carter_prim_path=runtime.carter_prim_path)
        except Exception as exc:
            print(f"[run_patrol_sim] WARNING: StandalonePatrolRig 생략 ({exc})", flush=True)

    follow_cams = None
    active_follow_cam = ""
    if not args.headless:
        fac_bounds = cfg["facility"]["bounds_m"]
        cx_clean = 0.5 * (float(cfg["facility"]["central_wall_x_m"]) + float(fac_bounds["x_max"]))
        al_xy = cfg["enclosures"]["patrol_airlock"]["center_xy"]
        div_y = float(cfg["facility"]["storage_divider_y_m"])
        follow_cams = {
            "clean": _define_overhead_cam(
                stage, "/World/Cameras/PatrolCleanCam", (cx_clean, 0.5 * (div_y + float(fac_bounds["y_max"])), 15.5), (cx_clean, 0.5 * (div_y + float(fac_bounds["y_max"])), 0.8)
            ),
            "airlock": _define_overhead_cam(
                stage, "/World/Cameras/PatrolAirlockCam", (float(al_xy[0]) + 0.1, float(al_xy[1]) + 2.6, 10.5), (float(al_xy[0]), float(al_xy[1]), 0.8)
            ),
            "quarantine": _define_overhead_cam(
                stage, "/World/Cameras/PatrolQuarantineCam", (cx_clean, 0.5 * div_y, 14.5), (cx_clean, 0.5 * div_y, 0.8)
            ),
        }

    world.reset()
    if standalone_rig is not None:
        standalone_rig.initialize_after_reset()
    world.play()

    if not args.headless:
        try:
            from omni.kit.viewport.utility import get_active_viewport

            vp = get_active_viewport()
            if vp is not None:
                if args.carter_view and runtime.carter_cam_path:
                    vp.set_active_camera(runtime.carter_cam_path)
                elif follow_cams is not None:
                    vp.set_active_camera(follow_cams["clean"])
                    active_follow_cam = "clean"
        except Exception:
            pass

    print(
        f"[run_patrol_sim] Ready | zones={args.zones_file} | use_ros2={use_ros2} | "
        f"PATROL_CONTROL={sorted(link.control_parts)}",
        flush=True,
    )

    sim_time = float(ckpt_data["sim_time"]) if ckpt_data else 0.0
    wall_start = time.monotonic()
    last_ckpt_wall = wall_start
    last_xy = ckpt_data["xy"] if ckpt_data else None
    last_yaw = float(ckpt_data["yaw_deg"]) if ckpt_data else 0.0
    try:
        while sim_app.is_running():
            step_out = link.step(runtime, physics_dt, sim_time)
            if step_out.get("xy") is not None:
                last_xy = step_out["xy"]
                if step_out.get("yaw_deg") is not None:
                    last_yaw = float(step_out["yaw_deg"])
            if standalone_rig is not None and world.is_playing():
                dose_val = (step_out.get("dose") or {}).get("dose_msvh", 0.02)
                standalone_rig.step(
                    physics_dt,
                    door_ctrl=door_ctrl,
                    ambient_dose_msvh=float(dose_val),
                    hold=bool(runtime.estop_active or runtime.watchdog_hold),
                )

            if args.patrol_follow_cam and follow_cams is not None:
                xy = step_out.get("xy")
                if xy is not None:
                    al_xy = cfg["enclosures"]["patrol_airlock"]["center_xy"]
                    div_y = float(cfg["facility"]["storage_divider_y_m"])
                    if abs(float(xy[0]) - float(al_xy[0])) < 2.2 and abs(float(xy[1]) - float(al_xy[1])) < 3.4:
                        want_cam = "airlock"
                    elif float(xy[1]) < div_y:
                        want_cam = "quarantine"
                    else:
                        want_cam = "clean"
                    if want_cam != active_follow_cam:
                        try:
                            from omni.kit.viewport.utility import get_active_viewport

                            vp = get_active_viewport()
                            if vp is not None:
                                vp.set_active_camera(follow_cams[want_cam])
                                active_follow_cam = want_cam
                        except Exception:
                            pass

            world.step(render=True)
            sim_time += physics_dt
            now_wall = time.monotonic()
            if ckpt_path is not None and last_xy is not None and (now_wall - last_ckpt_wall) >= 5.0:
                save_patrol_checkpoint(ckpt_path, xy=last_xy, yaw_deg=last_yaw, sim_time=sim_time)
                last_ckpt_wall = now_wall
            if args.duration_sec > 0.0 and (now_wall - wall_start) >= float(args.duration_sec):
                break
    finally:
        if ckpt_path is not None and last_xy is not None:
            save_patrol_checkpoint(ckpt_path, xy=last_xy, yaw_deg=last_yaw, sim_time=sim_time)
        link.close()
        sim_app.close()


if __name__ == "__main__":
    main()
