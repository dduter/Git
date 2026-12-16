"""Isaac Sim 없이 (기구학 모델) 같은 명령 · 계획 · 추종: 목적지 명령이 어떻게 계획되고 따라가지는지 빨리 봄.

  python3 isaacsim/forklift_c/goal_nav/run_cpu.py --goals load_a storage_a1 home      # 줄 세운 목표를 차례로, 끝나면 종료
  python3 isaacsim/forklift_c/goal_nav/run_cpu.py --serve                             # 명령을 기다림 (send_goal.py), Ctrl+C 로 끝
  python3 isaacsim/forklift_c/goal_nav/run_cpu.py --goals 30,15,0 --controller lqi    # 자세 목표, 조향 제어기 바꿈
  python3 isaacsim/forklift_c/goal_nav/run_cpu.py --ros                               # ROS 2 토픽으로도 명령을 받음 (jazzy 를 source 한 셸)

격자 = AMR 지도 + 팔레트 · 스택 · 닫힌 문 (장면 충돌체는 Isaac 실행에서만). 기구학 모델에는 바퀴 미끄럼 (kinematic_model.wheel_slip) 이 있음.
결과: isaacsim/forklift_c/artifacts/goal_nav/cpu_<시각>/ (goal_XX_<목적지>.csv · 그림, summary.md · json)
"""
from __future__ import annotations

import argparse
from datetime import datetime
from pathlib import Path
import sys
import time

ISAACSIM_DIR = Path(__file__).resolve().parents[2]
if str(ISAACSIM_DIR) not in sys.path:
    sys.path.append(str(ISAACSIM_DIR))

from forklift_c.goal_nav import nav_config as nc  # noqa: E402  (isaacsim/scene 도 sys.path 에 넣음)
from forklift_c.goal_nav.command_link import CommandServer  # noqa: E402
from forklift_c.goal_nav.destinations import load_destinations  # noqa: E402
from forklift_c.goal_nav.goal_navigator import GoalNavigator  # noqa: E402
from forklift_c.goal_nav.ros_link import open_ros  # noqa: E402
from forklift_c.goal_nav.session import GoalSession  # noqa: E402
from forklift_nav import nav_task as nt  # noqa: E402
from forklift_nav.run_cpu import PidKinematicPlant, apply_smooth  # noqa: E402
from forklift_nav.speed_pid import pid_from_config  # noqa: E402
from forklift_nav.viewer_link import ViewerLink  # noqa: E402
from forklift_b.path_tracking.trackers import CONTROLLERS  # noqa: E402
from forklift_b.path_tracking.vehicle_model import KinematicForklift, VehicleState  # noqa: E402


def add_common_args(ap: argparse.ArgumentParser) -> None:
    ap.add_argument("--config", type=Path, default=nc.CONFIG)
    ap.add_argument("--goals", nargs="*", default=[], help="처음에 줄 세울 목표: 목적지 이름 또는 x,y,도 (차례로)")
    ap.add_argument("--start", default="", help="시작 자세 x,y,도 (기준점 P, 없으면 config 의 start_pose)")
    ap.add_argument("--pallets", default="ab", help="적재 자리 팔레트: ab · a · b · none (기본 ab)")
    ap.add_argument("--controller", choices=list(CONTROLLERS), default=None, help="조향 제어기 (기본 config 의 tracking.controller)")
    ap.add_argument("--smooth", action="store_true", help="곡률이 이어지는 5 차 (G2) 궤적")
    ap.add_argument("--serve", action="store_true", help="명령을 받음 (--goals 가 다 끝나도 계속 기다림)")
    ap.add_argument("--port", type=int, default=None, help="명령 포트 (기본 config 의 command.port)")
    ap.add_argument("--no-server", action="store_true", help="명령 포트를 열지 않음")
    ap.add_argument("--ros", action="store_true",
                    help="ROS 2 토픽으로도 명령을 받고 진행 상황 · 상태를 냄 (ros_link.py, 계속 기다림). "
                         "액션 노드: ros2 launch nuclear_forklift_goal_nav goal_nav.launch.py")
    ap.add_argument("--ros-namespace", default="", help="ROS 2 토픽 이름 앞부분 (기본 config 의 ros.namespace)")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--no-plots", action="store_true")
    ap.add_argument("--no-viewer", action="store_true", help="OpenCV 지도 창을 띄우지 않음")


def setup(args, cfg, zones, extra_boxes=None, log=print):
    """격자 · 목적지 · 기하. Isaac 실행은 장면 충돌체 상자 (extra_boxes) 를 더 넣음."""
    geom = nt.geometry(cfg)
    fp = nt.footprint_from_config(cfg)
    pallets = nt.parse_pallets(args.pallets)
    amr, grid, added = nt.planning_grid(cfg, zones, pallets)
    if extra_boxes:
        from forklift_nav.occupancy import rasterize_boxes

        added["stage_colliders"] = grid.merge(rasterize_boxes(grid, [b for _, b in extra_boxes]))
    dests = load_destinations(cfg, zones, fork_ahead_m=geom.fork_ahead_of_ref_m, front_m=fp.front_m)
    start = nt.parse_pose(args.start)
    if start is None:
        s = cfg.get("start_pose") or [19.2, 10.2, 90.0]
        start = nt.parse_pose(",".join(str(v) for v in s))
    log(f"[goal_nav] Forklift C: 축간거리 {geom.wheelbase_m:.3f} m, 조향 한계 {geom.steer_limit_rad:.3f} rad "
        f"(최소 회전 반지름 {1.0 / geom.kappa_max:.2f} m), 외곽 앞 {fp.front_m:.2f} / 뒤 {fp.rear_m:.2f} / 반폭 {fp.half_width_m:.2f} m "
        f"+ 여유 {fp.margin_m:.2f} m")
    log(f"[goal_nav] 격자에 더한 장애물: {', '.join(f'{k} {v}' for k, v in added.items()) or '없음'}; "
        f"닫힌 문 {cfg['extra_obstacles'].get('closed_doors') or '없음'}")
    log(f"[goal_nav] 목적지 {len(dests)} 개: {', '.join(dests)}")
    return geom, fp, amr, grid, dests, start


def open_server(args, cfg, log=print):
    if args.no_server:
        return None
    c = cfg.get("command") or {}
    host, port = str(c.get("host", "127.0.0.1")), int(args.port or c.get("port", 47820))
    try:
        srv = CommandServer(host, port, log=log)
    except OSError as e:
        log(f"[goal_nav] 명령 포트 {host}:{port} 를 열지 못했습니다 ({e}). --port 로 바꾸거나 --no-server")
        raise SystemExit(2)
    log(f"[goal_nav] 명령: python3 isaacsim/forklift_c/goal_nav/send_goal.py --port {port} <목적지>  (또는 nc {host} {port})")
    return srv


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(ap)
    ap.add_argument("--dt", type=float, default=1.0 / 60.0)
    ap.add_argument("--speed", type=float, default=None, help="실제 시간의 몇 배로 (기본: 창 · 명령이 있으면 viewer.cpu_speed, 없으면 최대)")
    ap.add_argument("--max-time", type=float, default=3600.0, help="(--serve 가 아닐 때) 시뮬레이션 시간 상한 s")
    args = ap.parse_args(argv)
    zones = nt.load_facility()
    cfg = nc.with_doors(apply_smooth(nc.load_config(args.config), args), zones)
    geom, fp, amr, grid, dests, start = setup(args, cfg, zones)
    ctrl = args.controller or str((cfg.get("tracking") or {}).get("controller", "mpc"))
    dt = float(args.dt)
    km = cfg.get("kinematic_model") or {}
    model = KinematicForklift(geom, VehicleState(start[0], start[1], start[2], 0.0, 0.0),
                              steer_tau_s=float(km.get("steer_time_constant_s", 0.08)),
                              speed_tau_s=float(km.get("speed_time_constant_s", 0.25)))
    plant = PidKinematicPlant(model, dt, pid_from_config(cfg), slip=float(km.get("wheel_slip", 0.0)))
    server = open_server(args, cfg) if (args.serve or not args.goals) and not args.no_server else None
    ros = open_ros(args, cfg, dests)
    serve = bool(args.serve or ros is not None or (server is not None and not args.goals))
    nav = GoalNavigator(cfg, grid=grid, amr=amr, footprint=fp, geom=geom, destinations=dests, controller=ctrl, dt=dt,
                        threaded=serve)
    vw = cfg.get("viewer") or {}
    viewer = ViewerLink(enabled=bool(vw.get("enabled", True)) and not args.no_viewer)
    out_dir = args.out or nc.ARTIFACTS / f"cpu_{datetime.now():%Y%m%d_%H%M%S}"
    session = GoalSession(cfg, nav, out_dir=out_dir, viewer=viewer, server=[server, ros], label="기구학 모델", plots=not args.no_plots,
                          pid_rows=plant.rows, header=f"# Forklift C 목적지 명령 주행 (기구학 모델, 제어기 {ctrl})")
    viewer.scene(amr, grid, fp, geom, out_dir, float(vw.get("scale", 1.5)))
    session.send_marks(dests)
    session.queue_goals(args.goals)
    speed = args.speed if args.speed is not None else (float(vw.get("cpu_speed", 3.0)) if (viewer.active or serve) else 0.0)
    t, wall0 = 0.0, time.time()
    try:
        while True:
            session.poll(t)
            st = plant.state()
            out = nav.step(st, t)
            session.handle_events(t)
            session.tick(t)
            session.view(t, st, out)
            plant.apply(out.v_cmd, out.steer_cmd)
            plant.advance()
            t += dt
            if not serve and nav.idle:
                break
            if not serve and t > args.max_time:
                print(f"[goal_nav] 시뮬레이션 시간 상한 {args.max_time:.0f} s")
                break
            if speed > 0:
                lag = t / speed - (time.time() - wall0)
                if lag > 0:
                    time.sleep(min(lag, 0.05))
    except KeyboardInterrupt:
        print("[goal_nav] 멈춤 (Ctrl+C)")
    finally:
        nav.close()
        if server is not None:
            server.close()
        if ros is not None:
            ros.close()
        viewer.close()
    if session.rows:
        print(session.write_summary())
        print(f"[goal_nav] 결과: {out_dir}")
    return 0 if session.rows and all(r.get("completed") for r in session.rows) else (0 if serve else 1)


if __name__ == "__main__":
    sys.exit(main())
