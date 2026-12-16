"""Isaac Sim: 반입 라인 맵 (순찰 개편 · 북쪽 4 m 확장 맵) 에서 로봇팔 3 대와 Forklift B 를 빼고 NVIDIA 공식 Forklift C 를 둔 뒤, 목적지 명령을 받을 때마다
지금 자세에서 그곳까지 Hybrid A* 로 경로를 만들어 조향 제어기 + 속도 PID 로 따라갑니다.

  bash isaacsim/forklift_c/goal_nav/goal_nav.sh                                   # 창, 명령을 기다림 (send_goal.py)
  bash isaacsim/forklift_c/goal_nav/goal_nav.sh --goals load_a storage_a1 home    # 처음에 줄 세울 목표 (창을 닫을 때까지 명령도 받음)
  bash isaacsim/forklift_c/goal_nav/goal_nav.sh --headless --goals load_b home    # 창 없이, 줄 세운 목표가 끝나면 종료
  python3 isaacsim/forklift_c/goal_nav/send_goal.py --wait storage_b1             # 다른 터미널에서 명령
  bash isaacsim/forklift_c/goal_nav/goal_nav.sh --ros                             # ROS 2 토픽으로도 (ros_link.py, 액션 노드는 ros2_ws/src/forklift_c)

- 장면: facility/facility_intake_line.usd 를 열고 세션 레이어에서 scene.remove_prims (로봇팔 · Forklift B · 그 자리표시),
  --pallets 에 없는 팔레트, scene.open_doors 의 문짝을 끄고, 라인 behavior script 를 비운 뒤, forklift_c.prim_path 에
  forklift_c.usd 를 참조로 둡니다 (원본 파일은 바꾸지 않음). 바퀴 구동을 force 형으로, 몸체 · 리프트 질량을 덮어씁니다.
- 지도: AMR (Nova Carter Nav2) 지도 + 팔레트 · 스택 · 닫힌 문 + 장면 충돌체. 위치는 정확히 안다고 가정 (루트 자세를 그대로 읽음).
- 조향: 자전거 조향각을 애커먼으로 두 뒷바퀴 rotator 관절에 나눔. 구동: 기준점 속도 (PID) 를 바퀴마다 각속도로
  (forklift_c.drive_wheels: front = 앞바퀴 둘, all = 네 바퀴). forklift_c_model.py 참고.
- 바닥에 1 m 격자, 막힌 칸, 목적지 표시, 계획 경로 (파랑 전진 · 주황 후진) · 차체 외곽 · 자취 (초록) 를 그리고,
  OpenCV 지도 창 (scene/forklift_nav/map_viewer.py) 에도 목적지 · 계획 · 자세를 그립니다.
- 결과: isaacsim/forklift_c/artifacts/goal_nav/isaac_<시각>/ (goal_XX_<목적지>.csv · _plan.png · _speed.png · _map.png, summary.md · json)
"""
from __future__ import annotations

import argparse
from datetime import datetime
import math
from pathlib import Path
import sys
import time

ISAACSIM_DIR = Path(__file__).resolve().parents[2]
if str(ISAACSIM_DIR) not in sys.path:
    sys.path.append(str(ISAACSIM_DIR))

from forklift_c.goal_nav import nav_config as nc  # noqa: E402  (isaacsim/scene 도 sys.path 에 넣음)
from forklift_c.goal_nav.forklift_c_model import (  # noqa: E402
    FRONT_WHEELS, JOINTS, REAR_WHEELS, bicycle_steer_from_joints, origin_from_ref, ref_from_origin, spec_from_config,
    steer_joint_targets, wheel_rates,
)
from forklift_c.goal_nav.goal_navigator import DRIVING, GoalNavigator  # noqa: E402
from forklift_c.goal_nav.ros_link import open_ros  # noqa: E402
from forklift_c.goal_nav.run_cpu import add_common_args, open_server, setup  # noqa: E402
from forklift_c.goal_nav.session import GoalSession  # noqa: E402
from forklift_nav import nav_task as nt  # noqa: E402
from forklift_nav.run_cpu import apply_smooth  # noqa: E402
from forklift_nav.speed_pid import pid_from_config  # noqa: E402
from forklift_nav.viewer_link import ViewerLink  # noqa: E402
from forklift_b.path_tracking.vehicle_model import VehicleState, wrap_pi  # noqa: E402

WHEELS = FRONT_WHEELS + REAR_WHEELS


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(ap)
    ap.add_argument("--headless", action="store_true", help="창 없이. --goals 가 있으면 다 끝난 뒤 종료 (--serve 면 계속 기다림)")
    ap.add_argument("--line-usd", type=Path, default=None, help="열 장면 (기본 config 의 scene.line_usd)")
    ap.add_argument("--forklift-usd", default="", help="forklift_c.usd 경로 또는 URL (없으면 캐시, 그것도 없으면 NVIDIA 에셋 서버)")
    ap.add_argument("--no-stage-obstacles", action="store_true", help="장면 충돌체를 격자에 더하지 않음")
    ap.add_argument("--no-floor-map", action="store_true", help="바닥에 막힌 칸을 그리지 않음")
    ap.add_argument("--no-follow", action="store_true", help="창 모드에서 카메라가 지게차를 따라가지 않게")
    return ap.parse_args(argv)


def forklift_usd(args, cfg) -> str:
    if args.forklift_usd:
        return str(args.forklift_usd)
    fc = cfg.get("forklift_c") or {}
    cache = nc.ROBOT_DIR / str(fc.get("usd_cache", ""))
    if fc.get("usd_cache") and cache.is_file():
        return str(cache)
    return str(fc["usd_url"])


def main(argv=None) -> int:
    args = parse_args(argv)
    zones = nt.load_facility()
    cfg = nc.with_doors(apply_smooth(nc.load_config(args.config), args), zones)
    sc = cfg.get("scene") or {}
    line_usd = args.line_usd or (nc.SCENE_DIR / sc.get("line_usd", "facility/facility_intake_line.usd"))
    if not Path(line_usd).is_file():
        print(f"[goal_nav] 장면이 없습니다: {line_usd}\n"
              "  bash isaacsim/scene/conveyor_diverter/intake_line.sh --rebuild 로 한 번 만들어 두세요 (만든 뒤 창을 닫아도 됩니다)")
        return 2
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": bool(args.headless), "width": 1600, "height": 900})
    rc = 1
    try:
        if args.ros:                                    # 이 확장이 jazzy rclpy 를 올림 (goal_nav.sh --ros 가 환경을 맞춤)
            from isaacsim.core.utils.extensions import enable_extension

            enable_extension("isaacsim.ros2.bridge")
            for _ in range(5):
                app.update()
        rc = run(app, args, cfg, zones, Path(line_usd))
    finally:
        app.close()
    return rc


def open_scene(app, line_usd: Path, cfg: dict, zones: dict, pallets, usd: str):
    import omni.usd
    from pxr import Sdf, Usd, UsdPhysics
    from isaacsim.core.utils.stage import is_stage_loading

    ctx = omni.usd.get_context()
    if not ctx.open_stage(str(line_usd)):
        raise RuntimeError(f"장면을 열지 못했습니다: {line_usd}")
    while is_stage_loading():
        app.update()
    stage = ctx.get_stage()
    sc = cfg.get("scene") or {}
    fc = cfg.get("forklift_c") or {}
    fk_path = str(fc.get("prim_path", "/World/Robots/ForkliftC"))
    removed, missing = [], []

    def deactivate(p):
        prim = stage.GetPrimAtPath(p)
        if prim and prim.IsValid():
            prim.SetActive(False)
            removed.append(p)
        else:
            missing.append(p)

    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for p in sc.get("remove_prims", []):
            deactivate(p)
        for key, p in (sc.get("pallet_prims") or {}).items():
            if key not in pallets:
                deactivate(p)
        for name in sc.get("open_doors") or []:
            g = (zones.get("gates") or {}).get(name) or {}
            if g.get("prim_path"):
                deactivate(str(g["prim_path"]))
        for p in sc.get("scripted_prims", []):
            prim = stage.GetPrimAtPath(p)
            attr = prim.GetAttribute("omni:scripting:scripts") if prim and prim.IsValid() else None
            if attr:
                attr.Set(Sdf.AssetPathArray([]))
        fk = stage.DefinePrim(fk_path, "Xform")
        fk.GetReferences().SetReferences([Sdf.Reference(usd)])
    for _ in range(3):
        app.update()
    while is_stage_loading():
        app.update()
    body = stage.GetPrimAtPath(f"{fk_path}/body")
    if not body or not body.IsValid():
        raise RuntimeError(f"Forklift C USD 를 불러오지 못했습니다: {usd}\n"
                           "  네트워크가 없으면 python3 isaacsim/forklift_c/goal_nav/cache_forklift_c.py 로 먼저 받아 두세요")
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        # 원본 바퀴 구동은 acceleration 형 (왼쪽 앞) 과 force 형이 섞여 있어 force 형으로 맞춤 (이득은 world.reset 뒤 set_gains)
        for key in WHEELS:
            j = stage.GetPrimAtPath(f"{fk_path}/{JOINTS[key]}")
            if j and j.IsValid():
                UsdPhysics.DriveAPI.Apply(j, "angular").CreateTypeAttr().Set("force")
        for link, mass in (fc.get("mass_kg") or {}).items():
            prim = stage.GetPrimAtPath(f"{fk_path}/{link}")
            if prim and prim.IsValid():
                UsdPhysics.MassAPI.Apply(prim).CreateMassAttr().Set(float(mass))
    for _ in range(3):
        app.update()
    print(f"[goal_nav] 장면 {line_usd.name}: 끈 프림 {len(removed)} 개, 없는 프림 {missing or '없음'}, Forklift C USD {usd}")
    return stage, fk_path


def run(app, args, cfg, zones, line_usd: Path) -> int:
    import numpy as np
    from pxr import Gf, UsdGeom, Vt
    from isaacsim.core.api import World
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.rotations import euler_angles_to_quat, quat_to_euler_angles
    from isaacsim.core.utils.types import ArticulationAction
    from isaacsim.core.utils.viewports import set_camera_view
    from forklift_nav.stage_map import collider_boxes

    sc = cfg.get("scene") or {}
    fc = cfg.get("forklift_c") or {}
    draw = cfg.get("draw") or {}
    spec = spec_from_config(cfg)
    hz = float(sc.get("physics_hz", 60))
    dt = 1.0 / hz
    gui = not args.headless
    follow = gui and not args.no_follow
    pallets = nt.parse_pallets(args.pallets)
    usd = forklift_usd(args, cfg)
    stage, fk_path = open_scene(app, line_usd, cfg, zones, pallets, usd)
    world = World(stage_units_in_meters=1.0, physics_dt=dt, rendering_dt=dt)
    art = world.scene.add(SingleArticulation(prim_path=fk_path, name="forklift_c"))
    world.reset()
    idx = {k: art.get_dof_index(name) for k, name in JOINTS.items()}
    view = art._articulation_view
    drive_all = str(fc.get("drive_wheels", "front")).lower() == "all"
    kd = float(fc.get("drive_kd", 2.0e5))
    view.set_gains(kps=np.zeros((1, len(WHEELS))),
                   kds=np.array([[kd if (k in FRONT_WHEELS or drive_all) else 0.0 for k in WHEELS]]),
                   joint_indices=np.array([idx[k] for k in WHEELS]))
    view.set_gains(kps=np.full((1, 2), float(fc.get("steer_kp", 1.0e7))), kds=np.full((1, 2), float(fc.get("steer_kd", 1.0e3))),
                   joint_indices=np.array([idx["steer_left"], idx["steer_right"]]))
    view.set_gains(kps=np.array([[float(fc.get("lift_kp", 1.0e6))]]), kds=np.array([[float(fc.get("lift_kd", 1.0e4))]]),
                   joint_indices=np.array([idx["lift"]]))
    n_dof = art.num_dof
    spawn_z = float((cfg.get("vehicle") or {}).get("spawn_z_m", 0.02))
    print(f"[goal_nav] 관절 {dict((k, int(v)) for k, v in idx.items())}, 구동 {'네 바퀴' if drive_all else '앞바퀴'}")

    boxes = []
    if sc.get("stage_obstacles", True) and not args.no_stage_obstacles:
        boxes = collider_boxes(stage, sc.get("stage_z_range_m", [0.06, 2.6]), sc.get("stage_skip_prefix", [fk_path]))
        print(f"[goal_nav] 장면 충돌체 {len(boxes)} 개를 격자에 더함")
    geom, fp, amr, grid, dests, start = setup(args, cfg, zones, extra_boxes=boxes)
    ctrl = args.controller or str((cfg.get("tracking") or {}).get("controller", "mpc"))

    # ---- 그리기 도구 ----
    def curve(path, pts, z, rgb, width, counts=None):
        c = UsdGeom.BasisCurves.Define(stage, path)
        c.CreateTypeAttr(UsdGeom.Tokens.linear)
        c.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(float(a), float(b), z) for a, b in pts]))
        c.CreateCurveVertexCountsAttr(Vt.IntArray(counts if counts is not None else [len(pts)]))
        c.CreateWidthsAttr(Vt.FloatArray([width]))
        c.SetWidthsInterpolation(UsdGeom.Tokens.constant)
        c.CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(*rgb)]))
        return c

    def set_curve(c, pts, z):
        c.GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(float(a), float(b), z) for a, b in pts]))
        c.GetCurveVertexCountsAttr().Set(Vt.IntArray([len(pts)]))

    def grid_lines(path, x0, y0, x1, y1, step, z, rgb, width):
        pts, counts = [], []
        for x in np.arange(math.ceil(x0 / step) * step, x1 + 1e-6, step):
            pts += [(x, y0), (x, y1)]; counts.append(2)
        for y in np.arange(math.ceil(y0 / step) * step, y1 + 1e-6, step):
            pts += [(x0, y), (x1, y)]; counts.append(2)
        return curve(path, pts, z, rgb, width, counts)

    def floor_cells(path, mask, res, origin, z, rgb):
        pts, counts, ids = [], [], []
        for iy in range(mask.shape[0]):
            row = mask[iy]
            if not row.any():
                continue
            edges = np.flatnonzero(np.diff(np.concatenate([[0], row.astype(np.int8), [0]])))
            for a, b in zip(edges[::2], edges[1::2]):
                x0, x1 = origin[0] + a * res, origin[0] + b * res
                y0, y1 = origin[1] + iy * res, origin[1] + (iy + 1) * res
                k = len(pts)
                pts += [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]
                counts.append(4); ids += [k, k + 1, k + 2, k + 3]
        if not counts:
            return None
        m = UsdGeom.Mesh.Define(stage, path)
        m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(float(a), float(b), z) for a, b in pts]))
        m.CreateFaceVertexCountsAttr(Vt.IntArray(counts))
        m.CreateFaceVertexIndicesAttr(Vt.IntArray(ids))
        m.CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(*rgb)]))
        m.CreateDoubleSidedAttr(True)
        return m

    def rect_pts(pose):
        return [tuple(p) for p in fp.corners(pose[0], pose[1], pose[2], margin=0.0)]

    def arrow_pts(pose, length):
        x, y, th = pose
        tip = (x + length * math.cos(th), y + length * math.sin(th))
        a, b = th + math.radians(150), th - math.radians(150)
        return [(x, y), tip, (tip[0] + 0.35 * math.cos(a), tip[1] + 0.35 * math.sin(a)), tip,
                (tip[0] + 0.35 * math.cos(b), tip[1] + 0.35 * math.sin(b))]

    # ---- 바닥: 격자 · 막힌 칸 · 목적지 ----
    x0, y0, x1, y1 = grid.bounds
    grid_lines("/World/GoalNav/Grid1m", x0, y0, x1, y1, float(draw.get("grid_step_m", 1.0)), 0.012, (0.55, 0.55, 0.55), 0.012)
    if not args.no_floor_map:
        f = max(1, int(round(0.10 / grid.resolution)))
        ny, nx = grid.ny // f * f, grid.nx // f * f

        def pool(a):
            return a[:ny, :nx].reshape(ny // f, f, nx // f, f).any(axis=(1, 3))

        keep = (grid.distance_field() < fp.half_width_eff) & ~grid.occ
        floor_cells("/World/GoalNav/Map/AmrObstacles", pool(amr.occ), grid.resolution * f, grid.origin, 0.008, (0.30, 0.30, 0.30))
        floor_cells("/World/GoalNav/Map/SceneObstacles", pool(grid.occ & ~amr.occ), grid.resolution * f, grid.origin, 0.009, (0.93, 0.27, 0.28))
        floor_cells("/World/GoalNav/Map/KeepOut", pool(keep) & ~pool(grid.occ), grid.resolution * f, grid.origin, 0.007, (0.96, 0.90, 0.55))
    for i, d in enumerate(dests.values()):
        root = f"/World/GoalNav/Destinations/D{i:02d}_{d.name}"
        curve(f"{root}/Arrow", arrow_pts(d.final, 1.2), 0.03, (0.75, 0.16, 0.78), 0.05)
        if d.target_xy is not None:
            h = 0.68
            cx, cy = d.target_xy
            curve(f"{root}/Target", [(cx - h, cy - h), (cx + h, cy - h), (cx + h, cy + h), (cx - h, cy + h), (cx - h, cy - h)],
                  0.02, (0.75, 0.16, 0.78), 0.03)

    # ---- 지게차 ----
    pid = pid_from_config(cfg)

    class Plant:
        """루트 자세를 그대로 읽음 (위치를 안다고 가정). 조향 = 애커먼 위치 목표, 구동 = 기준점 속도 PID -> 바퀴 각속도."""

        def __init__(self):
            self.pid = pid
            self.last = None
            self.q_steer = (0.0, 0.0)
            self.k = 0
            self.rows = []

        def state(self) -> VehicleState:
            pos, quat = art.get_world_pose()
            heading = wrap_pi(float(quat_to_euler_angles(quat)[2]))
            px, py = ref_from_origin(spec, float(pos[0]), float(pos[1]), heading)
            vel = art.get_linear_velocity()
            v = float(vel[0]) * math.cos(heading) + float(vel[1]) * math.sin(heading)
            q = art.get_joint_positions()
            self.q_steer = (float(q[idx["steer_left"]]), float(q[idx["steer_right"]]))
            steer = bicycle_steer_from_joints(spec, *self.q_steer)
            self.last = VehicleState(px, py, heading, v, steer)
            return self.last

        def apply(self, v_ref: float, steer_cmd: float) -> None:
            st = self.last or self.state()
            v_cmd = self.pid.update(v_ref, st.v, 0.0, dt)          # 기준점 P 의 속도 명령 (바퀴마다 나누는 것은 wheel_rates)
            self.rows.append((self.k * dt, v_ref, st.v, v_cmd, self.pid.last["ff"], self.pid.last["p"], self.pid.last["i"],
                              self.pid.last["d"]))
            tl, tr = steer_joint_targets(spec, steer_cmd)
            rates = wheel_rates(spec, v_cmd, st.steer, *self.q_steer)
            art.apply_action(ArticulationAction(joint_positions=np.array([tl, tr, 0.0]),
                                                joint_indices=np.array([idx["steer_left"], idx["steer_right"], idx["lift"]])))
            art.apply_action(ArticulationAction(joint_velocities=np.array([rates[k] for k in WHEELS]),
                                                joint_indices=np.array([idx[k] for k in WHEELS])))

        def advance(self) -> None:
            world.step(render=gui)
            self.k += 1

    plant = Plant()
    ox, oy = origin_from_ref(spec, start[0], start[1], start[2])
    art.set_world_pose(position=np.array([ox, oy, spawn_z]), orientation=euler_angles_to_quat(np.array([0.0, 0.0, start[2]])))
    art.set_linear_velocity(np.zeros(3))
    art.set_angular_velocity(np.zeros(3))
    art.set_joint_positions(np.zeros(n_dof))
    art.set_joint_velocities(np.zeros(n_dof))
    for _ in range(int(0.6 * hz)):
        plant.state(); plant.apply(0.0, 0.0); plant.advance()
    plant.rows.clear()
    if gui:
        set_camera_view(eye=[start[0] - 9.0, start[1] - 9.0, 11.0], target=[start[0], start[1], 0.5])

    # ---- 명령 · 계획 · 추종 ----
    server = open_server(args, cfg)
    ros = open_ros(args, cfg, dests)
    exit_when_done = bool(args.goals) and args.headless and not args.serve and ros is None
    if args.headless and not args.goals and server is None and ros is None:
        print("[goal_nav] --headless 에서는 --goals 나 명령 포트가 있어야 합니다")
        return 2
    nav = GoalNavigator(cfg, grid=grid, amr=amr, footprint=fp, geom=geom, destinations=dests, controller=ctrl, dt=dt, threaded=True)
    vw = cfg.get("viewer") or {}
    viewer = ViewerLink(enabled=bool(vw.get("enabled", True)) and not args.no_viewer)
    out_dir = args.out or nc.ARTIFACTS / f"isaac_{datetime.now():%Y%m%d_%H%M%S}"
    trail = {"pts": [], "curve": None, "root": None, "n": 0}

    def on_planned(ev, prep):
        traj = prep["traj"]
        if trail["root"] is not None and gui:
            UsdGeom.Imageable(stage.GetPrimAtPath(trail["root"])).MakeInvisible()
        root = f"/World/GoalNav/{traj.name}"
        trail.update(pts=[], curve=None, root=root)
        for d, col, nm in ((1, (0.145, 0.49, 0.878), "Forward"), (-1, (0.957, 0.447, 0.188), "Reverse")):
            pts, counts = [], []
            for lo, hi in traj.segment_ranges:
                if int(traj.direction[lo]) == d:
                    seg = list(zip(traj.x[lo:hi + 1:2], traj.y[lo:hi + 1:2]))
                    pts += seg; counts.append(len(seg))
            if counts:
                curve(f"{root}/Plan{nm}", pts, 0.03, col, 0.06, counts)
        fps, counts, next_s = [], [], 0.0
        for i in range(traj.n):
            if traj.s[i] >= next_s:
                fps += rect_pts((traj.x[i], traj.y[i], traj.heading[i])); counts.append(5)
                next_s = traj.s[i] + float(draw.get("footprint_every_m", 1.5))
        curve(f"{root}/Footprints", fps, 0.025, (0.45, 0.45, 0.45), 0.02, counts)
        curve(f"{root}/FinalFootprint", rect_pts(prep["destination"].final), 0.035, (0.75, 0.16, 0.78), 0.04)
        if gui:
            bx0, by0, bx1, by1 = traj.x.min() - 2.0, traj.y.min() - 2.0, traj.x.max() + 2.0, traj.y.max() + 2.0
            cx, cy, span = 0.5 * (bx0 + bx1), 0.5 * (by0 + by1), max(bx1 - bx0, by1 - by0)
            set_camera_view(eye=[cx - 0.35 * span, cy - 0.55 * span, 0.9 * span + 4.0], target=[cx, cy, 0.0])

    def flush_trail():
        if trail["root"] is None or len(trail["pts"]) < 2:
            return
        if trail["curve"] is None:
            trail["curve"] = curve(f"{trail['root']}/Trail", trail["pts"], 0.04, (0.0, 0.72, 0.58), 0.07)
        else:
            set_curve(trail["curve"], trail["pts"], 0.04)

    session = GoalSession(cfg, nav, out_dir=out_dir, viewer=viewer, server=[server, ros], label="Isaac Sim", plots=not args.no_plots,
                          pid_rows=plant.rows, header=f"# Forklift C 목적지 명령 주행 (Isaac Sim, 물리 {hz:.0f} Hz, 제어기 {ctrl})",
                          on_planned=on_planned, on_finished=lambda ev: flush_trail())
    session.pallet_size = float(((zones.get("pallet_zones") or {}).get("pallet_size_m") or [1.36])[0])
    viewer.scene(amr, grid, fp, geom, out_dir, float(vw.get("scale", 1.5)))
    session.send_marks(dests)
    session.queue_goals(args.goals)
    print("[goal_nav] 준비 끝. " + ("줄 세운 목표를 차례로 갑니다" if args.goals else "명령을 기다립니다")
          + (" (창을 닫으면 끝)" if gui else " (Ctrl+C 로 끝)" if not exit_when_done else ""), flush=True)

    t, k, wall0 = 0.0, 0, time.time()
    try:
        while app.is_running():
            session.poll(t)
            st = plant.state()
            out = nav.step(st, t)
            session.handle_events(t)
            session.tick(t)
            session.view(t, st, out)
            if out.state == DRIVING:
                if k % 6 == 0:
                    trail["pts"].append((st.x, st.y))
                if gui and k % 30 == 0:
                    flush_trail()
                if follow and k % 3 == 0:
                    set_camera_view(eye=[st.x - 7.0, st.y - 7.0, 9.0], target=[st.x, st.y, 0.5])
            plant.apply(out.v_cmd, out.steer_cmd)
            plant.advance()
            t += dt
            k += 1
            if exit_when_done and nav.idle:
                break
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
        print(f"[goal_nav] 결과: {out_dir} (시뮬레이션 {t:.0f} s, 벽시계 {time.time() - wall0:.0f} s)")
    return 0 if all(r.get("completed") for r in session.rows) else 1


if __name__ == "__main__":
    sys.exit(main())
