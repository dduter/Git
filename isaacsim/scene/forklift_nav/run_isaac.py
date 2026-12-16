"""Isaac Sim: 반입 라인 맵에서 로봇팔 3 대를 빼고 Forklift B 만 둔 뒤, 무작위 자리에서 팔레트 앞까지 Hybrid A* + 조향 제어기 (Stanley · LQI · MPC, *_dock) + 속도 PID 로 갑니다.

  bash isaacsim/scene/forklift_nav/forklift.sh                       # 창, 팔레트 A · B, 목표 A, 무작위 출발 1 번
  bash isaacsim/scene/forklift_nav/forklift.sh --headless --trials 5 --seed 1
  bash isaacsim/scene/forklift_nav/forklift.sh --pallets b --target b --insert --keep-open
  bash isaacsim/scene/forklift_nav/forklift.sh --headless --trials 5 --seed 1 --controllers stanley lqi   # 같은 출발 자세에서 비교

- 장면: facility/facility_intake_line.usd (intake_line.sh 가 만드는 재생용 USD) 를 열고, 세션 레이어에서
  config 의 scene.remove_prims (ARM #1 · #2 · #3 와 그리퍼 · 장착 조인트) 와 --pallets 에 없는 팔레트를 끄고,
  리프트 충돌 형상을 실제 메시 모양의 볼록 조각으로 바꾸고 (scene.lift_collision_groups, 예전 상자는 끔),
  라인 behavior script 를 비웁니다 (파일은 바꾸지 않음). 컨베이어 · 받침대 · 문 · 팔레트 스택은 그대로 둡니다.
- 지도: AMR (Nova Carter Nav2) 지도 + AMR 지도에 없는 팔레트 · 스택 · 닫힌 문 + 장면 충돌체 (stage_map.py). 위치는 정확히 안다고 가정
  (지게차 루트 자세를 그대로 읽음, 위치 추정 없음).
- 경로: 차체 외곽을 지키는 Hybrid A* (hybrid_astar.py) -> 3 차 Hermite 궤적 (--smooth 면 5 차 G2) -> 조향 제어기 (--controllers, 기본 Stanley) + 속도 PID (구동 바퀴 속도).
  제어기를 둘 이상 주면 주행마다 같은 계획 · 출발 자세로 순서대로 돌리고 (출발 자세로 다시 옮김), 자취를 제어기 색으로 겹쳐 그립니다.
- 바닥에 그림: 1 m 격자 + 계획 경로 둘레 계획 격자 (0.25 m), 막힌 칸 (회색 = AMR 지도, 빨강 = 장면에만 있음,
  옅은 노랑 = 차 폭 때문에 기준점이 갈 수 없음), 계획 경로 (파랑 전진 · 주황 후진), 차체 외곽, 실제 자취 (초록).
- OpenCV 지도 창 (map_viewer.py, 시스템 python3): AMR 지도 위에 지게차 자세 · 방향, 목표, 계획 경로, 자취, 제어기 기준점을 실시간으로.
  끄려면 --no-viewer. 주행이 끝날 때마다 그 그림을 trial_XX_map.png 로 저장합니다.
- 결과: isaacsim/scene/artifacts/forklift_nav/isaac_<시각>/ (trial_XX_plan.png · _speed.png · _map.png · .csv · _pid.csv, summary.md · json)
"""
from __future__ import annotations

import argparse
from datetime import datetime
import math
from pathlib import Path
import sys
import time

FEATURE_DIR = Path(__file__).resolve().parent
if str(FEATURE_DIR.parent) not in sys.path:
    sys.path.append(str(FEATURE_DIR.parent))

from forklift_nav import nav_task as nt  # noqa: E402  (isaacsim/ 도 sys.path 에 넣음)
from forklift_nav.run_cpu import (  # noqa: E402
    add_common_args, apply_smooth, controller_label, controller_names, report_trial, run_tag, viewer_result, write_summary,
)
from forklift_nav.viewer_link import ViewerLink  # noqa: E402
from forklift_nav.speed_pid import pid_from_config  # noqa: E402
from forklift_b.forklift_rig import LIFT_COLLISION_GROUPS, install_lift_collision_shapes  # noqa: E402
from forklift_b.forklift_safety import FORKLIFT_USD_REL_PATH  # noqa: E402
from forklift_b.path_tracking.trackers import make_tracker  # noqa: E402
from forklift_b.path_tracking.tracking_eval import SERIES, run_episode  # noqa: E402
from forklift_b.path_tracking.vehicle_model import VehicleState, wrap_pi  # noqa: E402

FORKLIFT_CACHE = nt.SCENE_DIR / "assets" / "robots" / "nvidia_forklift" / FORKLIFT_USD_REL_PATH.lstrip("/")


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(ap)
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--line-usd", type=Path, default=None, help="열 장면 (기본 config 의 scene.line_usd)")
    ap.add_argument("--forklift-usd", default="", help="forklift_b.usd 경로 (없으면 캐시, 그것도 없으면 장면의 참조 그대로)")
    ap.add_argument("--no-stage-obstacles", action="store_true", help="장면 충돌체를 격자에 더하지 않음 (AMR 지도 + 설정 장애물만)")
    ap.add_argument("--no-floor-map", action="store_true", help="바닥에 막힌 칸을 그리지 않음 (격자 선 · 경로는 그림)")
    ap.add_argument("--no-follow", action="store_true", help="창 모드에서 카메라가 지게차를 따라가지 않게")
    ap.add_argument("--keep-open", action="store_true", help="다 돈 뒤 창을 닫지 않음")
    return ap.parse_args(argv)


def main(argv=None) -> int:
    args = parse_args(argv)
    cfg = apply_smooth(nt.load_config(args.config), args)
    zones = nt.load_facility()
    sc = cfg.get("scene") or {}
    line_usd = args.line_usd or (nt.SCENE_DIR / sc.get("line_usd", "facility/facility_intake_line.usd"))
    if not Path(line_usd).is_file():
        print(f"[forklift_nav] 장면이 없습니다: {line_usd}\n"
              "  bash isaacsim/scene/conveyor_diverter/intake_line.sh --rebuild 로 한 번 만들어 두세요 (만든 뒤 창을 닫아도 됩니다)")
        return 2
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": bool(args.headless), "width": 1600, "height": 900})
    rc = 1
    try:
        rc = run(app, args, cfg, zones, Path(line_usd))
    finally:
        app.close()
    return rc


def open_scene(app, line_usd: Path, cfg: dict, pallets, forklift_usd: str):
    import omni.usd
    from pxr import Sdf, Usd
    from isaacsim.core.utils.stage import is_stage_loading

    ctx = omni.usd.get_context()
    if not ctx.open_stage(str(line_usd)):
        raise RuntimeError(f"장면을 열지 못했습니다: {line_usd}")
    while is_stage_loading():
        app.update()
    stage = ctx.get_stage()
    sc = cfg.get("scene") or {}
    removed, missing = [], []
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        for p in sc.get("remove_prims", []):
            prim = stage.GetPrimAtPath(p)
            if prim and prim.IsValid():
                prim.SetActive(False)
                removed.append(p)
            else:
                missing.append(p)
        for key, p in (sc.get("pallet_prims") or {}).items():
            prim = stage.GetPrimAtPath(p)
            if prim and prim.IsValid() and key not in pallets:
                prim.SetActive(False)
                removed.append(p)
        for p in sc.get("scripted_prims", []):
            prim = stage.GetPrimAtPath(p)
            attr = prim.GetAttribute("omni:scripting:scripts") if prim and prim.IsValid() else None
            if attr:
                attr.Set(Sdf.AssetPathArray([]))
        fk = stage.GetPrimAtPath(sc.get("forklift_path", "/World/Robots/ForkliftB"))
        if not fk or not fk.IsValid():
            raise RuntimeError("장면에 Forklift B 가 없습니다 (scene.forklift_path)")
        usd = forklift_usd or (str(FORKLIFT_CACHE) if FORKLIFT_CACHE.is_file() else "")
        if usd:
            fk.GetReferences().SetReferences([Sdf.Reference(usd)])
        groups = sc.get("lift_collision_groups", list(LIFT_COLLISION_GROUPS))
        hulls = install_lift_collision_shapes(stage, fk.GetPath().pathString, groups)
    if hulls:
        print(f"[forklift_nav] 리프트 충돌 조각 {len(hulls)} 개 ({', '.join(groups)}), 예전 상자 끔")
    else:
        print("[forklift_nav] 경고: 지게차 USD 에 lift/SM_Forklift_OperatorCab_B01_01 이 없어 리프트 충돌 형상을 못 바꿈")
    for _ in range(3):
        app.update()
    while is_stage_loading():
        app.update()
    print(f"[forklift_nav] 장면 {line_usd.name}: 끈 프림 {len(removed)} 개, 없는 프림 {missing or '없음'}, "
          f"지게차 USD {usd or '장면 참조 그대로'}")
    return stage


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
    vc = cfg.get("vehicle") or {}
    ev = cfg.get("evaluation") or {}
    draw = cfg.get("draw") or {}
    pallets = nt.parse_pallets(args.pallets)
    goal = nt.parse_pose(args.goal)
    start_fixed = nt.parse_pose(args.start)
    hz = float(sc.get("physics_hz", 60))
    dt = 1.0 / hz
    gui = not args.headless
    follow = gui and not args.no_follow
    geom = nt.geometry(cfg)

    vw = cfg.get("viewer") or {}
    viewer = ViewerLink(enabled=bool(vw.get("enabled", True)) and not args.no_viewer)
    every = max(1, int(round(hz / float(vw.get("rate_hz", 20)))))
    stage = open_scene(app, line_usd, cfg, pallets, args.forklift_usd)
    world = World(stage_units_in_meters=1.0, physics_dt=dt, rendering_dt=dt)
    fk_path = sc.get("forklift_path", "/World/Robots/ForkliftB")
    art = world.scene.add(SingleArticulation(prim_path=fk_path, name="forklift_b"))
    world.reset()
    drive_idx = art.get_dof_index("back_wheel_drive")
    steer_idx = art.get_dof_index("back_wheel_swivel")
    lift_idx = art.get_dof_index("lift_joint")
    view = art._articulation_view
    # forklift_b/forklift_rig.py 의 ForkliftRig 와 같은 이득 (구동 kp 0, 리프트 고정)
    view.set_gains(kps=np.array([[0.0]]), kds=np.array([[float(vc.get("drive_kd", 5.0e5))]]), joint_indices=np.array([drive_idx]))
    view.set_gains(kps=np.array([[1.0e6]]), kds=np.array([[1.0e4]]), joint_indices=np.array([lift_idx]))
    view.set_max_efforts(np.array([[2000.0 * 9.81 * 1.25]]), joint_indices=np.array([lift_idx]))
    n_dof = art.num_dof
    spawn_z = float(vc.get("spawn_z_m", 0.05))

    # ---- 장면 충돌체 -> 격자 ----
    boxes = []
    if sc.get("stage_obstacles", True) and not args.no_stage_obstacles:
        boxes = collider_boxes(stage, sc.get("stage_z_range_m", [0.06, 2.6]), sc.get("stage_skip_prefix", [fk_path]))
        print(f"[forklift_nav] 장면 충돌체 {len(boxes)} 개를 격자에 더함")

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

    def hex_rgb(h):
        return tuple(int(h[i:i + 2], 16) / 255.0 for i in (1, 3, 5))

    def grid_lines(path, x0, y0, x1, y1, step, z, rgb, width):
        pts, counts = [], []
        for x in np.arange(math.ceil(x0 / step) * step, x1 + 1e-6, step):
            pts += [(x, y0), (x, y1)]; counts.append(2)
        for y in np.arange(math.ceil(y0 / step) * step, y1 + 1e-6, step):
            pts += [(x0, y), (x1, y)]; counts.append(2)
        return curve(path, pts, z, rgb, width, counts)

    def floor_cells(path, mask, res, origin, z, rgb):
        """mask (행 = y) 의 참인 칸을 줄마다 이어 붙인 사각형 Mesh 하나로."""
        pts, counts, idx = [], [], []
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
                counts.append(4); idx += [k, k + 1, k + 2, k + 3]
        if not counts:
            return None
        m = UsdGeom.Mesh.Define(stage, path)
        m.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(float(a), float(b), z) for a, b in pts]))
        m.CreateFaceVertexCountsAttr(Vt.IntArray(counts))
        m.CreateFaceVertexIndicesAttr(Vt.IntArray(idx))
        m.CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(*rgb)]))
        m.CreateDoubleSidedAttr(True)
        return m

    def rect_pts(fp, pose):
        c = fp.corners(pose[0], pose[1], pose[2], margin=0.0)
        return [tuple(p) for p in c]

    def pose_for(st: VehicleState):
        ox, oy = geom.ref_to_origin((st.x, st.y), st.heading)
        quat = euler_angles_to_quat(np.array([0.0, 0.0, wrap_pi(st.heading - math.pi)]))
        return np.array([ox, oy, spawn_z]), quat

    class Plant:
        """루트 자세를 그대로 읽음 (위치를 안다고 가정). 구동 = 속도 PID, 조향 = 위치 목표, 리프트 0."""

        def __init__(self):
            self.pid = pid_from_config(cfg)
            self.last = None
            self.k = 0
            self.rows = []

        def state(self) -> VehicleState:
            pos, quat = art.get_world_pose()
            heading = wrap_pi(float(quat_to_euler_angles(quat)[2]) + math.pi)
            px, py = geom.origin_to_ref((float(pos[0]), float(pos[1])), heading)
            vel = art.get_linear_velocity()
            v = float(vel[0]) * math.cos(heading) + float(vel[1]) * math.sin(heading)
            steer = float(art.get_joint_positions()[steer_idx])
            self.last = VehicleState(px, py, heading, v, steer)
            return self.last

        def apply(self, v_ref: float, steer_cmd: float) -> None:
            st = self.last or self.state()
            wheel = self.pid.update(v_ref, st.v, st.steer, dt)
            self.rows.append((self.k * dt, v_ref, st.v, wheel, self.pid.last["ff"], self.pid.last["p"], self.pid.last["i"], self.pid.last["d"]))
            omega = geom.forward_wheel_sign * wheel / geom.wheel_radius_m
            art.apply_action(ArticulationAction(joint_positions=np.array([steer_cmd, 0.0]),
                                                joint_indices=np.array([steer_idx, lift_idx])))
            art.apply_action(ArticulationAction(joint_velocities=np.array([omega]), joint_indices=np.array([drive_idx])))

        def advance(self) -> None:
            world.step(render=gui)
            self.k += 1

    plant = Plant()

    def teleport(st: VehicleState, settle_s: float):
        pos, quat = pose_for(st)
        art.set_world_pose(position=pos, orientation=quat)
        art.set_linear_velocity(np.zeros(3))
        art.set_angular_velocity(np.zeros(3))
        art.set_joint_positions(np.zeros(n_dof))
        art.set_joint_velocities(np.zeros(n_dof))
        plant.pid.reset()
        for _ in range(max(1, int(settle_s * hz))):
            plant.state(); plant.apply(0.0, 0.0); world.step(render=gui)
        plant.rows.clear()
        plant.k = 0

    # ---- 주행 ----
    out_dir = args.out or nt.ARTIFACTS / f"isaac_{datetime.now():%Y%m%d_%H%M%S}"
    ctrls = controller_names(args, cfg)
    rows = []
    t_wall0 = time.time()
    drawn_map = False
    for k in range(max(1, args.trials)):
        tag = f"trial_{k:02d}"
        seed = None if args.seed is None else args.seed + k
        prep = nt.prepare(cfg, zones, pallets=pallets, target=args.target, goal=goal, start=start_fixed, seed=seed,
                          insert=args.insert, extra_boxes=boxes, name=tag)
        if not drawn_map:
            grid, amr, fp = prep["grid"], prep["amr"], prep["footprint"]
            viewer.scene(amr, grid, fp, geom, out_dir, float(vw.get("scale", 1.5)))
            x0, y0, x1, y1 = grid.bounds
            grid_lines("/World/ForkliftNav/Grid1m", x0, y0, x1, y1, float(draw.get("grid_step_m", 1.0)), 0.012, (0.55, 0.55, 0.55), 0.012)
            if not args.no_floor_map:
                # 0.10 m 칸으로 줄여 그림 (칸 안에 하나라도 막혔으면 막힘)
                f = max(1, int(round(0.10 / grid.resolution)))
                ny, nx = grid.ny // f * f, grid.nx // f * f
                def pool(a):
                    return a[:ny, :nx].reshape(ny // f, f, nx // f, f).any(axis=(1, 3))
                keep = (grid.distance_field() < fp.half_width_eff) & ~grid.occ
                floor_cells("/World/ForkliftNav/Map/AmrObstacles", pool(amr.occ), grid.resolution * f, grid.origin, 0.008, (0.30, 0.30, 0.30))
                floor_cells("/World/ForkliftNav/Map/SceneObstacles", pool(grid.occ & ~amr.occ), grid.resolution * f, grid.origin, 0.009, (0.93, 0.27, 0.28))
                floor_cells("/World/ForkliftNav/Map/KeepOut", pool(keep) & ~pool(grid.occ), grid.resolution * f, grid.origin, 0.007, (0.96, 0.90, 0.55))
            drawn_map = True
        if prep["traj"] is None:
            print(f"[forklift_nav] {tag}: 경로를 못 찾아 건너뜀 ({prep['plan'].reason if prep['plan'] else ''})")
            for ctrl in ctrls:
                rows.append({"trial": tag, "controller": f"{ctrl}+pid", "completed": False,
                             "reason": prep["plan"].reason if prep["plan"] else "no plan"})
            continue
        traj, fp, plan = prep["traj"], prep["footprint"], prep["plan"]
        root = f"/World/ForkliftNav/{tag}"
        # 계획 격자 (경로 둘레 0.25 m)
        bx0, by0 = traj.x.min() - 2.0, traj.y.min() - 2.0
        bx1, by1 = traj.x.max() + 2.0, traj.y.max() + 2.0
        grid_lines(f"{root}/PlanGrid", bx0, by0, bx1, by1, prep["planner"].xy_res_m, 0.014, (0.70, 0.70, 0.70), 0.006)
        for d, col, nm in ((1, "#257de0", "Forward"), (-1, "#f47230", "Reverse")):
            pts, counts = [], []
            for lo, hi in traj.segment_ranges:
                if int(traj.direction[lo]) == d:
                    seg = list(zip(traj.x[lo:hi + 1:2], traj.y[lo:hi + 1:2]))
                    pts += seg; counts.append(len(seg))
            if counts:
                curve(f"{root}/Plan{nm}", pts, 0.03, hex_rgb(col), 0.06, counts)
        fps, counts = [], []
        next_s = 0.0
        for i in range(traj.n):
            if traj.s[i] >= next_s:
                fps += rect_pts(fp, (traj.x[i], traj.y[i], traj.heading[i])); counts.append(5)
                next_s = traj.s[i] + float(draw.get("footprint_every_m", 1.5))
        curve(f"{root}/Footprints", fps, 0.025, (0.45, 0.45, 0.45), 0.02, counts)
        curve(f"{root}/StartFootprint", rect_pts(fp, prep["start"]), 0.035, (0.10, 0.10, 0.10), 0.05)
        if prep["dock"] is not None:
            curve(f"{root}/PreDockFootprint", rect_pts(fp, prep["dock"]["pre_dock"]), 0.035, (0.10, 0.10, 0.10), 0.03)

        for ctrl in ctrls:
            rtag = run_tag(tag, ctrl, len(ctrls))
            viewer.trial(rtag, prep, float(zones["pallet_zones"].get("pallet_size_m", [1.36])[0]), controller=controller_label(ctrl))
            s0 = prep["start"]
            teleport(VehicleState(s0[0], s0[1], s0[2], 0.0, 0.0), 0.6)
            if gui:
                cx, cy = 0.5 * (bx0 + bx1), 0.5 * (by0 + by1)
                span = max(bx1 - bx0, by1 - by0)
                set_camera_view(eye=[cx - 0.35 * span, cy - 0.55 * span, 0.9 * span + 4.0], target=[cx, cy, 0.0])
            trail = {"pts": [], "curve": None}
            trail_path = f"{root}/Trail" if len(ctrls) == 1 else f"{root}/Trail_{ctrl}"
            trail_rgb = (0.0, 0.72, 0.58) if len(ctrls) == 1 else hex_rgb(SERIES.get(ctrl, ("#00b894", ""))[0])

            def on_step(i, st, cmd, trail=trail, trail_path=trail_path, trail_rgb=trail_rgb):
                if i % every == 0:
                    viewer.state(i * dt, st, cmd)
                if i % 6 == 0:
                    trail["pts"].append((st.x, st.y))
                if gui and i % 30 == 0 and len(trail["pts"]) >= 2:
                    if trail["curve"] is None:
                        trail["curve"] = curve(trail_path, trail["pts"], 0.04, trail_rgb, 0.07)
                    else:
                        trail["curve"].GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(a, b, 0.04) for a, b in trail["pts"]]))
                        trail["curve"].GetCurveVertexCountsAttr().Set(Vt.IntArray([len(trail["pts"])]))
                if follow and i % 3 == 0:
                    set_camera_view(eye=[st.x - 7.0, st.y - 7.0, 9.0], target=[st.x, st.y, 0.5])

            tracker = make_tracker(ctrl, traj, geom, cfg)
            max_t = float(ev.get("timeout_factor", 3.0)) * traj.nominal_duration_s() + float(ev.get("timeout_extra_s", 30.0))
            t0 = time.time()
            log = run_episode(tracker, plant, dt, max_t, on_step=on_step)
            if len(trail["pts"]) >= 2:
                if trail["curve"] is None:
                    curve(trail_path, trail["pts"], 0.04, trail_rgb, 0.07)
                else:
                    trail["curve"].GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(a, b, 0.04) for a, b in trail["pts"]]))
                    trail["curve"].GetCurveVertexCountsAttr().Set(Vt.IntArray([len(trail["pts"])]))
            row = report_trial(out_dir, rtag, prep, log, cfg, label="Isaac Sim", pid_rows=list(plant.rows), plots=not args.no_plots,
                               controller=ctrl)
            row["wall_s"] = round(time.time() - t0, 2)
            rows.append(row)
            viewer.end(out_dir / f"{rtag}_map.png", viewer_result(row))
            print(f"  {rtag} {controller_label(ctrl):8s} 완주={row['completed']!s:5s} 계획 {row['plan_length_m']:5.1f} m (전환 {row['plan_switches']}) "
                  f"옆 RMS {row['cte_rms_m'] * 100:4.1f} cm 최대 {row['cte_max_m'] * 100:4.1f} cm  "
                  f"차체 여유 계획 {row['clearance_min_m'] * 100:4.0f} / 실제 {row['actual_clearance_min_m'] * 100:4.0f} cm  "
                  f"진입 옆 {row.get('dock_lateral_err_m', float('nan')) * 100:+.1f} cm 방향 {row.get('dock_heading_err_deg', float('nan')):+.2f} 도"
                  f"  ({row['time_s']:.1f} s 주행, 벽시계 {row['wall_s']:.1f} s)", flush=True)
        if k < max(1, args.trials) - 1 and gui:
            # 다음 주행이 겹쳐 보이지 않게 이번 그림은 숨김
            from pxr import UsdGeom as _G

            _G.Imageable(stage.GetPrimAtPath(root)).MakeInvisible()

    text = write_summary(out_dir, rows, f"# 지게차 단독 주행 (Isaac Sim, 물리 {hz:.0f} Hz, 제어기 {' · '.join(ctrls)}, 팔레트 {args.pallets}, "
                                        f"목표 {args.goal or args.target}, 벽시계 {time.time() - t_wall0:.0f} s)")
    viewer.close()
    print(text)
    print(f"[forklift_nav] 결과: {out_dir}")
    if gui and args.keep_open:
        print("[forklift_nav] 창을 닫으면 끝납니다")
        while app.is_running():
            plant.state(); plant.apply(0.0, plant.last.steer if plant.last else 0.0)
            world.step(render=True)
    return 0 if rows and all(r.get("completed") for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main())
