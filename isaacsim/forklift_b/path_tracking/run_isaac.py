"""Isaac Sim: 빈 바닥(ground plane) 위에 Forklift B 하나만 두고 Pure Pursuit · Stanley 로 기준 궤적을 따라가게 한 뒤 평가합니다.

  ~/isaacsim/python.sh isaacsim/forklift_b/path_tracking/run_isaac.py                # 창을 띄우고 모든 경로 x 두 제어기
  ~/isaacsim/python.sh isaacsim/forklift_b/path_tracking/run_isaac.py --headless     # 화면 없이 평가만 (빠름)
  ~/isaacsim/python.sh isaacsim/forklift_b/path_tracking/run_isaac.py --paths dock_kturn --controllers stanley --keep-open
  ~/isaacsim/python.sh isaacsim/forklift_b/path_tracking/run_isaac.py --headless --methods stanley lqi mpc lqi+g2 lqi+ilc --ilc-iters 6
      (--methods: benchmark.py 의 방법 이름. G2 경로 · 이득 덮어쓰기 · ILC 반복을 함께 씀. 주면 --controllers 대신)

ROS 2 를 source 한 셸이면 앞에 env -u PYTHONPATH -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH 를 붙입니다.

- 경로는 config/tracking.yaml (고정 경로 + 무작위 경로). 바닥 위에 y 방향으로 겹치지 않게 늘어놓고,
  기준 경로(흰색), 웨이포인트 방향(짧은 선), 주행 자취(Pure Pursuit 파랑, Stanley 주황)를 그립니다.
- 주행마다 지게차를 그 경로의 출발 자세(start_offset 만큼 어긋나게)로 옮긴 뒤 같은 제어 루프를 돌립니다.
  조향 = back_wheel_swivel 위치 목표, 구동 = back_wheel_drive 속도 목표 (v / (r cos delta) + 속도 PI),
  리프트는 0 에 고정. 관절 이득은 forklift_b/forklift_rig.py 의 ForkliftRig 와 같습니다.
- 처음에 부호 확인 (전진 명령이면 포크 쪽으로 가는지, + 조향이면 반시계로 도는지) 을 하고 틀리면 멈춥니다.
- 결과: isaacsim/forklift_b/artifacts/path_tracking/isaac_<시각>/ (summary.md · csv · json, 주행별 CSV, plots/*.png).
  기록은 경로 원래 좌표로 되돌려 저장하므로 run_kinematic.py 결과와 바로 비교됩니다.
- 지게차 USD: --usd 로 주거나, scene/assets/robots/nvidia_forklift/ 캐시 (facility/cache_facility_assets.py 로 받음),
  없으면 NVIDIA 에셋 서버.
"""
from __future__ import annotations

import argparse
from datetime import datetime
import math
from pathlib import Path
import sys
import time

FEATURE_DIR = Path(__file__).resolve().parent
ISAACSIM_DIR = FEATURE_DIR.parents[1]
if str(ISAACSIM_DIR) not in sys.path:
    sys.path.append(str(ISAACSIM_DIR))

from forklift_b.forklift_safety import FORKLIFT_USD_REL_PATH  # noqa: E402
from forklift_b.path_tracking.path_gen import trajectories_from_config  # noqa: E402
from forklift_b.path_tracking.trackers import CONTROLLERS, TRACK, make_tracker  # noqa: E402
from forklift_b.path_tracking.benchmark import METHODS, aggregate as bench_aggregate, cfg_for, plot_bars, plot_ilc, table  # noqa: E402
from forklift_b.path_tracking.ilc import ilc_settings, ilc_update  # noqa: E402
from forklift_b.path_tracking.tracking_eval import (  # noqa: E402
    aggregate, compute_errors, evaluation_settings, perturbed_start, plot_overview, plot_path,
    run_episode, series_style, summarize, write_run_csv, write_summary,
)
from forklift_b.path_tracking.vehicle_model import (  # noqa: E402
    DEFAULT_CONFIG, VehicleState, geometry_from_config, load_config, wrap_pi,
)

ARTIFACTS = FEATURE_DIR.parent / "artifacts" / "path_tracking"
FORKLIFT_CACHE = ISAACSIM_DIR / "scene" / "assets" / "robots" / "nvidia_forklift" / FORKLIFT_USD_REL_PATH.lstrip("/")
FORKLIFT_PATH = "/World/ForkliftB"


def parse_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    ap.add_argument("--paths", nargs="+", default=["all"])
    ap.add_argument("--controllers", nargs="+", default=["pure_pursuit", "stanley", "lqi", "mpc"], choices=list(CONTROLLERS))
    ap.add_argument("--methods", nargs="+", default=None, choices=list(METHODS),
                    help="benchmark.py 의 방법 이름 (G2 경로 · ILC 포함). 주면 --controllers 대신")
    ap.add_argument("--ilc-iters", type=int, default=6, help="+ilc 방법의 반복 횟수 (0 = 학습 전 한 번 + 이 횟수)")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--usd", type=str, default="", help="forklift_b.usd 경로 (없으면 캐시 -> 에셋 서버)")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--no-follow", action="store_true", help="창 모드에서 카메라가 지게차를 따라가지 않게")
    ap.add_argument("--keep-open", action="store_true", help="다 돈 뒤 창을 닫지 않음")
    ap.add_argument("--skip-self-check", action="store_true")
    ap.add_argument("--no-plots", action="store_true")
    return ap.parse_args(argv)


def resolve_usd(arg: str) -> str:
    if arg:
        return arg
    if FORKLIFT_CACHE.is_file():
        return str(FORKLIFT_CACHE)
    from isaacsim.storage.native import get_assets_root_path

    root = get_assets_root_path()
    if not root:
        raise RuntimeError(
            f"Forklift B USD 가 없습니다: {FORKLIFT_CACHE}\n"
            "  --usd 로 주거나 ~/isaacsim/python.sh isaacsim/scene/facility/cache_facility_assets.py 로 받으세요")
    return root.rstrip("/") + FORKLIFT_USD_REL_PATH


def layout(trajs, gap: float):
    """경로들을 y 방향으로 겹치지 않게 늘어놓음. (배치된 경로, (dx, dy)) 목록."""
    out = []
    cursor = 0.0
    for t in trajs:
        x0, y0, x1, y1 = t.bounds()
        dx, dy = -x0, cursor - y0
        out.append((t.translated(dx, dy), (dx, dy)))
        cursor += (y1 - y0) + gap
    return out


def main(argv=None) -> int:
    args = parse_args(argv)
    cfg = load_config(args.config)
    geom = geometry_from_config(cfg)
    trajs = trajectories_from_config(cfg, geom.kappa_max, args.paths)
    if args.methods and any(METHODS[m][2] == "g2" for m in args.methods):
        args.g2_trajs = {t.name: t for t in trajectories_from_config(dict(cfg, path_gen=dict(cfg.get("path_gen") or {}, continuity="g2")),
                                                                     geom.kappa_max, args.paths)}
    else:
        args.g2_trajs = {}

    from isaacsim import SimulationApp

    app = SimulationApp({"headless": bool(args.headless), "width": 1600, "height": 900})
    rc = 1
    try:
        rc = run(app, args, cfg, geom, trajs)
    finally:
        app.close()
    return rc


def run(app, args, cfg, geom, trajs) -> int:
    import numpy as np
    from pxr import Gf, UsdGeom, UsdLux, UsdPhysics, Vt
    from isaacsim.core.api import World
    from isaacsim.core.api.materials import PhysicsMaterial
    from isaacsim.core.api.objects import GroundPlane
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.utils.rotations import euler_angles_to_quat, quat_to_euler_angles
    from isaacsim.core.utils.stage import add_reference_to_stage
    from isaacsim.core.utils.types import ArticulationAction

    ic = cfg.get("isaac") or {}
    vc = cfg.get("vehicle") or {}
    ev = evaluation_settings(cfg)
    hz = float(ic.get("physics_hz", 60))
    dt = 1.0 / hz
    gui = not args.headless
    follow = gui and not args.no_follow

    world = World(stage_units_in_meters=1.0, physics_dt=dt, rendering_dt=dt)
    stage = world.stage
    floor_mat = PhysicsMaterial(
        prim_path="/World/PhysicsMaterials/floor",
        static_friction=float(ic.get("ground_static_friction", 0.85)),
        dynamic_friction=float(ic.get("ground_dynamic_friction", 0.75)),
        restitution=0.0,
    )
    GroundPlane(prim_path="/World/GroundPlane", size=600.0, color=np.array([0.40, 0.41, 0.43]), physics_material=floor_mat)
    sun = UsdLux.DistantLight.Define(stage, "/World/Lights/Sun")
    sun.CreateIntensityAttr(2500.0)
    UsdGeom.Xformable(sun.GetPrim()).AddRotateXYZOp().Set(Gf.Vec3f(-40.0, 25.0, 0.0))
    UsdLux.DomeLight.Define(stage, "/World/Lights/Dome").CreateIntensityAttr(700.0)

    # ---- 경로 배치 · 그리기 ----
    placed = layout(trajs, float(ic.get("layout_gap_m", 8.0)))

    def curve(path, xs, ys, z, rgb, width, counts=None):
        c = UsdGeom.BasisCurves.Define(stage, path)
        c.CreateTypeAttr(UsdGeom.Tokens.linear)
        c.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(float(a), float(b), z) for a, b in zip(xs, ys)]))
        c.CreateCurveVertexCountsAttr(Vt.IntArray(counts if counts is not None else [len(xs)]))
        c.CreateWidthsAttr(Vt.FloatArray([width]))
        c.SetWidthsInterpolation(UsdGeom.Tokens.constant)
        c.CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(*rgb)]))
        return c

    def hex_rgb(h):
        return tuple(int(h[i:i + 2], 16) / 255.0 for i in (1, 3, 5))

    for t, _ in placed:
        root = f"/World/Paths/{t.name}"
        curve(f"{root}/reference", t.x[::2], t.y[::2], 0.02, (0.92, 0.92, 0.92), 0.06)
        tick_x, tick_y = [], []
        for wx, wy, wh in t.waypoints:
            tick_x += [wx, wx + 1.0 * math.cos(wh)]
            tick_y += [wy, wy + 1.0 * math.sin(wh)]
        curve(f"{root}/waypoint_heading", tick_x, tick_y, 0.025, (0.15, 0.15, 0.15), 0.10, [2] * len(t.waypoints))

    # ---- 지게차 ----
    usd = resolve_usd(args.usd)
    print(f"[path_tracking] Forklift B USD: {usd}")
    add_reference_to_stage(usd_path=usd, prim_path=FORKLIFT_PATH)
    first = placed[0][0]
    p0 = perturbed_start(first, ev["start_lateral_m"], ev["start_heading_deg"])
    spawn_z = float(vc.get("spawn_z_m", 0.05))

    def pose_for(st: VehicleState):
        ox, oy = geom.ref_to_origin((st.x, st.y), st.heading)
        quat = euler_angles_to_quat(np.array([0.0, 0.0, wrap_pi(st.heading - math.pi)]))
        return np.array([ox, oy, spawn_z]), quat

    pos0, quat0 = pose_for(p0)
    art = world.scene.add(SingleArticulation(prim_path=FORKLIFT_PATH, name="forklift_b", position=pos0, orientation=quat0))
    body = stage.GetPrimAtPath(f"{FORKLIFT_PATH}/body")
    if body and body.IsValid():
        UsdPhysics.MassAPI.Apply(body).CreateMassAttr(float(vc.get("body_mass_kg", 2500.0)))
    world.reset()

    drive_idx = art.get_dof_index("back_wheel_drive")
    steer_idx = art.get_dof_index("back_wheel_swivel")
    lift_idx = art.get_dof_index("lift_joint")
    view = art._articulation_view
    # ForkliftRig.initialize_after_reset 와 같은 이득: 구동 kp 0 (USD 의 kp 5729.6 은 고무줄처럼 바퀴를 잡아당김), 리프트 고정
    view.set_gains(kps=np.array([[0.0]]), kds=np.array([[float(ic.get("drive_kd", 5.0e5))]]), joint_indices=np.array([drive_idx]))
    view.set_gains(kps=np.array([[1.0e6]]), kds=np.array([[1.0e4]]), joint_indices=np.array([lift_idx]))
    view.set_max_efforts(np.array([[2000.0 * 9.81 * 1.25]]), joint_indices=np.array([lift_idx]))
    n_dof = art.num_dof

    from isaacsim.core.utils.viewports import set_camera_view

    class Plant:
        def __init__(self):
            self.i_term = 0.0
            self.last = None
            self.k = 0
            self.on_frame = None

        def state(self) -> VehicleState:
            pos, quat = art.get_world_pose()
            yaw = float(quat_to_euler_angles(quat)[2])
            heading = wrap_pi(yaw + math.pi)
            px, py = geom.origin_to_ref((float(pos[0]), float(pos[1])), heading)
            vel = art.get_linear_velocity()
            v = float(vel[0]) * math.cos(heading) + float(vel[1]) * math.sin(heading)
            steer = float(art.get_joint_positions()[steer_idx])
            self.last = VehicleState(px, py, heading, v, steer)
            return self.last

        def apply(self, v_cmd: float, steer_cmd: float) -> None:
            st = self.last or self.state()
            if abs(v_cmd) < 1e-6:
                wheel = 0.0
                self.i_term = 0.0
            else:
                err = v_cmd - st.v
                self.i_term = max(-0.2, min(0.2, self.i_term + float(ic.get("speed_ki", 0.5)) * err * dt))
                wheel = v_cmd / max(0.3, math.cos(st.steer)) + float(ic.get("speed_kp", 0.3)) * err + self.i_term
            omega = geom.forward_wheel_sign * wheel / geom.wheel_radius_m
            art.apply_action(ArticulationAction(joint_positions=np.array([steer_cmd, 0.0]),
                                                joint_indices=np.array([steer_idx, lift_idx])))
            art.apply_action(ArticulationAction(joint_velocities=np.array([omega]), joint_indices=np.array([drive_idx])))

        def advance(self) -> None:
            world.step(render=gui)
            self.k += 1
            if self.on_frame is not None:
                self.on_frame(self.k)

    plant = Plant()

    def teleport(st: VehicleState, settle_s: float):
        pos, quat = pose_for(st)
        art.set_world_pose(position=pos, orientation=quat)
        art.set_linear_velocity(np.zeros(3))
        art.set_angular_velocity(np.zeros(3))
        art.set_joint_positions(np.zeros(n_dof))
        art.set_joint_velocities(np.zeros(n_dof))
        plant.i_term = 0.0
        for _ in range(max(1, int(settle_s * hz))):
            plant.apply(0.0, 0.0)
            world.step(render=gui)
        if follow:
            set_camera_view(eye=[st.x - 9.0, st.y - 9.0, 8.0], target=[st.x, st.y, 0.5])

    # ---- 부호 확인 ----
    if not args.skip_self_check:
        teleport(VehicleState(-30.0, -20.0, 0.0, 0.0, 0.0), 0.5)
        a = plant.state()
        for _ in range(int(1.5 * hz)):
            plant.state(); plant.apply(0.4, 0.0); plant.advance()
        b = plant.state()
        fwd = (b.x - a.x) * math.cos(a.heading) + (b.y - a.y) * math.sin(a.heading)
        for _ in range(int(2.0 * hz)):
            plant.state(); plant.apply(0.4, 0.4); plant.advance()
        c = plant.state()
        dyaw = wrap_pi(c.heading - b.heading)
        print(f"[path_tracking] 부호 확인: 전진 0.4 m/s x 1.5 s -> 포크 쪽 {fwd:+.3f} m (속도 {b.v:+.3f}), "
              f"조향 +0.4 rad x 2 s -> 방향 {math.degrees(dyaw):+.1f} 도 (기구학 예상 {math.degrees(0.4 * math.tan(0.4) / geom.wheelbase_m * 2.0):+.1f})")
        if fwd < 0.2 or dyaw < math.radians(3.0):
            print("[path_tracking] 부호가 맞지 않아 멈춥니다 (vehicle.forward_wheel_sign 또는 조향 방향 확인)")
            return 2

    # ---- 주행 ----
    stamp = datetime.now()
    out_dir = args.out or ARTIFACTS / f"isaac_{stamp:%Y%m%d_%H%M%S}"
    rows = []
    t_wall0 = time.time()
    sim_total = 0.0
    methods = args.methods or args.controllers
    ilc_cfg = ilc_settings(cfg)
    ilc_curves = {}
    for t_placed, (dx, dy) in placed:
        t_orig = next(t for t in trajs if t.name == t_placed.name)
        runs = {}
        for method in methods:
            if args.methods:
                ctrl, _, cont, use_ilc = METHODS[method]
                mcfg = cfg_for(cfg, method)
            else:
                ctrl, cont, use_ilc, mcfg = method, "g1", False, cfg
            t_ref = t_orig if cont == "g1" else args.g2_trajs[t_orig.name]
            t_run = t_placed if cont == "g1" else t_ref.translated(dx, dy)
            iters = max(0, int(args.ilc_iters)) if use_ilc else 0
            ff = None
            color = hex_rgb(series_style(method)[0])
            for it in range(iters + 1):
                tracker = make_tracker(ctrl, t_run, geom, mcfg)
                tracker.ff = ff
                start = perturbed_start(t_run, ev["start_lateral_m"], ev["start_heading_deg"])
                teleport(start, float(ic.get("settle_s", 0.6)))
                tag = method.replace("+", "_") + (f"_it{it}" if iters else "")
                trail_path = f"/World/Paths/{t_placed.name}/trail_{tag}"
                trail = {"xs": [], "ys": [], "curve": None}

                def on_step(k, st, cmd, trail=trail, trail_path=trail_path, color=color):
                    if k % 6 == 0:
                        trail["xs"].append(st.x); trail["ys"].append(st.y)
                    if gui and k % 30 == 0 and len(trail["xs"]) >= 2:
                        if trail["curve"] is None:
                            trail["curve"] = curve(trail_path, trail["xs"], trail["ys"], 0.035, color, 0.08)
                        else:
                            trail["curve"].GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(a, b, 0.035) for a, b in zip(trail["xs"], trail["ys"])]))
                            trail["curve"].GetCurveVertexCountsAttr().Set(Vt.IntArray([len(trail["xs"])]))
                    if follow and k % 3 == 0:
                        set_camera_view(eye=[st.x - 9.0, st.y - 9.0, 8.0], target=[st.x, st.y, 0.5])

                max_t = ev["timeout_factor"] * t_run.nominal_duration_s() + ev["timeout_extra_s"]
                t0 = time.time()
                log = run_episode(tracker, plant, dt, max_t, on_step=on_step)
                sim_total += float(log["t"][-1])
                if len(trail["xs"]) >= 2 and (it == iters or not gui):
                    if trail["curve"] is None:
                        curve(trail_path, trail["xs"], trail["ys"], 0.035, color, 0.08)
                    else:
                        trail["curve"].GetPointsAttr().Set(Vt.Vec3fArray([Gf.Vec3f(a, b, 0.035) for a, b in zip(trail["xs"], trail["ys"])]))
                        trail["curve"].GetCurveVertexCountsAttr().Set(Vt.IntArray([len(trail["xs"])]))
                if gui and it < iters and trail["curve"] is not None:
                    UsdGeom.Imageable(trail["curve"].GetPrim()).MakeInvisible()
                # 경로 원래 좌표로 되돌려 평가 (CPU 결과와 같은 좌표)
                for kx, ky in (("x", "y"), ("ctrl_x", "ctrl_y"), ("target_x", "target_y")):
                    log[kx] = log[kx] - dx
                    log[ky] = log[ky] - dy
                err = compute_errors(t_ref, log, geom)
                row = summarize(t_ref, log, err, geom, controller=method, settle_m=ev["settle_m"],
                                cte_ok_m=ev["cte_ok_m"], heading_ok_deg=ev["heading_ok_deg"])
                row.update(method=method, scenario="isaac", ilc_iter=it, final=(it == iters), wall_s=round(time.time() - t0, 2))
                rows.append(row)
                if iters:
                    ilc_curves.setdefault(("isaac", method), [[] for _ in range(iters + 1)])[it].append(row["cte_rms_m"] * 100.0)
                    ff = ilc_update(t_ref, log, err, ff, **ilc_cfg)
                if it == iters:
                    runs[method] = {"log": log, "err": err}
                write_run_csv(out_dir / "runs" / f"{t_orig.name}__{tag}.csv", log, err)
                print(f"  {t_orig.name:12s} {method:13s}{'' if not iters else f' it{it}':4s} 완주={row['completed']!s:5s} "
                      f"옆 RMS {row['cte_rms_m']*100:5.2f} cm  최대 {row['cte_max_m']*100:5.1f} cm  방향 RMS {row['heading_rms_deg']:5.2f} 도"
                      f"  구간 끝 옆 {row['seg_end_lat_err_max_m']*100:4.1f} cm / {row['seg_end_heading_err_max_deg']:5.2f} 도"
                      f"  계산 {row['step_ms_mean']:.3f} ms  ({row['time_s']:.1f} s 주행, 벽시계 {row['wall_s']:.1f} s)", flush=True)
        if not args.no_plots:
            plot_path(out_dir / "plots" / f"{t_orig.name}.png", t_orig, runs, geom, title_note="Isaac Sim")
    wall = time.time() - t_wall0
    final = [r for r in rows if r.get("final", True)]
    text = write_summary(out_dir, final, header_note=f"# 경로 추종 평가 (Isaac Sim, 물리 {hz:.0f} Hz, 주행 {sim_total:.0f} s / 벽시계 {wall:.0f} s)")
    aggs = {"isaac": bench_aggregate(rows, methods, "isaac")}
    curves = {k: [float(np.mean(v)) for v in its] for k, its in ilc_curves.items()}
    md = ["", "## 방법별 (경로 평균 · 최대, 마지막 반복)", "", table(aggs["isaac"])]
    if curves:
        n_it = max(len(v) for v in curves.values())
        md += ["", "## ILC 반복별 옆 RMS 평균 (cm)", "", "| 방법 | " + " | ".join(str(i) for i in range(n_it)) + " |", "|" + "---|" * (n_it + 1)]
        md += [f"| {k[1]} | " + " | ".join(f"{x:.2f}" for x in v) + " |" for k, v in curves.items()]
    text += "\n".join(md) + "\n"
    (out_dir / "summary.md").write_text(text, encoding="utf-8")
    import json as _json

    (out_dir / "all_runs.json").write_text(_json.dumps(rows, ensure_ascii=False, indent=1, default=float), encoding="utf-8")
    if not args.no_plots:
        plot_overview(out_dir / "plots" / "overview.png", final, title_note="Isaac Sim")
        for key, label in (("cte_rms_m", "옆 RMS cm"), ("cte_max_m", "옆 최대 cm"), ("seg_end_lat_err_max_m", "구간 끝 옆 cm"),
                           ("heading_rms_deg", "방향 RMS 도"), ("step_ms_mean", "계산 ms (평균)")):
            plot_bars(out_dir / "plots" / f"bench_{key}.png", aggs, methods if args.methods else [m for m in methods], key, label)
        plot_ilc(out_dir / "plots" / "ilc.png", curves)
    print(text)
    for a in aggregate(final):
        print("  ", a)
    print(f"[path_tracking] 결과: {out_dir}")

    if gui:
        xs = [v for t, _ in placed for v in (t.x.min(), t.x.max())]
        ys = [v for t, _ in placed for v in (t.y.min(), t.y.max())]
        cx, cy = 0.5 * (min(xs) + max(xs)), 0.5 * (min(ys) + max(ys))
        span = max(max(xs) - min(xs), max(ys) - min(ys))
        set_camera_view(eye=[cx - 0.6 * span, cy - 0.6 * span, 0.7 * span], target=[cx, cy, 0.0])
        if args.keep_open:
            print("[path_tracking] 창을 닫으면 끝납니다")
            while app.is_running():
                world.step(render=True)
    return 0 if all(r["completed"] for r in rows) else 1


if __name__ == "__main__":
    sys.exit(main())
