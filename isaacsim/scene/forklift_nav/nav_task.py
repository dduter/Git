"""지게차 단독 주행 과제: 계획용 격자, 팔레트 진입 자세, 무작위 출발 자세, 계획 경로 -> 추종 궤적.

- 격자 = AMR 지도 (ros2_ws/src/nuclear_fleet_nav/maps/facility.yaml, Nova Carter Nav2 가 쓰는 것) + AMR 지도에 없지만 반입 라인 장면에 있는 것
  (facility_zones.yaml 자리의 팔레트 · 팔레트 스택 · 닫힌 자동문). Isaac 실행에서는 장면 충돌체를 한 번 더 더함 (run_isaac.py).
- 팔레트 진입: 팔레트 자리(pallet_zones.load_a / load_b)의 refill_approach_dir 방향으로 포크를 향함.
    pre_dock  : 포크 끝이 팔레트 앞면에서 standoff_m 떨어진 자세
    approach  : pre_dock 에서 run_in_m 뒤 (A* 의 목표). 여기서 pre_dock 까지는 곧은 진입 (속도 run_in_speed_mps)
    engaged   : --insert 일 때만 (속도 insert_speed_mps). 운전석(cab) 충돌 형상을 넣으면 팔레트 앞면이 운전석 앞면
                insert_clearance_m 앞, 안 넣으면 포크 가운데 = 팔레트 가운데
- 자세는 모두 기준점 P (고정 축 가운데) 와 지게차 방향(포크 쪽, rad) 입니다 (forklift_b/path_tracking 과 같음).
"""
from __future__ import annotations

import math
from pathlib import Path
import sys
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
ISAACSIM_DIR = SCENE_DIR.parent
REPO_DIR = ISAACSIM_DIR.parent
CONFIG = FEATURE_DIR / "config" / "forklift_nav.yaml"
FACILITY_CONFIG = SCENE_DIR / "facility" / "config" / "facility_zones.yaml"
ARTIFACTS = SCENE_DIR / "artifacts" / "forklift_nav"
if str(ISAACSIM_DIR) not in sys.path:
    sys.path.append(str(ISAACSIM_DIR))

from forklift_b.path_tracking.path_gen import FORWARD, REVERSE, SegmentSpec, SpeedLimits, Trajectory, build_trajectory  # noqa: E402
from forklift_b.path_tracking.vehicle_model import ForkliftGeometry, geometry_from_config  # noqa: E402
from forklift_nav.hybrid_astar import Heuristic2D, PlannedPath, PlannerConfig  # noqa: E402
from forklift_nav.occupancy import Footprint, OccupancyGrid, footprint_clearance, footprint_free, load_map_yaml  # noqa: E402

PALLET_KEYS = {"a": "load_a", "b": "load_b"}
APPROACH_DIRS = {"+x": 0.0, "-x": math.pi, "+y": 0.5 * math.pi, "-y": -0.5 * math.pi}


def load_config(path: Optional[Path] = None) -> Dict:
    import yaml

    with open(path or CONFIG, "r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def load_facility(path: Optional[Path] = None) -> Dict:
    import yaml

    with open(path or FACILITY_CONFIG, "r", encoding="utf-8") as fh:
        return yaml.safe_load(fh)


def repo_path(rel: str) -> Path:
    p = Path(rel)
    return p if p.is_absolute() else REPO_DIR / p


def geometry(cfg: Dict) -> ForkliftGeometry:
    return geometry_from_config(cfg)


def footprint_from_config(cfg: Dict) -> Footprint:
    f = cfg.get("footprint") or {}
    base = Footprint()
    return Footprint(**{k: (int(f[k]) if k == "n_discs" else float(f[k])) for k in base.__dataclass_fields__ if k in f})


def planner_config(cfg: Dict, geom: ForkliftGeometry) -> PlannerConfig:
    p = dict(cfg.get("planner") or {})
    ratio = float(p.pop("kappa_ratio", 0.7))
    base = PlannerConfig()
    kw = {}
    for k in base.__dataclass_fields__:
        if k in p:
            v = p[k]
            kw[k] = type(getattr(base, k))(v) if not isinstance(getattr(base, k), bool) else bool(v)
    kw["kappa_max"] = ratio * geom.kappa_max
    return PlannerConfig(**kw)


def speed_limits(cfg: Dict) -> SpeedLimits:
    sp = cfg.get("speed") or {}
    base = SpeedLimits()
    return SpeedLimits(**{k: float(sp.get(k, getattr(base, k))) for k in base.__dataclass_fields__})  # steer_rate_* 는 따로 읽음


def scene_obstacles(cfg: Dict, zones: Dict, pallets: Sequence[str]) -> List[Tuple[str, Tuple[float, float, float, float]]]:
    """AMR 지도에 없지만 반입 라인 장면에 있는 것들 (이름, 축 정렬 상자)."""
    out = []
    pz = zones["pallet_zones"]
    size = float(pz.get("pallet_size_m", [1.36, 1.36])[0])
    h = 0.5 * size
    for key in pallets:
        c = pz[PALLET_KEYS[key]]["center_xy"]
        out.append((f"pallet_{key}", (c[0] - h, c[1] - h, c[0] + h, c[1] + h)))
    extra = cfg.get("extra_obstacles") or {}
    for name in extra.get("pallet_stacks", []):
        c = pz[name]["center_xy"]
        out.append((name, (c[0] - h, c[1] - h, c[0] + h, c[1] + h)))
    wall_t = float(zones["facility"].get("central_wall_thickness_m", 1.0))
    wall_x = float(zones["facility"]["central_wall_x_m"])
    for name in extra.get("closed_doors", []):
        g = zones["gates"][name]
        cx, cy = map(float, g["center_xy"])
        w = float(g["width_m"])
        out.append((name, (wall_x - wall_t / 2.0, cy - w / 2.0, wall_x + wall_t / 2.0, cy + w / 2.0)))
    return out


def planning_grid(cfg: Dict, zones: Dict, pallets: Sequence[str]) -> Tuple[OccupancyGrid, OccupancyGrid, Dict]:
    """(AMR 지도 그대로, 장면 장애물을 더한 계획용 격자, 더한 셀 수)."""
    amr = load_map_yaml(repo_path((cfg.get("map") or {}).get("yaml", "ros2_ws/src/nuclear_fleet_nav/maps/facility.yaml")))
    grid = amr.copy()
    added = {}
    for name, box in scene_obstacles(cfg, zones, pallets):
        added[name] = grid.fill_rect(*box)
    return amr, grid, added


def insert_stop_ahead_m(cfg: Dict, geom: ForkliftGeometry) -> Optional[float]:
    """--insert 끝에서 팔레트 앞면이 기준점 P 앞 몇 m 에 오는지. 운전석(cab) 충돌 형상을 안 넣으면 None.

    Forklift B 는 포크 뿌리 위에 운전석 틀이 있어서 (앞 끝 차체 x -1.13 m) 1.36 m 팔레트를 포크 가운데까지 넣을 수 없습니다."""
    if "cab" not in ((cfg.get("scene") or {}).get("lift_collision_groups") or []):
        return None
    from forklift_b.forklift_rig import load_lift_collision

    front_x = float(load_lift_collision()["summary"]["cab_front_x_m"])          # 차체 x (포크 쪽이 -x)
    return geom.fixed_axle_x_m - front_x + float((cfg.get("dock") or {}).get("insert_clearance_m", 0.03))


def dock_poses(zones: Dict, key: str, geom: ForkliftGeometry, fp: Footprint, cfg: Dict) -> Dict:
    pz = zones["pallet_zones"]
    zone = pz[PALLET_KEYS[key]]
    cx, cy = map(float, zone["center_xy"])
    th = APPROACH_DIRS[str(zone.get("refill_approach_dir", "+y"))]
    hx, hy = math.cos(th), math.sin(th)
    half = 0.5 * float(pz.get("pallet_size_m", [1.36, 1.36])[0])
    dk = cfg.get("dock") or {}
    standoff = float(dk.get("standoff_m", 0.30))
    run_in = float(dk.get("run_in_m", 2.0))
    back = half + standoff + fp.front_m
    pre = (cx - back * hx, cy - back * hy, th)
    app = (pre[0] - run_in * hx, pre[1] - run_in * hy, th)
    ahead = geom.fork_ahead_of_ref_m                                # 포크 가운데 = 팔레트 가운데
    stop = insert_stop_ahead_m(cfg, geom)
    if stop is not None:
        ahead = max(ahead, stop + half)                              # 팔레트 앞면이 운전석 앞면 직전
    eng = (cx - ahead * hx, cy - ahead * hy, th)
    return {"key": key, "pallet_xy": (cx, cy), "heading": th, "approach": app, "pre_dock": pre, "engaged": eng}


def sample_start(grid: OccupancyGrid, fp: Footprint, heur: Heuristic2D, rng: np.random.Generator, goal, *,
                 clearance_m: float = 0.3, min_goal_dist_m: float = 5.0, region=None, tries: int = 20000):
    """목표에 닿을 수 있는 빈 자리에서 무작위 자세 (P, 방향)."""
    x0, y0, x1, y1 = region if region else grid.bounds
    for _ in range(tries):
        x, y = float(rng.uniform(x0, x1)), float(rng.uniform(y0, y1))
        th = float(rng.uniform(-math.pi, math.pi))
        if math.hypot(x - goal[0], y - goal[1]) < min_goal_dist_m:
            continue
        if not heur.reachable(x, y):
            continue
        if footprint_free(grid, fp, x, y, th, extra=clearance_m)[0]:
            return (x, y, th)
    raise RuntimeError("출발 자세를 못 찾았습니다 (region · clearance 를 확인하세요)")


def limit_speed_by_steer_rate(traj: Trajectory, geom: ForkliftGeometry, lim: SpeedLimits, *, frac: float = 0.6,
                              window_m: float = 0.5) -> None:
    """조향각이 빨리 바뀌어야 하는 곳 (원호 조각이 바뀌는 곳) 의 기준 속도를 낮춤.

    기준 조향 delta(s) = atan(L kappa) 가 window_m 동안 바뀌는 양으로 |d delta / ds| 를 어림하고,
    v <= frac x 조향 속도 한계 / |d delta / ds| 로 자른 뒤 가속 · 감속 한계로 다시 이음. 곡률 크기만 보는 speed_profile 이
    모르는 부분 (조향 속도 포화) 을 메움.
    """
    L = geom.wheelbase_m
    rate = frac * geom.steer_rate_rad_s
    for lo, hi in traj.segment_ranges:
        s = traj.s[lo:hi + 1]
        if s.size < 3:
            continue
        delta = np.arctan(L * traj.kappa[lo:hi + 1])
        a = np.searchsorted(s, s - 0.5 * window_m)
        b = np.clip(np.searchsorted(s, s + 0.5 * window_m), 0, s.size - 1)
        span = np.maximum(s[b] - s[a], 1e-3)
        dd = np.abs(delta[b] - delta[a]) / np.maximum(span, 0.5 * window_m)
        v = traj.v_ref[lo:hi + 1]
        v[:] = np.minimum(v, rate / np.maximum(dd, 1e-6))
        for i in range(1, v.size):
            v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2.0 * lim.accel_mps2 * float(s[i] - s[i - 1])))
        v[-1] = 0.0
        for i in range(v.size - 2, -1, -1):
            v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2.0 * lim.decel_mps2 * float(s[i + 1] - s[i])))
        v[:-1] = np.maximum(v[:-1], lim.min_mps)


def cap_speed(traj: Trajectory, i_from: int, v_cap: float, decel: float) -> None:
    """i_from 부터 그 구간 끝까지 속도를 v_cap 이하로, 그 앞은 감속 한계로 미리 줄임."""
    seg = int(traj.segment[i_from])
    lo, hi = traj.segment_ranges[seg]
    v = traj.v_ref
    v[i_from:hi + 1] = np.minimum(v[i_from:hi + 1], v_cap)
    for i in range(i_from - 1, lo - 1, -1):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2.0 * decel * float(traj.s[i + 1] - traj.s[i])))


def trajectory_from_plan(plan: PlannedPath, dock: Optional[Dict], cfg: Dict, *, insert: bool = False,
                         name: str = "nav") -> Tuple[Trajectory, Dict]:
    """계획 경로 (구간별 자세) + 곧은 진입 -> 추종 궤적. 진입 · 끼우기 구간 속도를 낮춤. dock 이 없으면 계획 경로만.

    path_gen.continuity 가 g2 면 노드 사이를 5 차 Hermite 로 이어 곡률이 이어지게 함 (A* 노드 자리는 그대로)."""
    segs = [(d, list(p)) for d, p in plan.segments()]
    last_pose = plan.poses[-1]
    if dock is None:
        tail = []
    else:
        tail = [dock["pre_dock"]] + ([dock["engaged"]] if insert else [])
    if tail and segs and segs[-1][0] == FORWARD:
        segs[-1][1].extend(tail)
    elif tail:
        segs.append((FORWARD, [last_pose] + tail))
    specs = []
    for d, poses in segs:
        clean = [poses[0]]
        for p in poses[1:]:
            if math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) > 0.05:
                clean.append(p)
        if len(clean) >= 2:
            specs.append(SegmentSpec(d, tuple((float(x), float(y), math.degrees(th)) for x, y, th in clean)))
    pg = cfg.get("path_gen") or {}
    lim = speed_limits(cfg)
    traj = build_trajectory(name, specs, lim, ds=float(pg.get("ds_m", 0.05)), tangent_scale=float(pg.get("tangent_scale", 1.0)),
                            continuity=str(pg.get("continuity", "g1")))
    sp = cfg.get("speed") or {}
    limit_speed_by_steer_rate(traj, geometry(cfg), lim, frac=float(sp.get("steer_rate_frac", 0.6)),
                              window_m=float(sp.get("steer_rate_window_m", 0.5)))
    lo, hi = traj.segment_ranges[-1]
    def nearest(pose):
        d2 = (traj.x[lo:hi + 1] - pose[0]) ** 2 + (traj.y[lo:hi + 1] - pose[1]) ** 2
        return lo + int(np.argmin(d2))
    dk = cfg.get("dock") or {}
    i_app = nearest(last_pose)
    if dock is None:
        return traj, {"i_approach": i_app, "i_pre_dock": traj.n - 1, "s_pre_dock": float(traj.s[-1])}
    i_pre = nearest(dock["pre_dock"])
    cap_speed(traj, i_app, float(dk.get("run_in_speed_mps", 0.3)), lim.decel_mps2)
    if insert:
        cap_speed(traj, i_pre, float(dk.get("insert_speed_mps", 0.15)), lim.decel_mps2)
    marks = {"i_approach": i_app, "i_pre_dock": i_pre, "s_pre_dock": float(traj.s[i_pre])}
    return traj, marks


def trajectory_clearance(traj: Trajectory, grid: OccupancyGrid, fp: Footprint, upto: Optional[int] = None) -> np.ndarray:
    n = traj.n if upto is None else int(upto) + 1
    return footprint_clearance(grid, fp, traj.x[:n], traj.y[:n], traj.heading[:n])


def parse_pose(text: Optional[str]) -> Optional[Tuple[float, float, float]]:
    """'x,y,deg' (기준점 P, 지게차 방향 도) -> (x, y, rad)."""
    if not text:
        return None
    parts = [float(v) for v in str(text).replace(" ", "").split(",")]
    if len(parts) != 3:
        raise ValueError(f"자세는 x,y,도 세 값입니다: {text!r}")
    return parts[0], parts[1], math.radians(parts[2])


def parse_pallets(text: str) -> List[str]:
    t = (text or "").strip().lower()
    if t in ("", "none", "no", "0"):
        return []
    out = [c for c in t.replace(",", "") if c in PALLET_KEYS]
    if not out:
        raise ValueError(f"--pallets 는 ab · a · b · none 입니다: {text!r}")
    return sorted(set(out))


def prepare(cfg: Dict, zones: Dict, *, pallets: Sequence[str], target: str = "a", goal=None, start=None,
            seed: Optional[int] = None, insert: bool = False, extra_boxes=None, max_start_tries: int = 8,
            log=print, name: str = "nav") -> Dict:
    """격자 -> 목표 -> 출발 자세 -> Hybrid A* -> 추종 궤적. 출발 자세를 무작위로 뽑았는데 계획이 안 되면 다시 뽑음."""
    from forklift_nav.hybrid_astar import HybridAStar

    geom = geometry(cfg)
    fp = footprint_from_config(cfg)
    amr, grid, added = planning_grid(cfg, zones, pallets)
    if extra_boxes:
        from forklift_nav.occupancy import rasterize_boxes

        added["stage_colliders"] = grid.merge(rasterize_boxes(grid, [b for _, b in extra_boxes]))
    if goal is not None:
        dock = None
        goal_pose = tuple(goal)
    else:
        dock = dock_poses(zones, target, geom, fp, cfg)
        goal_pose = dock["approach"]
    pc = planner_config(cfg, geom)
    planner = HybridAStar(grid, fp, pc)
    heur = planner.heuristic_for(goal_pose)
    sc = cfg.get("start") or {}
    rng = np.random.default_rng(seed)
    tries = 1 if start is not None else max(1, int(max_start_tries))
    plan = None
    st_pose = None
    for k in range(tries):
        if start is not None:
            st_pose = tuple(start)
        else:
            st_pose = sample_start(grid, fp, heur, rng, goal_pose, clearance_m=float(sc.get("clearance_m", 0.3)),
                                   min_goal_dist_m=float(sc.get("min_goal_dist_m", 6.0)), region=sc.get("region"))
        plan = planner.plan(st_pose, goal_pose, heur)
        log(f"[forklift_nav] 출발 ({st_pose[0]:.2f}, {st_pose[1]:.2f}, {math.degrees(st_pose[2]):.0f} 도) -> "
            f"목표 ({goal_pose[0]:.2f}, {goal_pose[1]:.2f}, {math.degrees(goal_pose[2]):.0f} 도): "
            f"{'찾음' if plan.found else '못 찾음 (' + plan.reason + ')'}, 노드 {plan.expansions}, {plan.time_s:.2f} s")
        if plan.found:
            break
    out = {"geom": geom, "footprint": fp, "amr": amr, "grid": grid, "added": added, "dock": dock, "goal": goal_pose,
           "start": st_pose, "plan": plan, "planner": pc, "traj": None, "marks": None, "clearance_min_m": float("nan"),
           "insert": bool(insert)}
    if plan is None or not plan.found:
        return out
    traj, marks = trajectory_from_plan(plan, dock, cfg, insert=insert, name=name)
    clr = trajectory_clearance(traj, grid, fp, upto=marks["i_pre_dock"])
    pg = cfg.get("path_gen") or {}
    continuity = str(pg.get("continuity", "g1"))
    if continuity == "g2":
        # 곡률을 잇느라 A* 노드 사이에서 조금 벗어나므로 차체 여유를 다시 보고, 모자라면 3 차 (g1) 로 되돌림
        cfg_g1 = dict(cfg, path_gen=dict(pg, continuity="g1"))
        traj1, marks1 = trajectory_from_plan(plan, dock, cfg_g1, insert=insert, name=name)
        clr1 = trajectory_clearance(traj1, grid, fp, upto=marks1["i_pre_dock"])
        need = min(float(pg.get("g2_min_clearance_m", 0.10)), float(clr1.min()))
        if float(clr.min()) < need - 1e-6:
            log(f"[forklift_nav] g2 경로의 차체 여유 {clr.min():.3f} m < {need:.3f} m 라 g1 로 되돌림")
            traj, marks, clr, continuity = traj1, marks1, clr1, "g1"
    out.update(traj=traj, marks=marks, clearance_min_m=float(clr.min()), clearance=clr, continuity=continuity)
    return out
