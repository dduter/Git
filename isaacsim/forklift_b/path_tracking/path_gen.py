"""기준 궤적 생성: 자세 웨이포인트 (x, y, 지게차 방향) -> 3 차 Hermite 곡선 -> 호 길이 등간격 표본 + 속도 프로파일.

- 경로는 구간(segment)의 목록이고, 구간마다 전진(forward) 또는 후진(reverse) 입니다. 구간 끝에서 멈추고 방향을 바꿉니다.
- 웨이포인트의 각도는 지게차 방향(포크가 향하는 쪽, 도)입니다. 전진 구간은 진행 방향 = 지게차 방향,
  후진 구간은 진행 방향 = 지게차 방향 + 180 도. 그래서 경로를 따라가면 웨이포인트에서 지게차 방향(배향)이 맞춰집니다.
- 이웃 웨이포인트 사이는 양 끝 위치 · 접선을 맞춘 3 차 Hermite 곡선 (접선 크기 = tangent_scale x 현 길이). 웨이포인트에서
  방향은 이어지고 곡률은 끊길 수 있습니다.
- 곡률 kappa 는 진행 방향 기준 (왼쪽으로 돌면 +). 지게차 방향의 변화율은 전진 · 후진 모두 |v| x kappa 입니다.
- 속도: 구간마다 정지에서 출발해 정지로 끝남. 상한 = min(방향별 최고 속도, sqrt(횡가속도 한계 / |kappa|)), 가속 · 감속 한계.

Isaac Sim 없이 numpy 만 씁니다.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

FORWARD = 1
REVERSE = -1
DIRECTIONS = {"forward": FORWARD, "reverse": REVERSE}


def wrap_pi_arr(a):
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi


@dataclass(frozen=True)
class SegmentSpec:
    direction: int                                   # FORWARD / REVERSE
    poses: Tuple[Tuple[float, float, float], ...]    # (x, y, 지게차 방향 deg)


@dataclass(frozen=True)
class SpeedLimits:
    forward_max_mps: float = 1.0
    reverse_max_mps: float = 0.3
    min_mps: float = 0.08
    lateral_accel_mps2: float = 0.30
    accel_mps2: float = 0.30
    decel_mps2: float = 0.40


@dataclass
class Trajectory:
    name: str
    s: np.ndarray            # 처음부터의 호 길이 (m, 구간을 이어서 셈)
    x: np.ndarray            # 기준점 P 의 위치 (m)
    y: np.ndarray
    heading: np.ndarray      # 지게차 방향 (rad)
    travel_yaw: np.ndarray   # 진행 방향 (rad)
    kappa: np.ndarray        # 진행 곡률 (1/m, 왼쪽 +)
    direction: np.ndarray    # +1 / -1
    v_ref: np.ndarray        # 기준 속력 크기 (m/s)
    segment: np.ndarray      # 구간 번호
    segment_ranges: List[Tuple[int, int]]          # 구간마다 [시작, 끝] 표본 번호 (끝 포함)
    waypoints: List[Tuple[float, float, float]] = field(default_factory=list)   # (x, y, heading rad)
    specs: Tuple[SegmentSpec, ...] = ()

    @property
    def length(self) -> float:
        return float(self.s[-1])

    @property
    def n(self) -> int:
        return int(self.s.size)

    def start_pose(self) -> Tuple[float, float, float]:
        return float(self.x[0]), float(self.y[0]), float(self.heading[0])

    def goal_pose(self) -> Tuple[float, float, float]:
        return float(self.x[-1]), float(self.y[-1]), float(self.heading[-1])

    def segment_end_poses(self) -> List[Tuple[float, float, float]]:
        return [(float(self.x[b]), float(self.y[b]), float(self.heading[b])) for _, b in self.segment_ranges]

    def nominal_duration_s(self) -> float:
        ds = np.diff(self.s)
        v = np.maximum(0.5 * (self.v_ref[1:] + self.v_ref[:-1]), 1e-3)
        return float(np.sum(ds / v))

    def bounds(self) -> Tuple[float, float, float, float]:
        return float(self.x.min()), float(self.y.min()), float(self.x.max()), float(self.y.max())

    def translated(self, dx: float, dy: float) -> "Trajectory":
        specs = tuple(SegmentSpec(sp.direction, tuple((px + dx, py + dy, ph) for px, py, ph in sp.poses)) for sp in self.specs)
        return Trajectory(
            name=self.name, s=self.s.copy(), x=self.x + dx, y=self.y + dy, heading=self.heading.copy(),
            travel_yaw=self.travel_yaw.copy(), kappa=self.kappa.copy(), direction=self.direction.copy(),
            v_ref=self.v_ref.copy(), segment=self.segment.copy(), segment_ranges=list(self.segment_ranges),
            waypoints=[(wx + dx, wy + dy, wh) for wx, wy, wh in self.waypoints], specs=specs,
        )


def _hermite_piece(p0, yaw0, p1, yaw1, scale: float, ds: float):
    """두 자세 사이 3 차 Hermite. 촘촘한 표본의 (x, y, 진행 방향, 곡률, 누적 길이) 를 돌려줌."""
    p0 = np.asarray(p0, float)
    p1 = np.asarray(p1, float)
    chord = float(np.hypot(*(p1 - p0)))
    if chord < 1e-6:
        raise ValueError("같은 자리의 웨이포인트가 이웃해 있습니다")
    m = scale * chord
    t0 = m * np.array([math.cos(yaw0), math.sin(yaw0)])
    t1 = m * np.array([math.cos(yaw1), math.sin(yaw1)])
    n = max(64, int(math.ceil(chord / ds * 8)))
    u = np.linspace(0.0, 1.0, n)[:, None]
    u2, u3 = u * u, u * u * u
    pos = (2 * u3 - 3 * u2 + 1) * p0 + (u3 - 2 * u2 + u) * t0 + (-2 * u3 + 3 * u2) * p1 + (u3 - u2) * t1
    d1 = (6 * u2 - 6 * u) * p0 + (3 * u2 - 4 * u + 1) * t0 + (-6 * u2 + 6 * u) * p1 + (3 * u2 - 2 * u) * t1
    d2 = (12 * u - 6) * p0 + (6 * u - 4) * t0 + (-12 * u + 6) * p1 + (6 * u - 2) * t1
    speed = np.hypot(d1[:, 0], d1[:, 1])
    if np.any(speed < 1e-9):
        raise ValueError("Hermite 곡선에 첨점이 생깁니다 (웨이포인트 방향을 확인하세요)")
    yaw = np.unwrap(np.arctan2(d1[:, 1], d1[:, 0]))
    kappa = (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / speed ** 3
    seg_len = np.hypot(np.diff(pos[:, 0]), np.diff(pos[:, 1]))
    cum = np.concatenate([[0.0], np.cumsum(seg_len)])
    return pos, yaw, kappa, cum


def _hermite_end_curvatures(p0, yaw0, p1, yaw1, scale: float) -> Tuple[float, float]:
    """3 차 Hermite 조각 양 끝의 곡률 (G2 조각의 끝 곡률을 정할 때 씀)."""
    p0 = np.asarray(p0, float)
    p1 = np.asarray(p1, float)
    m = scale * float(np.hypot(*(p1 - p0)))
    t0 = m * np.array([math.cos(yaw0), math.sin(yaw0)])
    t1 = m * np.array([math.cos(yaw1), math.sin(yaw1)])
    out = []
    for u, d1 in ((0.0, t0), (1.0, t1)):
        d2 = (12 * u - 6) * p0 + (6 * u - 4) * t0 + (-12 * u + 6) * p1 + (6 * u - 2) * t1
        sp = float(np.hypot(*d1))
        out.append(float((d1[0] * d2[1] - d1[1] * d2[0]) / sp ** 3))
    return out[0], out[1]


def _hermite5_piece(p0, yaw0, k0, p1, yaw1, k1, scale: float, ds: float):
    """두 자세 + 끝 곡률 사이 5 차 Hermite (G2: 위치 · 방향 · 곡률이 끝에서 맞음). _hermite_piece 와 같은 꼴로 돌려줌."""
    p0 = np.asarray(p0, float)
    p1 = np.asarray(p1, float)
    chord = float(np.hypot(*(p1 - p0)))
    if chord < 1e-6:
        raise ValueError("같은 자리의 웨이포인트가 이웃해 있습니다")
    m = scale * chord
    c0, s0, c1, s1 = math.cos(yaw0), math.sin(yaw0), math.cos(yaw1), math.sin(yaw1)
    t0 = m * np.array([c0, s0])
    t1 = m * np.array([c1, s1])
    a0 = k0 * m * m * np.array([-s0, c0])           # 접선 가속 0, 법선 가속 = kappa |P'|²
    a1 = k1 * m * m * np.array([-s1, c1])
    n = max(64, int(math.ceil(chord / ds * 8)))
    u = np.linspace(0.0, 1.0, n)[:, None]
    u2, u3, u4, u5 = u ** 2, u ** 3, u ** 4, u ** 5
    h0 = 1 - 10 * u3 + 15 * u4 - 6 * u5
    h1 = u - 6 * u3 + 8 * u4 - 3 * u5
    h2 = 0.5 * u2 - 1.5 * u3 + 1.5 * u4 - 0.5 * u5
    h3 = 0.5 * u3 - u4 + 0.5 * u5
    h4 = -4 * u3 + 7 * u4 - 3 * u5
    h5 = 10 * u3 - 15 * u4 + 6 * u5
    pos = h0 * p0 + h1 * t0 + h2 * a0 + h3 * a1 + h4 * t1 + h5 * p1
    d_h0 = -30 * u2 + 60 * u3 - 30 * u4
    d_h1 = 1 - 18 * u2 + 32 * u3 - 15 * u4
    d_h2 = u - 4.5 * u2 + 6 * u3 - 2.5 * u4
    d_h3 = 1.5 * u2 - 4 * u3 + 2.5 * u4
    d_h4 = -12 * u2 + 28 * u3 - 15 * u4
    d_h5 = 30 * u2 - 60 * u3 + 30 * u4
    d1 = d_h0 * p0 + d_h1 * t0 + d_h2 * a0 + d_h3 * a1 + d_h4 * t1 + d_h5 * p1
    dd_h0 = -60 * u + 180 * u2 - 120 * u3
    dd_h1 = -36 * u + 96 * u2 - 60 * u3
    dd_h2 = 1 - 9 * u + 18 * u2 - 10 * u3
    dd_h3 = 3 * u - 12 * u2 + 10 * u3
    dd_h4 = -24 * u + 84 * u2 - 60 * u3
    dd_h5 = 60 * u - 180 * u2 + 120 * u3
    d2 = dd_h0 * p0 + dd_h1 * t0 + dd_h2 * a0 + dd_h3 * a1 + dd_h4 * t1 + dd_h5 * p1
    speed = np.hypot(d1[:, 0], d1[:, 1])
    if np.any(speed < 1e-9):
        raise ValueError("Hermite 곡선에 첨점이 생깁니다 (웨이포인트 방향을 확인하세요)")
    yaw = np.unwrap(np.arctan2(d1[:, 1], d1[:, 0]))
    kappa = (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / speed ** 3
    seg_len = np.hypot(np.diff(pos[:, 0]), np.diff(pos[:, 1]))
    cum = np.concatenate([[0.0], np.cumsum(seg_len)])
    return pos, yaw, kappa, cum


def _sample_segment(spec: SegmentSpec, scale: float, ds: float, continuity: str = "g1"):
    """구간 하나를 호 길이 ds 간격으로. (x, y, travel_yaw, kappa) 배열."""
    if len(spec.poses) < 2:
        raise ValueError("구간에는 자세가 둘 이상 있어야 합니다")
    flip = 0.0 if spec.direction == FORWARD else math.pi
    xs, ys, yaws, ks = [], [], [], []
    yaw_offset = None
    pairs = list(zip(spec.poses[:-1], spec.poses[1:]))
    node_k = None
    if continuity == "g2":
        # 웨이포인트 곡률 = 이웃한 3 차 조각 끝 곡률의 평균 (끝 웨이포인트는 한쪽 값). 이 값을 양쪽 5 차 조각이 함께 써서 곡률이 이어짐
        ends = [_hermite_end_curvatures((ax, ay), math.radians(ah) + flip, (bx, by), math.radians(bh) + flip, scale)
                for (ax, ay, ah), (bx, by, bh) in pairs]
        node_k = [ends[0][0]] + [0.5 * (ends[j][1] + ends[j + 1][0]) for j in range(len(ends) - 1)] + [ends[-1][1]]
    elif continuity != "g1":
        raise ValueError(f"continuity 는 g1 · g2 입니다: {continuity!r}")
    for j, ((ax, ay, ah), (bx, by, bh)) in enumerate(pairs):
        y0 = math.radians(ah) + flip
        y1 = math.radians(bh) + flip
        # 웨이포인트 각도가 360 도 넘게 감겨 있어도 짧은 쪽이 아니라 적은 그대로 (loop 의 0 -> 360 같은 경우)
        if node_k is None:
            pos, yaw, kappa, cum = _hermite_piece((ax, ay), y0, (bx, by), y1, scale, ds)
        else:
            pos, yaw, kappa, cum = _hermite5_piece((ax, ay), y0, node_k[j], (bx, by), y1, node_k[j + 1], scale, ds)
        total = float(cum[-1])
        n = max(2, int(round(total / ds)) + 1)
        s_new = np.linspace(0.0, total, n)
        px = np.interp(s_new, cum, pos[:, 0])
        py = np.interp(s_new, cum, pos[:, 1])
        pyaw = np.interp(s_new, cum, yaw)
        pk = np.interp(s_new, cum, kappa)
        if yaw_offset is not None:
            # 앞 조각 끝 방향과 이어지게 2 pi 단위로 맞춤
            pyaw = pyaw + 2.0 * math.pi * round((yaw_offset - pyaw[0]) / (2.0 * math.pi))
        skip = 1 if xs else 0
        xs.append(px[skip:]); ys.append(py[skip:]); yaws.append(pyaw[skip:]); ks.append(pk[skip:])
        yaw_offset = float(pyaw[-1])
    return np.concatenate(xs), np.concatenate(ys), np.concatenate(yaws), np.concatenate(ks)


def speed_profile(kappa: np.ndarray, s: np.ndarray, direction: int, lim: SpeedLimits) -> np.ndarray:
    """구간 하나의 기준 속력 (정지 -> 정지). 끝 표본만 0, 나머지는 min_mps 이상."""
    vmax = lim.forward_max_mps if direction == FORWARD else lim.reverse_max_mps
    v = np.minimum(vmax, np.sqrt(lim.lateral_accel_mps2 / np.maximum(np.abs(kappa), 1e-6)))
    ds = np.diff(s)
    v[0] = min(v[0], lim.min_mps)
    for i in range(1, v.size):
        v[i] = min(v[i], math.sqrt(v[i - 1] ** 2 + 2.0 * lim.accel_mps2 * ds[i - 1]))
    v[-1] = 0.0
    for i in range(v.size - 2, -1, -1):
        v[i] = min(v[i], math.sqrt(v[i + 1] ** 2 + 2.0 * lim.decel_mps2 * ds[i]))
    v[:-1] = np.maximum(v[:-1], lim.min_mps)
    return v


def build_trajectory(name: str, segments: Sequence[SegmentSpec], limits: SpeedLimits, *,
                     ds: float = 0.05, tangent_scale: float = 1.15, continuity: str = "g1") -> Trajectory:
    """구간마다 웨이포인트를 Hermite 로 잇고 호 길이 ds 로 다시 뽑음.

    continuity: "g1" = 3 차 Hermite (위치 · 방향만 이어짐, 웨이포인트에서 곡률이 계단),
                "g2" = 5 차 Hermite (곡률까지 이어짐, 조향이 계단 없이 바뀜).
    """
    xs, ys, hs, tys, ks, dirs, vs, segs, ss = [], [], [], [], [], [], [], [], []
    ranges: List[Tuple[int, int]] = []
    waypoints: List[Tuple[float, float, float]] = []
    s_offset = 0.0
    count = 0
    for k, spec in enumerate(segments):
        x, y, tyaw, kappa = _sample_segment(spec, tangent_scale, ds, continuity)
        seg_s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(x), np.diff(y)))])
        heading = tyaw if spec.direction == FORWARD else tyaw - math.pi
        v = speed_profile(kappa, seg_s, spec.direction, limits)
        xs.append(x); ys.append(y); tys.append(wrap_pi_arr(tyaw)); hs.append(wrap_pi_arr(heading)); ks.append(kappa)
        dirs.append(np.full(x.size, spec.direction, dtype=int)); vs.append(v)
        segs.append(np.full(x.size, k, dtype=int)); ss.append(seg_s + s_offset)
        ranges.append((count, count + x.size - 1))
        count += x.size
        s_offset += float(seg_s[-1])
        for px, py, ph in spec.poses:
            wp = (float(px), float(py), float(wrap_pi_arr(math.radians(ph))))
            if not waypoints or abs(waypoints[-1][0] - wp[0]) > 1e-9 or abs(waypoints[-1][1] - wp[1]) > 1e-9:
                waypoints.append(wp)
    return Trajectory(
        name=name, s=np.concatenate(ss), x=np.concatenate(xs), y=np.concatenate(ys), heading=np.concatenate(hs),
        travel_yaw=np.concatenate(tys), kappa=np.concatenate(ks), direction=np.concatenate(dirs),
        v_ref=np.concatenate(vs), segment=np.concatenate(segs), segment_ranges=ranges, waypoints=waypoints,
        specs=tuple(segments),
    )


def random_forward_specs(rng: np.random.Generator, *, waypoints: int, step_m: Sequence[float],
                         turn_deg: Sequence[float]) -> List[SegmentSpec]:
    """(0, 0, 0 도) 에서 출발하는 전진 경로 하나. 웨이포인트마다 거리 · 방향 변화를 무작위로."""
    x = y = 0.0
    heading = 0.0
    poses = [(0.0, 0.0, 0.0)]
    for _ in range(int(waypoints) - 1):
        step = float(rng.uniform(*step_m))
        turn = math.radians(float(rng.uniform(*turn_deg)))
        mid = heading + 0.5 * turn
        x += step * math.cos(mid)
        y += step * math.sin(mid)
        heading += turn
        poses.append((round(x, 3), round(y, 3), round(math.degrees(heading), 2)))
    return [SegmentSpec(FORWARD, tuple(poses))]


def random_trajectories(count: int, seed: int, *, waypoints: int, step_m, turn_deg, limits: SpeedLimits,
                        kappa_limit: float, ds: float, tangent_scale: float, max_tries: int = 500,
                        continuity: str = "g1") -> List[Trajectory]:
    """곡률이 kappa_limit 를 넘지 않는 무작위 전진 경로 count 개 (같은 seed 면 같은 경로)."""
    rng = np.random.default_rng(int(seed))
    out: List[Trajectory] = []
    tries = 0
    while len(out) < int(count):
        tries += 1
        if tries > max_tries:
            raise RuntimeError(f"곡률 {kappa_limit:.3f} 1/m 안의 무작위 경로를 {max_tries} 번 안에 못 만들었습니다")
        specs = random_forward_specs(rng, waypoints=waypoints, step_m=step_m, turn_deg=turn_deg)
        traj = build_trajectory(f"random_{len(out) + 1}", specs, limits, ds=ds, tangent_scale=tangent_scale)
        if float(np.max(np.abs(traj.kappa))) <= kappa_limit:
            if continuity != "g1":
                # 같은 웨이포인트로 (무작위 경로가 g1 · g2 에서 같은 것이 되게), 곡률 한계는 g1 기준
                traj = build_trajectory(traj.name, specs, limits, ds=ds, tangent_scale=tangent_scale, continuity=continuity)
            out.append(traj)
    return out


def speed_limits_from_config(cfg: Dict) -> SpeedLimits:
    sp = cfg.get("speed", {})
    base = SpeedLimits()
    return SpeedLimits(**{k: float(sp.get(k, getattr(base, k))) for k in base.__dataclass_fields__})


def segments_from_config(entries: Sequence[Dict]) -> List[SegmentSpec]:
    out = []
    for e in entries:
        d = DIRECTIONS[str(e.get("dir", "forward")).lower()]
        out.append(SegmentSpec(d, tuple((float(p[0]), float(p[1]), float(p[2])) for p in e["poses"])))
    return out


def trajectories_from_config(cfg: Dict, kappa_max: float, names: Optional[Sequence[str]] = None) -> List[Trajectory]:
    """설정의 고정 경로(paths) + 무작위 경로(random_paths). names 가 있으면 그 이름만."""
    lim = speed_limits_from_config(cfg)
    pg = cfg.get("path_gen", {})
    ds = float(pg.get("ds_m", 0.05))
    scale = float(pg.get("tangent_scale", 1.15))
    cont = str(pg.get("continuity", "g1"))
    kappa_limit = float(pg.get("kappa_ratio_max", 0.6)) * float(kappa_max)
    out: List[Trajectory] = []
    for name, entries in (cfg.get("paths") or {}).items():
        out.append(build_trajectory(str(name), segments_from_config(entries), lim, ds=ds, tangent_scale=scale, continuity=cont))
    rp = cfg.get("random_paths") or {}
    if int(rp.get("count", 0)) > 0:
        out.extend(random_trajectories(
            int(rp["count"]), int(rp.get("seed", 0)), waypoints=int(rp.get("waypoints", 5)),
            step_m=tuple(rp.get("step_m", (5.0, 9.0))), turn_deg=tuple(rp.get("turn_deg", (-80.0, 80.0))),
            limits=lim, kappa_limit=kappa_limit, ds=ds, tangent_scale=scale, continuity=cont))
    if names and "all" not in names:
        known = {t.name for t in out}
        missing = [n for n in names if n not in known]
        if missing:
            raise KeyError(f"없는 경로: {missing} (있는 것: {sorted(known)})")
        out = [t for t in out if t.name in names]
    return out
