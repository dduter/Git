"""차체 크기를 지키는 A* 경로 계획 (Hybrid A*): 상태 격자 (x, y, 방향) 위의 A*.

- 노드 = 기준점 P 의 자세 (x, y, 방향). 같은 셀 (xy_res_m x xy_res_m, 방향 heading_bins 칸) 에는 비용이 가장 작은 노드 하나만 둠.
- 펼치기 = 곡률 kappa 를 n_curvatures 개 (최대 kappa_ratio x 최대 조향 곡률, 즉 최소 회전 반지름을 지킴), 전진 · 후진으로
  step_m 만큼 가는 호. 호 위 sub_samples 개 자세에서 차체 외곽(원 덮개)이 장애물에 닿으면 버림.
- 비용 = 거리 (후진은 x reverse_cost) + 방향 전환 switch_cost_m + 곡률 · 곡률 변화 벌점.
- 휴리스틱 = 차 폭(+여유)보다 좁은 곳은 막은 2D 격자에서 목표까지의 A*/Dijkstra 거리 (장애물을 돌아가는 거리), 유클리드 거리 중 큰 값.
- 목표 근처(connect_dist_m 안)에서는 3 차 Hermite 곡선으로 목표 자세에 바로 이어 보고 (곡률 · 충돌 검사), 되면 끝.
  안 되면 목표 허용 (goal_tol_m, goal_tol_deg) 안에 든 노드에서 끝.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import heapq
import math
import time
from typing import Dict, List, Optional, Sequence, Tuple

import numpy as np

from forklift_nav.occupancy import Footprint, OccupancyGrid, footprint_free

TWO_PI = 2.0 * math.pi


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


@dataclass(frozen=True)
class PlannerConfig:
    xy_res_m: float = 0.25
    heading_bins: int = 72
    step_m: float = 0.6
    kappa_max: float = 0.54             # 1/m (최소 회전 반지름 1.85 m)
    n_curvatures: int = 5
    allow_reverse: bool = True
    reverse_cost: float = 2.0
    switch_cost_m: float = 6.0
    steer_cost: float = 0.4             # |kappa| x step 당
    steer_change_cost: float = 0.6      # |kappa 변화| 당
    heuristic_weight: float = 1.3
    sub_samples: int = 4
    connect_dist_m: float = 10.0
    connect_every: int = 5
    goal_tol_m: float = 0.30
    goal_tol_deg: float = 6.0
    max_expansions: int = 200000
    max_time_s: float = 60.0


@dataclass
class PlannedPath:
    found: bool
    reason: str
    poses: List[Tuple[float, float, float]] = field(default_factory=list)   # 노드 자세 (P, 방향 rad)
    dirs: List[int] = field(default_factory=list)       # poses[i] 로 들어온 움직임의 방향 (poses[0] 은 0)
    dense: np.ndarray = field(default_factory=lambda: np.zeros((0, 4)))   # (x, y, 방향, dir) 촘촘한 자세 (그리기 · 검사용)
    expansions: int = 0
    time_s: float = 0.0
    cost: float = 0.0
    connected: bool = False             # Hermite 로 목표에 정확히 이었는지

    def segments(self) -> List[Tuple[int, List[Tuple[float, float, float]]]]:
        """방향이 같은 움직임끼리 묶은 (방향, 자세 목록). 자세 목록은 앞 구간 끝 자세에서 시작."""
        out: List[Tuple[int, List[Tuple[float, float, float]]]] = []
        for i in range(1, len(self.poses)):
            d = self.dirs[i]
            if not out or out[-1][0] != d:
                out.append((d, [self.poses[i - 1]]))
            out[-1][1].append(self.poses[i])
        return out

    @property
    def length_m(self) -> float:
        if self.dense.shape[0] < 2:
            return 0.0
        return float(np.sum(np.hypot(np.diff(self.dense[:, 0]), np.diff(self.dense[:, 1]))))

    @property
    def n_switches(self) -> int:
        return max(0, len(self.segments()) - 1)


class Heuristic2D:
    """목표에서 퍼져 나가는 8 방향 Dijkstra 거리 (m). 차 폭보다 좁은 곳은 막음."""

    def __init__(self, grid: OccupancyGrid, res: float, min_clearance: float, goal_xy: Tuple[float, float]):
        x0, y0, x1, y1 = grid.bounds
        self.res = float(res)
        self.origin = (x0, y0)
        nx = int(math.ceil((x1 - x0) / res))
        ny = int(math.ceil((y1 - y0) / res))
        cx = x0 + (np.arange(nx) + 0.5) * res
        cy = y0 + (np.arange(ny) + 0.5) * res
        gx, gy = np.meshgrid(cx, cy)
        self.passable = grid.clearance(gx.ravel(), gy.ravel()).reshape(ny, nx) >= min_clearance
        self.dist = np.full((ny, nx), np.inf)
        gix = min(nx - 1, max(0, int((goal_xy[0] - x0) / res)))
        giy = min(ny - 1, max(0, int((goal_xy[1] - y0) / res)))
        self.dist[giy, gix] = 0.0
        heap = [(0.0, giy, gix)]
        moves = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                 (-1, -1, math.sqrt(2)), (-1, 1, math.sqrt(2)), (1, -1, math.sqrt(2)), (1, 1, math.sqrt(2))]
        dist, passable = self.dist, self.passable
        while heap:
            d, iy, ix = heapq.heappop(heap)
            if d > dist[iy, ix]:
                continue
            for dy, dx, w in moves:
                jy, jx = iy + dy, ix + dx
                if 0 <= jy < ny and 0 <= jx < nx and passable[jy, jx]:
                    nd = d + w * res
                    if nd < dist[jy, jx]:
                        dist[jy, jx] = nd
                        heapq.heappush(heap, (nd, jy, jx))

    def __call__(self, x: float, y: float) -> float:
        ix = int((x - self.origin[0]) / self.res)
        iy = int((y - self.origin[1]) / self.res)
        if 0 <= iy < self.dist.shape[0] and 0 <= ix < self.dist.shape[1]:
            return float(self.dist[iy, ix])
        return math.inf

    def reachable(self, x: float, y: float) -> bool:
        return math.isfinite(self(x, y))


def hermite_poses(p0: Tuple[float, float, float], p1: Tuple[float, float, float], scale: float, ds: float = 0.1):
    """두 자세 (진행 방향 기준) 사이 3 차 Hermite 를 ds 간격 근처로. (xy [n,2], 진행 방향 [n], 곡률 [n])"""
    a = np.array(p0[:2], float)
    b = np.array(p1[:2], float)
    chord = float(np.hypot(*(b - a)))
    m = scale * chord
    t0 = m * np.array([math.cos(p0[2]), math.sin(p0[2])])
    t1 = m * np.array([math.cos(p1[2]), math.sin(p1[2])])
    n = max(8, int(math.ceil(chord / ds)) + 1)
    u = np.linspace(0.0, 1.0, n)[:, None]
    u2, u3 = u * u, u * u * u
    pos = (2 * u3 - 3 * u2 + 1) * a + (u3 - 2 * u2 + u) * t0 + (-2 * u3 + 3 * u2) * b + (u3 - u2) * t1
    d1 = (6 * u2 - 6 * u) * a + (3 * u2 - 4 * u + 1) * t0 + (-6 * u2 + 6 * u) * b + (3 * u2 - 2 * u) * t1
    d2 = (12 * u - 6) * a + (6 * u - 4) * t0 + (-12 * u + 6) * b + (6 * u - 2) * t1
    sp = np.maximum(np.hypot(d1[:, 0], d1[:, 1]), 1e-9)
    yaw = np.arctan2(d1[:, 1], d1[:, 0])
    kappa = (d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / sp ** 3
    return pos, yaw, kappa


class HybridAStar:
    def __init__(self, grid: OccupancyGrid, footprint: Footprint, cfg: PlannerConfig):
        self.grid = grid
        self.fp = footprint
        self.cfg = cfg
        k = np.linspace(-cfg.kappa_max, cfg.kappa_max, max(1, cfg.n_curvatures))
        if cfg.n_curvatures % 2 == 1:
            k[cfg.n_curvatures // 2] = 0.0
        dirs = [1, -1] if cfg.allow_reverse else [1]
        self.prims = [(d, float(kk)) for d in dirs for kk in k]
        fr = (np.arange(cfg.sub_samples) + 1.0) / cfg.sub_samples
        P, F = len(self.prims), fr.size
        self.LX = np.zeros((P, F))
        self.LY = np.zeros((P, F))
        self.DTH = np.zeros((P, F))
        for p, (d, kk) in enumerate(self.prims):
            s = d * cfg.step_m * fr
            if abs(kk) < 1e-9:
                self.LX[p], self.LY[p] = s, 0.0
            else:
                dth = kk * s
                self.LX[p] = np.sin(dth) / kk
                self.LY[p] = (1.0 - np.cos(dth)) / kk
                self.DTH[p] = dth

    def heuristic_for(self, goal: Tuple[float, float, float]) -> Heuristic2D:
        return Heuristic2D(self.grid, self.cfg.xy_res_m, self.fp.half_width_eff, goal[:2])

    def _key(self, x: float, y: float, th: float) -> Tuple[int, int, int]:
        r = self.cfg.xy_res_m
        b = self.cfg.heading_bins
        return (int(math.floor(x / r)), int(math.floor(y / r)), int(math.floor((th % TWO_PI) / TWO_PI * b)) % b)

    def _try_connect(self, x: float, y: float, th: float, goal) -> Optional[np.ndarray]:
        """(x, y, th) 에서 목표 자세까지 전진 Hermite. 되면 (x, y, 방향) 촘촘한 자세 [n, 3]."""
        dx, dy = goal[0] - x, goal[1] - y
        chord = math.hypot(dx, dy)
        if chord < 0.3 or chord > self.cfg.connect_dist_m:
            return None
        ang = math.atan2(dy, dx)
        if math.cos(th - ang) < 0.3 or math.cos(goal[2] - ang) < 0.3:
            return None
        for scale in (1.0, 0.75, 1.3):
            pos, yaw, kappa = hermite_poses((x, y, th), goal, scale)
            if np.max(np.abs(kappa)) > self.cfg.kappa_max * 1.02:
                continue
            if np.all(footprint_free(self.grid, self.fp, pos[:, 0], pos[:, 1], yaw)):
                return np.stack([pos[:, 0], pos[:, 1], yaw], axis=1)
        return None

    def plan(self, start: Tuple[float, float, float], goal: Tuple[float, float, float],
             heuristic: Optional[Heuristic2D] = None) -> PlannedPath:
        t0 = time.time()
        cfg = self.cfg
        if not footprint_free(self.grid, self.fp, start[0], start[1], start[2])[0]:
            return PlannedPath(False, "출발 자세에서 차체가 장애물에 닿음")
        if not footprint_free(self.grid, self.fp, goal[0], goal[1], goal[2])[0]:
            return PlannedPath(False, "목표 자세에서 차체가 장애물에 닿음")
        h2d = heuristic or self.heuristic_for(goal)

        def h(x, y):
            hv = h2d(x, y)
            e = math.hypot(goal[0] - x, goal[1] - y)
            if not math.isfinite(hv):
                hv = 3.0 * e
            return cfg.heuristic_weight * max(hv, e)

        xs, ys, ths, ds, ks, gs, parents, prim_ids = [start[0]], [start[1]], [start[2]], [0], [0.0], [0.0], [-1], [-1]
        best: Dict[Tuple[int, int, int], float] = {self._key(*start): 0.0}
        heap = [(h(start[0], start[1]), 0, 0)]
        counter = 1
        expansions = 0
        tol_th = math.radians(cfg.goal_tol_deg)
        end_node, connect = -1, None
        while heap:
            _, _, i = heapq.heappop(heap)
            x, y, th, g = xs[i], ys[i], ths[i], gs[i]
            if g > best.get(self._key(x, y, th), math.inf) + 1e-9:
                continue
            expansions += 1
            if expansions > cfg.max_expansions or time.time() - t0 > cfg.max_time_s:
                return PlannedPath(False, f"탐색 한도 (노드 {expansions}, {time.time() - t0:.1f} s)", expansions=expansions,
                                   time_s=time.time() - t0)
            dist_goal = math.hypot(goal[0] - x, goal[1] - y)
            if dist_goal <= cfg.connect_dist_m and (expansions % cfg.connect_every == 0 or dist_goal < 2.0):
                connect = self._try_connect(x, y, th, goal)
                if connect is not None:
                    end_node = i
                    break
            if dist_goal <= cfg.goal_tol_m and abs(wrap_pi(th - goal[2])) <= tol_th:
                end_node = i
                break
            c, s = math.cos(th), math.sin(th)
            X = x + c * self.LX - s * self.LY
            Y = y + s * self.LX + c * self.LY
            TH = th + self.DTH
            ok = footprint_free(self.grid, self.fp, X.ravel(), Y.ravel(), TH.ravel()).reshape(X.shape).all(axis=1)
            for p in np.nonzero(ok)[0]:
                d, kk = self.prims[p]
                nx_, ny_, nth = float(X[p, -1]), float(Y[p, -1]), float(wrap_pi(TH[p, -1]))
                cost = g + cfg.step_m * (1.0 if d > 0 else cfg.reverse_cost)
                if ds[i] != 0 and ds[i] != d:
                    cost += cfg.switch_cost_m
                cost += cfg.steer_cost * abs(kk) * cfg.step_m + cfg.steer_change_cost * abs(kk - ks[i])
                key = self._key(nx_, ny_, nth)
                if cost < best.get(key, math.inf) - 1e-9:
                    best[key] = cost
                    xs.append(nx_); ys.append(ny_); ths.append(nth); ds.append(d); ks.append(kk); gs.append(cost)
                    parents.append(i); prim_ids.append(int(p))
                    heapq.heappush(heap, (cost + h(nx_, ny_), counter, len(xs) - 1))
                    counter += 1
        if end_node < 0:
            return PlannedPath(False, "닿을 수 없음 (열린 노드가 다 떨어짐)", expansions=expansions, time_s=time.time() - t0)

        chain = []
        j = end_node
        while j >= 0:
            chain.append(j)
            j = parents[j]
        chain.reverse()
        poses = [(xs[j], ys[j], ths[j]) for j in chain]
        dirs = [ds[j] for j in chain]
        dense = [(xs[chain[0]], ys[chain[0]], ths[chain[0]], 0)]
        fine = np.linspace(0.0, 1.0, 7)[1:]
        for j in chain[1:]:
            par = parents[j]
            d, kk = self.prims[prim_ids[j]]
            s_arr = d * cfg.step_m * fine
            if abs(kk) < 1e-9:
                lx, ly, dth = s_arr, np.zeros_like(s_arr), np.zeros_like(s_arr)
            else:
                dth = kk * s_arr
                lx, ly = np.sin(dth) / kk, (1.0 - np.cos(dth)) / kk
            c, s = math.cos(ths[par]), math.sin(ths[par])
            for a, b_, t in zip(lx, ly, dth):
                dense.append((xs[par] + c * a - s * b_, ys[par] + s * a + c * b_, wrap_pi(ths[par] + t), d))
        cost = gs[end_node]
        if connect is not None:
            step = max(1, int(round(cfg.step_m / max(1e-6, float(np.mean(np.hypot(np.diff(connect[:, 0]), np.diff(connect[:, 1]))))))))
            idx = list(range(step, connect.shape[0] - 1, step)) + [connect.shape[0] - 1]
            for k_i in idx:
                poses.append((float(connect[k_i, 0]), float(connect[k_i, 1]), float(connect[k_i, 2])))
                dirs.append(1)
            for row in connect[1:]:
                dense.append((float(row[0]), float(row[1]), float(row[2]), 1))
            cost += float(np.sum(np.hypot(np.diff(connect[:, 0]), np.diff(connect[:, 1]))))
            if poses and dirs[-1] == 1:
                poses[-1] = (float(goal[0]), float(goal[1]), float(goal[2]))
        return PlannedPath(True, "ok", poses=poses, dirs=dirs, dense=np.array(dense, dtype=float), expansions=expansions,
                           time_s=time.time() - t0, cost=cost, connected=connect is not None)
