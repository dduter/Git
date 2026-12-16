#!/usr/bin/env python3
"""Forklift B 리프트 링크 충돌 형상 생성기: 원본 메시를 실제 모양대로 볼록 조각으로 나눠 JSON 으로 적습니다.

  isaacsim/scene/.venv/bin/python isaacsim/forklift_b/lift_collision/build_lift_collision.py --usd <forklift_b.usd>
  python3 isaacsim/forklift_b/lift_collision/build_lift_collision.py --preview-only      # 미리보기 PNG 만 다시 그림

입력    NVIDIA ForkliftB (forklift_b.usd) 의 lift/SM_Forklift_OperatorCab_B01_01
        (원본이 리프트 링크 충돌에 쓰던 메시: 포크 두 개, 캐리지 · 등받이, 포크 뿌리 위 운전석 틀)
        --usd 를 안 주면 scene/assets/robots/nvidia_forklift/ 의 사본 (facility/cache_facility_assets.py 로 받음)
출력    forklift_b/assets/lift_collision/lift_collision.json   lift 링크 좌표의 볼록 껍질 (꼭짓점 · 삼각형 면 · 묶음)
        forklift_b/assets/lift_collision/preview.png           옆 · 위 · 앞에서 본 조각 (matplotlib 이 있을 때)
쓰는 곳 forklift_b/forklift_rig.install_lift_collision_shapes (v5 반입 라인 USD, 시설 실행, scene/forklift_nav)

나누는 방법
  1. 메시를 붙어 있는 부품(연결 성분)으로 나눕니다. 가장 긴 변이 6 cm 보다 작은 부품(볼트 · 단추)은 빼고,
     볼록 껍질이 3 L 보다 작은 부품(손잡이 · 레버 · 핸들)은 껍질 하나로 둡니다.
  2. 부품마다 표면을 4 mm 간격으로 뽑고 1 cm 복셀로 채웁니다 (닫힌 부품은 속까지).
  3. 볼록 껍질 표면이 실제 재료에서 1.5 cm 넘게 떨어지면(오목하면) 축에 수직인 면으로 자릅니다.
     자를 자리 후보는 단면의 재료 양이 크게 바뀌는 곳(기둥 · 판 · 포크 꺾임의 가장자리)과 가운데이고, 한 면 또는
     두 면(가운데를 덜어 냄)으로 자른 뒤 떨어진 덩어리는 따로 셉니다. 껍질 부피 합이 가장 작은 자르기를 고릅니다.
  4. 다 자른 뒤 이웃 조각을 합쳐도 1.5 cm 안이면 합치고, 12 cm 보다 작은 조각은 3.5 cm 까지 이웃(붙어 있는 다른
     부품 포함)에 합칩니다. 남은 4 cm 미만 부스러기와 다른 조각 안에 다 들어가는 조각은 뺍니다.
     잘라도 오목함이 줄지 않는 조각(메시에 틈이 있어 속이 비어 보이는 닫힌 부품)은 더 자르지 않습니다.
  5. 조각마다 실제 표면 점의 볼록 껍질을 꼭짓점 64 개 이하로 줄여 적습니다 (PhysX convexHull 한도).
묶음 (차체 좌표: 포크 쪽 -x, 왼쪽 +y, 위 +z, 원점은 지게차 원점)
  fork_left / fork_right   포크 (날 + 세운 부분), 차체 +y / -y
  carriage                 캐리지 · 등받이와 그 뒤 (조각의 앞 끝이 x >= -0.55 m)
  cab                      포크 뿌리 위 운전석 틀 · 바닥판 (조각의 앞 끝이 x < -0.55 m)
"""
from __future__ import annotations

import argparse
from itertools import combinations
import json
from pathlib import Path
import sys
import time

import numpy as np

FEATURE_DIR = Path(__file__).resolve().parent
FORKLIFT_DIR = FEATURE_DIR.parent
ISAACSIM_DIR = FORKLIFT_DIR.parent
ASSET_DIR = FORKLIFT_DIR / "assets" / "lift_collision"
OUT_JSON = ASSET_DIR / "lift_collision.json"
OUT_PNG = ASSET_DIR / "preview.png"
ASSET_REL = "Isaac/Robots/IsaacSim/ForkliftB/forklift_b.usd"
DEFAULT_USD = ISAACSIM_DIR / "scene" / "assets" / "robots" / "nvidia_forklift" / ASSET_REL
SOURCE_MESH = "lift/SM_Forklift_OperatorCab_B01_01"

GROUPS = {
    "fork_left": "포크 (차체 +y): 날 + 세운 부분",
    "fork_right": "포크 (차체 -y): 날 + 세운 부분",
    "carriage": "캐리지 · 등받이와 그 뒤 (조각 앞 끝 x >= -0.55 m)",
    "cab": "포크 뿌리 위 운전석 틀 · 바닥판 (조각 앞 끝 x < -0.55 m)",
}
CAB_SPLIT_X_M = -0.55        # 차체 x: 이보다 앞(-x)까지 나온 조각은 cab
FORK_REACH_X_M = -1.9        # 차체 x: 이보다 앞까지 나온 부품은 포크

PARAMS = dict(sample_m=0.004, voxel_m=0.01, tol_m=0.015, min_part_m=0.06, small_part_m3=0.003, detail_m=0.12,
              detail_tol_m=0.035, min_piece_m=0.04, max_verts=64, max_depth=14, edge_candidates=5, gain=0.92, seed=0)


# ----------------------------------------------------------------------------------------------------------- 메시
def read_source(usd_path: Path):
    """(lift 좌표 꼭짓점 (N, 3), 삼각형 (M, 3), lift -> 차체 4x4 행 벡터 행렬)."""
    from pxr import Usd, UsdGeom

    stage = Usd.Stage.Open(str(usd_path))
    if stage is None:
        raise SystemExit(f"USD 를 열지 못했습니다: {usd_path}")
    root = stage.GetDefaultPrim()
    lift = stage.GetPrimAtPath(root.GetPath().AppendPath("lift"))
    mesh = stage.GetPrimAtPath(root.GetPath().AppendPath(SOURCE_MESH))
    if not lift.IsValid() or not mesh.IsValid():
        raise SystemExit(f"{root.GetPath()}/{SOURCE_MESH} 가 없습니다: {usd_path}")
    xc = UsdGeom.XformCache(Usd.TimeCode.Default())
    m_mesh, m_lift, m_root = (np.array(xc.GetLocalToWorldTransform(p)) for p in (mesh, lift, root))
    to_lift = m_mesh @ np.linalg.inv(m_lift)                 # 행 벡터: p_lift = [p, 1] @ to_lift
    lift_to_vehicle = m_lift @ np.linalg.inv(m_root)
    g = UsdGeom.Mesh(mesh)
    pts = np.asarray(g.GetPointsAttr().Get(), float)
    counts = np.asarray(g.GetFaceVertexCountsAttr().Get(), int)
    idx = np.asarray(g.GetFaceVertexIndicesAttr().Get(), int)
    P = (np.c_[pts, np.ones(len(pts))] @ to_lift)[:, :3]
    starts = np.r_[0, np.cumsum(counts)[:-1]]
    tris = []
    for k in range(1, int(counts.max()) - 1):                # 부채꼴로 삼각형 분할
        sel = counts > k + 1
        tris.append(np.c_[idx[starts[sel]], idx[starts[sel] + k], idx[starts[sel] + k + 1]])
    return P, np.concatenate(tris), lift_to_vehicle


def weld_components(P, tris):
    """같은 자리 꼭짓점을 합치고 (UV 이음매), 붙어 있는 삼각형끼리 부품 번호를 매깁니다."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components

    key = np.round(P / 1e-5).astype(np.int64)
    _, first, inv = np.unique(key, axis=0, return_index=True, return_inverse=True)
    W = P[first]
    T = inv.ravel()[tris]
    T = T[(T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])]
    n = len(W)
    A = coo_matrix((np.ones(2 * len(T)), (np.r_[T[:, 0], T[:, 1]], np.r_[T[:, 1], T[:, 2]])), shape=(n, n))
    _, lab = connected_components(A, directed=False)
    return W, T, lab[T[:, 0]]


def sample_surface(W, T, spacing, rng, cap=900_000):
    a, b, c = W[T[:, 0]], W[T[:, 1]], W[T[:, 2]]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    s = spacing
    if area.sum() / s ** 2 > cap:
        s = float(np.sqrt(area.sum() / cap))
    n = np.maximum(1, np.ceil(area / s ** 2)).astype(int)
    rep = np.repeat(np.arange(len(T)), n)
    r1, r2 = rng.random(len(rep)), rng.random(len(rep))
    flip = r1 + r2 > 1.0
    r1[flip], r2[flip] = 1.0 - r1[flip], 1.0 - r2[flip]
    S = a[rep] + r1[:, None] * (b - a)[rep] + r2[:, None] * (c - a)[rep]
    return np.vstack([S, W[np.unique(T)]])


# ----------------------------------------------------------------------------------------------------------- 껍질
def hull_volume(pts) -> float:
    from scipy.spatial import ConvexHull

    if len(pts) < 4:
        return 0.0
    try:
        return float(ConvexHull(pts).volume)
    except Exception:
        return 0.0


def _sample_triangles(tri, spacing, rng, cap):
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    area = 0.5 * np.linalg.norm(np.cross(b - a, c - a), axis=1)
    s = spacing
    if area.sum() / s ** 2 > cap:
        s = float(np.sqrt(area.sum() / cap))
    n = np.maximum(1, np.ceil(area / s ** 2)).astype(int)
    rep = np.repeat(np.arange(len(tri)), n)
    r1, r2 = rng.random(len(rep)), rng.random(len(rep))
    flip = r1 + r2 > 1.0
    r1[flip], r2[flip] = 1.0 - r1[flip], 1.0 - r2[flip]
    return a[rep] + r1[:, None] * (b - a)[rep] + r2[:, None] * (c - a)[rep]


def concavity(pts, rng) -> float:
    """볼록 껍질 표면에서 재료(표면 점 + 채운 속의 복셀 가운데)까지 가장 먼 거리 (m)."""
    from scipy.spatial import ConvexHull, cKDTree

    if len(pts) < 5:
        return 0.0
    try:
        hull = ConvexHull(pts)
    except Exception:
        return 0.0                                           # 납작함 = 볼록
    q = np.vstack([_sample_triangles(pts[hull.simplices], 0.008, rng, 40_000), pts[hull.vertices]])
    d, _ = cKDTree(pts).query(q, k=1)
    return float(d.max())


def directions(n: int) -> np.ndarray:
    i = np.arange(n) + 0.5
    phi = np.arccos(1.0 - 2.0 * i / n)
    th = np.pi * (1.0 + 5 ** 0.5) * i
    fib = np.c_[np.cos(th) * np.sin(phi), np.sin(th) * np.sin(phi), np.cos(phi)]
    lat = np.array([(x, y, z) for x in (-1, 0, 1) for y in (-1, 0, 1) for z in (-1, 0, 1) if (x, y, z) != (0, 0, 0)], float)
    lat /= np.linalg.norm(lat, axis=1, keepdims=True)
    return np.vstack([lat, fib])


def final_hull(pts, max_verts):
    """(꼭짓점, 바깥을 향한 삼각형 면, 부피, 무게중심). 납작하면 2 mm 두께를 줍니다. 만들 수 없으면 None."""
    from scipy.spatial import ConvexHull

    if len(pts) < 4:
        return None
    c = pts.mean(0)
    _, sv, vt = np.linalg.svd(pts - c, full_matrices=False)
    if sv[-1] / max(np.sqrt(len(pts)), 1.0) < 1.0e-4:        # 판 한 장 두께: 법선 방향으로 ±1 mm
        nrm = vt[-1]
        pts = np.vstack([pts + 0.001 * nrm, pts - 0.001 * nrm])
    try:
        hull = ConvexHull(pts)
    except Exception:
        return None
    V = pts[hull.vertices]
    if len(V) > max_verts:
        for n in (300, 220, 160, 120, 90, 64, 48, 36):
            sel = np.unique(np.argmax(V @ directions(n).T, axis=0))
            if len(sel) <= max_verts:
                break
        V = V[sel[:max_verts]]
    hull = ConvexHull(V)
    V = np.unique(np.round(V[hull.vertices], 4), axis=0)      # JSON 에 적는 0.1 mm 로 맞춘 뒤 면을 구함
    hull = ConvexHull(V)
    V = V[hull.vertices]
    hull = ConvexHull(V)
    faces = hull.simplices.copy()
    for k, (eq, f) in enumerate(zip(hull.equations, faces)):
        a, b, cc = V[f]
        if np.dot(np.cross(b - a, cc - a), eq[:3]) < 0:
            faces[k] = f[[0, 2, 1]]
    ctr = V.mean(0)
    tet = V[faces]
    vol6 = np.einsum("ij,ij->i", tet[:, 0] - ctr, np.cross(tet[:, 1] - ctr, tet[:, 2] - ctr))
    vol = float(vol6.sum() / 6.0)
    com = ((tet.sum(1) + ctr) / 4.0 * vol6[:, None]).sum(0) / max(vol6.sum(), 1e-12)
    return V, faces, vol, com


# ----------------------------------------------------------------------------------------------------------- 나누기
_CORNERS = np.array([(i, j, k) for i in (0, 1) for j in (0, 1) for k in (0, 1)])


class Part:
    """부품 하나의 표면 점 · 복셀."""

    def __init__(self, S, prm):
        from scipy import ndimage

        self.S, self.h = S, prm["voxel_m"]
        self.org = S.min(0) - self.h
        ijk = np.floor((S - self.org) / self.h).astype(int)
        self.shape = tuple(ijk.max(0) + 2)
        surf = np.zeros(self.shape, bool)
        surf[tuple(ijk.T)] = True
        closed = ndimage.binary_closing(np.pad(surf, 2), structure=np.ones((3, 3, 3), bool))[2:-2, 2:-2, 2:-2]
        solid = ndimage.binary_fill_holes(closed) | surf        # 1 ~ 2 cm 틈은 메우고 속을 채움 (닫힌 부품)
        self.inner = solid & ~surf
        self.V0 = np.argwhere(solid)
        sid = np.ravel_multi_index(ijk.T, self.shape)
        self.order = np.argsort(sid, kind="stable")
        self.sid = sid[self.order]

    def samples(self, V):
        flat = np.ravel_multi_index(V.T, self.shape)
        lo = np.searchsorted(self.sid, flat, "left")
        hi = np.searchsorted(self.sid, flat, "right")
        ln = hi - lo
        tot = int(ln.sum())
        if tot == 0:
            return np.zeros((0, 3))
        idx = np.repeat(lo - np.r_[0, np.cumsum(ln)[:-1]], ln) + np.arange(tot)
        return self.S[self.order[idx]]

    def material(self, V):
        inner = V[self.inner[tuple(V.T)]]
        return np.vstack([self.samples(V), self.org + (inner + 0.5) * self.h])

    def corners(self, V):
        """복셀 모서리 점 (부피 비교용, 한 겹짜리 판도 두께 h 를 가짐). 큰 조각은 2 cm 로 성기게."""
        step = 1
        if len(V) > 20_000:
            V, step = np.unique(V // 2, axis=0) * 2, 2
        C = np.unique((V[:, None, :] + step * _CORNERS[None]).reshape(-1, 3), axis=0)
        return self.org + C * self.h


def cc_split(V):
    from scipy import ndimage

    lo = V.min(0)
    sub = np.zeros(tuple(V.max(0) - lo + 1), bool)
    loc = tuple((V - lo).T)
    sub[loc] = True
    lab, n = ndimage.label(sub, structure=np.ones((3, 3, 3), bool))
    if n <= 1:
        return [V]
    l = lab[loc]
    return [V[l == k] for k in range(1, n + 1)]


def decompose(part: Part, V, depth, prm, rng, stats):
    """오목하면 잘라서 나눕니다. [복셀 좌표 배열, ...] 을 돌려줍니다."""
    if len(V) < 8 or depth >= prm["max_depth"]:
        return [V]
    conc = concavity(part.material(V), rng)
    ext = (V.max(0) - V.min(0) + 1) * part.h
    if conc <= prm["tol_m"] or ext.max() < prm["min_part_m"]:
        return [V]
    stats["cuts"] += 1
    hv = hull_volume(part.corners(V))
    best = None
    for ax in range(3):
        vals = V[:, ax]
        lo, hi = int(vals.min()), int(vals.max())
        if hi - lo < 2:
            continue
        prof = np.bincount(vals - lo).astype(float)
        d = np.abs(np.diff(prof))
        ks = np.argsort(-d)[: prm["edge_candidates"]]
        cands = sorted({int(lo + k + 1) for k in ks if d[k] > 0} | {(lo + hi + 1) // 2})
        for cut in [(c,) for c in cands] + list(combinations(cands, 2)):
            edges = [lo, *cut, hi + 1]
            pieces = []
            for k in range(len(edges) - 1):
                m = (vals >= edges[k]) & (vals < edges[k + 1])
                if m.any():
                    pieces += cc_split(V[m])
            if len(pieces) < 2:
                continue
            J = sum(hull_volume(part.corners(p)) for p in pieces)
            if best is None or J < best[0]:
                best = (J, pieces)
    if best is None or best[0] >= prm["gain"] * hv:          # 부피가 줄지 않으면 가장 긴 축 가운데를 자름
        ax = int(np.argmax(ext))
        vals = V[:, ax]
        c = (int(vals.min()) + int(vals.max()) + 1) // 2
        pieces = cc_split(V[vals < c]) + cc_split(V[vals >= c])
        if max(concavity(part.material(p), rng) for p in pieces) > 0.85 * conc:
            stats["hollow"] += 1                               # 잘라도 오목함이 그대로 = 속이 빈 닫힌 부품 (메시 틈)
            return [V]
        stats["fallback"] += 1
    else:
        pieces = best[1]
    out = []
    for p in pieces:
        out += decompose(part, p, depth + 1, prm, rng, stats)
    return out


def merge(part: Part, leaves, prm, rng, detail: bool = False):
    """이웃 조각을 합쳐도 오목함이 허용치 안이면 합칩니다 (오목함이 작은 쌍부터).

    detail: 한쪽이 detail_m 보다 작은 조각(부스러기 · 작은 돌기)이면 detail_tol_m 까지 허용합니다."""
    ext = lambda V: float((V.max(0) - V.min(0) + 1).max() * part.h)  # noqa: E731
    pieces = dict(enumerate(leaves))
    next_id = len(pieces)
    cache = {}
    while True:
        lab = -np.ones(part.shape, np.int32)
        for i, V in pieces.items():
            lab[tuple(V.T)] = i
        pairs = set()
        for ax in range(3):
            a = np.take(lab, np.arange(part.shape[ax] - 1), axis=ax)
            b = np.take(lab, np.arange(1, part.shape[ax]), axis=ax)
            m = (a >= 0) & (b >= 0) & (a != b)
            for x, y in np.unique(np.sort(np.c_[a[m], b[m]], axis=1), axis=0):
                pairs.add((int(x), int(y)))
        costs = []
        for i, j in pairs:
            if (i, j) not in cache:
                cache[(i, j)] = concavity(part.material(np.vstack([pieces[i], pieces[j]])), rng)
            tol = prm["tol_m"]
            if detail and min(ext(pieces[i]), ext(pieces[j])) < prm["detail_m"]:
                tol = prm["detail_tol_m"]
            if cache[(i, j)] <= tol:
                costs.append((cache[(i, j)], i, j))
        if not costs:
            break
        used = set()
        for _, i, j in sorted(costs):
            if i in used or j in used:
                continue
            pieces[next_id] = np.vstack([pieces.pop(i), pieces.pop(j)])
            used |= {i, j}
            next_id += 1
    return list(pieces.values())


def absorb_details(hulls, prm, rng, stats, to_vehicle):
    """작은 조각(가장 긴 변 < detail_m)을 붙어 있는 다른 부품의 조각에 합칩니다 (합친 껍질의 오목함 <= detail_tol_m).

    볼트로 붙은 손잡이 · 브래킷 · 레버처럼 큰 판에 붙은 부품이 따로 껍질을 갖지 않게 합니다. 포크에는 합치지 않습니다."""
    from scipy.spatial import cKDTree

    def ext(h):
        return float((h["points"].max(0) - h["points"].min(0)).max())

    alive = list(range(len(hulls)))
    while True:
        lo = np.array([hulls[i]["points"].min(0) for i in alive])
        hi = np.array([hulls[i]["points"].max(0) for i in alive])
        cands = []
        for a, i in enumerate(alive):
            if ext(hulls[i]) >= prm["detail_m"] or hulls[i]["fork"]:
                continue
            near = np.all((lo <= hi[a] + 0.01) & (hi >= lo[a] - 0.01), axis=1)
            for b in np.nonzero(near)[0]:
                j = alive[b]
                if j == i or hulls[j]["fork"]:
                    continue
                pi, pj = hulls[i]["surface"], hulls[j]["surface"]
                if len(pi) == 0 or len(pj) == 0 or cKDTree(pj).query(pi, k=1)[0].min() > 0.01:
                    continue                                    # 닿아 있지 않음
                c = concavity(np.vstack([hulls[i]["material"], hulls[j]["material"]]), rng)
                if c <= prm["detail_tol_m"]:
                    cands.append((c, i, j))
        if not cands:
            break
        used = set()
        for _, i, j in sorted(cands):
            if i in used or j in used:
                continue
            surf = np.vstack([hulls[i]["surface"], hulls[j]["surface"]])
            res = final_hull(surf, prm["max_verts"])
            if res is None:
                continue
            Vh, F, vol, com = res
            keep = j if ext(hulls[j]) >= ext(hulls[i]) else i
            vv = to_vehicle(Vh)
            group = hulls[keep]["group"]
            if group in ("cab", "carriage"):
                group = "cab" if vv[:, 0].min() < CAB_SPLIT_X_M else "carriage"
            hulls.append(dict(group=group, fork=False, points=Vh, faces=F, volume=vol, com=com, vehicle=vv, surface=surf,
                              material=np.vstack([hulls[i]["material"], hulls[j]["material"]])))
            used |= {i, j}
            alive = [k for k in alive if k not in (i, j)] + [len(hulls) - 1]
            stats["absorbed"] += 1
    return [hulls[i] for i in alive]


def drop_contained(hulls, stats, eps: float = 0.005):
    """다른 (더 큰) 조각 안에 5 mm 까지 다 들어가는 조각은 뺍니다."""
    from scipy.spatial import ConvexHull

    eqs = [ConvexHull(h["points"]).equations for h in hulls]
    removed = set()
    for i in sorted(range(len(hulls)), key=lambda k: hulls[k]["volume"]):
        P = hulls[i]["points"]
        for j, E in enumerate(eqs):
            if j == i or j in removed or hulls[j]["volume"] < hulls[i]["volume"]:
                continue
            if np.all(P @ E[:, :3].T + E[:, 3] <= eps):
                removed.add(i)
                break
    stats["contained"] = len(removed)
    return [h for k, h in enumerate(hulls) if k not in removed]


# ----------------------------------------------------------------------------------------------------------- 만들기
def build(usd_path: Path, prm=PARAMS, log=print) -> dict:
    t0 = time.time()
    rng = np.random.default_rng(prm["seed"])
    P, tris, l2v = read_source(usd_path)
    W, T, tlab = weld_components(P, tris)
    to_vehicle = lambda X: (np.c_[X, np.ones(len(X))] @ l2v)[:, :3]  # noqa: E731
    hulls, skipped, stats = [], [], {"cuts": 0, "fallback": 0, "leaves": 0, "merged": 0, "dropped": 0, "small_parts": 0, "hollow": 0, "absorbed": 0,
                                       "contained": 0}
    comps = np.unique(tlab)
    log(f"[lift_collision] {usd_path.name}: 꼭짓점 {len(W)}, 삼각형 {len(T)}, 부품 {len(comps)}")
    for c in comps:
        Tc = T[tlab == c]
        Wc = W[np.unique(Tc)]
        ext = Wc.max(0) - Wc.min(0)
        if ext.max() < prm["min_part_m"]:
            skipped.append(float(ext.max()))
            continue
        vmin_x = to_vehicle(Wc)[:, 0].min()
        fork = vmin_x < FORK_REACH_X_M
        S = sample_surface(W, Tc, prm["sample_m"], rng)
        part = Part(S, prm)
        if not fork and hull_volume(Wc) < prm["small_part_m3"]:
            leaves = [part.V0]                                 # 작은 부품(손잡이 · 레버 · 핸들)은 껍질 하나
            stats["small_parts"] += 1
        else:
            leaves = decompose(part, part.V0, 0, prm, rng, stats)
        stats["leaves"] += len(leaves)
        if len(leaves) > 1:
            n0 = len(leaves)
            leaves = merge(part, leaves, prm, rng)
            leaves = merge(part, leaves, prm, rng, detail=True)
            stats["merged"] += n0 - len(leaves)
        for V in leaves:
            res = final_hull(part.samples(V), prm["max_verts"])
            if res is None:
                stats["dropped"] += 1
                continue
            Vh, F, vol, com = res
            if (Vh.max(0) - Vh.min(0)).max() < prm["min_piece_m"]:     # 자르고 남은 4 cm 미만 부스러기
                stats["dropped"] += 1
                continue
            vv = to_vehicle(Vh)
            if fork:
                group = "fork_left" if vv[:, 1].mean() > 0 else "fork_right"
            else:
                group = "cab" if vv[:, 0].min() < CAB_SPLIT_X_M else "carriage"
            hulls.append(dict(group=group, fork=fork, points=Vh, faces=F, volume=vol, com=com, vehicle=vv,
                              surface=part.samples(V), material=part.material(V)))
    hulls = absorb_details(hulls, prm, rng, stats, to_vehicle)
    hulls = drop_contained(hulls, stats)
    for h in hulls:
        h["conc"] = concavity(np.vstack([h["points"], h["material"]]), rng)
    order = {g: k for k, g in enumerate(GROUPS)}
    hulls.sort(key=lambda h: (order[h["group"]], round(float(h["vehicle"][:, 0].min()), 3), round(float(h["vehicle"][:, 2].min()), 3)))
    count = {g: 0 for g in GROUPS}
    out_hulls = []
    for h in hulls:
        name = f"{h['group']}_{count[h['group']]:02d}"
        count[h["group"]] += 1
        out_hulls.append({
            "name": name, "group": h["group"], "volume_m3": round(h["volume"], 7), "concavity_m": round(h["conc"], 4),
            "vehicle_bbox_m": [np.round(h["vehicle"].min(0), 4).tolist(), np.round(h["vehicle"].max(0), 4).tolist()],
            "points": np.round(h["points"], 4).tolist(), "faces": h["faces"].astype(int).tolist(),
        })
    vols = np.array([h["volume"] for h in hulls])
    com = (np.array([h["com"] for h in hulls]) * vols[:, None]).sum(0) / vols.sum()
    cab = np.vstack([h["vehicle"] for h in hulls if h["group"] == "cab"]) if count["cab"] else None
    forks = np.vstack([h["vehicle"] for h in hulls if h["group"].startswith("fork")])
    data = {
        "generator": "isaacsim/forklift_b/lift_collision/build_lift_collision.py",
        "source": {"asset": ASSET_REL, "mesh": SOURCE_MESH, "vertices": int(len(W)), "triangles": int(len(T))},
        "frame": "lift 링크 좌표 (lift prim 아래에 변환 없이 둠). 차체 좌표 = [p, 1] @ lift_to_vehicle",
        "lift_to_vehicle": np.round(l2v, 6).tolist(),
        "params": dict(prm),
        "groups": GROUPS,
        "summary": {
            "hulls": len(out_hulls), "per_group": count, "skipped_small_parts": len(skipped),
            "total_volume_m3": round(float(vols.sum()), 5),
            "max_concavity_m": round(max(h["conc"] for h in hulls), 4),
            "fork_top_z_m": round(float(forks[:, 2].max()), 4), "fork_bottom_z_m": round(float(forks[:, 2].min()), 4),
            "fork_tip_x_m": round(float(forks[:, 0].min()), 4),
            "cab_front_x_m": round(float(cab[:, 0].min()), 4) if cab is not None else None,
            "cab_bottom_z_m": round(float(cab[:, 2].min()), 4) if cab is not None else None,
            **stats,
        },
        "center_of_mass_lift_m": np.round(com, 4).tolist(),
        "hulls": out_hulls,
    }
    log(f"[lift_collision] 조각 {len(out_hulls)} 개 {count}, 뺀 작은 부품 {len(skipped)} 개, "
        f"자르기 {stats['cuts']} 번, 합침 {stats['merged']}, {time.time() - t0:.1f} s")
    return data


def write_json(data: dict, path: Path = OUT_JSON) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    hulls = data["hulls"]
    head = {k: v for k, v in data.items() if k != "hulls"}
    lines = json.dumps(head, ensure_ascii=False, indent=1)[:-2]
    body = ",\n".join("  " + json.dumps(h, ensure_ascii=False, separators=(",", ":")) for h in hulls)
    path.write_text(lines + ',\n "hulls": [\n' + body + "\n ]\n}\n", encoding="utf-8")


# ----------------------------------------------------------------------------------------------------------- 그림
COLORS = {"fork_left": "#2a78c2", "fork_right": "#1f9e6e", "carriage": "#e08a1e", "cab": "#8e5cc4"}


def render_preview(data: dict, png: Path = OUT_PNG) -> Path:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch, Polygon
    from scipy.spatial import ConvexHull

    l2v = np.array(data["lift_to_vehicle"])
    views = ((0, 2, "side (x-z)"), (0, 1, "top (x-y)"), (1, 2, "front (y-z), seen from the fork tips"))
    fig, axs = plt.subplots(1, 3, figsize=(20, 7.5), gridspec_kw=dict(width_ratios=[2.0, 2.0, 1.15]))
    for h in data["hulls"]:
        V = (np.c_[np.array(h["points"]), np.ones(len(h["points"]))] @ l2v)[:, :3]
        col = COLORS[h["group"]]
        for ax, (i, j, _) in zip(axs, views):
            Q = V[:, [i, j]]
            try:
                Q = Q[ConvexHull(Q).vertices]
            except Exception:
                continue
            ax.add_patch(Polygon(Q, closed=True, facecolor=col, edgecolor=col, alpha=0.22, lw=0.7))
    for ax, (i, j, name) in zip(axs, views):
        ax.set_title(name)
        ax.autoscale()
        ax.set_aspect("equal")
        ax.grid(True, lw=0.3, alpha=0.6)
        ax.set_xlabel("xyz"[i] + " (m)")
        ax.set_ylabel("xyz"[j] + " (m)")
        if j == 2:
            ax.axhline(0.0, color="k", lw=0.8, ls="--")
    axs[2].invert_xaxis()
    s = data["summary"]
    fig.suptitle(f"Forklift B lift collision: {s['hulls']} convex hulls {s['per_group']}, "
                 f"tolerance {data['params']['tol_m'] * 100:.1f} cm, vehicle frame (forks toward -x), lift at 0", fontsize=12)
    fig.legend(handles=[Patch(color=COLORS[g], alpha=0.5, label=g) for g in COLORS], loc="lower center", ncol=4)
    fig.tight_layout(rect=(0, 0.05, 1, 0.95))
    png.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png, dpi=80)
    plt.close(fig)
    return png


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--usd", default=str(DEFAULT_USD), help="forklift_b.usd (기본: scene/assets/robots/nvidia_forklift/ 사본)")
    ap.add_argument("--out", default=str(OUT_JSON))
    ap.add_argument("--preview-only", action="store_true", help="JSON 은 두고 preview.png 만 다시 그림")
    args = ap.parse_args(argv)
    out = Path(args.out)
    if args.preview_only:
        data = json.loads(out.read_text(encoding="utf-8"))
    else:
        usd = Path(args.usd)
        if not usd.is_file():
            print(f"[lift_collision] forklift_b.usd 가 없습니다: {usd}\n"
                  "  ~/isaacsim/python.sh isaacsim/scene/facility/cache_facility_assets.py 로 받거나 --usd 로 주세요", file=sys.stderr)
            return 2
        data = build(usd)
        write_json(data, out)
        print(f"[lift_collision] {out}")
    try:
        png = render_preview(data, out.with_name("preview.png"))
        print(f"[lift_collision] {png}")
    except ImportError as exc:
        print(f"[lift_collision] 미리보기는 건너뜀 ({exc}). python3 {Path(__file__).name} --preview-only 로 그립니다")
    return 0


if __name__ == "__main__":
    sys.exit(main())
