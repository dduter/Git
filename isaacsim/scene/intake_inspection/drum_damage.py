"""200L 밴드 드럼의 파손 형상: 드럼 좌표의 점들을 받아 파손된 위치로 옮깁니다.

pxr · Isaac Sim 없이 import 할 수 있습니다 (numpy 만 사용). 스테이지의 드럼에 적용하는 쪽은 drum_damage_usd.py.
collision_pieces() 는 같은 식으로 찌그러진 충돌체를 볼록 조각들로 만듭니다 (PhysX 는 동적 강체에 오목한 충돌체를 못 씀).

파손 종류
  dents        둥근 찌그러짐 여러 개 (개수 지정). drum_overpack_band/drum_dent.py 와 같은 모양 식
  dent_side    지게차 포크 충돌: 아래 보강 링에 걸친 바닥이 평평한 넓은 찌그러짐 + 가장자리 주름, 반대쪽에 작은 둥근 찌그러짐
  crushed_top  윗테두리로 떨어짐: 테두리가 직선(현)으로 눌리고 아래 · 안쪽으로 밀림, 그 아래에 주름
  buckled      적재 과하중: 보강 링 사이에 마름모꼴 좌굴, 키가 줄고 윗부분이 기울어짐
  squashed     옆에서 눌림: 단면이 타원이 되고 한쪽 면이 평평하게 눌림

dent_side · crushed_top · buckled · squashed 는 예전 200L 드럼(다른 메시)에 만들었던 make_damaged_drums.py 의 변형 식을
옮긴 것입니다. 그 드럼과 몸체 지름 · 높이 · 보강 링 높이가 거의 같아 식은 그대로 두고, 치수는 DrumShape 로 받고,
방향(face)과 크기는 시드로 바꿀 수 있게 했습니다. 그 도구가 변형량으로 칠 벗겨짐 텍스처를 만들던 부분은 옮기지 않았습니다.

좌표: 드럼 좌표 (원점 = 바닥 중심, z 위, 라벨이 +X = 방위 0 도). face_deg 는 파손이 향하는 방위입니다.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import random
from typing import Dict, List, Optional, Tuple

import numpy as np

KINDS = ("dents", "dent_side", "crushed_top", "buckled", "squashed")


@dataclass(frozen=True)
class DrumShape:
    """drum_overpack_band/make_drum_assets.py 의 제원 (m). 그 파일을 고치면 여기도 맞춥니다."""
    radius: float = 0.2835                              # 몸체 외경 567 mm
    height: float = 0.884                               # 덮개 포함 최상단
    rim_radius: float = 0.3075                          # 밴드 최대 외경 615 mm
    ring_z: Tuple[float, float, float] = (0.286, 0.591, 0.801)
    ring_half: float = 0.017
    dent_z: Tuple[float, float] = (0.06, 0.82)          # 둥근 찌그러짐이 생길 수 있는 높이


SHAPE = DrumShape()


# ---------------------------------------------------------------------------------------- 도우미
def smoothstep(e0, e1, x):
    t = np.clip((np.asarray(x, float) - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def bump(x):
    """0 에서 1, |x| >= 1 에서 0 인 매끄러운 언덕."""
    x = np.clip(np.abs(x), 0.0, 1.0)
    return (1.0 - x * x) ** 2


def angdiff(a, b):
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def _cyl(V):
    return np.hypot(V[:, 0], V[:, 1]), np.arctan2(V[:, 1], V[:, 0]), V[:, 2]


def _rhat(V):
    r = np.maximum(np.hypot(V[:, 0], V[:, 1]), 1e-9)
    return np.stack([V[:, 0] / r, V[:, 1] / r], 1)


def _push_in(out, V, depth):
    out[:, :2] -= _rhat(V) * depth[:, None]


def _rotate_z(V, angle):
    c, s = math.cos(angle), math.sin(angle)
    out = V.copy()
    out[:, 0], out[:, 1] = c * V[:, 0] - s * V[:, 1], s * V[:, 0] + c * V[:, 1]
    return out


# ---------------------------------------------------------------------------------------- 파손 식
# 모두 파손이 +X (방위 0 도)를 향하는 기준 자세로 적혀 있고, deform() 이 face_deg 만큼 돌려서 씁니다.
def _dents(V, p, shape):
    r, th, z = _cyl(V)
    out = V.copy()
    shell = smoothstep(0.22, 0.26, r)
    depth = np.zeros(len(V))
    for azimuth_deg, zc, ru, rv, d in p["dents"]:
        du = angdiff(th, math.radians(azimuth_deg))
        q = (du * shape.radius / ru) ** 2 + ((z - zc) / rv) ** 2
        depth = np.maximum(depth, d * np.clip(1.0 - q, 0.0, 1.0) ** 2)
    _push_in(out, V, depth * shell)
    return out


def _dent_side(V, p, shape):
    r, th, z = _cyl(V)
    out = V.copy()
    shell = smoothstep(0.22, 0.26, r)
    # 포크 끝: 아래 보강 링에 걸친 넓고 바닥이 평평한(초타원) 찌그러짐, 위쪽 가장자리를 따라 주름
    s = angdiff(th, 0.0) * r / p["half_width"]
    t = (z - p["center_z"]) / p["half_height"]
    rho = (np.abs(s) ** 3 + np.abs(t) ** 3) ** (1.0 / 3.0)
    g = 1.0 - smoothstep(0.45, 1.0, rho)
    g += 0.18 * np.exp(-((t - 0.55) / 0.08) ** 2) * (1.0 - smoothstep(0.7, 1.05, np.abs(s)))
    _push_in(out, V, p["depth"] * g * shell)
    # 다른 드럼의 바닥 이음부에 부딪힌 작은 둥근 찌그러짐
    s = angdiff(th, math.radians(p["second_offset_deg"])) * r / p["second_radius"]
    t = (z - p["second_z"]) / p["second_radius"]
    _push_in(out, V, p["second_depth"] * bump(np.hypot(s, t)) * shell)
    return out


def _crushed_top(V, p, shape):
    r, th, z = _cyl(V)
    out = V.copy()
    H = shape.height
    wa = bump(angdiff(th, 0.0) / math.radians(p["half_angle_deg"]))
    wz = bump((H - z) / p["reach"])
    wr = smoothstep(0.05, 0.26, r)
    w = wa * wz * wr
    # 바닥에 닿은 테두리는 직선(현)이 됩니다
    chord = shape.rim_radius * math.cos(math.radians(p["chord_deg"]))
    rim = smoothstep(H - 0.09, H - 0.02, z) * smoothstep(0.2, 0.28, r)
    flat = np.clip(V[:, 0] - chord, 0.0, None) * rim * bump(angdiff(th, 0.0) / math.radians(40.0))
    out[:, 0] -= flat
    out[:, 2] -= p["drop"] * w ** 1.5
    _push_in(out, V, p["inward"] * w ** 1.2)
    wall = smoothstep(0.25, 0.27, r)                     # 몸체 벽에만 (덮개 판은 주름지지 않음)
    fold = p["fold"] * np.sin((H - z) / 0.034 * math.pi) * w * smoothstep(0.02, 0.05, H - z) * wall
    _push_in(out, V, fold)
    return out


def buckle_zone(shape: DrumShape = SHAPE) -> Tuple[float, float]:
    """좌굴이 생기는 높이: 아래 보강 링과 가운데 보강 링 사이."""
    margin = 0.012
    return shape.ring_z[0] + shape.ring_half + margin, shape.ring_z[1] - shape.ring_half - margin


def _buckled(V, p, shape):
    r, th, z = _cyl(V)
    out = V.copy()
    z0, z1 = buckle_zone(shape)
    dh, lobes, phase = p["shorten"], int(p["lobes"]), p["phase"]
    t = np.clip((z - z0) / (z1 - z0), 0.0, 1.0)
    out[:, 2] = np.where(z <= z0, z, np.where(z >= z1, z - dh, z0 + (z - z0) * (1.0 - dh / (z1 - z0))))
    wall = smoothstep(0.24, 0.26, r)                     # 몸체 벽에만
    env = np.sin(math.pi * t) * wall
    dr = (p["amplitude"] * env * np.cos(lobes * th + phase)
          + 0.45 * p["amplitude"] * np.sin(2.0 * math.pi * t) * np.cos(lobes * th + phase + math.pi / 2.0) * wall
          + 0.4 * p["amplitude"] * env)
    out[:, :2] += _rhat(V) * dr[:, None]
    a = math.radians(p["lean_deg"]) * t                  # 윗부분이 +X 쪽으로 기울어짐, 회전 중심은 좌굴 구간 아래 끝
    x, zz = out[:, 0].copy(), out[:, 2] - z0
    out[:, 0] = x * np.cos(a) + zz * np.sin(a)
    out[:, 2] = -x * np.sin(a) + zz * np.cos(a) + z0
    return out


def _squashed(V, p, shape):
    out = V.copy()
    z = V[:, 2]
    w = np.sin(math.pi * np.clip(z / shape.height, 0.0, 1.0)) ** 1.2
    k = p["oval"]
    out[:, 0] = V[:, 0] * (1.0 - k * w)
    out[:, 1] = V[:, 1] * (1.0 + 0.55 * k * w)
    plate = shape.radius * (1.0 - k * w) - p["plate"] * w        # +X 쪽에서 누르는 판의 위치
    a, s = out[:, 0], 0.008
    smin = -s * np.logaddexp(-a / s, -plate / s)                 # min(a, plate) 의 매끄러운 형태
    out[:, 0] = np.where(a > 0.0, np.minimum(a, smin + (a - smin) * (1.0 - w)), a)
    return out


_FUNCTIONS = {"dents": _dents, "dent_side": _dent_side, "crushed_top": _crushed_top,
              "buckled": _buckled, "squashed": _squashed}


# ---------------------------------------------------------------------------------------- 매개변수
def sample_params(kind: str, seed: Optional[int] = None, face_deg: float = 0.0, *, count: Optional[int] = None,
                  spread_deg: float = 60.0, shape: DrumShape = SHAPE) -> Dict:
    """파손 하나의 매개변수. seed 가 같으면 같은 모양입니다.

    face_deg  파손이 향하는 방위 (드럼 좌표, 라벨이 0 도)
    count     dents 의 찌그러짐 개수 (생략하면 2~6 개)
    spread_deg  dents 가 face_deg 좌우로 퍼지는 범위
    """
    if kind not in KINDS:
        raise ValueError(f"모르는 파손 종류 {kind!r}; {KINDS} 중에서 고르세요")
    if seed is None:
        seed = random.randrange(1_000_000)
    rng = random.Random(int(seed))
    u = rng.uniform
    p: Dict = {"kind": kind, "seed": int(seed), "face_deg": float(face_deg)}
    if kind == "dents":
        n = int(count) if count is not None else rng.randint(2, 6)
        if n < 1:
            raise ValueError("count 는 1 이상이어야 합니다")
        dents = []
        for _ in range(n):
            radius = u(0.05, 0.11)
            dents.append((round(u(-spread_deg, spread_deg), 2), round(u(*shape.dent_z), 4),
                          round(radius * u(0.8, 1.3), 4), round(radius * u(0.7, 1.2), 4), round(u(0.02, 0.05), 4)))
        p["dents"] = dents                                # (face 기준 방위, 높이, 가로 반지름, 세로 반지름, 깊이)
    elif kind == "dent_side":
        p.update(depth=u(0.030, 0.045), half_width=u(0.11, 0.15), half_height=u(0.065, 0.085),
                 center_z=shape.ring_z[0] + u(0.01, 0.05), second_offset_deg=u(120.0, 240.0),
                 second_z=u(0.61, 0.67), second_radius=u(0.06, 0.09), second_depth=u(0.015, 0.025))
    elif kind == "crushed_top":
        # 4-갈고리(90° 간격, 창 ±14° -> 빈 공간 62°)가 상한 테두리를 피해 잡을 수 있도록 눌림 폭을 52° 이하로 제한
        p.update(drop=u(0.035, 0.050), inward=u(0.020, 0.028), half_angle_deg=u(32.0, 42.0), reach=u(0.22, 0.30),
                 chord_deg=u(26.0, 34.0), fold=u(0.005, 0.009))
    elif kind == "buckled":
        p.update(shorten=u(0.040, 0.065), amplitude=u(0.020, 0.030), lobes=rng.choice([4, 5, 5, 6]),
                 phase=u(0.0, 2.0 * math.pi), lean_deg=u(2.0, 4.0))
    else:
        p.update(oval=u(0.10, 0.16), plate=u(0.050, 0.080))
    return p


def deform(V, params: Dict, shape: DrumShape = SHAPE) -> np.ndarray:
    """드럼 좌표의 점 N x 3 -> 파손된 위치 N x 3. params 는 sample_params 의 결과입니다."""
    V = np.asarray(V, float)
    face = math.radians(params["face_deg"])
    canonical = _rotate_z(V, -face)
    return _rotate_z(_FUNCTIONS[params["kind"]](canonical, params, shape), face)


def describe(params: Dict) -> Dict:
    """기록용 요약 (JSON 으로 쓸 수 있는 값만, 방위는 드럼 좌표)."""
    out = {k: (round(v, 4) if isinstance(v, float) else v) for k, v in params.items() if k != "dents"}
    if "dents" in params:
        out["dents"] = [dict(azimuth_deg=round(params["face_deg"] + a, 1), height_m=z, radius_m=[ru, rv], depth_m=d)
                        for a, z, ru, rv, d in params["dents"]]
    return out


# ---------------------------------------------------------------------------------------- 메시 세분
def subdivide_quads(points, normals, uvs, indices):
    """사각형만으로 된 회전체 메시를 한 번 세분합니다 (면 4 배). 드럼 몸체가 주름을 표현할 만큼 촘촘해지도록.

    새 점은 원통 좌표에서 보간하므로(반지름 · 높이 평균, 각도 중간) 원통면 위에 그대로 놓입니다.
    indices 는 F x 4. (points, normals, uvs, indices) 를 돌려줍니다.
    """
    P, N, UV = np.asarray(points, float), np.asarray(normals, float), np.asarray(uvs, float)
    F = np.asarray(indices, np.int64).reshape(-1, 4)
    edges = np.stack([F, np.roll(F, -1, axis=1)], -1).reshape(-1, 2)        # 면마다 (a,b) (b,c) (c,d) (d,a)
    key = np.sort(edges, axis=1)
    unique, inverse = np.unique(key, axis=0, return_inverse=True)
    inverse = inverse.reshape(-1, 4)
    n_v, n_e = len(P), len(unique)

    def cylindrical_mean(groups):
        pts = P[groups]                                                   # G x k x 3
        radius = np.hypot(pts[..., 0], pts[..., 1])
        direction = (pts[..., :2] / np.maximum(radius, 1e-12)[..., None]).sum(1)
        norm = np.linalg.norm(direction, axis=1, keepdims=True)
        straight = pts[..., :2].mean(1)
        # 축 위의 점이 섞였거나 마주 보는 점이면 각도가 정해지지 않으므로 직선 평균을 씁니다.
        ok = (norm[:, 0] > 1e-6) & (radius.min(1) > 1e-6)
        xy = np.where(ok[:, None], direction / np.maximum(norm, 1e-12) * radius.mean(1)[:, None], straight)
        return np.c_[xy, pts[..., 2].mean(1)]

    def unit(v):
        return v / np.maximum(np.linalg.norm(v, axis=1, keepdims=True), 1e-12)

    P2 = np.concatenate([P, cylindrical_mean(unique), cylindrical_mean(F)])
    N2 = np.concatenate([N, unit(N[unique].sum(1)), unit(N[F].sum(1))])
    UV2 = np.concatenate([UV, UV[unique].mean(1), UV[F].mean(1)])
    a, b, c, d = F.T
    ab, bc, cd, da = (n_v + inverse).T
    m = n_v + n_e + np.arange(len(F))
    F2 = np.stack([np.stack([a, ab, m, da], 1), np.stack([ab, b, bc, m], 1),
                   np.stack([m, bc, c, cd], 1), np.stack([da, m, cd, d], 1)], 1).reshape(-1, 4)
    return P2, N2, UV2, F2


# ---------------------------------------------------------------------------------------- 충돌체
# make_drum_assets.py 의 드럼 충돌체(Collision/Body, Chime, Ring1~3, Top). 그 파일을 고치면 여기도 맞춥니다.
COLLIDER_CHIME = (0.2925, 0.021)                     # 바닥 이음부 (반지름, 윗높이)
COLLIDER_RING_RADIUS = 0.2915                        # 보강 링 (높이는 DrumShape.ring_z ± ring_half)
COLLIDER_BODY_TOP = 0.856                            # 몸통 (반지름은 DrumShape.radius)
COLLIDER_TOP = ((0.286, 0.856), (0.3075, 0.869), (0.283, 0.884))     # 덮개 · 밴드의 바깥 단면 (반지름, 높이)
HULL_VERTEX_LIMIT = 64                               # PhysX convex hull 꼭짓점 한도 (hullVertexLimit 기본값)


def collider_spans(shape: DrumShape = SHAPE) -> List[Tuple[Tuple[float, float], ...]]:
    """충돌체 바깥 단면을 높이 구간으로 나눈 것. 구간마다 (반지름, 높이) 꼭짓점들 (높이 순). 구간 경계에서 반지름이 바뀝니다."""
    r_chime, z_chime = COLLIDER_CHIME
    spans = [((r_chime, 0.0), (r_chime, z_chime))]
    z = z_chime
    for zc in shape.ring_z:
        lo, hi = zc - shape.ring_half, zc + shape.ring_half
        spans.append(((shape.radius, z), (shape.radius, lo)))
        spans.append(((COLLIDER_RING_RADIUS, lo), (COLLIDER_RING_RADIUS, hi)))
        z = hi
    spans.append(((shape.radius, z), (shape.radius, COLLIDER_BODY_TOP)))
    spans.append(COLLIDER_TOP)
    return spans


def _grid(profile, thetas, zs) -> Tuple[np.ndarray, np.ndarray]:
    """구간 단면을 thetas 로 돌린 바깥 점 (nz x nθ x 3) 과 축 위의 점 (nz x 3). 변형 전."""
    r = np.interp(zs, [p[1] for p in profile], [p[0] for p in profile])
    T, Z = np.meshgrid(thetas, zs)
    R = np.broadcast_to(r[:, None], T.shape)
    outer = np.stack([R * np.cos(T), R * np.sin(T), Z], -1)
    axis = np.stack([np.zeros_like(zs), np.zeros_like(zs), zs], -1)
    return outer, axis


def _hull2d(P: np.ndarray) -> np.ndarray:
    """2 차원 볼록 껍질 (반시계 방향 꼭짓점, monotone chain)."""
    pts = sorted(set(map(tuple, np.round(np.asarray(P, float), 12))))
    if len(pts) <= 2:
        return np.array(pts)

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower: List = []
    for q in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], q) <= 0.0:
            lower.pop()
        lower.append(q)
    upper: List = []
    for q in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], q) <= 0.0:
            upper.pop()
        upper.append(q)
    return np.array(lower[:-1] + upper[:-1])


def concavity(points_xy) -> float:
    """점들이 그 볼록 껍질의 테두리에서 안쪽으로 들어간 가장 깊은 거리 (m). 볼록 껍질로 메우면 이만큼 부풉니다."""
    P = np.asarray(points_xy, float)[:, :2]
    hull = _hull2d(P)
    if len(hull) < 3:
        return 0.0
    edge = np.roll(hull, -1, axis=0) - hull
    length = np.maximum(np.linalg.norm(edge, axis=1), 1e-12)
    inward = np.stack([-edge[:, 1], edge[:, 0]], 1) / length[:, None]          # 반시계 다각형의 안쪽 = 변의 왼쪽
    depth = ((P[:, None, :] - hull[None, :, :]) * inward[None, :, :]).sum(-1).min(1)
    return float(max(0.0, depth.max()))


def piece_faces(n_theta: int, n_z: int) -> Tuple[np.ndarray, np.ndarray]:
    """collision_pieces 의 조각 점 배치(바깥 nz x nθ 다음 축 위 nz)로 닫힌 메시의 (faceVertexCounts, faceVertexIndices)."""
    def o(m, k):
        return k * n_theta + m

    def a(k):
        return n_theta * n_z + k

    faces = []
    for k in range(n_z - 1):
        faces += [[o(m, k), o(m + 1, k), o(m + 1, k + 1), o(m, k + 1)] for m in range(n_theta - 1)]
        faces.append([a(k), o(0, k), o(0, k + 1), a(k + 1)])
        faces.append([o(n_theta - 1, k), a(k), a(k + 1), o(n_theta - 1, k + 1)])
    faces += [[a(0), o(m + 1, 0), o(m, 0)] for m in range(n_theta - 1)]
    top = n_z - 1
    faces += [[a(top), o(m, top), o(m + 1, top)] for m in range(n_theta - 1)]
    return np.array([len(f) for f in faces], np.int64), np.array([i for f in faces for i in f], np.int64)


def _piece(outer: np.ndarray, axis: np.ndarray, intact: bool) -> Dict:
    n_z, n_theta = outer.shape[:2]
    return dict(points=np.concatenate([outer.reshape(-1, 3), axis]), n_theta=int(n_theta), n_z=int(n_z), intact=bool(intact))


def collision_pieces(params: Dict, shape: DrumShape = SHAPE, *, sectors: int = 16, theta_sub: int = 2, band_max: float = 0.09,
                     z_step: float = 0.03, merge_deg: float = 90.0, intact_tol: float = 0.0005,
                     concave_tol: float = 0.0015) -> List[Dict]:
    """파손된 드럼의 충돌체를 볼록 조각들로 나눕니다 (드럼 좌표).

    조각마다 {"points": 점 (nz * nθ + nz) x 3, "n_theta", "n_z", "intact"}: 바깥면 점(높이 k, 방위 m 은 k * nθ + m)과
    축 위의 점. PhysX 는 이 점들의 볼록 껍질(convexHull)을 조각 하나로 씁니다.

    충돌체 단면(collider_spans)을 높이 구간 -> 띠(band_max 이하) -> 방위 칸(sectors)으로 나누고, 칸마다 바깥면과 축 위의
    점을 deform 으로 옮깁니다. 볼록 껍질은 칸 안의 찌그러짐을 메우므로 칸이 작아야 합니다 (기본 22.5 도 x 9 cm 이하. 2026-12-17 에 15 도 x 6 cm 에서
    약간 키움: 파손 드럼 조각 평균 72 -> 60 개, 생성 · cooking · 접촉 부하를 줄이려고).
      변형 없는 방위 칸 (구간의 모든 띠에서 intact_tol 이하)   구간 높이 전체 · 방위 merge_deg 까지 하나로 (원래 원통과 같음)
      변형된 칸                                              같은 띠에서 단면이 볼록한 동안(concave_tol 이하) 옆 칸과 합침
    조각의 점 수는 HULL_VERTEX_LIMIT 을 넘지 않게 합니다 (넘으면 PhysX 가 껍질을 줄여 모양이 바뀜).
    """
    if sectors < 4 or theta_sub < 1 or band_max <= 0.0 or z_step <= 0.0:
        raise ValueError("sectors >= 4, theta_sub >= 1, band_max > 0, z_step > 0")
    step = 2.0 * math.pi / sectors
    max_run = max(1, int(round(merge_deg / (360.0 / sectors))))
    pieces: List[Dict] = []
    for profile in collider_spans(shape):
        z0, z1 = profile[0][1], profile[-1][1]
        corners = sorted({float(p[1]) for p in profile})
        edges = np.linspace(z0, z1, max(1, math.ceil((z1 - z0) / band_max - 1e-9)) + 1)
        thetas = np.linspace(0.0, 2.0 * math.pi, sectors * theta_sub + 1)
        bands = []
        for lo, hi in zip(edges[:-1], edges[1:]):
            zs = np.unique(np.r_[np.linspace(lo, hi, max(2, math.ceil((hi - lo) / z_step - 1e-9) + 1)),
                                 [c for c in corners if lo < c < hi]])
            outer, axis = _grid(profile, thetas, zs)
            moved = deform(np.concatenate([outer.reshape(-1, 3), axis]), params, shape)
            mo, ma = moved[:outer.shape[0] * outer.shape[1]].reshape(outer.shape), moved[outer.shape[0] * outer.shape[1]:]
            disp = np.linalg.norm(mo - outer, axis=-1)
            axis_disp = float(np.linalg.norm(ma - axis, axis=-1).max())
            intact = [max(float(disp[:, i * theta_sub:(i + 1) * theta_sub + 1].max()), axis_disp) <= intact_tol
                      for i in range(sectors)]
            bands.append(dict(zs=zs, outer=mo, axis=ma, intact=intact))

        # 변형 없는 방위 칸: 구간 높이 전체를 한 조각으로 (단면 꼭짓점 높이만 씀)
        whole = [all(b["intact"][i] for b in bands) for i in range(sectors)]
        covered = [False] * sectors
        zc = np.array(corners)
        i = 0
        while i < sectors:
            if not whole[i]:
                i += 1
                continue
            j = i
            while (j + 1 < sectors and whole[j + 1] and j + 1 - i < max_run
                   and ((j + 2 - i) * theta_sub + 2) * len(zc) <= HULL_VERTEX_LIMIT):
                j += 1
            th = np.linspace(i * step, (j + 1) * step, (j - i + 1) * theta_sub + 1)
            outer, axis = _grid(profile, th, zc)
            moved = deform(np.concatenate([outer.reshape(-1, 3), axis]), params, shape)
            n = outer.shape[0] * outer.shape[1]
            pieces.append(_piece(moved[:n].reshape(outer.shape), moved[n:], True))
            covered[i:j + 1] = [True] * (j + 1 - i)
            i = j + 1

        # 나머지: 띠마다, 단면이 볼록한 동안 옆 방위 칸과 합침
        for b in bands:
            nz = len(b["zs"])
            i = 0
            while i < sectors:
                if covered[i]:
                    i += 1
                    continue
                j = i
                while (j + 1 < sectors and not covered[j + 1] and j + 1 - i < max_run
                       and ((j + 2 - i) * theta_sub + 2) * nz <= HULL_VERTEX_LIMIT
                       and _convex_run(b, i, j + 1, theta_sub, concave_tol)):
                    j += 1
                cols = slice(i * theta_sub, (j + 1) * theta_sub + 1)
                pieces.append(_piece(b["outer"][:, cols], b["axis"], all(b["intact"][i:j + 1])))
                i = j + 1
    return pieces


def _convex_run(band: Dict, i: int, j: int, theta_sub: int, tol: float) -> bool:
    """띠의 방위 칸 i..j 를 합쳐도 높이마다 단면(바깥면 점 + 축 위 점)이 tol 안에서 볼록한지."""
    cols = slice(i * theta_sub, (j + 1) * theta_sub + 1)
    for k in range(len(band["zs"])):
        pts = np.vstack([band["outer"][k, cols, :2], band["axis"][k, :2][None, :]])
        if concavity(pts) > tol:
            return False
    return True
