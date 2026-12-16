"""200L 밴드 드럼 파손 형상 (Isaac Sim 없이 실행).

    python3 -m pytest -q isaacsim/scene/intake_inspection/tests
"""
import json
import math
from pathlib import Path
import sys

import numpy as np
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from intake_inspection import drum_damage as dd  # noqa: E402

S = dd.SHAPE


def drum_points(around=180, rows=160):
    """드럼 몸체 옆면 + 덮개 판 + 바닥판을 흉내 낸 점들 (드럼 좌표)."""
    theta = np.linspace(0.0, 2.0 * math.pi, around, endpoint=False)
    z = np.linspace(0.0, S.height, rows)
    T, Z = np.meshgrid(theta, z)
    side = np.c_[S.radius * np.cos(T.ravel()), S.radius * np.sin(T.ravel()), Z.ravel()]
    radius = np.linspace(0.0, 0.25, 12)
    R, T2 = np.meshgrid(radius, theta)
    lid = np.c_[R.ravel() * np.cos(T2.ravel()), R.ravel() * np.sin(T2.ravel()), np.full(R.size, 0.856)]
    floor = lid.copy()
    floor[:, 2] = 0.0
    return np.concatenate([side, lid, floor])


def move(V, W):
    return np.linalg.norm(W - V, axis=1)


@pytest.mark.parametrize("kind", dd.KINDS)
def test_same_seed_same_shape_and_other_seed_differs(kind):
    V = drum_points()
    a = dd.deform(V, dd.sample_params(kind, 11, 25.0))
    b = dd.deform(V, dd.sample_params(kind, 11, 25.0))
    c = dd.deform(V, dd.sample_params(kind, 12, 25.0))
    assert np.isfinite(a).all()
    assert np.array_equal(a, b)
    assert not np.allclose(a, c)
    assert move(V, a).max() > 0.015                               # 눈에 띄는 크기


@pytest.mark.parametrize("kind", dd.KINDS)
def test_face_direction_rotates_the_damage(kind):
    V = drum_points()
    face = 70.0
    rotation = math.radians(face)
    c, s = math.cos(rotation), math.sin(rotation)
    R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    params0, params1 = dd.sample_params(kind, 5, 0.0), dd.sample_params(kind, 5, face)
    # face 만큼 돌린 드럼에 face 방향 파손 = 기준 파손을 그대로 돌린 것
    assert np.allclose(dd.deform(V @ R.T, params1), dd.deform(V, params0) @ R.T, atol=1e-9)


def test_unknown_kind_and_bad_count_are_rejected():
    with pytest.raises(ValueError):
        dd.sample_params("melted", 1)
    with pytest.raises(ValueError):
        dd.sample_params("dents", 1, count=0)


@pytest.mark.parametrize("count", [1, 4, 9])
def test_dents_makes_the_requested_number_of_dents(count):
    params = dd.sample_params("dents", 3, 0.0, count=count, spread_deg=40.0)
    assert len(params["dents"]) == count
    for azimuth, zc, ru, rv, depth in params["dents"]:
        assert -40.0 <= azimuth <= 40.0
        assert S.dent_z[0] <= zc <= S.dent_z[1]
        assert 0.02 <= depth <= 0.05
    V = drum_points()
    W = dd.deform(V, params)
    r0, r1 = np.hypot(V[:, 0], V[:, 1]), np.hypot(W[:, 0], W[:, 1])
    assert (r1 <= r0 + 1e-12).all()                               # 안쪽으로만 들어감
    assert np.allclose(W[:, 2], V[:, 2])                          # 높이는 그대로
    deepest = max(d for *_, d in params["dents"])
    assert (r0 - r1).max() <= deepest + 1e-9
    assert (r0 - r1).max() > 0.7 * min(d for *_, d in params["dents"])
    lid = r0 < 0.2
    assert np.allclose(W[lid], V[lid])                            # 덮개 판 · 바닥판은 그대로


def test_dents_default_count_is_several():
    counts = {len(dd.sample_params("dents", seed)["dents"]) for seed in range(40)}
    assert counts <= set(range(2, 7)) and len(counts) > 2


def test_dent_side_is_a_wide_dent_across_the_lower_ring():
    V = drum_points(around=360, rows=300)
    p = dd.sample_params("dent_side", 2, 0.0)
    W = dd.deform(V, p)
    depth = np.hypot(V[:, 0], V[:, 1]) - np.hypot(W[:, 0], W[:, 1])
    assert np.allclose(W[:, 2], V[:, 2])
    assert p["depth"] * 0.95 < depth.max() <= p["depth"] * 1.19   # 바닥은 depth, 주름에서 최대 18 % 더
    deep = depth > 0.9 * p["depth"]
    assert deep.sum() > 50                                        # 바닥이 평평하게 넓음
    z = V[deep, 2]
    assert z.min() < S.ring_z[0] + S.ring_half and z.max() > S.ring_z[0] - S.ring_half   # 아래 보강 링에 걸침
    azimuth = np.degrees(np.arctan2(V[deep, 1], V[deep, 0]))
    assert np.abs(azimuth).max() < 30.0                           # 주 찌그러짐은 face 쪽
    # 반대쪽의 작은 찌그러짐
    far = np.abs(np.degrees(dd.angdiff(np.arctan2(V[:, 1], V[:, 0]), math.radians(p["second_offset_deg"])))) < 20.0
    assert p["second_depth"] * 0.8 < depth[far].max() <= p["second_depth"] + 1e-9
    untouched = (V[:, 2] < 0.1) | (V[:, 2] > 0.8) | (np.hypot(V[:, 0], V[:, 1]) < 0.2)
    assert np.allclose(W[untouched], V[untouched])


def test_crushed_top_only_changes_the_top_on_the_hit_side():
    V = drum_points()
    p = dd.sample_params("crushed_top", 3, 0.0)
    W = dd.deform(V, p)
    below = V[:, 2] < S.height - p["reach"] - 1e-9
    assert np.allclose(W[below], V[below])
    azimuth = np.abs(np.degrees(np.arctan2(V[:, 1], V[:, 0])))
    away = (azimuth > p["half_angle_deg"] + 1.0) & (np.hypot(V[:, 0], V[:, 1]) > 0.2)
    assert np.allclose(W[away], V[away])
    rim = (V[:, 2] > S.height - 0.01) & (azimuth < 5.0) & (np.hypot(V[:, 0], V[:, 1]) > 0.28)
    drop = (V[rim, 2] - W[rim, 2]).max()
    assert 0.7 * p["drop"] < drop <= p["drop"] + 1e-9             # 맞은 쪽 테두리가 내려앉음
    assert (W[:, 2] <= V[:, 2] + 1e-12).all()                     # 위로 올라가는 점은 없음


def test_crushed_top_flattens_the_rim_to_a_chord():
    # 밴드(가장 바깥 테두리) 높이의 점들
    theta = np.linspace(-math.pi, math.pi, 720, endpoint=False)
    rim = np.c_[S.rim_radius * np.cos(theta), S.rim_radius * np.sin(theta), np.full(theta.size, 0.869)]
    p = dd.sample_params("crushed_top", 3, 0.0)
    W = dd.deform(rim, p)
    chord = S.rim_radius * math.cos(math.radians(p["chord_deg"]))
    assert rim[:, 0].max() > chord + 0.02
    hit = np.abs(np.degrees(theta)) < 15.0
    assert (rim[hit, 0] > chord + 0.03).all()                     # 원래는 현 밖으로 3 cm 넘게 나와 있던 곳이
    assert (W[hit, 0] < chord).all()                              # 현 안쪽으로 눌림
    assert (W[:, 0] <= rim[:, 0] + 1e-12).all()


def test_buckle_zone_lies_between_the_lower_two_rings():
    z0, z1 = dd.buckle_zone()
    assert S.ring_z[0] + S.ring_half < z0 < z1 < S.ring_z[1] - S.ring_half
    assert z1 - z0 > 0.2


def test_buckled_shortens_the_drum_and_keeps_the_base():
    V = drum_points()
    p = dd.sample_params("buckled", 4, 0.0)
    W = dd.deform(V, p)
    z0, z1 = dd.buckle_zone()
    base = V[:, 2] <= z0
    assert np.allclose(W[base], V[base])
    top_centre = W[(np.hypot(V[:, 0], V[:, 1]) < 1e-9) & (V[:, 2] > 0.8)]
    assert len(top_centre)
    assert abs((0.856 - top_centre[0, 2]) - p["shorten"]) < 0.004          # 축 위에서는 줄어든 만큼만 내려감
    assert top_centre[0, 0] > 0.0                                          # face(+X) 쪽으로 기울어짐
    lean = math.degrees(math.atan2(top_centre[0, 0], top_centre[0, 2] - z0))
    assert abs(lean - p["lean_deg"]) < 0.3
    # 좌굴 구간의 반지름이 둘레를 따라 lobes 번 출렁임
    theta = np.linspace(0.0, 2.0 * math.pi, 360, endpoint=False)
    ring = np.c_[S.radius * np.cos(theta), S.radius * np.sin(theta), np.full(theta.size, (z0 + z1) / 2)]
    no_lean = dict(p, lean_deg=0.0)                               # 기울기를 빼고 좌굴 무늬만 봅니다
    bent = dd.deform(ring, no_lean)
    radius = np.hypot(bent[:, 0], bent[:, 1])
    assert radius.max() - radius.min() > 1.5 * p["amplitude"]
    spectrum = np.abs(np.fft.rfft(radius - radius.mean()))
    assert int(np.argmax(spectrum)) == p["lobes"]


def test_squashed_presses_one_face_flat_and_widens_the_other_axis():
    V = drum_points()
    p = dd.sample_params("squashed", 5, 0.0)
    W = dd.deform(V, p)
    ends = (V[:, 2] < 1e-9) | (np.abs(V[:, 2] - S.height) < 1e-9)
    assert np.allclose(W[ends], V[ends], atol=1e-6)               # 바닥과 맨 위는 그대로
    mid = np.abs(V[:, 2] - S.height / 2) < 0.01
    assert W[mid, 0].max() < S.radius - p["plate"] * 0.8          # 눌린 면
    assert W[mid, 0].min() < -S.radius * (1.0 - p["oval"]) + 0.01  # 반대쪽은 타원만
    assert W[mid, 1].max() > S.radius * (1.0 + 0.5 * p["oval"])   # 옆으로 퍼짐
    pressed = mid & (V[:, 0] > 0.23)                              # 판에 닿는 폭 안쪽
    assert pressed.sum() > 20 and np.ptp(W[pressed, 0]) < 0.01    # 눌린 면은 평평함
    assert np.allclose(W[:, 2], V[:, 2])


@pytest.mark.parametrize("kind", dd.KINDS)
def test_describe_is_json_and_keeps_the_seed(kind):
    record = dd.describe(dd.sample_params(kind, 9, 33.0, count=3 if kind == "dents" else None))
    again = json.loads(json.dumps(record))
    assert again["kind"] == kind and again["seed"] == 9 and again["face_deg"] == 33.0
    if kind == "dents":
        assert len(again["dents"]) == 3


def test_subdivide_quads_keeps_the_cylinder_and_quadruples_the_faces():
    around, rows = 16, 4
    theta = 2.0 * math.pi * np.arange(around + 1) / around        # 이음매 열은 따로 있음 (u = 0 과 1)
    z = np.linspace(0.0, 0.3, rows + 1)
    P, N, UV = [], [], []
    for i, t in enumerate(theta):
        for j, h in enumerate(z):
            P.append((S.radius * math.cos(t), S.radius * math.sin(t), h))
            N.append((math.cos(t), math.sin(t), 0.0))
            UV.append((i / around, j / rows))
    index = lambda i, j: i * (rows + 1) + j                       # noqa: E731
    F = [(index(i, j), index(i + 1, j), index(i + 1, j + 1), index(i, j + 1)) for i in range(around) for j in range(rows)]
    P, N, UV, F = np.array(P), np.array(N), np.array(UV), np.array(F)

    P2, N2, UV2, F2 = dd.subdivide_quads(P, N, UV, F)
    edges = around * (rows + 1) + (around + 1) * rows
    assert len(F2) == 4 * len(F)
    assert len(P2) == len(P) + edges + len(F) == len(N2) == len(UV2)
    assert np.array_equal(P2[: len(P)], P)                        # 원래 점은 그대로
    assert np.allclose(np.hypot(P2[:, 0], P2[:, 1]), S.radius)    # 새 점도 원통면 위
    assert np.allclose(np.linalg.norm(N2, axis=1), 1.0)
    assert np.allclose(N2[:, :2] * S.radius, P2[:, :2], atol=1e-9)
    assert UV2.min() >= 0.0 and UV2.max() <= 1.0
    # UV 와 위치가 계속 맞음: u = 각도 / 2pi, v = 높이 / 0.3
    angle = np.mod(np.arctan2(P2[:, 1], P2[:, 0]), 2.0 * math.pi) / (2.0 * math.pi)
    interior = (UV2[:, 0] > 1e-9) & (UV2[:, 0] < 1.0 - 1e-9)
    assert np.allclose(angle[interior], UV2[interior, 0], atol=1e-9)
    assert np.allclose(P2[:, 2] / 0.3, UV2[:, 1], atol=1e-9)
    # 면의 방향(바깥쪽)이 유지됨
    a, b, c = P2[F2[:, 0]], P2[F2[:, 1]], P2[F2[:, 2]]
    normal = np.cross(b - a, c - a)
    centre = P2[F2].mean(1)
    assert ((normal[:, :2] * centre[:, :2]).sum(1) > 0).all()
    # 한 번 더 세분해도 같은 성질
    P3, _, _, F3 = dd.subdivide_quads(P2, N2, UV2, F2)
    assert len(F3) == 16 * len(F) and np.allclose(np.hypot(P3[:, 0], P3[:, 1]), S.radius)


def test_shape_matches_the_asset_generator_constants():
    # make_drum_assets.py 는 pxr 이 있어야 import 되므로 값이 적힌 줄을 읽어 비교합니다.
    text = (SCENE_DIR / "assets" / "drum_overpack_band" / "make_drum_assets.py").read_text(encoding="utf-8")

    def has(line):
        return any(row.split("#")[0].strip() == line for row in text.splitlines())

    assert has("R_BODY = 567 / 2 * MM") and abs(S.radius - 0.2835) < 1e-12
    assert has("H_TOTAL = 884 * MM") and abs(S.height - 0.884) < 1e-12
    assert has("RING_Z = [286 * MM, 591 * MM, 801 * MM]") and S.ring_z == (0.286, 0.591, 0.801)
    assert has("RING_HALF = 17 * MM") and S.ring_half == 0.017
    assert has("BAND_APEX = (307.5 * MM, 869 * MM)") and S.rim_radius == 0.3075
    assert has("DENT_Z = (0.06, 0.82)") and S.dent_z == (0.06, 0.82)


# ---------------------------------------------------------------------------------------- 찌그러진 충돌체
def test_collider_constants_match_asset():
    text = (SCENE_DIR / "assets" / "drum_overpack_band" / "make_drum_assets.py").read_text(encoding="utf-8")
    assert 'convex_revolve(stage, root_path + "/Collision/Body", [(0.2835, 0.0), (0.2835, 0.856)])' in text
    assert 'convex_revolve(stage, root_path + "/Collision/Chime", [(0.2925, 0.0), (0.2925, 0.021)])' in text
    assert "[(0.2915, zc - RING_HALF), (0.2915, zc + RING_HALF)]" in text
    assert "[(0, 0.856), (0.286, 0.856), (0.3075, 0.869), (0.283, 0.884), (0, 0.884)]" in text
    assert dd.COLLIDER_CHIME == (0.2925, 0.021) and dd.COLLIDER_RING_RADIUS == 0.2915 and dd.COLLIDER_BODY_TOP == 0.856


def test_collider_spans_are_contiguous():
    spans = dd.collider_spans()
    assert spans[0][0][1] == 0.0 and spans[-1][-1][1] == pytest.approx(S.height)
    for a, b in zip(spans[:-1], spans[1:]):
        assert a[-1][1] == pytest.approx(b[0][1])


def test_concavity_of_convex_and_dented_outline():
    theta = np.linspace(0.0, math.pi / 2.0, 13)
    arc = np.c_[np.cos(theta), np.sin(theta)] * S.radius
    assert dd.concavity(np.vstack([arc, [[0.0, 0.0]]])) < 1e-9
    dented = arc.copy()
    dented[6] *= (S.radius - 0.02) / S.radius
    assert dd.concavity(np.vstack([dented, [[0.0, 0.0]]])) == pytest.approx(0.02, abs=0.003)


def test_piece_faces_are_valid():
    counts, indices = dd.piece_faces(5, 3)
    assert counts.sum() == len(indices) and indices.min() == 0 and indices.max() == 5 * 3 + 3 - 1


@pytest.mark.parametrize("kind", dd.KINDS)
def test_collision_pieces_respect_vertex_limit(kind):
    pieces = dd.collision_pieces(dd.sample_params(kind, seed=11, face_deg=30.0))
    assert pieces
    for piece in pieces:
        assert len(piece["points"]) == piece["n_theta"] * piece["n_z"] + piece["n_z"] <= dd.HULL_VERTEX_LIMIT
        assert np.isfinite(piece["points"]).all()


def test_dents_keep_far_side_as_few_intact_wedges():
    """찌그러짐이 라벨 쪽(±60 도)에만 있으면 반대쪽은 변형이 없어 큰 조각(90 도 이하, 구간 높이 전체)으로 합쳐집니다."""
    params = dd.sample_params("dents", seed=4, face_deg=0.0, count=2, spread_deg=20.0)
    pieces = dd.collision_pieces(params)
    intact = [p for p in pieces if p["intact"]]
    assert intact and len(pieces) < 24 * 19
    for piece in intact:
        outer = piece["points"][:piece["n_theta"] * piece["n_z"]]
        r = np.hypot(outer[:, 0], outer[:, 1])
        assert r.min() > S.radius - 0.001                   # 원래 원통 그대로


def _ray_radius(pieces, theta, z):
    """조각들(높이 z 에 가장 가까운 점 줄의 단면 볼록 껍질)이 방위 theta 로 뻗은 거리의 최댓값 = 그 방향의 충돌체 반지름."""
    d = np.array((math.cos(theta), math.sin(theta)))
    best = 0.0
    for piece in pieces:
        nt, nz = piece["n_theta"], piece["n_z"]
        outer = piece["points"][:nt * nz].reshape(nz, nt, 3)
        axis = piece["points"][nt * nz:]
        if not (outer[..., 2].min() <= z <= outer[..., 2].max()):
            continue
        k = int(np.argmin(np.abs(outer[:, 0, 2] - z)))
        hull = dd._hull2d(np.vstack([outer[k, :, :2], axis[k, :2][None, :]]))
        for a, b in zip(hull, np.roll(hull, -1, axis=0)):
            m = np.column_stack([d, a - b])                 # t * d = a + s * (b - a)
            if abs(np.linalg.det(m)) < 1e-12:
                continue
            t, s_ = np.linalg.solve(m, a)
            if t >= 0.0 and -1e-9 <= s_ <= 1.0 + 1e-9:
                best = max(best, float(t))
    return best


def test_dent_is_not_filled_by_hull():
    """찌그러짐 가운데 방향의 충돌체 반지름이 원래보다 찌그러짐 깊이의 0.6 배 넘게 안쪽에 있습니다 (볼록 껍질로 메워지지 않음).
    반대쪽은 원래 반지름 그대로."""
    params = {"kind": "dents", "seed": 0, "face_deg": 0.0, "dents": [(0.0, 0.45, 0.08, 0.08, 0.04)]}
    pieces = dd.collision_pieces(params)
    assert _ray_radius(pieces, 0.0, 0.45) < S.radius - 0.6 * 0.04
    assert _ray_radius(pieces, math.pi, 0.45) == pytest.approx(S.radius, abs=0.001)


def test_squashed_merges_convex_sections():
    """옆에서 눌린 드럼은 단면이 볼록해 옆 방위 칸과 합쳐집니다 (칸 하나씩 두는 것보다 훨씬 적음)."""
    pieces = dd.collision_pieces(dd.sample_params("squashed", seed=2))
    assert len(pieces) < 24 * 19 / 2
