"""Forklift B 리프트 링크 충돌 형상 (lift_collision.json, install_lift_collision_shapes) 확인. Isaac Sim 없이 돕니다.

  python3 -m pytest -q isaacsim/forklift_b/lift_collision/tests
마지막 테스트는 pxr (usd-core) 가 있을 때만 돕니다 (isaacsim/scene/.venv/bin/python -m pytest ...).
"""
from pathlib import Path
import sys

import numpy as np
import pytest

ISAACSIM_DIR = Path(__file__).resolve().parents[3]
if str(ISAACSIM_DIR) not in sys.path:
    sys.path.append(str(ISAACSIM_DIR))

from forklift_b.forklift_rig import (  # noqa: E402
    LIFT_COLLISION_DEFAULT_GROUPS,
    LIFT_COLLISION_GROUPS,
    LIFT_LINK_MASS_KG,
    LIFT_SOURCE_MESH,
    install_lift_collision_shapes,
    load_lift_collision,
)
from forklift_b.forklift_safety import FORK_CENTER_FROM_ORIGIN_M, FORK_TOP_ABOVE_LIFT_ORIGIN_F702_M  # noqa: E402

DATA = load_lift_collision()
L2V = np.array(DATA["lift_to_vehicle"])
PALLET_HALF_M = 0.68                                         # 1.36 m 4 방향 팔레트


def vehicle(points) -> np.ndarray:
    """lift 링크 좌표 -> 차체 좌표 (포크 쪽 -x, 왼쪽 +y, 위 +z)."""
    P = np.asarray(points, float)
    return (np.c_[P, np.ones(len(P))] @ L2V)[:, :3]


def hulls(groups=LIFT_COLLISION_GROUPS):
    return [h for h in DATA["hulls"] if h["group"] in groups]


def inside_any(Q, groups=LIFT_COLLISION_GROUPS, eps=0.002) -> np.ndarray:
    from scipy.spatial import ConvexHull

    m = np.zeros(len(Q), bool)
    for h in hulls(groups):
        E = ConvexHull(vehicle(h["points"])).equations
        m |= np.all(Q @ E[:, :3].T + E[:, 3] <= eps, axis=1)
    return m


def grid(x, y, z, n=(50, 30, 20)):
    return np.stack(np.meshgrid(np.linspace(*x, n[0]), np.linspace(*y, n[1]), np.linspace(*z, n[2]), indexing="ij"), -1).reshape(-1, 3)


def test_hulls_are_closed_convex_meshes_within_physx_limits():
    names = [h["name"] for h in DATA["hulls"]]
    assert len(names) == len(set(names)) == DATA["summary"]["hulls"]
    for h in DATA["hulls"]:
        P, F = np.array(h["points"]), np.array(h["faces"])
        assert 4 <= len(P) <= 64, h["name"]                    # PhysX convexHull 꼭짓점 한도
        assert F.min() >= 0 and F.max() < len(P)
        assert h["group"] in LIFT_COLLISION_GROUPS
        a, b, c = P[F[:, 0]], P[F[:, 1]], P[F[:, 2]]
        n = np.cross(b - a, c - a)
        assert np.all(np.einsum("ij,ij->i", n, a - P.mean(0)) > -1e-9), h["name"]   # 면이 바깥을 봄
        assert set(F.ravel()) == set(range(len(P)))           # 안쪽 꼭짓점 없음
    assert all(DATA["summary"]["per_group"][g] > 0 for g in LIFT_COLLISION_GROUPS)


def test_forks_match_the_rig_constants():
    for group, sign in (("fork_left", 1.0), ("fork_right", -1.0)):
        P = np.vstack([vehicle(h["points"]) for h in hulls((group,))])
        blade = P[P[:, 0] < -1.2]
        assert P[:, 0].min() == pytest.approx(-2.146, abs=0.005)               # 포크 끝
        assert blade[:, 2].max() == pytest.approx(FORK_TOP_ABOVE_LIFT_ORIGIN_F702_M, abs=0.005)
        assert blade[:, 2].min() > 0.17                                         # 리프트 0 에서 바닥에 닿지 않음
        assert np.all(sign * P[:, 1] > 0.24) and np.all(sign * P[:, 1] < 0.37)  # 포크 사이 0.5 m


def test_no_collision_shape_in_the_pallet_space_in_front_of_the_cab():
    front = DATA["summary"]["cab_front_x_m"]
    assert -1.2 < front < -1.05
    above = grid((-2.10, front - 0.01), (-0.62, 0.62), (0.25, 1.2))          # 포크 위 (팔레트 윗판 · 드럼)
    between = grid((-2.10, front - 0.01), (-0.22, 0.22), (0.0, 0.25))        # 두 포크 사이 (팔레트 가운데 블록)
    assert not inside_any(above).any()
    assert not inside_any(between).any()


def test_default_groups_leave_room_for_the_v5_load_but_the_cab_does_not():
    # 시설 실행 · v5 는 팔레트 가운데를 원점에서 FORK_CENTER_FROM_ORIGIN_M 앞까지 넣음
    load = grid((-(FORK_CENTER_FROM_ORIGIN_M + PALLET_HALF_M), -(FORK_CENTER_FROM_ORIGIN_M - PALLET_HALF_M)),
                (-PALLET_HALF_M, PALLET_HALF_M), (0.25, 1.3))
    assert not inside_any(load, LIFT_COLLISION_DEFAULT_GROUPS).any()
    assert inside_any(load, ("cab",)).any()
    assert "cab" not in LIFT_COLLISION_DEFAULT_GROUPS


def test_install_authors_hulls_in_the_rotated_lift_frame():
    Usd = pytest.importorskip("pxr.Usd")
    from pxr import Gf, UsdGeom, UsdPhysics

    stage = Usd.Stage.CreateInMemory()
    robot = UsdGeom.Xform.Define(stage, "/World/Robots/ForkliftB")
    lift = UsdGeom.Xform.Define(stage, "/World/Robots/ForkliftB/lift")
    lift.AddOrientOp().Set(Gf.Quatf(0.70710678, 0.0, 0.0, -0.70710678))   # 원본 에셋처럼 z 로 -90 도
    source = UsdGeom.Mesh.Define(stage, f"/World/Robots/ForkliftB/lift/{LIFT_SOURCE_MESH}")
    UsdPhysics.CollisionAPI.Apply(source.GetPrim())
    UsdGeom.Cube.Define(stage, "/World/Robots/ForkliftB/lift/LiftCarriage")        # 예전 상자

    made = install_lift_collision_shapes(stage, "/World/Robots/ForkliftB", LIFT_COLLISION_GROUPS)
    assert len(made) == len(DATA["hulls"])
    assert not stage.GetPrimAtPath("/World/Robots/ForkliftB/lift/LiftCarriage").IsActive()
    assert UsdPhysics.CollisionAPI(source.GetPrim()).GetCollisionEnabledAttr().Get() is False
    lift_mass = UsdPhysics.MassAPI(lift.GetPrim())
    assert lift_mass.GetMassAttr().Get() == pytest.approx(LIFT_LINK_MASS_KG)

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.guide])
    box = cache.ComputeRelativeBound(stage.GetPrimAtPath("/World/Robots/ForkliftB/lift/CollisionHulls"),
                                     robot.GetPrim()).ComputeAlignedRange()
    lo, hi = box.GetMin(), box.GetMax()
    assert lo[0] == pytest.approx(-2.146, abs=0.01) and hi[0] < -0.1         # 포크는 차체 -x 쪽
    assert lo[1] > -0.56 and hi[1] < 0.56                                     # 차 폭 안 (옆으로 나가지 않음)
    assert lo[2] > 0.17 and hi[2] < 2.55

    install_lift_collision_shapes(stage, "/World/Robots/ForkliftB")              # 기본 묶음: cab 을 끔
    for h in DATA["hulls"]:
        prim = stage.GetPrimAtPath(f"/World/Robots/ForkliftB/lift/CollisionHulls/{h['name']}")
        assert prim.IsActive() == (h["group"] in LIFT_COLLISION_DEFAULT_GROUPS)
    with pytest.raises(ValueError):
        install_lift_collision_shapes(stage, "/World/Robots/ForkliftB", ("tines",))
