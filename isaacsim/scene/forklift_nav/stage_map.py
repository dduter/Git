"""장면(USD 스테이지)의 충돌체를 계획용 격자에 더함 (pxr 만 씀: Isaac Sim 안이나 usd-core 가 있는 파이썬에서).

AMR 지도는 문 · 팔레트처럼 Nav2 가 모르는 것을 비워 두므로, 실제 장면의 충돌체 중 바닥 위 z_range 높이에 걸친 것을
축 정렬 상자(AABB)로 칠합니다. 비활성 프림(뺀 로봇 · 끈 팔레트)은 돌지 않고, skip_prefix 로 시작하는 것(지게차 자신, 바닥)은 뺍니다.
기울어진 물체는 AABB 가 커서 보수적으로 막힙니다.
"""
from __future__ import annotations

from typing import List, Sequence, Tuple

Box = Tuple[str, Tuple[float, float, float, float]]


def collider_boxes(stage, z_range: Sequence[float] = (0.06, 2.6), skip_prefix: Sequence[str] = (),
                   max_extent_m: float = 60.0) -> List[Box]:
    from pxr import Usd, UsdGeom, UsdPhysics

    cache = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.render,
                                                         UsdGeom.Tokens.guide, UsdGeom.Tokens.proxy])
    z0, z1 = float(z_range[0]), float(z_range[1])
    skip = tuple(p.rstrip("/") for p in skip_prefix)
    out: List[Box] = []
    it = iter(Usd.PrimRange(stage.GetPseudoRoot()))
    for prim in it:
        path = prim.GetPath().pathString
        if any(path == s or path.startswith(s + "/") for s in skip):
            it.PruneChildren()
            continue
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        en = UsdPhysics.CollisionAPI(prim).GetCollisionEnabledAttr().Get()
        if en is False:
            continue
        rng = cache.ComputeWorldBound(prim).ComputeAlignedRange()
        if rng.IsEmpty():
            continue
        mn, mx = rng.GetMin(), rng.GetMax()
        if mx[2] < z0 or mn[2] > z1:
            continue
        if (mx[0] - mn[0]) > max_extent_m or (mx[1] - mn[1]) > max_extent_m:
            continue
        out.append((path, (float(mn[0]), float(mn[1]), float(mx[0]), float(mx[1]))))
    return out
