"""steel_pallet_v2 상판 조각: 볼록 조각 수를 줄여도 덮는 영역(갈고리 창 포함)은 그대로인지 확인."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))

from conveyor_diverter import steel_pallet_v2 as sp  # noqa: E402


def _area(poly):
    return 0.5 * sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]))


def _inside(poly, x, y, eps=1e-9):
    """볼록 다각형(반시계) 안쪽인가 (경계 제외)."""
    return all((x1 - x0) * (y - y0) - (y1 - y0) * (x - x0) > eps for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]))


def test_convex_cells_are_fewer_convex_and_counterclockwise():
    cells = sp.deck_convex_cells()
    assert len(cells) == 32 < len(sp.deck_cells()) == 120
    for poly in cells:
        assert _area(poly) > 0.0                                   # 반시계 (윗면 법선 +z)
        for a, b, c in zip(poly, poly[1:] + poly[:1], poly[2:] + poly[:2]):
            cross = (b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])
            assert cross >= -1e-12                                 # 오목 꼭짓점 없음 (일직선은 허용)


def test_convex_cells_cover_exactly_the_original_deck():
    old, new = sp.deck_cells(), sp.deck_convex_cells()
    assert sum(_area(p) for p in new) == pytest.approx(sum(_area(p) for p in old), rel=1e-12)
    n, half = 137, sp.SIZE / 2.0
    for i in range(n):
        for j in range(n):
            x, y = -half + (i + 0.5) * sp.SIZE / n, -half + (j + 0.5) * sp.SIZE / n
            in_old = any(_inside(p, x, y) for p in old)
            in_new = any(_inside(p, x, y) for p in new)
            if in_old != in_new:                                   # 조각 경계 위의 점만 허용
                assert any(_inside(p, x, y, eps=-1e-6) for p in (new if in_old else old))


def test_hook_windows_stay_open():
    """갈고리 창(축 방향, INNER ~ OUTER 반지름 사이)은 어느 조각에도 덮이지 않는다."""
    cells = sp.deck_convex_cells()
    r = (sp.INNER_RADIUS + sp.OUTER_RADIUS) / 2.0
    for axis in range(4):
        for da in (-20.0, -10.0, 0.0, 10.0, 20.0):
            a = math.radians(90.0 * axis + da)
            assert not any(_inside(p, r * math.cos(a), r * math.sin(a), eps=-1e-9) for p in cells)
