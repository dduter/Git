"""ARM #2 위치 측정 커튼: 커튼 배치와 원 맞춤 · 검증 (Isaac Sim 없이 실행).

    python3 -m pytest -q isaacsim/scene/conveyor_diverter/tests
"""
from dataclasses import replace
from pathlib import Path
import sys

import numpy as np
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from conveyor_diverter import bypass_tunnel as bt  # noqa: E402
from conveyor_diverter import diverter as dv  # noqa: E402
from conveyor_diverter import drum_locator as dl  # noqa: E402
from conveyor_diverter import overpack_cell as oc  # noqa: E402


@pytest.fixture(scope="module")
def tunnel():
    return bt.load_tunnel(next(s for s in dv.load_specs() if s.route == dv.BYPASS))


@pytest.fixture(scope="module")
def cell():
    return oc.load_cell()


@pytest.fixture(scope="module")
def locators(tunnel, cell):
    stand, overpack = dl.load_locators(tunnel, cell)
    assert stand is not None and overpack is not None
    return stand, overpack


def _hits(spec, center, radius=None, sigma=0.0, seed=0):
    rng = np.random.default_rng(seed)
    r = spec.radius if radius is None else radius
    return {c.name: dl.add_noise(dl.ray_hits(c, center, r), c, sigma, rng) for c in spec.curtains}


def test_curtains_stay_outside_belts_and_lane(tunnel, cell, locators):
    stand, overpack = locators
    assert [c.name for c in stand.curtains] == ["StandLeft", "StandRight", "StandEnd"]
    for c in stand.curtains:
        u, v = tunnel.uv(c.origin[:2])
        # 투광기는 레일 바깥이거나 끝 막음판 너머, 몸통 높이(보강 링 사이)
        assert abs(v) > tunnel.half_width or u > tunnel.end_u + tunnel.rail_thickness
        assert 0.303 < c.origin[2] - tunnel.belt_z < 0.574
        # 광선은 받침 중심 쪽으로
        to_center = np.array(tunnel.stand_xy) - np.array(c.origin[:2])
        assert float(to_center @ np.array(c.forward)) == pytest.approx(c.max_range)
    for c in overpack.curtains:
        a, b = cell.ab(c.origin[:2])
        # 팔레트가 지나는 두 쪽(들어오는 벨트 a < 0, 출구 벨트 b > 0)이 아님
        assert a > cell.guide_offset + cell.guide_thickness or b < -(cell.guide_offset + cell.guide_thickness)
        assert cell.overpack_base_z + 0.01 < c.origin[2] < cell.rim_z


@pytest.mark.parametrize("offset", [(0.0, 0.0), (0.012, -0.008), (-0.06, 0.04), (0.09, 0.07)])
def test_stand_center_from_curtains(tunnel, locators, offset):
    stand, _ = locators
    center = np.array(tunnel.stand_xy) + np.array(offset)
    result = dl.locate(stand, _hits(stand, center, sigma=stand.noise, seed=3))
    assert result.ok, result.reason
    assert np.linalg.norm(np.array(result.xy) - center) < 0.001
    assert all(n >= stand.min_hits for n in result.hits.values())


@pytest.mark.parametrize("offset", [(0.0, 0.0), (0.025, -0.02), (-0.04, 0.03)])
def test_overpack_center_from_curtains(cell, locators, offset):
    _, overpack = locators
    center = np.array(cell.load_xy) + np.array(offset)
    result = dl.locate(overpack, _hits(overpack, center, sigma=overpack.noise, seed=5))
    assert result.ok, result.reason
    assert np.linalg.norm(np.array(result.xy) - center) < 0.0015


def test_noise_free_fit_is_exact(tunnel, locators):
    stand, _ = locators
    center = np.array(tunnel.stand_xy) + np.array((0.031, -0.017))
    result = dl.locate(stand, _hits(stand, center))
    assert result.ok and np.linalg.norm(np.array(result.xy) - center) < 1e-6
    assert result.radius_free == pytest.approx(stand.radius, abs=1e-6) and result.rms < 1e-6


def test_wrong_radius_is_rejected(tunnel, locators):
    """반지름이 다른 원통(다른 물체 · 기운 드럼의 타원 단면)은 반지름 검증에 걸립니다."""
    stand, _ = locators
    result = dl.locate(stand, _hits(stand, tunnel.stand_xy, radius=stand.radius + 0.02))
    assert not result.ok and "반지름" in result.reason


def test_too_few_hits_is_rejected(tunnel, locators):
    stand, _ = locators
    hits = _hits(stand, tunnel.stand_xy)
    hits["StandEnd"] = hits["StandEnd"][:stand.min_hits - 1]
    result = dl.locate(stand, hits)
    assert not result.ok and "StandEnd" in result.reason


def test_far_from_nominal_is_rejected(tunnel, locators):
    stand, _ = locators
    tight = replace(stand, max_offset=0.02)
    center = np.array(tunnel.stand_xy) + np.array((0.05, 0.0))
    result = dl.locate(tight, _hits(tight, center))
    assert not result.ok and "명목" in result.reason


def test_stray_point_is_dropped(tunnel, locators):
    """원에서 벗어난 점(커튼 앞을 지나는 다른 물체)은 빼고 다시 맞춥니다."""
    stand, _ = locators
    center = np.array(tunnel.stand_xy) + np.array((0.02, 0.01))
    hits = _hits(stand, center, sigma=stand.noise, seed=7)
    first = np.array(hits["StandLeft"][len(hits["StandLeft"]) // 2])
    hits["StandLeft"][len(hits["StandLeft"]) // 2] = tuple(first + 0.03 * np.array(stand.curtains[0].forward) * -1.0)
    result = dl.locate(stand, hits)
    assert result.ok, result.reason
    assert result.used == sum(len(v) for v in hits.values()) - 1
    assert np.linalg.norm(np.array(result.xy) - center) < 0.001


def test_disabled_returns_none(tunnel, cell, tmp_path):
    config = tmp_path / "repack.yaml"
    config.write_text("locator:\n  enabled: false\n", encoding="utf-8")
    assert dl.load_locators(tunnel, cell, config) == (None, None)


def test_failed_measurement_still_gives_center(tunnel, locators):
    """검증을 못 지나도 맞춘 중심은 돌려줍니다 (런타임은 max_attempts 뒤 이 값으로 집음)."""
    stand, _ = locators
    center = np.array(tunnel.stand_xy) + np.array((0.01, 0.02))
    result = dl.locate(stand, _hits(stand, center, radius=stand.radius + 0.02))
    assert not result.ok and result.xy is not None
    assert np.linalg.norm(np.array(result.xy) - center) < 0.03
    hits = _hits(stand, center)
    hits["StandEnd"] = hits["StandEnd"][:2]
    result = dl.locate(stand, hits)
    assert not result.ok and result.xy is not None
