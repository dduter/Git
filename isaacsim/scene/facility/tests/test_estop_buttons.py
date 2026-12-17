"""ARM #1 펜스 비상정지 버튼 모형의 위치 규칙 (Isaac Sim 없이)."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest
import yaml

SCENE_DIR = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SCENE_DIR))

from facility import estop_buttons as eb  # noqa: E402

CFG = yaml.safe_load((SCENE_DIR / "facility" / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
FENCE = CFG["cells"]["kuka_1_sorter"]["safety_fence"]


def _opening_edges(o):
    return sorted((float(o["from"]), float(o["to"])))


def test_one_button_beside_every_access_opening_outside_the_fence():
    poses = eb.button_poses(FENCE)
    walls = set(FENCE.get("wall_sides") or ())
    access = [o for o in FENCE["openings"] if o["side"] not in walls and o.get("kind") in eb.ACCESS_KINDS]
    assert len(poses) == len(access) >= 4
    x0, y0, x1, y1 = FENCE["rect_xy"]
    for p, o in zip(poses, access):
        x, y = p["xy"]
        assert not (x0 < x < x1 and y0 < y < y1), p                  # 펜스 바깥 (위험 구역 밖)
        assert p["side"] not in walls
        assert eb.MIN_Z_M <= p["z"] <= eb.MAX_Z_M                     # 손 닿는 높이
        a, b = _opening_edges(o)
        u = x if p["side"] in ("south", "north") else y
        assert not (a <= u <= b), p                                   # 개구부 (지게차 · 컨베이어 통로) 안이 아님
        assert min(abs(u - a), abs(u - b)) == pytest.approx(eb.EDGE_OFFSET_M)   # 출입구 바로 옆
    for p in poses:                                                   # 다른 개구부 안에도 들지 않음
        for o in FENCE["openings"]:
            if o["side"] == p["side"]:
                a, b = _opening_edges(o)
                u = p["xy"][0] if p["side"] in ("south", "north") else p["xy"][1]
                assert not (a - 0.05 <= u <= b + 0.05), (p["name"], o)


def test_buttons_keep_clear_of_bollards_and_mushroom_is_large_enough():
    for p in eb.button_poses(FENCE):
        for bx, by in FENCE.get("bollards_xy") or []:
            assert math.hypot(p["xy"][0] - bx, p["xy"][1] - by) > 0.4, p["name"]
    assert eb.MUSHROOM_DIAMETER_M >= 0.04                             # ISO 13850 버섯형 최소 지름


def test_no_fence_no_buttons_and_blocked_side_is_rejected():
    assert eb.button_poses(None) == []
    tight = dict(FENCE, openings=[{"side": "east", "from": FENCE["rect_xy"][1], "to": FENCE["rect_xy"][3], "kind": "door"}])
    with pytest.raises(ValueError):
        eb.button_poses(tight)
