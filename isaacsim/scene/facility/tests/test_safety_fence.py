"""ARM #1 안전 펜스 기하와 뮤팅 라이트 커튼 판정 (Isaac Sim 없이)."""
from __future__ import annotations

import math
import sys
from pathlib import Path

import pytest
import yaml

SCENE_DIR = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SCENE_DIR))

from facility import safety_fence as sf  # noqa: E402

CFG = yaml.safe_load((SCENE_DIR / "facility" / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
FENCE = CFG["cells"]["kuka_1_sorter"]["safety_fence"]
HALF_W, REAR, FRONT = 0.69, 1.87, 1.87                   # ForkliftC (forklift_b/forklift_safety.py)


def _curtain(name):
    return next(c for c in sf.build_muting_curtains(FENCE) if c.name == name)


def _forklift(x, y, heading=math.pi / 2):
    return sf.rect_footprint((x, y), heading, FRONT, REAR, HALF_W)


def _person(x, y, r=0.25):
    return [(x - r, y - r), (x + r, y - r), (x + r, y + r), (x - r, y + r)]


def test_two_narrow_openings_one_per_load_dock():
    curtains = sf.build_muting_curtains(FENCE)
    assert [c.name for c in curtains] == ["LoadA", "LoadB"]
    for c, dock in zip(curtains, ("load_a", "load_b")):
        x = CFG["pallet_zones"][dock]["center_xy"][0]
        a, b = c.span
        assert x - HALF_W - a >= 0.2 and b - (x + HALF_W) >= 0.2              # 양옆 여유 0.2 m 이상
        assert b - a <= 2.0                                                    # 개구부 폭 최소화


def test_forklift_entering_and_leaving_mutes_without_stop():
    c = _curtain("LoadA")
    x, t, states = 13.60, 0.0, set()
    for k in range(200):                                   # 0.5 m/s 로 들어가 적재 자리 앞까지
        y = 16.0 + 0.5 * t
        if y > 20.96:
            break
        states.add(c.update(t, [_forklift(x, y)]))
        t += 0.05
    for _ in range(200):                                   # 적재 자리에서 10 s 머묾 (팔레트 들기)
        states.add(c.update(t, [_forklift(x, 20.96)]))
        t += 0.05
    y = 20.96
    while y > 16.0:                                        # 후진으로 나감
        states.add(c.update(t, [_forklift(x, y)]))
        y -= 0.5 * 0.05
        t += 0.05
    states.add(c.update(t, []))
    assert "tripped" not in states and "muted" in states and c.state == "clear"
    assert [e["event"] for e in c.events] == ["mute_start", "mute_end"]


def test_person_walking_in_trips_the_curtain():
    c = _curtain("LoadA")
    t = 0.0
    for k in range(60):                                    # 1.2 m/s 로 걸어 들어감
        y = 19.8 + 1.2 * t
        c.update(t, [_person(13.6, y)])
        t += 0.05
    assert c.state == "tripped"


def test_person_following_after_forklift_left_trips():
    c = _curtain("LoadB")
    t = 0.0
    for k in range(40):
        c.update(t, [_forklift(15.6, 18.5 + 0.06 * k)])     # 지게차 진입 -> 뮤팅
        t += 0.05
    assert c.state == "muted"
    c.update(t, [])                                        # 지게차가 사라짐 (다 빠짐) -> 뮤팅 끝
    assert c.state == "clear"
    c.update(t + 0.05, [_person(15.6, 21.0)])              # 사람이 커튼 위에 바로 나타남
    assert c.state == "tripped"


def test_trip_resets_only_after_curtain_clear():
    c = _curtain("LoadA")
    c.update(0.0, [_person(13.6, 21.0)])
    assert c.state == "tripped"
    c.update(1.0, [])
    c.update(2.0, [])
    assert c.state == "tripped"
    c.update(1.0 + c.spec.reset_after_clear_s + 0.01, [])
    assert c.state == "clear"


def test_mute_times_out():
    c = _curtain("LoadA")
    t = 0.0
    for k in range(60):
        c.update(t, [_forklift(13.6, 18.5 + 0.05 * k)])
        t += 0.05
    assert c.state == "muted"
    c.update(t + c.spec.max_mute_s + 1.0, [_forklift(13.6, 21.0)])
    assert c.state == "tripped"


def test_panel_rects_skip_wall_side_and_openings():
    rects = sf.panel_rects(FENCE)
    y1 = float(FENCE["rect_xy"][3])
    assert not any(abs((r[2] + r[3]) / 2.0 - y1) < 1e-9 for r in rects)          # 북쪽 = 벽
    divider = [r for r in rects if r[0] < 14.6 < r[1] and abs((r[2] + r[3]) / 2.0 - float(FENCE["rect_xy"][1])) < 1e-9]
    assert len(divider) == 1                                                   # Load A · B 출입구 사이 칸막이

