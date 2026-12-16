"""우회 터널의 굽이 · 받침 구간 형상과 벨트 제어 (Isaac Sim 없이 실행).

    python3 -m pytest -q isaacsim/scene/conveyor_diverter/tests
"""
from dataclasses import replace
import math
from pathlib import Path
import sys

import numpy as np
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from conveyor_diverter import bypass_tunnel as bt  # noqa: E402
from conveyor_diverter import diverter as dv  # noqa: E402

DT = 1.0 / 120.0


@pytest.fixture(scope="module")
def bypass():
    return next(s for s in dv.load_specs() if s.route == dv.BYPASS)


@pytest.fixture(scope="module")
def tunnel(bypass):
    return bt.load_tunnel(bypass)


def test_corner_turns_about_inner_corner(tunnel):
    w = tunnel.half_width
    pivot, entry, exit_ = map(np.array, (tunnel.pivot_xy, tunnel.corner_entry_xy, tunnel.corner_exit_xy))
    # 드럼 중심의 길(입구 -> 출구)은 회전 중심에서 벨트 폭의 절반만큼 떨어진 원호
    assert np.linalg.norm(entry - pivot) == pytest.approx(w)
    assert np.linalg.norm(exit_ - pivot) == pytest.approx(w)
    omega = math.radians(tunnel.angular_speed_deg)
    for point, direction in ((entry, tunnel.in_dir), (exit_, tunnel.out_dir)):
        r = point - pivot
        velocity = omega * np.array((-r[1], r[0]))            # (0, 0, omega) x r
        assert velocity == pytest.approx(tunnel.belt_speed * np.array(direction), abs=1e-9)


def test_branch_belt_is_cut_at_corner_entry(bypass, tunnel):
    box, _ = replace(bypass, branch_overrun=0.0).belts()["Branch"]
    far = np.array(box.center[:2]) + box.size[1] / 2.0 * np.array(bypass.branch_dir)
    assert far == pytest.approx(np.array(tunnel.corner_entry_xy), abs=1e-9)
    # 기본(굽이 없음)은 벨트 폭의 절반만큼 더 깝니다
    box, _ = bypass.belts()["Branch"]
    far = np.array(box.center[:2]) + box.size[1] / 2.0 * np.array(bypass.branch_dir)
    assert np.linalg.norm(far - np.array(tunnel.corner_entry_xy)) == pytest.approx(bypass.half_width)


def test_straight_belts_meet_at_seam_and_carry_stand(tunnel):
    belts = tunnel.belts()
    east, stand = belts[bt.EAST_BELT][0], belts[bt.STAND_BELT][0]
    assert east.size[0] == pytest.approx(tunnel.seam_u)
    assert stand.size[0] == pytest.approx(tunnel.end_u - tunnel.seam_u)
    assert tunnel.uv(east.center)[0] + east.size[0] / 2.0 == pytest.approx(tunnel.uv(stand.center)[0] - stand.size[0] / 2.0)
    assert tunnel.seam_u < tunnel.stand_u < tunnel.end_u
    assert 0.0 < tunnel.shutter_u < tunnel.hold_u


def test_rails_clear_the_drum_path(tunnel):
    """굽이를 도는 드럼(중심이 원호 위)은 굽이 바깥 레일 · 안쪽 기둥과 rim 반지름보다 멀리 있습니다."""
    rails = {box.name: box for box in tunnel.rails()}
    pivot, w = np.array(tunnel.pivot_xy), tunnel.half_width
    start = math.atan2(*(np.array(tunnel.corner_entry_xy) - pivot)[::-1])
    for k in range(31):
        angle = start + tunnel.turn_sign * (math.pi / 2.0) * k / 30
        center = pivot + w * np.array((math.cos(angle), math.sin(angle)))
        for name in ("CornerOuterFar", "CornerOuterBack", "CornerPost"):
            box = rails[name]
            yaw = math.radians(box.yaw_deg)
            d = center - np.array(box.center[:2])
            local = np.array((d[0] * math.cos(yaw) + d[1] * math.sin(yaw), -d[0] * math.sin(yaw) + d[1] * math.cos(yaw)))
            gap = np.maximum(np.abs(local) - np.array(box.size[:2]) / 2.0, 0.0)
            assert float(np.linalg.norm(gap)) > tunnel.drum_rim_radius + 0.01, (name, k)


def _run(tunnel, drums, seconds, take_after=None, mouth=lambda t: False, beam=False):
    """굽이 뒤 곧은 구간을 1 차원으로 흉내: 드럼 중심 아래 벨트의 속도로 움직입니다. 받침에 선 뒤 take_after 초면 치웁니다.
    beam 이면 받침 정지 빔(드럼 몸통이 빔 자리를 덮으면 가려짐)으로 받침 벨트를 세웁니다."""
    control = bt.TunnelController(tunnel)
    log = []
    stood = {}
    t = 0.0
    while t < seconds:
        t += DT
        blocked = None
        if beam:
            blocked = any(abs(u - tunnel.stand_beam_u) <= tunnel.drum_body_radius for u in drums.values())
        factors = control.update(t, DT, [(tunnel.world_xy(u), tunnel.belt_z) for u in drums.values()], mouth(t),
                                 stand_blocked=blocked)
        for key, u in list(drums.items()):
            belt = bt.CORNER_BELT if u < 0.0 else (bt.EAST_BELT if u < tunnel.seam_u else bt.STAND_BELT)
            drums[key] = u + tunnel.belt_speed * factors[belt] * DT
            if control.holding_since is not None and abs(drums[key] - tunnel.stand_u) < 0.3 and key not in stood:
                stood[key] = t
            if take_after is not None and key in stood and t - stood[key] >= take_after:
                del drums[key]
        log.append((t, dict(drums), dict(factors), control.shutter))
    return control, log, stood


def test_stand_stops_drum_at_center(tunnel):
    drums = {1: tunnel.stand_u - 2.0}
    control, log, stood = _run(tunnel, drums, 12.0)
    assert 1 in stood
    assert drums[1] == pytest.approx(tunnel.stand_u, abs=0.01)
    assert control.stops == 1 and control.factor[bt.STAND_BELT] == 0.0
    assert control.factor[bt.EAST_BELT] == 1.0                 # 뒤에 드럼이 없으면 붙잡지 않음


def test_next_drum_waits_before_stand_belt_and_follows(tunnel):
    drums = {1: tunnel.stand_u - 1.0, 2: tunnel.stand_u - 3.0}
    control, log, stood = _run(tunnel, drums, 40.0, take_after=6.0)
    assert control.holds >= 1
    # 붙잡힌 동안 둘째 드럼의 앞면이 받침 벨트 입구를 넘지 않음
    held = [entry[1][2] for entry in log if 2 in entry[1] and 1 in entry[1] and entry[2][bt.EAST_BELT] == 0.0]
    assert held and max(held) + tunnel.drum_rim_radius < tunnel.seam_u
    assert 2 in stood and stood[2] > stood[1] + 6.0             # 첫 드럼을 치운 뒤에 받침으로


def test_mouth_keeps_branch_running_during_hold(tunnel):
    drums = {1: tunnel.stand_u - 1.0, 2: tunnel.stand_u - 2.5}
    control, log, _ = _run(tunnel, drums, 20.0, mouth=lambda t: 10.0 < t < 14.0)
    during = [entry[2] for entry in log if 11.0 < entry[0] < 13.5]
    assert all(f[bt.EAST_BELT] == 0.0 and f[bt.BRANCH_BELT] == 1.0 for f in during)
    after = [entry[2] for entry in log if entry[0] > 15.0]
    assert after[-1][bt.BRANCH_BELT] == 0.0 and control.branch_kept == 1


def test_shutter_opens_for_passing_drum(tunnel):
    drums = {1: tunnel.shutter_u - tunnel.shutter_open_before - 1.0}
    _, log, _ = _run(tunnel, drums, 25.0)
    opened = [entry[0] for entry in log if entry[3] >= 1.0]
    assert opened, "셔터가 다 열리지 않음"
    # 다 열렸을 때 드럼 앞면은 아직 셔터 앞
    u_at_open = next(entry[1][1] for entry in log if entry[3] >= 1.0)
    assert u_at_open + tunnel.drum_rim_radius < tunnel.shutter_u
    assert log[-1][3] == 0.0                                    # 지나간 뒤 닫힘


def test_load_rejects_branch_end_off_corner(bypass, tmp_path):
    with pytest.raises(ValueError, match="굽이 모듈 입구"):
        bt.load_tunnel(replace(bypass, branch_length=bypass.branch_length - 0.2))


def test_stand_beam_sits_on_stand_belt(tunnel):
    beam = tunnel.stand_beam()
    assert beam is not None and beam.name == bt.STAND_BEAM
    assert tunnel.seam_u < tunnel.stand_beam_u < tunnel.end_u
    # 빔은 받침 벨트를 가로지르고, 레일보다 높고 드럼 아래 보강 링보다 낮음
    a, b = tunnel.uv(beam.emitter[:2]), tunnel.uv(beam.receiver[:2])
    assert a[0] == pytest.approx(tunnel.stand_beam_u) and b[0] == pytest.approx(tunnel.stand_beam_u)
    assert min(abs(a[1]), abs(b[1])) > tunnel.half_width
    assert tunnel.rail_height < beam.emitter[2] - tunnel.belt_z < bt.RING1_BOTTOM_M


def test_stand_beam_stops_drum_at_center(tunnel):
    """ARM #1 끝 빔과 같은 방식: 빔이 끊기면 세워 드럼 중심이 받침 중심에 섭니다."""
    drums = {1: tunnel.stand_u - 2.0}
    control, _, stood = _run(tunnel, drums, 12.0, beam=True)
    assert 1 in stood and control.stops == 1 and control.factor[bt.STAND_BELT] == 0.0
    # 이 간이 모형에는 멈춤판이 없어 STAND_PUSH_M 만큼 더 갑니다 (실제로는 멈춤판 = 받침 중심 + 바닥 테 반지름에 닿아 섬)
    assert drums[1] == pytest.approx(tunnel.stand_u + bt.STAND_PUSH_M, abs=0.01)


def test_stand_guides_center_drum(tunnel):
    """받침 가이드: 평행 레일 안쪽 면이 드럼 바닥 테 + 틈, 멈춤판 앞면이 받침 중심 + 바닥 테 반지름."""
    boxes = {b.name: b for b in tunnel.pickup_guides()}
    assert set(boxes) == {"StandChannelLeft", "StandChannelRight", "StandFunnelLeft", "StandFunnelRight", "StandStopPlate"}
    for name in ("StandChannelLeft", "StandChannelRight"):
        u, v = tunnel.uv(boxes[name].center[:2])
        assert abs(v) - boxes[name].size[1] / 2.0 == pytest.approx(tunnel.drum_rim_radius + 0.008, abs=1e-6)
    u, v = tunnel.uv(boxes["StandStopPlate"].center[:2])
    assert u - boxes["StandStopPlate"].size[0] / 2.0 == pytest.approx(tunnel.stand_u + tunnel.drum_rim_radius, abs=1e-6)
    assert boxes["StandStopPlate"].center[2] + boxes["StandStopPlate"].size[2] / 2.0 < tunnel.belt_z + tunnel.stand_beam_height


def test_stand_beam_restarts_after_drum_taken(tunnel):
    drums = {1: tunnel.stand_u - 1.0, 2: tunnel.stand_u - 3.0}
    # 둘째 드럼은 약 14 s 에 받침에 서고 6 s 뒤 치워지므로, 그 전(18 s)까지만 봅니다
    control, log, stood = _run(tunnel, drums, 18.0, take_after=6.0, beam=True)
    assert 1 in stood and 2 in stood and stood[2] > stood[1] + 6.0
    assert control.stops == 2 and control.beam.passed == 1
    assert drums[2] == pytest.approx(tunnel.stand_u + bt.STAND_PUSH_M, abs=0.01)
