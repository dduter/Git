"""제염 루프 (decon_loop.py): 시설 설정으로 푼 형상, 본선 · 터널의 합류 자리, 다시 재기, 제어기 단계.

Isaac Sim 없이 돌립니다. 제어기는 드럼을 그 자리 벨트 · 모듈의 표면 속도로만 옮기는 간단한 모형으로 확인합니다
(미끄러짐 · 접촉은 없음: 물리는 intake_line.sh 에서 봅니다).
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
from conveyor_diverter import decon_loop as dl  # noqa: E402
from conveyor_diverter import diverter as dv  # noqa: E402

DT = 1.0 / 120.0


@pytest.fixture(scope="module")
def line():
    specs = dv.load_specs()
    specs = tuple(replace(s, branch_overrun=0.0) if s.route == dv.BYPASS else s for s in specs)
    tunnel = bt.load_tunnel(specs[0])
    return specs, tunnel, dl.load_decon(specs, tunnel)


def test_loop_follows_facility_layout(line):
    specs, tunnel, spec = line
    decon = next(s for s in specs if s.route == dv.DECON)
    lanes = {lane.name: lane for lane in spec.lanes}
    w = spec.half_width
    # 제염 분기 벨트 끝에서 이어지고, 세척대 · 통과 모듈 · 합류 자리 사이를 모듈 가장자리에서 가장자리로 잇습니다
    end = np.add(decon.junction_xy, (w + decon.branch_length) * np.array(decon.branch_dir))
    assert np.allclose(lanes[dl.INTAKE].start, end)
    wash, turn = spec.module(dl.WASH), spec.module(dl.TURN)
    merge, fail = spec.module(dl.MAIN_MERGE), spec.module(dl.TUNNEL_MERGE)
    assert np.allclose(lanes[dl.INTAKE].end, np.add(wash.center, np.multiply(-w, wash.in_dir)))
    assert np.allclose(lanes[dl.EAST].end, np.subtract(turn.center, np.multiply(w, turn.in_dir)))
    assert np.allclose(lanes[dl.RETURN].end, np.subtract(merge.center, np.multiply(w, merge.in_dir)))
    assert np.allclose(lanes[dl.FAIL_CHUTE].end, np.subtract(fail.center, np.multiply(w, fail.in_dir)))
    # 합류 자리는 본선 위와 터널 축 위
    assert abs(specs[0].junction_st(merge.center)[1]) < 1e-9
    assert abs(tunnel.uv(fail.center)[1]) < 1e-9
    # 셔터는 Intake · Return 위 (시설), 불합격 벨트 셔터는 부스 남쪽 벽 자리 (불합격 드럼만)
    assert {s.lane for s in spec.shutters if s.outcome is None} <= {dl.INTAKE, dl.RETURN}
    chute = [s for s in spec.shutters if s.lane == dl.FAIL_CHUTE]
    assert len(chute) == 1 and chute[0].outcome == dl.FAIL
    assert chute[0].center[1] == pytest.approx(spec.booth_south_y)
    assert chute[0].prim_path.startswith(spec.prim_path + "/")
    assert spec.fail_passage is not None and spec.fail_passage.half_width > spec.half_width
    # 붙잡힌 드럼의 앞면은 다음 모듈 hold_gap 앞
    for name in (dl.INTAKE, dl.RETURN, dl.FAIL_CHUTE):
        front = spec.hold_point(name) + spec.stop_lead + spec.drum_rim_radius
        assert front == pytest.approx(lanes[name].length - spec.hold_gap)


def test_merges_cut_host_belts_and_rails(line):
    specs, tunnel, spec = line
    (s0, s1), (u0, u1) = dl.merge_gaps(specs, tunnel, spec)
    assert s1 - s0 == pytest.approx(spec.belt_width) and u1 - u0 == pytest.approx(spec.belt_width)
    new_specs, new_tunnel = dl.with_merges(specs, tunnel, spec)
    first = new_specs[0]
    box, _ = first.belts()[dv.OUTFEED_BELT]
    center = first.junction_st(box.center[:2])[0]
    pieces = [(a + center, b + center) for a, b in first.belt_pieces(dv.OUTFEED_BELT)]
    assert len(pieces) == 2 and pieces[0][1] == pytest.approx(s0) and pieces[1][0] == pytest.approx(s1)
    assert (s0, s1) in first.near_rail_gaps
    assert next(s for s in new_specs if s.route == dv.DECON).branch_overrun == 0.0
    east = [b for b in new_tunnel.rails() if b.name.startswith("EastLeft")]
    assert len(east) == 2                                   # 불합격 벨트가 들어오는 북쪽 레일만 나뉨
    assert len([b for b in new_tunnel.rails() if b.name.startswith("EastRight")]) == 1
    assert len(new_tunnel.belt_pieces(bt.EAST_BELT)) == 2
    # 합류 모듈 자리를 뺀 나머지 벨트 길이는 그대로
    full = tunnel.belt_pieces(bt.EAST_BELT)
    assert sum(b - a for a, b in new_tunnel.belt_pieces(bt.EAST_BELT)) == pytest.approx(
        sum(b - a for a, b in full) - spec.belt_width)


def test_remeasure_is_repeatable_and_uses_limit():
    kw = dict(seed=7, noise_sigma_ratio=0.02, limit_msvh=2.0, residual_ratio=1.0)
    a, b = dl.remeasure(3, 1.2, **kw), dl.remeasure(3, 1.2, **kw)
    assert a == b and a["outcome"] == dl.PASS
    assert dl.remeasure(4, 2.6, **kw)["outcome"] == dl.FAIL
    assert dl.remeasure(5, 0.5, **kw, force_fail=[5])["outcome"] == dl.FAIL
    exact = dl.remeasure(6, 2.0, seed=7, noise_sigma_ratio=0.0, limit_msvh=2.0, residual_ratio=1.0)
    assert exact["outcome"] == dl.FAIL                      # 한도와 같으면 (2 이상) 재포장


# ---------------------------------------------------------------------------------------- 모형으로 돌려 보기
def _surface_velocity(spec, controller, xy, host_dirs):
    """드럼 중심이 놓인 표면의 속도 (모듈 > 루프 벨트 > 본선 · 터널 > 제염 분기 벨트)."""
    v = spec.belt_speed
    velocities = controller.velocities()
    for module in spec.modules:
        if spec.in_module(module.name, xy):
            return velocities[module.name]
    lane = spec.lane_of(xy, slack=0.0)
    if lane is not None:
        d = spec.lane(lane).direction
        return (d[0] * v * controller.lane_factor[lane], d[1] * v * controller.lane_factor[lane])
    for name, (origin, direction, half) in host_dirs.items():
        q = (xy[0] - origin[0]) * -direction[1] + (xy[1] - origin[1]) * direction[0]
        if abs(q) <= half:
            return (direction[0] * v, direction[1] * v)
    d = spec.lane(dl.INTAKE).direction                       # 제염 분기 벨트 (Intake 와 같은 방향)
    return (d[0] * v * controller.branch_factor, d[1] * v * controller.branch_factor)


def _run(spec, outcomes, starts, seconds=200.0, main=()):
    controller = dl.DeconController(spec)
    hosts = {"main": (spec.module(dl.MAIN_MERGE).center, spec.module(dl.MAIN_MERGE).host_dir, spec.half_width),
             "tunnel": (spec.module(dl.TUNNEL_MERGE).center, spec.module(dl.TUNNEL_MERGE).host_dir, spec.half_width)}
    start = spec.lane(dl.INTAKE).start
    pos, done, events, t = {}, {}, [], 0.0
    while t < seconds and (len(done) < len(outcomes)):
        for index, at in starts.items():
            if index not in pos and index not in done and t >= at:
                pos[index] = tuple(start)
                controller.receive(index, t)
        controller.update(t, DT, {i: p for i, p in pos.items() if i not in done}, main=main,
                          host={"main": 1.0, "tunnel": 1.0})
        for event, index in controller.take_events():
            events.append((round(t, 2), event, index))
            if event == "measure":
                controller.set_outcome(index, outcomes[index])
            elif event in ("rejoin", "to_tunnel"):
                done[index] = (event, pos[index])
        for index, p in pos.items():
            if index in done:
                continue
            vx, vy = _surface_velocity(spec, controller, p, hosts)
            pos[index] = (p[0] + vx * DT, p[1] + vy * DT)
        t += DT
    return controller, done, events


def test_pass_drum_rejoins_main_and_fail_drum_joins_tunnel(line):
    _, _, spec = line
    controller, done, events = _run(spec, {1: dl.PASS, 2: dl.FAIL}, {1: 0.0, 2: 6.0})
    assert done[1][0] == "rejoin" and done[2][0] == "to_tunnel"
    # 합류 모듈 가운데에 선 채로 넘김 (모형은 미끄러짐이 없어 stop_lead 로 맞춘 자리에 섬)
    assert np.allclose(done[1][1], spec.module(dl.MAIN_MERGE).center, atol=0.03)
    assert np.allclose(done[2][1], spec.module(dl.TUNNEL_MERGE).center, atol=0.03)
    kinds = [e for _, e, i in events if i == 1]
    assert kinds == ["washed", "measure", "rejoin"]
    # 둘째 드럼은 첫 드럼이 세척대를 비울 때까지 Intake 끝에서 붙잡힘
    assert controller.intake_holds >= 1
    assert not controller.busy


def test_merge_waits_for_a_gap_on_the_main_line(line):
    _, _, spec = line
    merge = spec.module(dl.MAIN_MERGE)
    blocker = (merge.center[0] - spec.half_width - 0.5, merge.center[1])     # 합류 자리 바로 상류에 선 본선 드럼
    controller, done, _ = _run(spec, {1: dl.PASS}, {1: 0.0}, seconds=120.0, main=[blocker])
    assert 1 not in done and controller.merge_waits[dl.MAIN_MERGE] > 1.0
    assert controller.lane_factor[dl.RETURN] == 0.0         # 복귀 벨트를 세우고 기다림


def test_fail_chute_shutter_opens_only_for_a_failed_drum(line):
    """불합격 벨트 셔터는 씻는 동안 닫혀 있고, 불합격이 나면 다 열린 뒤에야 드럼이 세척대를 떠남. 통과 드럼에는 열리지 않음."""
    _, _, spec = line
    name = next(s.name for s in spec.shutters if s.lane == dl.FAIL_CHUTE)
    controller = dl.DeconController(spec)
    wash = spec.module(dl.WASH).center
    controller.receive(1, 0.0)
    controller.drums[1].stage = "measuring"
    t = 0.0
    for _ in range(int(1.0 / DT)):                          # 씻는 중 (결과 없음): 닫힘
        controller.update(t, DT, {1: wash})
        t += DT
    assert controller.shutter[name] == 0.0
    controller.drums[1].since = -100.0
    controller.set_outcome(1, dl.FAIL)
    left_at, opening = None, []
    for _ in range(int(4.0 / DT)):
        controller.update(t, DT, {1: wash})
        opening.append(controller.shutter[name])
        if left_at is None and controller.drums[1].stage == "fail_out":
            left_at = len(opening)
        t += DT
    assert left_at is not None and opening[left_at - 2] >= 0.999   # 다 열린 다음 스텝에 떠남
    other = dl.DeconController(spec)
    other.receive(2, 0.0)
    other.drums[2].stage, other.drums[2].since = "measuring", -100.0
    other.set_outcome(2, dl.PASS)
    for k in range(int(2.0 / DT)):
        other.update(k * DT, DT, {2: wash})
    assert other.shutter[name] == 0.0

