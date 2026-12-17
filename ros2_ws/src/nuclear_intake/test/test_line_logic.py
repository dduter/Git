"""conveyor 노드의 판단 로직 (rclpy 없이): 빔 통과 판정, 분기 암, 끝 구간 정지, 경로 판정, 투입, 라인 배치 읽기."""
from pathlib import Path
import sys

import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from nuclear_intake.logic.conveyor import ConveyorLogic  # noqa: E402
from nuclear_intake.logic.feeding import Feeder, FeedPlan  # noqa: E402
from nuclear_intake.logic.layout import parse_layout  # noqa: E402
from nuclear_intake.logic.line import (BeamGate, DiverterController, EndStopSpec, JunctionSpec,  # noqa: E402
                                       LineController, OutfeedController)
from nuclear_intake.logic.routing import RoutingRules, decide  # noqa: E402

DT = 1.0 / 120.0
BEAMS = ("entry", "main_exit", "branch_exit")


def _layout_dict(**over):
    """Isaac Sim 쪽 ros_control.layout() 이 보내는 모양 (재포장 라인: 우회 + 제염 분기, 끝 구간 정지)."""
    data = dict(
        version=1, line_path="/World/IntakeLine", belt_speed_mps=0.32, beam_debounce_s=0.03, belts=["Main", "Outfeed"],
        junctions=[dict(name="Bypass", route="divert", beams=list(BEAMS), arm_open_deg=40.0, arm_swing_time_s=0.8),
                   dict(name="Decon", route="decon", beams=list(BEAMS), arm_open_deg=40.0, arm_swing_time_s=0.8)],
        routes=["straight", "divert", "decon"],
        end_stop=dict(junction="Bypass", end_beam="end", entry_junction="Decon", entry_beam="main_exit",
                      stop_time_s=0.3, start_time_s=0.5, restart_delay_s=0.5, entry_guard_m=0.2),
        feed=dict(interval_s=4.0, count=3, first_delay_s=1.0),
        routing=dict(dose_limit_msvh=2.0, on_no_result="divert", label_divert_on=["MISMATCH"]),
    )
    data.update(over)
    return data


def _junction(name="Bypass", route="divert"):
    return JunctionSpec(name, route, BEAMS, 40.0, 0.8, 0.03)


def _run(step, seconds, t0):
    """step(t) 를 seconds 동안 DT 마다 부르고 끝 시각을 돌려줍니다."""
    t = t0
    for _ in range(int(round(seconds / DT))):
        t += DT
        step(t)
    return t


# ---------------------------------------------------------------------- 빔
def test_beam_gate_ignores_flicker_and_reports_pass():
    gate = BeamGate("entry", debounce=0.03)
    assert gate.update(0.00, True) is None
    assert gate.update(0.01, False) is None             # 0.01 s 깜빡임은 무시
    assert not gate.occupied
    assert gate.update(0.10, True) is None
    assert gate.update(0.14, True) == "blocked"
    assert gate.update(1.00, False) is None
    assert gate.update(1.04, False) == "cleared"
    assert gate.passed == 1


# ---------------------------------------------------------------------- 분기 암
def test_diverter_opens_for_divert_and_closes_after_exit():
    ctrl = DiverterController(_junction())
    ctrl.request("divert")
    state = dict(entry=False, main_exit=False, branch_exit=False)
    t = _run(lambda t: ctrl.update(t, DT, state), 0.2, 0.0)
    state["entry"] = True
    t = _run(lambda t: ctrl.update(t, DT, state), 1.0, t)
    assert ctrl.angle == pytest.approx(40.0)            # 0.8 s 안에 다 엶
    state.update(entry=False, branch_exit=True)
    t = _run(lambda t: ctrl.update(t, DT, state), 0.5, t)
    state["branch_exit"] = False
    _run(lambda t: ctrl.update(t, DT, state), 1.0, t)
    assert [d.exited_via for d in ctrl.done] == ["divert"]
    assert ctrl.done[0].ok and ctrl.done[0].arm_ready
    assert ctrl.angle == pytest.approx(0.0)


def test_line_forwards_route_to_second_junction():
    line = LineController([_junction("Bypass", "divert"), _junction("Decon", "decon")])
    index = line.request("decon")
    beams = {"Bypass": dict(entry=False, main_exit=False, branch_exit=False),
             "Decon": dict(entry=False, main_exit=False, branch_exit=False)}

    def go(seconds, t, changes):
        for (j, b), v in changes.items():
            beams[j][b] = v
        return _run(lambda t: line.update(t, DT, beams), seconds, t)

    t = go(0.2, 0.0, {("Bypass", "entry"): True})
    t = go(0.2, t, {("Bypass", "entry"): False, ("Bypass", "main_exit"): True})
    t = go(0.2, t, {("Bypass", "main_exit"): False})
    assert line.controllers[0].angle == pytest.approx(0.0)      # 첫 분기는 직진
    t = go(1.0, t, {("Decon", "entry"): True})
    assert line.controllers[1].angle == pytest.approx(40.0)     # 둘째 분기가 엶
    t = go(0.3, t, {("Decon", "entry"): False, ("Decon", "branch_exit"): True})
    go(0.3, t, {("Decon", "branch_exit"): False})
    assert [(d.index, d.exited_via, d.ok) for d in line.done] == [(index, "decon", True)]


# ---------------------------------------------------------------------- 끝 구간 정지
def _end_spec():
    return EndStopSpec("Bypass", "end", "Decon", "main_exit", 0.3, 0.5, 0.5, 0.2, 0.32, 0.03)


def test_outfeed_stops_then_restarts_after_delay():
    ctrl = OutfeedController(_end_spec())
    out = {}
    t = _run(lambda t: out.update(v=ctrl.update(t, DT, True, False)), 0.5, 0.0)
    assert out["v"][0] == 0.0 and out["v"][1] == 1.0            # 끝 구간만 섬 (입구가 비어 본선은 돎)
    assert ctrl.holding_since is not None
    t = _run(lambda t: out.update(v=ctrl.update(t, DT, False, False)), 0.4, t)
    assert out["v"][0] == 0.0                                   # restart_delay 0.5 s 안
    _run(lambda t: out.update(v=ctrl.update(t, DT, False, False)), 0.8, t)
    assert out["v"][0] == pytest.approx(1.0)


def test_outfeed_holds_main_while_entry_blocked():
    ctrl = OutfeedController(_end_spec())
    out = {}
    _run(lambda t: out.update(v=ctrl.update(t, DT, True, True)), 0.5, 0.0)
    assert out["v"] == (0.0, 0.0)
    assert ctrl.main_holds == 1


# ---------------------------------------------------------------------- 경로 판정
RULES = RoutingRules(2.0, "divert", ("MISMATCH",))


@pytest.mark.parametrize("damaged, contaminated, dose, label, route", [
    (False, False, 0.5, None, "straight"),
    (True, True, 0.5, None, "divert"),          # 파손이 먼저
    (False, True, 0.5, None, "decon"),
    (False, False, 3.0, None, "divert"),        # 선량 초과
    (None, False, 0.5, None, "divert"),         # 외형 판정 없음 (on_no_result divert)
    (False, False, 0.5, "MISMATCH", "divert"),
])
def test_decide(damaged, contaminated, dose, label, route):
    assert decide(RULES, dose, damaged, label, contaminated=contaminated)[0] == route


# ---------------------------------------------------------------------- 투입
def test_feeder_counts_belt_time_and_retries():
    feeder = Feeder(FeedPlan(interval_s=2.0, count=2, first_delay_s=1.0), retry_s=0.5)
    feeder.advance(0.9, 1.0)
    assert not feeder.due(0.9, True)
    feeder.advance(0.5, 0.0)                    # 본선이 선 동안은 세지 않음
    assert not feeder.due(1.4, True)
    feeder.advance(0.2, 1.0)
    assert feeder.due(1.5, True) and not feeder.due(1.5, False)
    feeder.started()
    feeder.finished(False, 1.5, "자리 없음")
    assert not feeder.due(1.6, True) and feeder.due(2.0, True)
    feeder.started()
    feeder.finished(True, 2.0)
    feeder.advance(2.0, 1.0)
    feeder.started()
    feeder.finished(True, 4.0)
    assert feeder.done and not feeder.due(10.0, True)


# ---------------------------------------------------------------------- 라인 배치 · conveyor 판단
def test_parse_layout_reads_isaac_layout():
    layout = parse_layout(_layout_dict())
    assert [j.name for j in layout.junctions] == ["Bypass", "Decon"]
    assert layout.end_stop.entry_junction == "Decon" and layout.end_stop.belt_speed == 0.32
    assert layout.feed.count == 3 and layout.routing.label_divert_on == ("MISMATCH",)
    with pytest.raises(ValueError):
        parse_layout(_layout_dict(version=2))


def _beams(**blocked):
    out = {"Bypass": dict(entry=False, main_exit=False, branch_exit=False, end=False),
           "Decon": dict(entry=False, main_exit=False, branch_exit=False)}
    for key, value in blocked.items():
        junction, beam = key.split("__")
        out[junction][beam] = value
    return out


def test_conveyor_routes_gate_and_stops_on_estop():
    logic = ConveyorLogic(parse_layout(_layout_dict()))
    logic.set_mode(run=True)
    logic.fed(dict(index=1, serial="S1", t=1.0))
    route, reasons, drum = logic.gate(dict(index=1, t=2.0, dose_measured_msvh=0.5, damaged=True, contaminated=False,
                                           hits=["cam1"], source="model"))
    assert route == "divert" and drum["stage"] == "gated" and "cam1" in reasons[0]
    seq = 0
    t = 0.0
    for _ in range(60):
        seq, t = seq + 1, t + DT
        cmd = logic.tick(seq, t, _beams())
    assert cmd["belts"] == {"Main": 1.0, "Outfeed": 1.0}
    logic.set_mode(estop=True)
    for _ in range(60):                         # stop_time 0.3 s 안에 섬
        seq, t = seq + 1, t + DT
        cmd = logic.tick(seq, t, _beams())
    assert cmd["belts"] == {"Main": 0.0, "Outfeed": 0.0}
    assert not logic.want_feed(t)
    done = logic.exited(dict(index=1, t=9.0, exit="divert", lost=None, taken_by="tunnel"))
    assert done["ok"] and done["stage"] == "exited" and not logic.drums


def test_conveyor_feeds_on_interval():
    logic = ConveyorLogic(parse_layout(_layout_dict()), feed_retry_s=0.5)
    logic.set_mode(run=True, interval_s=2.0, count=1)
    seq, t, asked = 0, 0.0, 0
    for _ in range(int(5.0 / DT)):
        seq, t = seq + 1, t + DT
        logic.tick(seq, t, _beams())
        if logic.want_feed(t):
            asked += 1
            logic.feed_started()
            logic.feed_finished(True, t)
    assert asked == 1 and logic.feeder.done


def test_decon_drum_stays_tracked_until_mainline_pickup_and_exit():
    logic = ConveyorLogic(parse_layout(_layout_dict()))
    drum = logic._get(3)
    drum.update(route='decon', sensor_exit='decon')
    logic.decon_event(dict(event='decon_entered', index=3, t=10.))
    assert 3 in logic.drums and drum['stage'] == 'decon' and not logic.finished
    logic.decon_event(dict(event='decon_rejoined', index=3, t=30., decon={'outcome': 'pass'}))
    assert drum['stage'] == 'rejoined' and 3 in logic.drums
    logic.at_pickup(dict(index=3, t=40.))
    assert drum['stage'] == 'at_pickup'
    result = logic.exited(dict(index=3, t=45., exit='decon', final_exit='straight', taken_by='external'))
    assert result['ok'] and 3 not in logic.drums
