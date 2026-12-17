"""반입 라인 연결 (intake_link.py): 컨베이어 운전 모드 · 드럼 집계, Forklift C 임무 정하기 (rclpy 없이)."""
import ast
from pathlib import Path

import pytest

from nuclear_manager.intake_link import ForkliftDispatch, IntakeLink, LineControl, choose_slot, relay_topics

PKG = Path(__file__).resolve().parents[1]
SRC = PKG.parent
SLOTS = [[30.0, 10.0], [31.5, 10.0], [33.0, 10.0]]


def _exchange(rid="REQ-1", run="r1", grade="A", occupied=()):
    return dict(kind="exchange", id=rid, run=run, grade=grade, indices=[1, 2, 3, 4], job="J1", dock_xy=[13.6, 22.45],
                slots=SLOTS, occupied=list(occupied), t=10.0)


# ---------------------------------------------------------------------- 컨베이어
def test_line_mode_follows_start_stop_estop_reset():
    line = LineControl(run=True, interval_s=0.0, count=-1)
    assert line.mode() == dict(run=True, estop=False, interval_s=None, count=None)
    assert line.stop() == (True, "운전 멈춤") and line.mode()["run"] is False
    assert line.start()[0] and line.mode()["run"] is True
    line.trip("LINE_ESTOP")
    assert line.mode() == dict(run=False, estop=True, interval_s=None, count=None)
    assert line.start()[0] is False                                   # 비상 정지 중에는 거절
    assert line.reset()[0] and line.mode() == dict(run=False, estop=False, interval_s=None, count=None)   # 운전은 멈춘 채
    assert line.start()[0] and line.mode()["run"] is True


def test_facility_estop_keeps_the_line_stopped_until_the_facility_is_reset():
    line = LineControl(run=True, estop=True)                         # 시설 래치가 걸린 채로 뜸
    assert line.mode()["run"] is False and line.estop_reason == "FACILITY_ESTOP"
    ok, why = line.reset(facility_latched=True)
    assert not ok and "시설" in why and line.estop
    ok, why = line.start(facility_latched=True)
    assert not ok and "시설" in why
    assert line.reset(facility_latched=False)[0] and not line.estop


def test_drum_records_and_new_session():
    line = LineControl(interval_s=4, count=5)
    assert line.mode()["interval_s"] == 4 and line.mode()["count"] == 5
    assert line.on_conveyor_status(dict(session=1, ready=True)) is None
    for index, stage, route in ((1, "palletized", "straight"), (2, "lost", "divert"), (3, "gate", "")):
        line.on_drum(dict(session=1, drum_index=index, stage=stage, route=route, exit_route=route, ok=index != 2,
                          taken_by="", detail="", serial=""))
    st = line.status()
    assert st["fed"] == 3 and st["finished"] == 2 and st["on_line"] == [3] and st["palletized"] == [1] and st["lost"] == [2]
    assert st["wrong"] == [2] and st["exits"]["straight"] == 1
    note = line.on_conveyor_status(dict(session=2, ready=True))
    assert "새 재생 2" in note and line.status()["fed"] == 0


# ---------------------------------------------------------------------- 지게차
def test_choose_slot_takes_the_next_free_slot_then_wraps():
    assert choose_slot(SLOTS, [], 0) == 0
    assert choose_slot(SLOTS, [0], 0) == 1
    assert choose_slot(SLOTS, [1, 2], 1) == 0
    assert choose_slot(SLOTS, [0, 1, 2], 4) == 1                     # 다 찼으면 차례대로 (Isaac Sim 이 치움)
    with pytest.raises(ValueError):
        choose_slot([], [], 0)


def test_exchange_request_becomes_a_mission_with_the_slot_from_the_request():
    d = ForkliftDispatch()
    assert d.on_request(_exchange(occupied=[0])) == []
    (m,) = d.poll()
    assert m["kind"] == "exchange" and m["grade"] == "A" and m["slot"] == 1 and m["slot_xy"] == SLOTS[1]
    assert m["dock_xy"] == [13.6, 22.45] and m["run"] == "r1" and m["request"] == "REQ-1" and m["id"] == "EXCHANGE_A-1"
    assert d.busy and d.poll() == []
    d.on_request(_exchange("REQ-2"))                                  # 다음 교체는 다음 칸부터
    (m2,) = d.poll()
    assert m2["slot"] == 2 and m2["id"] == "EXCHANGE_A-2"


def test_resent_request_is_not_dispatched_twice_but_its_mission_is_resent():
    d = ForkliftDispatch()
    d.on_request(_exchange())
    assert d.on_request(_exchange()) == []                            # 아직 임무 전: 같은 요청을 버림
    (m,) = d.poll()
    assert d.on_request(_exchange()) == [m]                           # 답이 Isaac Sim 에 닿지 않았으면 같은 임무를 다시
    assert d.poll() == [] and d.sent == 1


def test_restock_waits_until_the_forklift_has_nothing_to_do():
    d = ForkliftDispatch()
    d.on_request(_exchange())
    d.on_request(dict(kind="restock", id="REQ-2", run="r1", count=4))
    (m,) = d.poll()
    assert m["kind"] == "exchange" and d.poll() == []                 # 교체가 끝나기 전에는 보충을 내지 않음
    d.on_event(dict(run="r1", event="PICK_DOCK_PALLET", id=m["id"]))
    assert d.poll() == []
    d.on_event(dict(run="r1", event="MISSION_DONE", id=m["id"], mission="EXCHANGE_A"))
    (r,) = d.poll()
    assert r["kind"] == "restock" and r["request"] == "REQ-2" and r["id"] == "RESTOCK-2"


def test_hold_stops_new_missions_and_release_sends_them():
    d = ForkliftDispatch()
    d.set_hold(True)
    d.on_request(_exchange())
    assert d.poll() == [] and d.status()["waiting"] == ["REQ-1"]
    d.set_hold(False)
    assert [m["request"] for m in d.poll()] == ["REQ-1"]


def test_failed_mission_stops_the_run_and_a_new_run_starts_over():
    d = ForkliftDispatch()
    d.on_request(_exchange())
    (m,) = d.poll()
    d.on_request(_exchange("REQ-2", grade="B"))
    d.on_event(dict(run="r1", event="MISSION_FAILED", id=m["id"], mission="EXCHANGE_A", step="pick", reason="막힘"))
    assert d.failed and d.poll() == [] and not d.busy
    d.on_event(dict(run="other", event="MISSION_DONE", id="x"))       # 다른 재생의 이벤트는 버림
    d.on_layout(dict(run="r2"))
    assert d.run == "r2" and d.failed is None and d.sent == 0
    d.on_request(_exchange("REQ-1", run="r2"))
    (m,) = d.poll()
    assert m["run"] == "r2" and m["slot"] == 0 and m["id"] == "EXCHANGE_A-1"


@pytest.mark.parametrize("bad", [dict(kind="exchange", id="R", run="r"), dict(kind="fly", id="R", run="r"),
                                 dict(kind="restock", run="r"), dict(_exchange(), grade="C")])
def test_bad_requests_are_refused(bad):
    with pytest.raises(ValueError):
        ForkliftDispatch().on_request(bad)


# ---------------------------------------------------------------------- 연결
def test_topics_stay_where_the_line_nodes_look():
    """conveyor 노드 · 웹 브리지 설정이 보는 토픽과 같음 (manager 가 nuclear_intake 의 manager 노드를 대신함)."""
    import yaml

    p = IntakeLink.PARAMS
    conveyor = yaml.safe_load((SRC / "nuclear_intake" / "config" / "intake.yaml").read_text(encoding="utf-8"))
    conveyor = conveyor["/intake/conveyor"]["ros__parameters"]
    assert conveyor["manager_mode_topic"] == f"{p['intake_manager_namespace']}/line_mode"
    assert conveyor["sim_namespace"] == p["intake_sim_namespace"]
    bridge = yaml.safe_load((SRC / "nuclear_intake_monitor_bridge" / "config" / "monitor_bridge.yaml").read_text(encoding="utf-8"))
    bridge = bridge["/intake/monitor_bridge"]["ros__parameters"]
    assert bridge["source_prefix"] == p["intake_monitor_prefix"]
    assert bridge["camera_nodes"] == p["intake_monitor_cameras"]
    assert bridge["gate_verdict_topic"] == p["intake_gate_verdict_topic"] and bridge["pickup_topic"] == p["intake_pickup_topic"]
    assert not (SRC / "nuclear_intake" / "nuclear_intake" / "manager_node.py").exists()


def test_intake_link_imports_no_simulator():
    tree = ast.parse((PKG / "nuclear_manager" / "intake_link.py").read_text(encoding="utf-8"))
    mods = {a.name.split(".")[0] for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
    mods |= {(n.module or "").split(".")[0] for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) and n.level == 0}
    assert not mods & {"isaacsim", "omni", "pxr", "carb", "nuclear_intake"}, mods


def test_relayed_topics_are_what_the_web_bridge_subscribes():
    import importlib.util

    spec = importlib.util.spec_from_file_location(
        "bridge_topics", SRC / "nuclear_intake_monitor_bridge" / "nuclear_intake_monitor_bridge" / "logic" / "topics.py")
    bridge = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(bridge)
    p = IntakeLink.PARAMS
    args = (p["intake_monitor_prefix"], p["intake_sim_namespace"], p["intake_monitor_cameras"], p["intake_gate_verdict_topic"],
            p["intake_pickup_topic"])
    relay, want = relay_topics(*args), bridge.source_topics(*args)
    direct = bridge.source_topics("", *args[1:])
    for name in ("sim", "layout", "gate", "pickup"):
        assert relay[name] == (direct[name], want[name])
    for cam in p["intake_monitor_cameras"]:
        assert relay[f"reply:{cam}"] == (direct["replies"][cam], want["replies"][cam])


def test_overpack_request_becomes_a_quarantine_mission():
    d = ForkliftDispatch()
    q = [[33.2, 9.0], [35.6, 9.0]]
    req = dict(kind="overpack", id="REQ-1", run="r1", unit=4, dock_xy=[16.95, 5.2], zone="Q1", slots=q, occupied=[0])
    assert d.on_request(req) == []
    (m,) = d.poll()
    assert m["kind"] == "overpack" and m["zone"] == "Q1" and m["slot"] == 1 and m["slot_xy"] == q[1]
    assert m["dock_xy"] == [16.95, 5.2] and m["unit"] == 4 and m["id"] == "OVERPACK_Q1-1"
    with pytest.raises(ValueError):
        ForkliftDispatch().on_request(dict(req, slots=[]))
