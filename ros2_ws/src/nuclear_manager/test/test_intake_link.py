"""반입 라인 연결 (intake_link.py): 컨베이어 운전 모드 · 드럼 집계, Forklift C 임무 정하기 (rclpy 없이)."""
import ast
from pathlib import Path

import pytest

from nuclear_manager.intake_link import ForkliftDispatch, IntakeLink, LineControl, choose_position, choose_slot, patrol_slot_manifest, relay_topics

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


def test_exchange_fills_the_second_level_before_the_next_slot():
    """2 층 적재 (levels 2): 칸 0 바닥 -> 칸 0 2 층 -> 칸 1 바닥. Isaac Sim 이 찬 (칸, 층) 을 보냄."""
    d = ForkliftDispatch()
    occupied, got = [], []
    for k in range(3):
        d.on_request(dict(_exchange(rid=f"REQ-{k}"), levels=2, occupied_levels=[list(p) for p in occupied]))
        (m,) = d.poll()
        got.append((m["slot"], m["level"]))
        occupied.append((m["slot"], m["level"]))
        d.on_event(dict(run="r1", event="MISSION_DONE", id=m["id"]))
    assert got == [(0, 0), (0, 1), (1, 0)]
    assert m["slot_xy"] == SLOTS[1]
    # levels 가 없으면 예전처럼 바닥만 (level 0)
    d2 = ForkliftDispatch()
    d2.on_request(_exchange(occupied=[0]))
    (m2,) = d2.poll()
    assert (m2["slot"], m2["level"]) == (1, 0)
    assert choose_position(2, 2, [(1, 0), (1, 1)], 3) == (0, 0)


def _facility_zones():
    import yaml

    return yaml.safe_load((PKG / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))


def test_patrol_manifest_adds_forklift_pallets_to_the_facility_mockups():
    """순찰 점검 목록: 시설 모형 팔레트 (slots_xy, slot_tiers) 그대로 + 지게차가 놓은 칸 (2 층 · 드럼 일련번호) + Q1 오버팩."""
    fz = _facility_zones()
    base = patrol_slot_manifest(fz, None)["slots"]
    sz = fz["storage_zones"]
    assert [(s["zone"], s["slot_index"]) for s in base] == sorted(
        (z, i) for z, c in sz.items() for i in range(len(c.get("slots_xy") or [])))
    a0 = next(s for s in base if (s["zone"], s["slot_index"]) == ("A", 0))
    assert a0["tiers"] == sz["A"]["slot_tiers"][0] and "expected_serials" not in a0
    front = sz["A"]["floor_slot_markers_xy"][4]                      # 앞줄 첫 구획 (모형 팔레트 없음) = 칸 번호 4
    drums = lambda base_serial: [dict(serial=f"{base_serial}{k}", dx=dx, dy=dy)
                                 for k, (dx, dy) in enumerate(((0.34, 0.34), (-0.34, 0.34), (0.34, -0.34), (-0.34, -0.34)))]
    storage = dict(pallets=[dict(zone="A", slot=0, level=0, xy=front, drums=drums("L0-")),
                            dict(zone="A", slot=0, level=1, xy=front, drums=drums("L1-")),
                            dict(zone="Q1", slot=0, level=0, xy=[33.2, 9.0], kind="overpack", drums=[])])
    got = {(s["zone"], s["slot_index"]): s for s in patrol_slot_manifest(fz, storage)["slots"]}
    rec = got[("A", 4)]
    assert rec["tiers"] == 2 and rec["xy"] == [float(v) for v in front] and rec["source"] == "forklift"
    # 앞줄 칸의 바깥 면은 남쪽 (dy < 0): 층마다 바깥 왼쪽 · 오른쪽, 안쪽 왼쪽 · 오른쪽
    assert rec["expected_serials"] == ["L0-3", "L0-2", "L0-1", "L0-0", "L1-3", "L1-2", "L1-1", "L1-0"]
    q = [s for s in got.values() if s["zone"] == "Q1"]
    assert len(q) == 1 and q[0]["xy"] == [33.2, 9.0] and q[0]["tiers"] == 1
    assert len(got) == len(base) + 2


def test_exchange_and_overpack_respect_fixed_and_fifo_eviction():
    """초기 적재(fixed)는 건드리지 않고, 만재 시 오래된 적재(fifo)부터 재사용."""
    d = ForkliftDispatch()
    slots = [[35.2, 24.65], [32.5, 21.85], [35.2, 21.85]]
    fixed = [[0, 0]]
    occ, fifo, got = [(0, 0)], [], []
    for k in range(5):
        d.on_request(dict(kind="exchange", id=f"REQ-{k}", run="r1", grade="A", indices=[1, 2, 3, 4],
                          dock_xy=[13.6, 22.45], slots=slots, levels=2,
                          occupied_levels=[list(p) for p in occ], fixed=fixed, fifo=[list(p) for p in fifo]))
        (m,) = d.poll()
        pos = (m["slot"], m["level"])
        got.append(pos)
        occ.append(pos)
        fifo.append(pos)
        d.on_event(dict(run="r1", event="MISSION_DONE", id=m["id"]))
    assert got == [(0, 1), (1, 0), (1, 1), (2, 0), (2, 1)]
    # 6번째: 만재 -> 초기 적재 (0, 0) 제외 가장 오래된 (0, 1) 선택
    d.on_request(dict(kind="exchange", id="REQ-5", run="r1", grade="A", indices=[1, 2, 3, 4],
                      dock_xy=[13.6, 22.45], slots=slots, levels=2,
                      occupied_levels=[list(p) for p in occ], fixed=fixed, fifo=[list(p) for p in fifo]))
    (m6,) = d.poll()
    assert (m6["slot"], m6["level"]) == (0, 1)
    # 격리 저장 6칸 만재 시 FIFO 순 재사용
    qslots = [[33.2, 9.0], [35.6, 9.0], [33.2, 6.2], [35.6, 6.2], [38.0, 6.2], [40.4, 6.2]]
    d.on_request(dict(kind="overpack", id="OV-7", run="r1", unit=7, dock_xy=[16.95, 5.2], zone="Q1",
                      slots=qslots, occupied=[0, 1, 2, 3, 4, 5], fifo=[2, 0, 1, 3, 4, 5]))
    (mo,) = d.poll()
    assert mo["slot"] == 2


def test_forklift_dispatch_defers_while_patrol_occupies_lane_and_reports_active_lanes():
    import yaml
    from pathlib import Path
    from nuclear_manager.intake_link import ForkliftDispatch, patrol_occupied_storage_lanes

    zones = yaml.safe_load((Path(__file__).resolve().parents[1] / "config" / "facility_zones.yaml").read_text())

    # 1. 에어록 내부, HOME_SAFE, 청정 북쪽 뒤통로(y >= 25.0), Q_SAFE 대기 중은 잠그지 않음
    assert patrol_occupied_storage_lanes(zones, (29.20, 11.52)) == set()
    assert patrol_occupied_storage_lanes(zones, (29.00, 26.45)) == set()
    assert patrol_occupied_storage_lanes(zones, (35.20, 26.15)) == set()
    assert patrol_occupied_storage_lanes(zones, (29.20, 6.20), patrol_fsm="IDLE") == set()

    # 2. Q1/Q2 점검 중에는 QUARANTINE 잠금, 청정 전면/본선 주행 중에는 CLEAN 잠금
    assert patrol_occupied_storage_lanes(zones, (33.85, 3.00), patrol_fsm="PATROLLING") == {"QUARANTINE"}
    assert patrol_occupied_storage_lanes(zones, (35.20, 23.15), patrol_fsm="PATROLLING") == {"CLEAN"}

    # 3. QUARANTINE 이 잠겨 있는 동안 overpack 임무는 대기열에 보류되고, CLEAN 교체 임무는 정상 배차됨
    d = ForkliftDispatch()
    d.on_request(dict(kind="overpack", id="REQ-Q", run="r2", unit=1, dock_xy=[16.95, 5.2], zone="Q1",
                      slots=[[33.2, 9.0], [35.6, 9.0]], occupied=[]))
    d.on_request(dict(kind="exchange", id="REQ-A", run="r2", grade="A", indices=[1, 2, 3, 4],
                      dock_xy=[13.6, 22.45], slots=[[32.5, 21.85]], levels=1, occupied=[]))
    sent_clean = d.poll(blocked_lanes=["QUARANTINE"])
    assert [m["kind"] for m in sent_clean] == ["exchange"]
    assert d.active_lanes() == ["CLEAN"]
    assert d.status()["waiting"] == ["REQ-Q"]

    # 순찰 로봇이 격리 구역에서 퇴출하면 보류됐던 overpack 임무가 즉시 배차되고 완료 시 active_lanes 해제
    sent_q = d.poll(blocked_lanes=[])
    assert [m["kind"] for m in sent_q] == ["overpack"]
    assert d.active_lanes() == ["CLEAN", "QUARANTINE"]
    d.on_event(dict(run="r2", event="MISSION_DONE", id=sent_clean[0]["id"]))
    d.on_event(dict(run="r2", event="MISSION_DONE", id=sent_q[0]["id"]))
    assert d.active_lanes() == []
