"""Forklift C 주행 계산을 ROS 2 노드로 나눈 것 (forklift_drive.py): Isaac Sim · rclpy 없이 메시지를 JSON 으로 오가게 해서 확인."""
import ast
import json
import math
from pathlib import Path
import sys

import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
for _p in (SCENE_DIR, SCENE_DIR.parent):
    if str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from conveyor_diverter import forklift_cell as fc  # noqa: E402
from conveyor_diverter import forklift_drive as fd  # noqa: E402
from conveyor_diverter import ros_control as rc  # noqa: E402

FEATURE_DIR = SCENE_DIR / "conveyor_diverter"


class LoopLink:
    """SimControlLink 대신: publish 를 JSON 으로 바꿔 DriveService 에 넘기고, 답을 받은 편지함에 쌓음 (ROS 2 없이)."""

    def __init__(self, service=None):
        self.service = service
        self.inbox = {name: [] for name in fd.TOPICS_IN}
        self.sent = {name: [] for name in fd.TOPICS_OUT}

    def publish(self, name, data):
        assert name in fd.TOPICS_OUT
        data = json.loads(json.dumps(data))                      # 경계를 넘는 것은 JSON 뿐
        self.sent[name].append(data)
        if self.service is None:
            return
        if name == "forklift/layout":
            self.service.on_layout(data)
        elif name == "forklift/mission":
            self.service.on_mission(data)
        else:
            cmd, events = self.service.on_state(data)
            if cmd is not None:                                 # SimControlLink 이 받는 것과 같이 읽음
                self.inbox["forklift/cmd"].append(rc.parse_object(json.dumps(cmd), "forklift/cmd"))
            self.inbox["forklift/events"] += [rc.parse_object(json.dumps(e), "forklift/events") for e in events]

    def take(self, name):
        out, self.inbox[name] = self.inbox[name], []
        return out

    def listeners(self, name):
        return 0 if self.service is None else 1


def _state(x=0.0, y=0.0, heading=0.0):
    from forklift_b.path_tracking.vehicle_model import VehicleState

    return VehicleState(x, y, heading, 0.0, 0.0)


def test_forklift_topics_are_a_control_part():
    assert "forklift" in rc.PARTS and rc.control_parts("ros")[-1] == "forklift"
    assert rc.EXTRA_OUT["forklift"] == fd.TOPICS_OUT and rc.EXTRA_IN["forklift"] == fd.TOPICS_IN
    assert rc.control_parts("line,forklift") == ("line", "forklift")
    with pytest.raises(ValueError):
        rc.control_parts("forklift")                             # 지게차도 line 의 연결 위에 있음
    assert rc.load_config().forklift_cmd_timeout > 0.0


def test_node_and_drive_modules_stay_out_of_isaac_sim():
    for name in ("forklift_node.py", "forklift_drive.py"):
        tree = ast.parse((FEATURE_DIR / name).read_text(encoding="utf-8"))
        mods = {a.name.split(".")[0] for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names}
        mods |= {(n.module or "").split(".")[0] for n in ast.walk(tree) if isinstance(n, ast.ImportFrom) and n.level == 0}
        assert not mods & {"isaacsim", "omni", "pxr", "carb"}, (name, mods)


def test_remote_driver_stops_until_the_node_answers():
    link = LoopLink()
    notes = []
    drv = fd.RemoteDriver(link, [(0.0, 0.0, 1.0, 1.0)], dt=0.05, cmd_timeout_s=0.5)
    layout = link.sent["forklift/layout"][0]
    assert layout["boxes"] == [[0.0, 0.0, 1.0, 1.0]] and layout["run"] == drv.run
    drv.add(dict(kind="restock", id="R-1"))
    assert drv.busy and drv.mission_names() == ["RESTOCK_ARM1_PALLET_STACK"]
    st = _state()
    for k in range(60):
        out = drv.step(st, (0.0, 0.0, 0.0), 0.1, False, 0.05 * k, 0.05, False)
        notes += out.notes
        assert out.v == 0.0 and out.phase == "waiting_ros" and out.lift == pytest.approx(0.1)
    assert len(notes) == 1 and "명령이 오지 않아" in notes[0]
    assert link.sent["forklift/state"][-1]["seq"] == 60 and link.sent["forklift/state"][-1]["run"] == drv.run
    # 다른 재생의 명령은 버림
    link.inbox["forklift/cmd"].append(dict(run="other", seq=99, v=1.0, steer=0.0, lift=0.0))
    assert drv.step(st, (0.0, 0.0, 0.0), 0.1, False, 3.1, 0.05, False).v == 0.0


def test_service_keeps_missions_that_arrive_before_the_layout():
    link = LoopLink()
    drv = fd.RemoteDriver(link, [], dt=0.05)
    service = fd.DriveService(log=lambda *a: None, threaded=False, controller="lqi")
    service.on_mission(link.sent["forklift/layout"] and dict(kind="restock", id="R-1", run=drv.run))
    assert service.driver is None
    service.on_layout(link.sent["forklift/layout"][0])
    assert service.driver.mission_ids() == ["R-1"]
    service.on_mission(dict(kind="restock", id="R-1", run=drv.run))     # 같은 임무를 다시 받아도 한 번만
    assert service.driver.mission_ids() == ["R-1"]
    assert service.on_layout(link.sent["forklift/layout"][0]) is False  # 같은 재생이면 그대로
    assert service.on_state(dict(run="other", seq=1)) == (None, [])
    with pytest.raises(ValueError):
        service.on_layout(dict(version=fd.LAYOUT_VERSION + 1, run="x"))
    service.close()


def test_node_restart_resends_unfinished_missions():
    link = LoopLink(fd.DriveService(log=lambda *a: None, threaded=False, controller="lqi"))
    drv = fd.RemoteDriver(link, [], dt=0.05)
    drv.add(dict(kind="restock", id="R-1"))
    spec, zones = fc.load_spec(), fc.load_facility()
    hx, hy, deg = fc.home_pose(spec, zones)
    st = _state(hx, hy, math.radians(deg))
    drv.step(st, (hx, hy, math.radians(deg)), 0.0, False, 0.0, 0.05, False)
    first = link.service.brain
    old = link.service
    old.close()
    link.service = fd.DriveService(log=lambda *a: None, threaded=False, controller="lqi")   # 노드를 다시 띄움 (latched layout)
    link.service.on_layout(link.sent["forklift/layout"][0])
    out = drv.step(st, (hx, hy, math.radians(deg)), 0.0, False, 0.05, 0.05, False)
    assert link.service.brain != first
    assert any("다시 보냅니다" in n for n in out.notes)
    assert link.service.driver.mission_ids() == ["R-1"]
    link.service.close()


def test_exchange_through_the_ros_boundary():
    """기구학 모델로 Load A 교체를 Isaac Sim 쪽 (RemoteDriver) 과 노드 쪽 (DriveService) 사이 JSON 만으로 돌림.
    (빈 팔레트는 공급 컨베이어가 보내므로 보충 임무는 돌리지 않음)"""
    from forklift_c.goal_nav.forklift_c_model import origin_from_ref
    from forklift_nav import nav_task as nt
    from forklift_nav.run_cpu import PidKinematicPlant
    from forklift_nav.speed_pid import pid_from_config
    from forklift_b.path_tracking.vehicle_model import KinematicForklift, VehicleState

    spec, zones = fc.load_spec(), fc.load_facility()
    m = fc.Missions(spec, zones)
    service = fd.DriveService(log=lambda *a: None, threaded=False, controller="lqi", spec=spec, zones=zones)
    link = LoopLink(service)
    dt = 0.05
    drv = fd.RemoteDriver(link, [], dt=dt, cmd_timeout_s=0.5)
    docks = {g: tuple(map(float, zones["pallet_zones"][f"load_{g.lower()}"]["center_xy"])) for g in fc.GRADES}
    placed = {"A": docks["A"], "B": docks["B"], "stack": m.stack_xy}
    h = m.size / 2.0 + 0.05
    version, carried, rel = 1, None, None

    def rects():
        return [(x - h, y - h, x + h, y + h) for key, (x, y) in placed.items() if key != carried]

    a_specs = fc.storage_slot_specs(zones, "A", levels=fc.stack_levels(spec))
    slot_idx = next(i for i, s in enumerate(a_specs) if s["pre_tiers"] == 0)
    slot_xy = a_specs[slot_idx]["xy"]
    drv.add(dict(kind="exchange", grade="A", slot=slot_idx, slot_xy=list(slot_xy), dock_xy=list(docks["A"]), id="EXCHANGE_A-1"))
    geom = nt.geometry(m.cfg)
    hx, hy, deg = fc.home_pose(spec, zones)
    plant = PidKinematicPlant(KinematicForklift(geom, VehicleState(hx, hy, math.radians(deg), 0.0, 0.0)), dt,
                              pid_from_config(m.cfg))
    t, lift, events, notes = 0.0, 0.0, [], []
    while (drv.busy or t < 1.0) and t < 900.0:
        st = plant.state()
        ox, oy = origin_from_ref(m.model, st.x, st.y, st.heading)
        out = drv.step(st, (ox, oy, st.heading), lift, carried is not None, t, dt, False, obstacles=(version, rects()),
                       others={})
        assert not drv.stale
        notes += out.notes
        plant.apply(out.v, out.steer)
        plant.advance()
        lift = out.lift                                             # 리프트는 명령대로 바로 섬
        c, s = math.cos(st.heading), math.sin(st.heading)
        if carried is not None:
            placed[carried] = (ox + rel[0] * c - rel[1] * s, oy + rel[0] * s + rel[1] * c)
        for ev in out.events:
            assert ev["run"] == drv.run
            events.append(ev["event"])
            if ev["event"] == "DISPENSE_EMPTY_STACK":
                placed.pop("stack")
                placed["pad"] = tuple(ev["xy"])
            elif ev["event"] in ("PICK_DOCK_PALLET", "PICK_EMPTY_STACK"):
                carried = "A" if ev["event"] == "PICK_DOCK_PALLET" else "pad"
                assert ev["id"] == ("EXCHANGE_A-1" if carried == "A" else "RESTOCK-2")
                dx, dy = placed[carried][0] - ox, placed[carried][1] - oy
                rel = (dx * c + dy * s, -dx * s + dy * c)
            elif ev["event"] in ("DROP_AT_STORAGE", "DROP_AT_ARM1_STACK"):
                assert math.hypot(placed[carried][0] - ev["drop_xy"][0], placed[carried][1] - ev["drop_xy"][1]) < 0.25
                placed[f"dropped_{carried}"] = placed.pop(carried)
                carried = None
            version += 1
        t += dt
    assert drv.completed == ["EXCHANGE_A"], drv.failed
    assert not any("ROS 2 주행 노드" in n for n in notes), notes              # 명령이 늘 왔으면 끊김 알림 없음
    assert "DROP_AT_STORAGE" in events
    assert not drv.busy and drv.summary()["remote"] is True and drv.cmds > 100
    service.close()


class ManagerLink(LoopLink):
    """LoopLink + nuclear_manager 대역: forklift/request 를 받아 임무를 정해 주행 노드와 Isaac Sim 에 함께 보냄 (manager 가 답하지
    않게 하려면 answer=False). 실제 규칙은 ros2_ws/src/nuclear_manager 의 intake_link.py (거기 테스트)."""

    def __init__(self, service=None, answer=True):
        super().__init__(service)
        self.sent["forklift/request"] = []
        self.answer, self.seq, self.answered = answer, 0, {}

    def publish(self, name, data):
        if name != "forklift/request":
            return super().publish(name, data)
        data = json.loads(json.dumps(data))
        self.sent[name].append(data)
        if not self.answer:
            return
        mission = self.answered.get(data["id"])
        if mission is None:
            self.seq += 1
            if data["kind"] == "exchange":
                slot = next(i for i in range(len(data["slots"])) if i not in data["occupied"])
                mission = dict(kind="exchange", grade=data["grade"], slot=slot, slot_xy=data["slots"][slot],
                               dock_xy=data["dock_xy"], id=f"EXCHANGE_{data['grade']}-{self.seq}")
            else:
                mission = dict(kind="restock", id=f"RESTOCK-{self.seq}")
            mission = dict(mission, run=data["run"], request=data["id"], by="nuclear_manager")
            self.answered[data["id"]] = mission
        if self.service is not None:
            self.service.on_mission(mission)
        self.inbox["forklift/mission"].append(rc.parse_object(json.dumps(mission), "forklift/mission"))

    def listeners(self, name):
        return 1 if (self.answer or name != "forklift/request") else 0


def test_isaac_asks_the_manager_and_takes_its_missions():
    """ROS 2 제어: Isaac Sim 은 사실 (적재 자리 · 저장 칸 · 찬 칸) 만 실어 청하고, manager 가 정한 임무를 받아 기록합니다."""
    link = ManagerLink()
    drv = fd.RemoteDriver(link, [], dt=0.05)
    slots = [[30.0, 10.0], [31.5, 10.0]]
    rid = drv.request("exchange", 1.0, grade="A", indices=[1, 2], job="J1", dock_xy=[13.6, 22.45], slots=slots, occupied=[0])
    sent = link.sent["forklift/request"][0]
    assert sent["id"] == rid and sent["run"] == drv.run and sent["slots"] == slots and sent["occupied"] == [0]
    out = drv.step(_state(), (0.0, 0.0, 0.0), 0.0, False, 1.05, 0.05, False)
    (m,) = out.missions
    assert m["slot"] == 1 and m["request"] == rid and drv.open_requests == [] and drv.busy
    assert drv.mission_names() == ["EXCHANGE_A"]
    link.inbox["forklift/mission"].append(dict(m))                      # 같은 임무가 다시 와도 (자기가 다시 보낸 것 등) 한 번만
    link.inbox["forklift/mission"].append(dict(kind="abort", reason="x", run=drv.run))
    link.inbox["forklift/mission"].append(dict(m, id="EXCHANGE_A-9", run="other-run"))
    assert drv.step(_state(), (0.0, 0.0, 0.0), 0.0, False, 1.1, 0.05, False).missions == []
    link.inbox["forklift/events"].append(dict(run=drv.run, event="MISSION_DONE", id=m["id"], mission="EXCHANGE_A"))
    drv.step(_state(), (0.0, 0.0, 0.0), 0.0, False, 1.15, 0.05, False)
    assert not drv.busy and drv.completed == ["EXCHANGE_A"]
    link.inbox["forklift/mission"].append(dict(m))                      # 끝난 임무가 늦게 다시 와도 버림
    assert drv.step(_state(), (0.0, 0.0, 0.0), 0.0, False, 1.2, 0.05, False).missions == [] and not drv.busy


def test_unanswered_requests_are_resent_and_reported():
    link = ManagerLink(answer=False)
    drv = fd.RemoteDriver(link, [], dt=0.05)
    drv.request("restock", 0.0, count=4)
    notes, t = [], 0.0
    while t < 2.5 * drv.resend_s:
        t += 0.5
        notes += drv.step(_state(), (0.0, 0.0, 0.0), 0.0, False, t, 0.5, False).notes
    assert len(link.sent["forklift/request"]) == 3                      # 처음 + resend_s 마다
    assert any("nuclear_manager 의 답이 없습니다" in n and "받는 노드 0 개" in n for n in notes), notes
    assert drv.status()["requests"] == 1 and drv.open_requests[0]["kind"] == "restock"
    link.answer = True                                                  # manager 가 늦게 떠도 다시 보낸 요청에 답함
    while not any("nuclear_manager 가 임무를 정합니다" in n for n in notes) and t < 4.0 * drv.resend_s:
        t += 0.5
        notes += drv.step(_state(), (0.0, 0.0, 0.0), 0.0, False, t, 0.5, False).notes
    assert drv.open_requests == [] and drv.mission_names() == ["RESTOCK_ARM1_PALLET_STACK"]
    with pytest.raises(ValueError):
        drv.request("fly", t)


def test_driver_yields_to_a_robot_on_its_path():
    """주행 계산이 다른 로봇 (순찰 Nova Carter) 이 경로 앞에 서면 세우고, 비키면 다시 감."""
    from forklift_c.goal_nav.forklift_c_model import origin_from_ref
    from forklift_nav import nav_task as nt
    from forklift_nav.run_cpu import PidKinematicPlant
    from forklift_nav.speed_pid import pid_from_config
    from forklift_b.path_tracking.vehicle_model import KinematicForklift, VehicleState

    spec, zones = fc.load_spec(), fc.load_facility()
    drv = fd.ForkliftDriver(spec, zones, [], dt=0.05, log=lambda *a: None, threaded=False, controller="lqi")
    m = drv.missions
    docks = {g: tuple(map(float, zones["pallet_zones"][f"load_{g.lower()}"]["center_xy"])) for g in fc.GRADES}
    h = m.size / 2.0 + 0.05
    drv.set_obstacles(1, [(x - h, y - h, x + h, y + h) for x, y in (docks["A"], docks["B"], m.stack_xy)])
    drv.add(dict(kind="exchange", grade="A", slot=0, slot_xy=list(fc.storage_slots(zones, "A")[0]), dock_xy=list(docks["A"])))
    hx, hy, deg = fc.home_pose(spec, zones)
    plant = PidKinematicPlant(KinematicForklift(nt.geometry(m.cfg), VehicleState(hx, hy, math.radians(deg), 0.0, 0.0)), 0.05,
                              pid_from_config(m.cfg))
    t, notes, path = 0.0, [], None
    while t < 30.0:                                                 # 계획이 서고 조금 달릴 때까지
        st = plant.state()
        origin = (*origin_from_ref(m.model, st.x, st.y, st.heading), st.heading)
        out = drv.step(st, origin, 0.0, False, t, 0.05, False)
        plant.apply(out.v, out.steer)
        plant.advance()
        t += 0.05
        path = drv.runner.path_ahead(plant.state(), 6.0)
        if path is not None and len(path) > 20 and abs(plant.state().v) > 0.2:
            break
    assert path is not None, "목적지 주행이 시작되지 않음"
    blocker = tuple(map(float, path[len(path) // 2]))
    drv.set_others({"nova_carter": blocker})
    stopped = 0
    for _ in range(100):
        st = plant.state()
        origin = (*origin_from_ref(m.model, st.x, st.y, st.heading), st.heading)
        out = drv.step(st, origin, 0.0, False, t, 0.05, False)
        notes += out.notes
        plant.apply(out.v, out.steer)
        plant.advance()
        t += 0.05
        stopped += abs(plant.state().v) < 0.05
    assert any("멈춥니다" in n for n in notes) and stopped > 20
    assert drv.runner._replans >= 1                                 # replan_after_s 뒤 그 로봇을 장애물로 넣어 다시 계획
    drv.set_others({})
    st = plant.state()
    out = drv.step(st, (*origin_from_ref(m.model, st.x, st.y, st.heading), st.heading), 0.0, False, t, 0.05, False)
    assert any("다시 갑니다" in n for n in notes + out.notes) and drv._blocked_since is None
    drv.close()


def test_overpack_request_and_mission_name():
    """오버팩: Isaac Sim 이 출구 도크 · Q1 칸 목록을 실어 청하고, 주행 계산은 overpack 임무를 Missions.overpack 으로 돕니다."""
    link = ManagerLink(answer=False)
    drv = fd.RemoteDriver(link, [], dt=0.05)
    slots = [[33.2, 9.0], [35.6, 9.0]]
    rid = drv.request("overpack", 0.0, unit=3, dock_xy=[16.95, 5.2], zone="Q1", slots=slots, occupied=[])
    sent = link.sent["forklift/request"][0]
    assert sent["id"] == rid and sent["kind"] == "overpack" and sent["slots"] == slots
    assert fd.mission_name(dict(kind="overpack", zone="Q1")) == "OVERPACK_TO_Q1"
    spec, zones = fc.load_spec(), fc.load_facility()
    local = fd.ForkliftDriver(spec, zones, [], dt=0.05, log=lambda *a: None, threaded=False, controller="lqi")
    try:
        name = local.add(dict(kind="overpack", zone="Q1", slot=0, slot_xy=slots[0], dock_xy=[16.95, 5.2], id="OVERPACK_Q1-1"))
        assert name == "OVERPACK_TO_Q1" and local.mission_ids() == ["OVERPACK_Q1-1"]
    finally:
        local.close()


def test_storage_manifest_goes_out_latched_with_the_run():
    """저장 칸 장부: forklift/storage (latched) 로 재생 id 와 함께. nuclear_manager 가 순찰 점검 목록으로 바꿈."""
    from conveyor_diverter import ros_control as rc

    link = ManagerLink(answer=False)
    drv = fd.RemoteDriver(link, [], dt=0.05)
    pallets = [dict(zone="A", slot=0, level=1, xy=[32.5, 21.85], drums=[dict(serial="2026000001", dx=0.34, dy=-0.34)])]
    drv.publish_storage(12.5, dict(pallets=pallets))
    (sent,) = link.sent["forklift/storage"]
    assert sent["run"] == drv.run and sent["t"] == 12.5 and sent["pallets"] == pallets
    assert "forklift/storage" in rc.LATCHED_OUT and fd.STORAGE_RESEND_S > 0


def test_loaded_and_empty_travel_limits_preserve_docking_speed():
    spec, zones = fc.load_spec(), fc.load_facility()
    driver = fd.ForkliftDriver(spec, zones, [], dt=.05, log=lambda *a: None, threaded=False)
    try:
        empty, loaded = driver.runner.navs[False].cfg, driver.runner.navs[True].cfg
        assert empty['speed']['forward_max_mps'] == pytest.approx(3.3)
        assert loaded['speed']['forward_max_mps'] == pytest.approx(2.5)
        assert empty['speed']['reverse_max_mps'] == pytest.approx(1.3)
        assert loaded['speed']['reverse_max_mps'] == pytest.approx(1.0)
        assert empty['speed']['decel_mps2'] == pytest.approx(0.65)
        assert loaded['speed']['decel_mps2'] == pytest.approx(0.55)
        assert empty['speed']['lateral_accel_mps2'] == pytest.approx(0.50)
        assert loaded['speed']['lateral_accel_mps2'] == pytest.approx(0.42)
        assert empty['dock']['run_in_speed_mps'] == loaded['dock']['run_in_speed_mps'] == .3
        assert spec.handling['creep_speed_mps'] == .28
    finally:
        driver.close()


def test_skip_home_preserves_door_return_when_next_mission_queued():
    from forklift_c.goal_nav.pallet_ops import VehicleState

    spec, zones = fc.load_spec(), fc.load_facility()
    driver = fd.ForkliftDriver(spec, zones, [], dt=.05, log=lambda *a: None, threaded=False)
    try:
        runner = driver.runner
        dock_a = list(zones["pallet_zones"]["load_a"]["center_xy"])
        slot_a = list(fc.storage_slots(zones, "A")[0])
        dock_b = list(zones["pallet_zones"]["load_b"]["center_xy"])
        slot_b = list(fc.storage_slots(zones, "B")[0])
        driver.add(dict(kind="exchange", grade="A", slot=0, level=0, slot_xy=slot_a, dock_xy=dock_a, id="EX-1"))
        driver.add(dict(kind="exchange", grade="B", slot=0, level=0, slot_xy=slot_b, dock_xy=dock_b, id="EX-2"))

        # Verify door return steps precede home in exchange mission
        names = [s.dest.name for s in runner.missions[0][1] if s.kind == "goto" and s.dest is not None]
        assert names[-3:] == ["clean_auto_door_return_align", "clean_auto_door_return_clear", "home"]

        # Advance runner to the final home step while EX-2 is queued -> skips home, emits MISSION_DONE, starts EX-2
        runner.name, runner.steps, runner.info = runner.missions.pop(0)
        runner.k = len(runner.steps) - 1
        assert runner.current.dest.name == "home"
        st = VehicleState(19.2, 10.2, 1.57, 0.0, 0.0)
        out = runner.step(st, 10.0, 0.0, 0.05)
        assert out.phase == "skip_home"
        events = runner.pop_events()
        assert any(e["event"] == "MISSION_DONE" and e["id"] == "EX-1" for e in events)
        assert runner.name is None and len(runner.missions) == 1

        # Next tick starts EX-2 directly without going home
        out2 = runner.step(st, 10.05, 0.0, 0.05)
        assert runner.info.get("id") == "EX-2"
        assert out2.phase != "skip_home"
    finally:
        driver.close()
