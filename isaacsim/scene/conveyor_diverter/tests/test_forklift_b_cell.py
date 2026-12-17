"""Forklift B 연결 (forklift_b_cell._BDriver): Isaac Sim 없이 기구학 차로 임무를 돌려 ForkliftCell 이 받는 이벤트 차례를 봅니다."""
import math
import sys
from pathlib import Path

import pytest

SCENE = Path(__file__).resolve().parents[2]
for p in (SCENE.parent, SCENE):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from conveyor_diverter import forklift_cell as fc  # noqa: E402
from conveyor_diverter.forklift_b_cell import _BDriver  # noqa: E402
from forklift_b.forklift_safety import ARC_RADIUS_MEASURED_M, ForkliftAutonomousPlanner  # noqa: E402

WHEELBASE = ARC_RADIUS_MEASURED_M * math.tan(0.55)   # Isaac 에서 잰 회전 반경 (forklift_b/test_forklift_b.py 와 같음)


@pytest.fixture(autouse=True)
def _use_forklift_b_vehicle(monkeypatch):
    monkeypatch.setenv("INTAKE_FORKLIFT_VEHICLE", "forklift_b")


class _KinRig:
    """ForkliftRig 대신: 계획기 명령을 뒷바퀴 조향 자전거 모델로 따라감."""

    def __init__(self, cfg):
        self.auto_planner = ForkliftAutonomousPlanner(cfg)
        x, y = cfg["robots"]["forklift_b"]["home_xy"]
        self.x, self.y, self.h, self.v, self.d = float(x), float(y), math.radians(90.0), 0.0, 0.0
        self.holds = 0

    def get_world_xy_and_heading(self):
        return (self.x, self.y), self.h

    def step(self, dt, *, door_ctrl=None, patrol_carter_xy=None, frame_idx=0, hold=False):
        lin, st, _ = self.auto_planner.compute_command(dt, (self.x, self.y), self.h, cruise_speed_mps=0.5,
                                                       reverse_speed_mps=0.3, max_steer_rad=0.55)
        if hold:
            lin, self.holds = 0.0, self.holds + 1
            self.auto_planner.advance_clearance_timer(dt, supervisor_stopped=True)
        self.v += (lin - self.v) * min(1.0, dt / 0.25)
        self.d += (st - self.d) * min(1.0, dt / 0.15)
        self.h += self.v * math.tan(self.d) / WHEELBASE * dt
        self.x += self.v * math.cos(self.h) * dt
        self.y += self.v * math.sin(self.h) * dt
        return None, {"mission": self.auto_planner.active_mission_name}

    def close(self):
        pass


class _Cell:
    """ForkliftCell 에서 _BDriver 가 읽는 것만: 적재 자리 · 저장 칸 장부 · 실은 묶음 · 설정."""

    def __init__(self):
        self.spec = fc.load_spec()
        self.cfg = fc.load_facility()
        pz = self.cfg["pallet_zones"]
        self.docks = {g: dict(xy=tuple(map(float, pz[f"load_{g.lower()}"]["center_xy"]))) for g in ("A", "B")}
        self.storage = {}
        self.carried = None

        class _Rig:
            missions = fc.Missions(self.spec, self.cfg)

        self.rig = _Rig()

    def on(self, ev):
        name = ev["event"]
        if name in ("PICK_DOCK_PALLET", "PICK_OVERPACK"):
            g = ev.get("grade")
            self.carried = self.docks.get(g) or dict(xy=(0.0, 0.0), rigid=True)
            if g in self.docks:
                self.docks[g] = None
        elif name in ("DROP_AT_STORAGE", "DROP_OVERPACK"):
            bundle, self.carried = self.carried, None
            bundle["xy"] = tuple(ev["drop_xy"])
            self.storage[(ev["zone"], ev["slot_index"], ev.get("level", 0))] = bundle


def _run(missions, t_max=1500.0, hold_door=False):
    cell = _Cell()
    rig = _KinRig(cell.cfg)
    driver = _BDriver(rig, cell, log=lambda _m: None)
    for m in missions:
        driver.add(m)
    events, t, dt = [], 0.0, 0.05
    door = cell.cfg["gates"]["clean_auto_door"]["center_xy"]
    while (driver.busy or t == 0.0) and t < t_max:
        hold = hold_door and math.hypot(rig.x - door[0], rig.y - door[1]) < 3.6 and t < 200.0
        out = driver.step(None, None, 0.0, cell.carried is not None, t, dt, hold)
        for ev in out.events:
            cell.on(ev)
            events.append(ev)
        t += dt
    return cell, rig, driver, events, t


@pytest.mark.parametrize("grade,slot,level", [("A", 0, 0), ("B", 1, 1)])
def test_exchange_events_reach_the_cell_in_order(grade, slot, level):
    cfg = fc.load_facility()
    slot_xy = fc.storage_slots(cfg, grade)[slot]
    cell, rig, driver, events, t = _run([dict(kind="exchange", grade=grade, slot=slot, level=level, slot_xy=list(slot_xy),
                                              dock_xy=[0, 0], id=f"EX-{grade}")])
    names = [e["event"] for e in events]
    want = ["STAGE_DOCK_PALLET", "PICK_DOCK_PALLET"] + (["STACK_OVER"] if level else []) + ["DROP_AT_STORAGE", "MISSION_DONE"]
    assert names == want, names
    drop = events[names.index("DROP_AT_STORAGE")]
    assert drop["zone"] == grade and drop["slot_index"] == slot and drop["level"] == level
    assert math.dist(drop["drop_xy"], slot_xy) < 1e-6
    if level:
        rest = events[names.index("STACK_OVER")]["rest_z"]
        assert rest == pytest.approx(fc.upper_heights(cell.spec, cell.rig.missions.handling)["rest_z"])
    assert not driver.busy and driver.failed == []
    assert math.dist((rig.x, rig.y), tuple(cfg["robots"]["forklift_b"]["home_xy"])) < 0.5     # 대기 자리로 돌아옴


def test_overpack_events_and_load_preempts_waiting_overpack():
    cfg = fc.load_facility()
    spec = fc.load_spec()
    q_xy = fc.overpack_slots(spec, cfg)[0]
    a_xy = fc.storage_slots(cfg, "A")[0]
    cell, rig, driver, events, t = _run([
        dict(kind="overpack", slot=0, slot_xy=list(q_xy), dock_xy=[0, 0], zone="Q1", id="OV-1"),
        dict(kind="exchange", grade="A", slot=0, level=0, slot_xy=list(a_xy), dock_xy=[0, 0], id="EX-A"),
    ], t_max=2500.0)
    names = [e["event"] for e in events]
    # 오버팩을 싣기 전이면 Load 가 먼저 (forklift_b 우선순위), 그 뒤 오버팩
    assert names == ["STAGE_DOCK_PALLET", "PICK_DOCK_PALLET", "DROP_AT_STORAGE", "MISSION_DONE",
                     "OVERPACK_READY", "PICK_OVERPACK", "DROP_OVERPACK", "MISSION_DONE"], names
    assert ("Q1", 0, 0) in cell.storage and ("A", 0, 0) in cell.storage
    assert driver.failed == []


def test_hold_stops_the_truck_without_a_clearance_fault():
    cfg = fc.load_facility()
    slot_xy = fc.storage_slots(cfg, "A")[0]
    cell, rig, driver, events, _ = _run([dict(kind="exchange", grade="A", slot=0, level=0, slot_xy=list(slot_xy), dock_xy=[0, 0],
                                              id="EX-A")], hold_door=True)
    assert rig.holds > 0
    assert [e["event"] for e in events][-1] == "MISSION_DONE" and driver.failed == []


def test_restock_is_refused():
    cell = _Cell()
    driver = _BDriver(_KinRig(cell.cfg), cell, log=lambda _m: None)
    with pytest.raises(ValueError):
        driver.add(dict(kind="restock", id="R-1"))


def test_storage_b_slots_back_row_first_and_fill_order():
    cfg, spec = fc.load_facility(), fc.load_spec()
    for g in ("A", "B"):
        slots = fc.storage_slots_b(cfg, g)
        assert len(slots) == 4
        entry_y = float(cfg["storage_zones"][g]["entry_xy"][1])
        far = [abs(y - entry_y) for _, y in slots]
        assert far[0] == far[1] > far[2] == far[3]               # 뒷줄 0 · 1, 앞줄 2 · 3
        assert slots[0][0] < slots[1][0] and slots[2][0] < slots[3][0]   # 서 -> 동
        assert fc.slot_blockers(slots, entry_y, 0) == [2] and fc.slot_blockers(slots, entry_y, 3) == []
    order = fc.fill_order_b(spec, 4, fc.stack_levels(spec))
    assert order == [(0, 0), (1, 0), (0, 1), (1, 1), (2, 0), (3, 0), (2, 1), (3, 1)]
    taken, cursor, got = [], 0, []
    for _ in range(8):
        idx, pos = fc.choose_in_order(order, taken, cursor)
        cursor = idx + 1
        taken.append(pos)
        got.append(pos)
    assert got == order
    assert fc.choose_in_order(order, taken, cursor) == (0, (0, 0))      # 다 차면 처음부터
    # 2 층은 그 칸 바닥이 찼을 때만: 칸 0 바닥이 비었으면 칸 0 2 층을 건너뛰고 칸 1 2 층
    assert fc.choose_in_order(order, [(1, 0)], 2) == (3, (1, 1))


def test_load_waits_when_forklift_is_already_at_the_exit_dock():
    """세 번째 오버팩 (2026-12-17): 출고 도크 앞까지 간 뒤 Load 가 차면 미루지 않고 오버팩을 끝까지 나른 뒤 Load 로."""
    cfg, spec = fc.load_facility(), fc.load_spec()
    q_xy = fc.overpack_slots(spec, cfg)[0]
    a_xy = fc.storage_slots_b(cfg, "A")[0]
    exit_xy = cfg["pallet_lanes"]["south_overpack_lane"]["exit_dock_xy"]
    cell = _Cell()
    rig = _KinRig(cell.cfg)
    driver = _BDriver(rig, cell, log=lambda _m: None)
    driver.add(dict(kind="overpack", slot=0, slot_xy=list(q_xy), dock_xy=[0, 0], zone="Q1", id="OV-3"))
    events, t, dt, added = [], 0.0, 0.05, False
    while (driver.busy or not added) and t < 2500.0:
        if not added and math.hypot(rig.x - exit_xy[0], rig.y - exit_xy[1]) < 3.5:
            driver.add(dict(kind="exchange", grade="A", slot=0, level=0, slot_xy=list(a_xy), dock_xy=[0, 0], id="EX-A"))
            added = True
        out = driver.step(None, None, 0.0, cell.carried is not None, t, dt, False)
        for ev in out.events:
            cell.on(ev)
            events.append(ev["event"])
        t += dt
    assert added and driver.failed == []
    assert events == ["OVERPACK_READY", "PICK_OVERPACK", "DROP_OVERPACK", "MISSION_DONE",
                      "STAGE_DOCK_PALLET", "PICK_DOCK_PALLET", "DROP_AT_STORAGE", "MISSION_DONE"], events


def test_reusing_the_same_slot_still_emits_one_shot_events():
    """같은 Q1 칸 · 같은 저장 칸을 다시 쓰는 임무 (계획기 임무 이름이 같음) 도 OVERPACK_READY · STAGE_DOCK_PALLET 를 낸다
    (세 번째 오버팩이 Q1 칸 0 을 다시 쓰다 도크 앞에서 영영 섰음, 2026-12-17)."""
    cfg, spec = fc.load_facility(), fc.load_spec()
    q_xy = fc.overpack_slots(spec, cfg)[0]
    a_xy = fc.storage_slots_b(cfg, "A")[0]
    cell, rig, driver, events, t = _run([
        dict(kind="overpack", slot=0, slot_xy=list(q_xy), dock_xy=[0, 0], zone="Q1", id="OV-1"),
        dict(kind="overpack", slot=0, slot_xy=list(q_xy), dock_xy=[0, 0], zone="Q1", id="OV-3"),
        dict(kind="exchange", grade="A", slot=0, level=0, slot_xy=list(a_xy), dock_xy=[0, 0], id="EX-1"),
        dict(kind="exchange", grade="A", slot=0, level=0, slot_xy=list(a_xy), dock_xy=[0, 0], id="EX-9"),
    ], t_max=5000.0)
    names = [e["event"] for e in events]
    assert names.count("OVERPACK_READY") == 2 and names.count("PICK_OVERPACK") == 2, names
    assert names.count("STAGE_DOCK_PALLET") == 2 and names.count("PICK_DOCK_PALLET") == 2, names
    assert names.count("MISSION_DONE") == 4 and driver.failed == []


def test_forklift_b_quarantine_order_q1_back_q2_back():
    """격리 북쪽 가로라인 4 칸 (1 단) 차례: Q1 0 · 1 -> Q2 0 · 1. Q2 모형은 끔."""
    cfg, spec = fc.load_facility(), fc.load_spec()
    slots = fc.overpack_slots(spec, cfg)
    assert [fc.quarantine_label(cfg, xy) for xy in slots] == ["Q1 칸 0", "Q1 칸 1", "Q2 칸 0", "Q2 칸 1"]
    q = cfg["storage_zones"]
    entry_y = float(q["Q1"]["entry_xy"][1])
    assert fc.slot_blockers(slots, entry_y, 0) == []
    hidden = spec.nav["forklift_b"]["hide_storage_mockups"]
    for i, xy in enumerate(q["Q2"]["slots_xy"]):                 # Q2 모형 자리를 쓰면 그 모형 · 충돌체를 끈다
        assert tuple(map(float, xy)) in slots
        assert f"/World/Facility/StorageMockups/BlockColliders/Collider_Q2_{i}" in hidden
    assert "/World/Facility/StorageMockups/QuarantineOverpackInstancer" in hidden


def test_overpack_is_attached_when_lifting_starts_not_after():
    """출고 도크: PICK_OVERPACK 은 포크를 다 넣고 들기 시작할 때 한 번, 포크가 닿는 리프트 높이와 함께
    (다 든 뒤에 붙이면 굳힌 팔레트를 포크가 뚫고 나옴, 2026-12-17)."""
    from forklift_b.forklift_safety import FORK_TOP_ABOVE_LIFT_ORIGIN_M, OVERPACK_POCKET_TOP_M

    cfg, spec = fc.load_facility(), fc.load_spec()
    q_xy = fc.overpack_slots(spec, cfg)[0]
    cell, rig, driver, events, t = _run([
        dict(kind="overpack", slot=0, slot_xy=list(q_xy), dock_xy=[0, 0], zone="Q1", id="OV-1"),
    ], t_max=3000.0)
    picks = [e for e in events if e["event"] == "PICK_OVERPACK"]
    assert len(picks) == 1, [e["event"] for e in events]
    contact = float(cfg["pallet_lanes"]["pallet_surface_z_m"]) + OVERPACK_POCKET_TOP_M - FORK_TOP_ABOVE_LIFT_ORIGIN_M
    assert picks[0]["contact_lift"] == pytest.approx(contact)
    assert driver.failed == []


def test_full_quarantine_keeps_stored_overpacks_and_waits():
    """격리 북쪽 가로라인 4 칸이 다 차면 5 번째 오버팩은 출구 도크에서 기다린다."""
    import types

    cfg, spec = fc.load_facility(), fc.load_spec()
    assert spec.vehicle == "forklift_b"
    cell = object.__new__(fc.ForkliftCell)
    added, notes = [], []
    cell.spec, cell.cfg = spec, cfg
    cell.rig = types.SimpleNamespace(remote=False, driver=types.SimpleNamespace(add=added.append, busy=True))
    cell.requests, cell.need_restock, cell.carried = [], False, None
    cell.storage = {(fc.OVERPACK_ZONE, s, 0): {"rigid": True, "xy": (0.0, 0.0)} for s in range(4)}
    cell.reserved, cell.slot_cursor, cell._mission_seq = set(), {fc.OVERPACK_ZONE: 4}, 0
    cell.notify, cell.vehicle_name = notes.append, "Forklift B"
    cell._overpack_asks, cell._full_waits = [dict(index=5, drum_index=12, dock_xy=[0.0, 0.0])], []
    stowed = []
    cell._stow_bundle = stowed.append
    cell._dispatch()
    assert added == [] and stowed == [] and len(cell.storage) == 4
    assert len(cell._overpack_asks) == 1 and any("모두 찼습니다" in n for n in notes)
    cell._dispatch()                                            # 알림은 한 번만
    assert sum("모두 찼습니다" in n for n in notes) == 1
    del cell.storage[(fc.OVERPACK_ZONE, 1, 0)]                  # Q1 칸 1 이 비면 그 칸으로
    cell._dispatch()
    assert [m["slot"] for m in added] == [1] and cell._overpack_asks == [] and stowed == []


def test_full_storage_zone_keeps_pallets_and_waits():
    """청정 저장 A 의 8 자리 (4 칸 x 2 층) 가 다 차면 Load A 팔레트는 적재 자리에서 기다린다. 예전에는 가장 오래된 칸과
    그 앞을 막는 앞줄 팔레트를 지워 (반출 대역) 드럼이 사라져 보였다 (2026-12-17)."""
    import types

    cfg, spec = fc.load_facility(), fc.load_spec()
    cell = object.__new__(fc.ForkliftCell)
    added, notes, stowed = [], [], []
    cell.spec, cell.cfg = spec, cfg
    cell.rig = types.SimpleNamespace(remote=False, driver=types.SimpleNamespace(add=added.append, busy=True))
    cell.docks, cell._link, cell._last_t = {"A": None}, None, 0.0
    cell.dock_xy = {"A": (0.0, 0.0)}
    cell.requests, cell.need_restock, cell.carried, cell.pending = [], False, None, {}
    order = fc.fill_order_b(spec, len(cell._slots("A")), fc.stack_levels(spec))
    cell.storage = {("A", s, lv): {"xy": (0.0, 0.0)} for s, lv in order}
    cell.reserved, cell.slot_cursor, cell._mission_seq = set(), {"A": 0}, 0
    cell.notify, cell.vehicle_name = notes.append, "Forklift B"
    cell._overpack_asks, cell._full_waits = [], []
    cell._stow_bundle = stowed.append
    where = cell.request_exchange("A", [], [1, 2, 3, 4])
    assert where["slot"] is None and where["by"] == "full"
    cell._dispatch()
    assert added == [] and stowed == [] and len(cell.storage) == len(order)
    del cell.storage[("A", 2, 1)]                               # 앞줄 2 층 하나가 비면 그 자리로
    cell._dispatch()
    assert [(m["kind"], m["slot"], m["level"]) for m in added] == [("exchange", 2, 1)]
    assert cell.pending["A"]["slot"] == 2 and cell._full_waits == [] and stowed == []
