"""팔레트 교체 셀의 설정 · 높이 계산 (Isaac Sim 없이)."""
from pathlib import Path
import sys

import pytest
import yaml

SCENE_DIR = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(SCENE_DIR))
sys.path.insert(0, str(SCENE_DIR.parent))

from conveyor_diverter import forklift_cell as fc  # noqa: E402


def test_spec_matches_the_steel_pallet():
    spec = fc.load_spec()
    from conveyor_diverter import steel_pallet_v2
    assert spec.pallet.height == pytest.approx(steel_pallet_v2.HEIGHT)
    assert spec.pallet_top_tcp == pytest.approx(0.189)
    assert spec.forklift_path.startswith("/World/") and spec.pallets_path.startswith("/World/")
    assert spec.restock_count >= 1 and spec.pallet_top_tcp > 0.0
    assert not Path(spec.usd_cache).is_absolute()                     # 상대 경로 (AGENTS.md)


def test_spec_rejects_bad_values(tmp_path):
    cfg = yaml.safe_load(fc.CONFIG.read_text(encoding="utf-8"))
    cfg["forklift"]["forklift_path"] = "World/ForkliftB"
    bad = tmp_path / "forklift.yaml"
    bad.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    with pytest.raises(ValueError):
        fc.load_spec(bad)
    cfg = yaml.safe_load(fc.CONFIG.read_text(encoding="utf-8"))
    cfg["forklift"]["restock_count"] = 0
    bad.write_text(yaml.safe_dump(cfg), encoding="utf-8")
    with pytest.raises(ValueError):
        fc.load_spec(bad)


def test_facility_has_the_revision_7_zones():
    cfg = fc.load_facility()
    zones = cfg["pallet_zones"]
    for key in ("load_a", "load_b", "arm1_pallet_stack", "empty_pallet_stack"):
        assert key in zones, key
    for grade in fc.GRADES:
        assert fc.slot_count(cfg, grade) >= 1
    assert "clean_auto_door" in cfg["gates"]


def test_storage_slots_follow_the_facility_layout():
    # 바닥 구획선이 없는 시설: slots_xy 그대로
    cfg = fc.load_facility()
    for grade in fc.GRADES:
        zone = cfg["storage_zones"][grade]
        if not zone.get("floor_slot_markers_xy"):
            assert fc.storage_slots(cfg, grade) == [tuple(map(float, s)) for s in zone["slots_xy"]]
    # 2026-12-15 순찰 개편 뒤: 초기 적재(A-1 2단, A-2 1단, B-2 2단) 제외 모든 빈 구획 사용 (뒷줄 -> 앞줄 순)
    new = dict(cfg, storage_zones={
        "A": {"entry_xy": [33.85, 14.82], "slots_xy": [[32.50, 20.65], [35.20, 20.65]], "slot_tiers": [2, 1],
              "floor_slot_markers_xy": [[32.50, 20.65], [35.20, 20.65], [32.50, 17.85], [35.20, 17.85]]},
        "B": {"entry_xy": [40.20, 14.82], "slots_xy": [[40.20, 20.65]], "slot_tiers": [2],
              "floor_slot_markers_xy": [[37.50, 20.65], [40.20, 20.65], [37.50, 17.85], [40.20, 17.85]]},
        "Q1": {"entry_xy": [33.85, 3.00], "slots_xy": []},
    })
    assert fc.storage_slots(new, "A") == [(35.20, 20.65), (32.50, 17.85), (35.20, 17.85)]
    assert fc.preoccupied_levels(new, "A") == [(0, 0)]                # A-2 1단은 초기 적재 -> 2단만 사용
    assert fc.storage_slots(new, "B") == [(37.50, 20.65), (37.50, 17.85), (40.20, 17.85)]
    assert fc.preoccupied_levels(new, "B") == []
    assert fc.slot_count(new, "A") == fc.slot_count(new, "B") == 3
    # 앞줄 구획에 초기 적재 모형이 서 있으면 그 열 뒷줄도 막힘
    blocked = dict(new, storage_zones=dict(new["storage_zones"], B=dict(new["storage_zones"]["B"], slots_xy=[[40.20, 17.85]], slot_tiers=[2])))
    assert fc.storage_slots(blocked, "B") == [(37.50, 20.65), (37.50, 17.85)]
    # 지게차 계획기에는 내려놓을 칸만 넘기고, 원래 설정은 그대로
    planned = fc.drop_config(new)
    assert planned["storage_zones"]["A"]["slots_xy"] == [[35.20, 20.65], [32.50, 17.85], [35.20, 17.85]]
    assert planned["storage_zones"]["Q1"] == new["storage_zones"]["Q1"]
    assert new["storage_zones"]["A"]["slots_xy"] == [[32.50, 20.65], [35.20, 20.65]]


def test_all_marked_clean_16_and_quarantine_8_with_fifo_eviction():
    """청정 16칸(초기 5 + 빈 11), 격리 8칸(초기 2 + 빈 6) 모두 사용 가능하고, 만재 시 초기 적재 제외 FIFO 순으로 재사용."""
    spec, cfg = fc.load_spec(), fc.load_facility()
    # 청정 A: A-1(초기 2) + A-2(초기 1 + 빈 1) + A-3(빈 2) + A-4(빈 2) = 8
    a_specs = fc.storage_slot_specs(cfg, "A", levels=2)
    assert [s["location"] for s in a_specs] == ["A-2", "A-3", "A-4"]
    assert fc.preoccupied_levels(cfg, "A", levels=2) == [(0, 0)]
    free_a = sum(2 - s["pre_tiers"] for s in a_specs)
    # 청정 B: B-2(초기 2) + B-1(빈 2) + B-3(빈 2) + B-4(빈 2) = 8
    b_specs = fc.storage_slot_specs(cfg, "B", levels=2)
    assert [s["location"] for s in b_specs] == ["B-1", "B-3", "B-4"]
    assert fc.preoccupied_levels(cfg, "B", levels=2) == []
    free_b = sum(2 - s["pre_tiers"] for s in b_specs)
    assert free_a + free_b == 11                                      # 초기 5 + 빈 11 = 총 16 팔레트

    # 격리 Q1+Q2 북쪽 가로라인 1줄: Q2-1, Q2-2(초기 2) + Q1-1, Q1-2(빈 2) = 총 4
    q_specs = fc.overpack_slot_specs(spec, cfg)
    assert [s["location"] for s in q_specs] == ["Q1-1", "Q1-2"]
    assert [s["fork"] for s in q_specs] == ["+y", "+y"]
    assert fc.storage_zone_and_location(cfg, "Q1", (33.2, 9.0), 0) == ("Q1", "Q1-1")
    assert fc.storage_zone_and_location(cfg, "Q1", (35.6, 9.0), 1) == ("Q1", "Q1-2")

    # FIFO 만재 테스트: A의 빈 5자리 모두 채운 뒤에는 초기 적재 (0,0) 을 건드리지 않고 가장 오래된 (0,1) 선택
    fixed_a = fc.preoccupied_levels(cfg, "A", levels=2)
    occ, fifo, picked = list(fixed_a), [], []
    for k in range(5):
        pos = fc.choose_position(len(a_specs), 2, occ, k, fixed=fixed_a, fifo=fifo)
        assert pos not in fixed_a
        picked.append(pos)
        occ.append(pos)
        fifo.append(pos)
    assert picked == [(0, 1), (1, 0), (1, 1), (2, 0), (2, 1)]
    # 6번째(만재): 가장 오래된 (0, 1) (A-2 2단) 선택, 초기 적재 (0, 0) 은 절대 선택되지 않음
    evict = fc.choose_position(len(a_specs), 2, occ, 5, fixed=fixed_a, fifo=fifo)
    assert evict == (0, 1)


def test_stack_heights():
    spec = fc.load_spec()
    stack = {"floor_z_m": 0.0}
    assert fc.stack_base_z(stack, spec, 0) == pytest.approx(0.0)
    assert fc.stack_base_z(stack, spec, 4) == pytest.approx(4 * spec.pallet.height)
    assert fc.stack_base_z({"floor_z_m": 0.1}, spec, 1) == pytest.approx(0.1 + spec.pallet.height)


# ---------------- Forklift C (forklift_c/goal_nav) ----------------
def _facility_world():
    from forklift_nav import nav_task as nt

    spec = fc.load_spec()
    zones = fc.load_facility()
    m = fc.Missions(spec, zones)
    amr, grid, _ = nt.planning_grid(m.cfg, zones, [])
    for rect in fc.amr_clear_rects(spec, zones):
        grid.fill_rect(*rect, value=False)
    return spec, zones, m, grid


def _pallet(grid, xy, size=1.36, margin=0.05):
    h = size / 2.0 + margin
    grid.fill_rect(xy[0] - h, xy[1] - h, xy[0] + h, xy[1] + h)


def test_spec_uses_forklift_c():
    spec = fc.load_spec()
    assert spec.forklift_path == "/World/Robots/ForkliftC"
    assert spec.usd_cache.endswith("ForkliftC/forklift_c.usd") and spec.usd_url.startswith("https://")
    zones = fc.load_facility()
    cfg = fc.nav_config(spec, zones)
    assert cfg["scene"]["open_doors"] == ["clean_auto_door", "quarantine_auto_door"]   # 오버팩을 격리 저장으로
    assert "quarantine_auto_door" not in cfg["extra_obstacles"]["closed_doors"]   # 지나가며 엶 (닫힌 문으로 막지 않음)
    assert cfg["extra_obstacles"]["pallet_stacks"] == []      # 보충 자리는 놓인 대로 다시 그림, 먼 빈 팔레트 더미는 없음
    hx, hy, deg = fc.home_pose(spec, zones)
    assert (hx, hy) == tuple(map(float, zones["robots"]["forklift_b"]["home_xy"])) and deg == 90.0


def test_supply_belt_stays_in_the_forklift_grid():
    # 팔레트 공급 컨베이어를 이 라인도 쓰므로 끄지 않고, 지게차 격자에서도 비우지 않음
    spec = fc.load_spec()
    zones = fc.load_facility()
    assert fc.amr_clear_rects(spec, zones) == []
    assert not any(p.endswith("PalletSupply_") for p in spec.hide_prefix)


def test_mission_destinations_are_clear_on_the_facility_grid():
    from forklift_nav.occupancy import footprint_clearance

    spec, zones, m, grid = _facility_world()
    for g in fc.GRADES:
        _pallet(grid, m.zones["pallet_zones"][f"load_{g.lower()}"]["center_xy"])
    _pallet(grid, m.stack_xy)
    for g in fc.GRADES:
        dock = tuple(map(float, zones["pallet_zones"][f"load_{g.lower()}"]["center_xy"]))
        for slot, s_info in enumerate(fc.storage_slot_specs(zones, g, levels=fc.stack_levels(spec))):
            xy = s_info["xy"]
            first_lv = int(s_info["pre_tiers"])
            steps = m.exchange(g, dock, slot, xy, level=first_lv)
            steps = [s for s in steps if s.dest is None or "auto_door" not in s.dest.name]
            kinds = [s.kind for s in steps]
            if first_lv == 0:
                assert kinds == ["goto", "creep", "emit", "lift", "creep", "goto", "lift", "emit", "creep", "goto"]
                exit_step = steps[4]                                    # 든 뒤 적재 자리에서 곧게 후진 (load_dock_exit_m)
                assert exit_step.loaded and exit_step.distance == pytest.approx(-float(spec.nav["load_dock_exit_m"]))
                pick, drop = steps[0].dest, steps[5].dest
                assert footprint_clearance(grid, m.fp, *pick.final)[0] >= 0.05, (g, "pickup")
                assert footprint_clearance(grid, m.fp_loaded, *drop.final)[0] >= 0.05, (g, slot, "drop")
                assert steps[7].payload["slot_index"] == slot and steps[7].payload["zone"] == g
            else:
                pick, stand = steps[0].dest, steps[5].dest
                assert footprint_clearance(grid, m.fp, *pick.final)[0] >= 0.05, (g, "pickup")
                assert footprint_clearance(grid, m.fp_loaded, *stand.final)[0] >= 0.05, (g, slot, "upper_stand")
    # 빈 팔레트는 공급 컨베이어가 ARM #1 픽업 자리로 보내므로 지게차 보충 임무는 끔 (보충 자리는 벨트 끝, 높이 floor_z_m)
    assert spec.restock is False


def test_interlock_follows_the_body_rectangle():
    import math

    spec, zones, m, _ = _facility_world()
    arm1 = tuple(map(float, zones["cells"]["kuka_1_sorter"]["base_xyz"][:2]))
    docks = {g: tuple(map(float, zones["pallet_zones"][f"load_{g.lower()}"]["center_xy"])) for g in fc.GRADES}
    # Load A 팔레트를 포크에 실은 자세 (원점 = 팔레트 가운데 - hold_x, 북쪽을 봄)
    ax, ay = docks["A"]
    at_dock = m.interlock((ax, ay - m.handling.hold_x_m, math.pi / 2), True, arm1, docks, 2.55, 1.0)
    assert at_dock["handoff_interlock_load_a"] and at_dock["handoff_interlock_arm1_swing"] and at_dock["handoff_interlock_arm1"]
    assert not at_dock["handoff_interlock_load_b"]
    hx, hy, deg = fc.home_pose(spec, zones)
    from forklift_c.goal_nav.forklift_c_model import origin_from_ref

    ox, oy = origin_from_ref(m.model, hx, hy, math.radians(deg))
    home = m.interlock((ox, oy, math.radians(deg)), False, arm1, docks, 2.55, 1.0)
    assert not any(home.values())


def test_forklift_c_exchange_and_restock_on_the_facility_grid():
    """기구학 모델로: Load A 교체 (저장 A 칸 0, 든 뒤 곧게 후진). 장면 충돌체 없이 AMR 지도 (안전 펜스 포함) + 시설 장애물."""
    import math

    from forklift_c.goal_nav.forklift_c_model import origin_from_ref
    from forklift_c.goal_nav.goal_navigator import GoalNavigator
    from forklift_c.goal_nav.pallet_ops import DONE, MissionRunner
    from forklift_nav import nav_task as nt
    from forklift_nav.run_cpu import PidKinematicPlant
    from forklift_nav.speed_pid import pid_from_config
    from forklift_b.path_tracking.vehicle_model import KinematicForklift, VehicleState

    spec, zones, m, grid = _facility_world()
    base = grid.occ.copy()
    docks = {g: tuple(map(float, zones["pallet_zones"][f"load_{g.lower()}"]["center_xy"])) for g in fc.GRADES}
    placed = {"A": docks["A"], "B": docks["B"], "stack": m.stack_xy}

    carried = None

    def sync():
        grid.occ[...] = base
        for key, xy in placed.items():
            if key != carried:                             # 포크 위의 팔레트는 차체 외곽 (실은 차) 에 들어 있음
                _pallet(grid, xy)
        grid._dist = None

    sync()
    dt = 0.05
    geom = nt.geometry(m.cfg)
    navs = {lo: GoalNavigator(m.cfg, grid=grid, amr=grid, footprint=fp, geom=geom, destinations={}, controller="lqi", dt=dt,
                              threaded=False, log=lambda *a, **k: None) for lo, fp in ((False, m.fp), (True, m.fp_loaded))}
    runner = MissionRunner(navs, m.handling, m.ref_ahead, geom.steer_limit_rad, log=lambda *a, **k: None)
    hx, hy, deg = fc.home_pose(spec, zones)
    plant = PidKinematicPlant(KinematicForklift(geom, VehicleState(hx, hy, math.radians(deg), 0.0, 0.0)), dt, pid_from_config(m.cfg))
    # Load A 첫 빈 바닥 칸(A-3, slot 1) 으로 1층 교체 기구학 시험
    a_specs = fc.storage_slot_specs(zones, "A", levels=fc.stack_levels(spec))
    slot_idx = next(i for i, s in enumerate(a_specs) if s["pre_tiers"] == 0)
    slot_xy = a_specs[slot_idx]["xy"]
    runner.add("EXCHANGE_A", m.exchange("A", docks["A"], slot_idx, slot_xy), grade="A", slot=slot_idx)
    t, rel, events, dirty = 0.0, None, [], False
    while runner.busy and t < 900.0:
        if dirty and not runner.planning:
            sync()
            dirty = False
        st = plant.state()
        out = runner.step(st, t, runner.lift_cmd, dt)             # 리프트는 명령대로 바로 섬
        plant.apply(out.v_cmd, out.steer_cmd)
        plant.advance()
        ox, oy = origin_from_ref(m.model, st.x, st.y, st.heading)
        c, s = math.cos(st.heading), math.sin(st.heading)
        if carried is not None:
            placed[carried] = (ox + rel[0] * c - rel[1] * s, oy + rel[0] * s + rel[1] * c)
        for ev in runner.pop_events():
            events.append(ev["event"])
            if ev["event"] == "DISPENSE_EMPTY_STACK":
                placed.pop("stack")
                placed["pad"] = tuple(ev["xy"])
            elif ev["event"] in ("PICK_DOCK_PALLET", "PICK_EMPTY_STACK"):
                carried = "A" if ev["event"] == "PICK_DOCK_PALLET" else "pad"
                dx, dy = placed[carried][0] - ox, placed[carried][1] - oy
                rel = (dx * c + dy * s, -dx * s + dy * c)
                assert abs(rel[0] - m.handling.hold_x_m) < 0.08 and abs(rel[1]) < 0.08
            elif ev["event"] in ("DROP_AT_STORAGE", "DROP_AT_ARM1_STACK"):
                assert math.hypot(placed[carried][0] - ev["drop_xy"][0], placed[carried][1] - ev["drop_xy"][1]) < 0.25
                placed[f"dropped_{carried}"] = placed.pop(carried)
                carried = None
            dirty = True
        t += dt
    assert runner.completed == ["EXCHANGE_A"], runner.failed
    assert events.count(DONE) == 1 and "DROP_AT_STORAGE" in events

def test_overpack_mission_steps():
    """오버팩: 도크 앞 -> 알림 (굳히기 · 막음판 끔) -> 포크를 입구 높이로 -> 넣기 -> 들기 -> 곧게 후진 -> Q1 칸 -> 내리기 -> 빼기 -> 대기."""
    spec, zones = fc.load_spec(), fc.load_facility()
    m = fc.Missions(spec, zones)
    ov = spec.nav["overpack"]
    slots = fc.overpack_slots(spec, zones)
    assert len(slots) == 2 and slots == [(33.2, 9.0), (35.6, 9.0)]
    dock = tuple(map(float, zones["pallet_lanes"]["south_overpack_lane"]["exit_dock_xy"]))
    steps = m.overpack(dock, 1, slots[1])
    steps = [s for s in steps if s.dest is None or "auto_door" not in s.dest.name]
    po = m.po
    assert [s.kind for s in steps] == [po.GOTO, po.EMIT, po.LIFT, po.CREEP, po.EMIT, po.LIFT, po.CREEP, po.GOTO, po.LIFT,
                                       po.EMIT, po.CREEP, po.GOTO]
    assert [s.event for s in steps if s.kind == po.EMIT] == ["OVERPACK_READY", "PICK_OVERPACK", "DROP_OVERPACK"]
    assert steps[2].height == pytest.approx(ov["entry_lift_m"]) and steps[5].height == pytest.approx(ov["carry_lift_m"])
    assert 0.0 < ov["entry_lift_m"] < ov["carry_lift_m"]
    assert steps[6].distance == pytest.approx(-ov["dock_exit_m"]) and steps[6].loaded
    assert steps[9].payload["zone"] == fc.OVERPACK_ZONE and steps[9].payload["slot_index"] == 1
    assert steps[9].payload["drop_xy"] == list(steps[7].dest.target_xy)
    assert "quarantine_auto_door" in spec.nav["open_doors"] and str(ov["end_stop"]).endswith("/ExitEnd")


def test_forklift_c_carries_overpacks_to_quarantine_on_the_facility_grid():
    """기구학 모델로: 출구 도크 (롤러 받침 · 레인 벨트 · 옆 가이드가 장애물, 막음판은 끔) 의 오버팩 둘을 Q1 칸으로."""
    import math

    from forklift_c.goal_nav.forklift_c_model import origin_from_ref
    from forklift_c.goal_nav.goal_navigator import GoalNavigator
    from forklift_c.goal_nav.pallet_ops import MissionRunner
    from forklift_nav import nav_task as nt
    from forklift_nav.occupancy import rasterize_boxes
    from forklift_nav.run_cpu import PidKinematicPlant
    from forklift_nav.speed_pid import pid_from_config
    from forklift_b.path_tracking.vehicle_model import KinematicForklift, VehicleState
    from conveyor_diverter import overpack_cell as oc

    spec, zones, m, grid = _facility_world()
    cell = oc.load_cell()
    lanes = zones["pallet_lanes"]
    half = float(lanes["lane_width_m"]) / 2.0
    lx = float(lanes["south_overpack_lane"]["load_xy"][0])
    dock = tuple(map(float, lanes["south_overpack_lane"]["exit_dock_xy"]))
    boxes = [(lx + half, dock[1] - half, dock[0] + 0.36, dock[1] + half)]      # facility_builder 의 HotCell_ExitDock 충돌체
    for b in [b for b, _ in cell.lane_belts().values()] + [b for b in cell.lane_guides() if b.name != "ExitEnd"]:
        (cx, cy, _), (sx, sy, _) = b.center, b.size
        boxes.append((cx - sx / 2.0, cy - sy / 2.0, cx + sx / 2.0, cy + sy / 2.0))
    grid.merge(rasterize_boxes(grid, boxes))
    base = grid.occ.copy()
    placed, carried, rel = {}, None, None

    def sync():
        grid.occ[...] = base
        for key, xy in placed.items():
            if key != carried:
                _pallet(grid, xy)
        grid._dist = None

    sync()
    dt = 0.05
    geom = nt.geometry(m.cfg)
    navs = {lo: GoalNavigator(m.cfg, grid=grid, amr=grid, footprint=fp, geom=geom, destinations={}, controller="lqi", dt=dt,
                              threaded=False, log=lambda *a, **k: None) for lo, fp in ((False, m.fp), (True, m.fp_loaded))}
    runner = MissionRunner(navs, m.handling, m.ref_ahead, geom.steer_limit_rad, log=lambda *a, **k: None)
    hx, hy, deg = fc.home_pose(spec, zones)
    plant = PidKinematicPlant(KinematicForklift(geom, VehicleState(hx, hy, math.radians(deg), 0.0, 0.0)), dt, pid_from_config(m.cfg))
    slots = fc.overpack_slots(spec, zones)
    for k in range(2):
        runner.add(f"OVERPACK_{k}", m.overpack(dock, k, slots[k]), slot=k)
    t, dirty, drops = 0.0, False, []
    while runner.busy and t < 900.0:
        if dirty and not runner.planning:
            sync()
            dirty = False
        st = plant.state()
        out = runner.step(st, t, runner.lift_cmd, dt)
        plant.apply(out.v_cmd, out.steer_cmd)
        plant.advance()
        ox, oy = origin_from_ref(m.model, st.x, st.y, st.heading)
        c, s = math.cos(st.heading), math.sin(st.heading)
        if carried is not None:
            placed[carried] = (ox + rel[0] * c - rel[1] * s, oy + rel[0] * s + rel[1] * c)
        for ev in runner.pop_events():
            if ev["event"] == "PICK_OVERPACK":
                carried = f"op{len(drops)}"
                dx, dy = dock[0] - ox, dock[1] - oy
                rel = (dx * c + dy * s, -dx * s + dy * c)
                assert abs(rel[0] - m.handling.hold_x_m) < 0.08 and abs(rel[1]) < 0.08
            elif ev["event"] == "DROP_OVERPACK":
                assert math.hypot(placed[carried][0] - ev["drop_xy"][0], placed[carried][1] - ev["drop_xy"][1]) < 0.25
                drops.append(ev["slot_index"])
                carried = None
            dirty = True
        t += dt
    assert runner.completed == ["OVERPACK_0", "OVERPACK_1"], runner.failed
    assert drops == [0, 1]


@pytest.mark.parametrize("gate_id", ["clean_auto_door", "quarantine_auto_door"])
@pytest.mark.parametrize("returning", [False, True])
def test_door_alignment_and_straight_corridor_are_clear(gate_id, returning):
    """양방향으로 문 중앙선을 따라 통과하며 차체와 짐 전체가 벽을 벗어납니다."""
    import math
    import numpy as np
    from forklift_nav.occupancy import footprint_clearance

    spec, zones, m, grid = _facility_world()
    steps = m._door_steps(gate_id, returning=returning, loaded=not returning)
    entry, exit = [s.dest.final for s in steps]
    cx, cy = zones["gates"][gate_id]["center_xy"]
    assert steps[1].dest.approach == entry
    assert entry[1] == exit[1] == cy
    assert (entry[0] + exit[0]) / 2 == pytest.approx(cx)
    expected = math.pi if returning else 0.0
    assert entry[2] == exit[2]
    assert math.cos(entry[2]) == pytest.approx(math.cos(expected))
    assert math.sin(entry[2]) == pytest.approx(math.sin(expected))
    fp = m.fp if returning else m.fp_loaded
    xs = np.linspace(entry[0], exit[0], 130)
    assert footprint_clearance(grid, fp, xs, np.full_like(xs, cy), np.full_like(xs, expected)).min() >= 0.05
    # 문 양쪽에서 차체 전체가 벽을 벗어난 뒤 다음 경로로 넘어갑니다.
    assert spec.nav["door"]["align_distance_m"] > max(fp.front_m, fp.rear_m)


def test_storage_order_fills_the_second_level_before_the_next_slot():
    """project c7d0831 과 같은 저장 순서: 칸 0 바닥 -> 칸 0 2 층 -> 칸 1 바닥 -> 칸 1 2 층 -> (다 차면) 칸 0 바닥부터 다시."""
    spec = fc.load_spec()
    assert fc.stack_levels(spec) == 2
    occupied, cursor, order = [], 0, []
    for _ in range(5):
        slot, level = fc.choose_position(2, 2, occupied, cursor)
        order.append((slot, level))
        occupied.append((slot, level))
        cursor = slot * 2 + level + 1
    assert order == [(0, 0), (0, 1), (1, 0), (1, 1), (0, 0)]
    # 2 층은 바닥이 빈 칸에는 고르지 않음 (바로 앞 차례가 아니면)
    assert fc.choose_position(2, 2, [(1, 0), (1, 1)], 3) == (0, 0)
    h = fc.upper_heights(spec, fc.Missions(spec, fc.load_facility()).handling)
    assert h["rest_z"] == pytest.approx(spec.pallet.height + 0.884)
    assert h["approach_lift"] == pytest.approx(1.45, abs=0.01)          # project 의 2 층 적재 높이 1.45 m
    assert h["place_lift"] < h["approach_lift"] - 0.2


def test_upper_level_mission_steps():
    """2 층: 칸 앞 -> 2 층 높이로 들기 -> STACK_OVER -> 곧게 들어가기 -> 내리기 -> DROP (level 1) -> 빼기 -> 포크 내리기 -> 대기."""
    spec, zones = fc.load_spec(), fc.load_facility()
    m = fc.Missions(spec, zones)
    po = m.po
    dock = tuple(map(float, zones["pallet_zones"]["load_a"]["center_xy"]))
    slot_xy = fc.storage_slots(zones, "A")[0]
    steps = [s for s in m.exchange("A", dock, 0, slot_xy, level=1) if s.dest is None or "auto_door" not in s.dest.name]
    h = fc.upper_heights(spec, m.handling)
    kinds = [s.kind for s in steps]
    assert kinds == [po.GOTO, po.CREEP, po.EMIT, po.LIFT, po.CREEP, po.GOTO, po.LIFT, po.EMIT, po.CREEP, po.LIFT, po.EMIT,
                     po.CREEP, po.LIFT, po.GOTO]
    assert [s.event for s in steps if s.kind == po.EMIT] == ["PICK_DOCK_PALLET", "STACK_OVER", "DROP_AT_STORAGE"]
    stand = steps[5].dest
    assert stand.target_xy[1] == pytest.approx(slot_xy[1] - h["standoff"]) and stand.target_xy[0] == pytest.approx(slot_xy[0])
    assert steps[6].height == pytest.approx(h["approach_lift"]) and steps[9].height == pytest.approx(h["place_lift"])
    assert steps[8].target_xy == pytest.approx(slot_xy) and steps[8].loaded
    assert steps[10].payload["level"] == 1 and steps[10].payload["slot_index"] == 0
    assert steps[12].height == 0.0
    floor = m.exchange("A", dock, 0, slot_xy)
    assert [s.payload.get("level") for s in floor if s.kind == po.EMIT and s.event == "DROP_AT_STORAGE"] == [0]


def test_forklift_c_stacks_on_the_second_level_on_the_facility_grid():
    """기구학 모델로: 저장 A 칸 0 에 팔레트가 놓인 상태에서 Load A 를 그 칸 2 층으로 (칸 앞에 선 뒤 곧게 들어가고 빼기)."""
    import math

    from forklift_c.goal_nav.forklift_c_model import origin_from_ref
    from forklift_c.goal_nav.goal_navigator import GoalNavigator
    from forklift_c.goal_nav.pallet_ops import DONE, MissionRunner
    from forklift_nav import nav_task as nt
    from forklift_nav.run_cpu import PidKinematicPlant
    from forklift_nav.speed_pid import pid_from_config
    from forklift_b.path_tracking.vehicle_model import KinematicForklift, VehicleState

    spec, zones, m, grid = _facility_world()
    base = grid.occ.copy()
    docks = {g: tuple(map(float, zones["pallet_zones"][f"load_{g.lower()}"]["center_xy"])) for g in fc.GRADES}
    slot_xy = fc.storage_slots(zones, "A")[0]
    placed = {"A": docks["A"], "B": docks["B"], "stack": m.stack_xy, "lower": slot_xy}
    carried = None

    def sync():
        grid.occ[...] = base
        for key, xy in placed.items():
            if key != carried:
                _pallet(grid, xy)
        grid._dist = None

    sync()
    dt = 0.05
    geom = nt.geometry(m.cfg)
    navs = {lo: GoalNavigator(m.cfg, grid=grid, amr=grid, footprint=fp, geom=geom, destinations={}, controller="lqi", dt=dt,
                              threaded=False, log=lambda *a, **k: None) for lo, fp in ((False, m.fp), (True, m.fp_loaded))}
    runner = MissionRunner(navs, m.handling, m.ref_ahead, geom.steer_limit_rad, log=lambda *a, **k: None)
    hx, hy, deg = fc.home_pose(spec, zones)
    plant = PidKinematicPlant(KinematicForklift(geom, VehicleState(hx, hy, math.radians(deg), 0.0, 0.0)), dt, pid_from_config(m.cfg))
    runner.add("EXCHANGE_A", m.exchange("A", docks["A"], 0, slot_xy, level=1), grade="A", slot=0)
    h = fc.upper_heights(spec, m.handling)
    t, rel, events, dirty, lifts = 0.0, None, [], False, {}
    while runner.busy and t < 900.0:
        if dirty and not runner.planning:
            sync()
            dirty = False
        st = plant.state()
        out = runner.step(st, t, runner.lift_cmd, dt)
        plant.apply(out.v_cmd, out.steer_cmd)
        plant.advance()
        ox, oy = origin_from_ref(m.model, st.x, st.y, st.heading)
        c, s = math.cos(st.heading), math.sin(st.heading)
        if carried is not None:
            placed[carried] = (ox + rel[0] * c - rel[1] * s, oy + rel[0] * s + rel[1] * c)
        for ev in runner.pop_events():
            events.append(ev["event"])
            lifts[ev["event"]] = runner.lift_cmd
            if ev["event"] == "PICK_DOCK_PALLET":
                carried = "A"
                dx, dy = placed[carried][0] - ox, placed[carried][1] - oy
                rel = (dx * c + dy * s, -dx * s + dy * c)
            elif ev["event"] == "STACK_OVER":                # 칸 앞: 실은 팔레트가 아래 팔레트와 겹치지 않음
                gap = math.hypot(placed["A"][0] - slot_xy[0], placed["A"][1] - slot_xy[1])
                assert gap > spec.pallet.size + 0.2, gap
            elif ev["event"] == "DROP_AT_STORAGE":
                assert ev["level"] == 1
                assert math.hypot(placed["A"][0] - slot_xy[0], placed["A"][1] - slot_xy[1]) < 0.15
                placed.pop("A")
                carried = None
            dirty = True
        t += dt
    assert runner.completed == ["EXCHANGE_A"], runner.failed
    assert events.count(DONE) == 1 and events.index("STACK_OVER") < events.index("DROP_AT_STORAGE")
    assert lifts["STACK_OVER"] == pytest.approx(h["approach_lift"]) and lifts["DROP_AT_STORAGE"] == pytest.approx(h["place_lift"])


def test_storage_location_name_maps_free_slots_to_floor_markers():
    zones = fc.load_facility()
    a_free = fc.storage_slots(zones, "A")
    b_free = fc.storage_slots(zones, "B")
    assert [fc.storage_location_name(zones, "A", xy, i) for i, xy in enumerate(a_free)] == ["A-2", "A-3", "A-4"]
    assert [fc.storage_location_name(zones, "B", xy, i) for i, xy in enumerate(b_free)] == ["B-1", "B-3", "B-4"]
    assert fc.storage_location_name(zones, "Q1", (33.20, 9.00), 0) == "Q1-1"
    assert fc.storage_location_name(zones, "Q1", (35.60, 9.00), 1) == "Q1-2"
    assert fc.storage_location_name(zones, "Q2", (38.00, 9.00), 0) == "Q2-1"
    assert fc.storage_location_name(zones, "Q2", (40.40, 9.00), 1) == "Q2-2"
