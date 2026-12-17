"""CPU-only unit tests for 36.0m x 20.0m static 2D map generation, Patrol Airlock routing, Forklift yield, and detour recovery."""

from pathlib import Path
import sys
import yaml
import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from nuclear_fleet_nav.map_generator import build_facility_map  # noqa: E402
from nuclear_fleet_nav.patrol_planner import PatrolPlanner  # noqa: E402
from nuclear_fleet_nav.patrol_safety import PatrolSafetyMonitor  # noqa: E402


@pytest.fixture
def configs():
    zones = yaml.safe_load((PKG_ROOT / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
    specs = yaml.safe_load((PKG_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))
    return zones, specs


def test_static_2d_map_geometry_matches_gates_walls_and_waypoints(configs, tmp_path):
    zones, _ = configs
    grid = build_facility_map(zones, resolution=0.05)
    pgm_path, yaml_path = grid.write_pgm_and_yaml(tmp_path, "facility")

    assert pgm_path.exists()
    assert yaml_path.exists()
    assert grid.width == 864   # 43.2m / 0.05m
    assert grid.height == 560  # 28.0m / 0.05m (2026-12-15 북쪽 4 m 확장)

    # Auto-doors and Patrol Airlock openings must be free in static map (central_wall_x = 27.60m)
    assert grid.is_free(27.60, 15.60) is True   # Clean Auto-Door
    assert grid.is_free(27.60, 3.60) is True    # Quarantine Auto-Door
    assert grid.is_free(29.20, 11.52) is True   # Patrol Airlock inside (west side, Option B)

    # 1.00m Central vertical shielding wall & 1.00m horizontal storage divider must be occupied
    assert grid.is_free(27.60, 9.60) is False
    assert grid.is_free(33.60, 11.52) is False

    # Individual placed storage pallets must be occupied while inter-pallet aisles stay FREE
    for zid in ("A", "B", "Q1", "Q2"):
        for sx, sy in zones["storage_zones"][zid]["slots_xy"]:
            assert grid.is_free(sx, sy) is False
    assert grid.is_free(33.85, 20.65) is True   # Bay A inter-pallet aisle
    assert grid.is_free(37.50, 20.65) is True   # Bay A-B open space
    assert grid.is_free(39.20, 9.00) is True    # Q2 inter-overpack aisle

    # Floor-marked Load A/B, Empty Stack & side-entry approach points must stay free
    pz = zones["pallet_zones"]
    for key in ("load_a", "load_b", "empty_pallet_stack"):
        xy = pz[key]["center_xy"]
        assert grid.is_free(xy[0], xy[1]) is True, f"Pallet zone blocked on 2D map: {key} {xy}"
    assert grid.is_free(*pz["load_a"]["refill_approach_xy"]) is True
    assert grid.is_free(*pz["load_b"]["refill_approach_xy"]) is True

    # Every patrol waypoint and robot spawn point must be in free space
    sx, sy, _ = zones["robots"]["patrol_carter"]["spawn_xyz"]
    assert grid.is_free(sx, sy) is True
    for wx, wy in zones["robots"]["patrol_carter"]["patrol_waypoints_xy"]:
        assert grid.is_free(wx, wy) is True, f"Waypoint ({wx}, {wy}) hit obstacle in 2D map"


def test_patrol_route_inserts_patrol_airlock_and_3stage_decon_dwell(configs):
    zones, specs = configs
    planner = PatrolPlanner(zones, specs)

    assert planner.has_patrol_airlock is True
    assert planner.home_safe_xy == (29.00, 26.45)  # 2026-12-16 북쪽 4 m 확장 맵: 저장 구역과 함께 4 m 북쪽
    route = planner.build_route(["B", "A", "Q2", "Q1", "B"], start_xy=planner.home_safe_xy)
    ids = [w.zone_id for w in route]

    assert "AIRLOCK_NORTH_WAIT" in ids and "AIRLOCK_INSIDE" in ids and "AIRLOCK_SOUTH_EXIT" in ids
    assert ids.index("A") < ids.index("AIRLOCK_NORTH_WAIT") < ids.index("Q2")
    # Return Q1 -> B must enforce 4.0s (60s @ 15x) 3-stage decon dwell inside Patrol Airlock
    return_airlocks = [w for w in route if w.zone_id == "AIRLOCK_INSIDE" and w.decon_dwell_sec >= 4.0]
    assert len(return_airlocks) == 1


def test_forklift_right_of_way_yield_in_shared_aisle_and_gate(configs):
    zones, specs = configs
    planner = PatrolPlanner(zones, specs)

    # 0. Forklift parked/operating in West Hall (< 27.60m) must NOT trigger East Storage aisle lock
    assert planner.evaluate_forklift_yield(patrol_xy=(36.50, 14.82), forklift_xy=(19.20, 10.20)).should_yield is False

    # 1. Forklift B inside Clean Auto-Door (27.60, 15.60) while Nova Carter approaches -> must yield
    yld_gate = planner.evaluate_forklift_yield(patrol_xy=(29.20, 15.60), forklift_xy=(27.80, 15.60))
    assert yld_gate.should_yield is True
    assert "YIELD_GATE_LOCK:clean_gate" in yld_gate.reason

    # 2. Forklift B close ahead in same East Clean Lane -> must yield
    yld_lane = planner.evaluate_forklift_yield(patrol_xy=(33.60, 14.82), forklift_xy=(31.80, 14.82))
    assert yld_lane.should_yield is True
    assert "YIELD_SAME_LANE:CLEAN" in yld_lane.reason

    # 3. Forklift B on opposite Quarantine Lane (separated by 1.00m shielding divider) -> clear
    yld_clear = planner.evaluate_forklift_yield(patrol_xy=(33.60, 14.82), forklift_xy=(33.60, 3.00))
    assert yld_clear.should_yield is False

    # 4. Aisle Lock: Forklift B active anywhere east of central wall (>= 27.60m) in Clean Lane -> yield
    yld_aisle = planner.evaluate_forklift_yield(patrol_xy=(37.50, 14.82), forklift_xy=(30.00, 14.82))
    assert yld_aisle.should_yield is True
    assert "YIELD_AISLE_LOCK:CLEAN" in yld_aisle.reason

    # 5. Aisle Lock hold at Patrol Airlock when next waypoint enters occupied Clean Lane
    wp_b = planner.zone_waypoints["B"]
    yld_hold = planner.evaluate_forklift_yield(patrol_xy=(29.20, 11.52), forklift_xy=(31.00, 14.82), next_wp=wp_b)
    assert yld_hold.should_yield is True
    assert "YIELD_AISLE_LOCK:CLEAN" in yld_hold.reason
    assert yld_hold.standoff_xy == (29.20, 11.52)

    # 6. Deadlock guard: patrol already in North Clean storage bay (y>=20.5) far from forklift may exit instead of freezing
    yld_bay = planner.evaluate_forklift_yield(patrol_xy=(32.50, 23.20), forklift_xy=(30.00, 14.82), next_wp=wp_b)
    assert yld_bay.should_yield is False


def test_blocked_lane_triggers_airlock_detour_and_dose_spike_alert(configs):
    zones, specs = configs
    planner = PatrolPlanner(zones, specs)

    assert planner.check_dose_spike("A", 0.35).triggered is False
    mid_alert = planner.check_dose_spike("A", 1.25)
    assert mid_alert.triggered is True and mid_alert.severity == "MEDIUM"
    high_alert = planner.check_dose_spike("Q1", 2.40)
    assert high_alert.triggered is True and high_alert.severity == "HIGH"

    route = planner.build_route(["B", "A", "Q2", "Q1"], start_xy=(40.32, 15.84))
    idx_a = [w.zone_id for w in route].index("A")
    detour = planner.plan_detour_on_block(route[idx_a], route[idx_a + 1 :], patrol_xy=(36.50, 14.82))
    assert detour.action == "DETOUR_VIA_CROSS_AISLE"
    detour_ids = [w.zone_id for w in detour.detour_waypoints]
    assert "AIRLOCK_INSIDE" in detour_ids
    assert "Q2" in detour_ids and "Q1" in detour_ids


def test_alara_q_safe_retreat_and_speed_limits_on_36x20m_facility(configs):
    zones, specs = configs
    safety = PatrolSafetyMonitor(zones, specs)

    t_q, xy_q = safety.select_safe_retreat_target((30.0, 3.00))
    assert t_q == "Q_SAFE" and xy_q == (29.2, 6.2)
    t_c, xy_c = safety.select_safe_retreat_target((30.0, 14.82))
    assert t_c == "HOME_SAFE" and xy_c == (29.0, 26.45)

    assert safety.compute_zone_speed_limit(33.6, 14.82) == pytest.approx(1.10)
    assert safety.compute_zone_speed_limit(28.5, 14.82) == pytest.approx(0.45)
    assert safety.compute_zone_speed_limit(29.2, 14.82) == pytest.approx(0.45)
    assert safety.compute_zone_speed_limit(33.6, 15.80) == pytest.approx(0.45)


def test_arm1_safety_fence_blocks_map_except_openings(configs):
    """ARM #1 안전 펜스: 막힌 변은 점유, 라이트 커튼(지게차 진입) · 컨베이어 통과 구간은 비어 있음."""
    zones, _ = configs
    fence = zones["cells"]["kuka_1_sorter"]["safety_fence"]
    x0, y0, x1, y1 = fence["rect_xy"]
    grid = build_facility_map(zones, resolution=0.05)
    # 동쪽 변 전체와 남쪽 라이트 커튼 바깥 구간은 막힘
    for y in (21.5, 23.0, 25.5, 26.8):
        assert not grid.is_free(x1, y)
    assert not grid.is_free(12.00, y0) and not grid.is_free(17.20, y0)
    # 남쪽 뮤팅 라이트 커튼 출입구 (Load A, Load B 하나씩)는 비어 있고, 사이 칸막이는 막힘
    for x in (13.0, 14.0, 15.2, 16.2):
        assert grid.is_free(x, y0)
    assert not grid.is_free(14.60, y0)
    # 북쪽은 차폐 외벽이 대신함: 펜스 변을 따로 그리지 않고, 동 · 서 변은 벽 안쪽 면까지 이어짐
    from nuclear_fleet_nav.map_generator import fence_wall_rects

    assert "north" in fence["wall_sides"]
    rects = fence_wall_rects(fence)
    assert not any(abs((r[2] + r[3]) / 2.0 - y1) < 1e-6 and (r[1] - r[0]) > 1.0 for r in rects)
    assert max(r[3] for r in rects) >= y1
    # 점검용 문은 닫힌 벽, 볼라드는 점유
    door = next(o for o in fence["openings"] if o["kind"] == "door")
    assert not grid.is_free(x1, (door["from"] + door["to"]) / 2.0)
    for bx, by in fence["bollards_xy"]:
        assert not grid.is_free(bx, by)
