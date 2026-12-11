"""CPU-only unit tests for static 2D map generation, cross-aisle patrol routing, Forklift yield, and detour recovery."""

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
    zones = yaml.safe_load((PKG_ROOT / "config" / "facility_2lane_zones.yaml").read_text(encoding="utf-8"))
    specs = yaml.safe_load((PKG_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))
    return zones, specs


def test_static_2d_map_geometry_matches_gates_walls_and_waypoints(configs, tmp_path):
    zones, _ = configs
    grid = build_facility_map(zones, resolution=0.05)
    pgm_path, yaml_path = grid.write_pgm_and_yaml(tmp_path, "facility_2lane")

    assert pgm_path.exists()
    assert yaml_path.exists()
    assert grid.width == 360   # 18m / 0.05m
    assert grid.height == 260  # 13m / 0.05m

    # Both shielded gates and East Cross-Aisle must be free
    assert grid.is_free(0.0, 2.2) is True    # Clean Gate
    assert grid.is_free(0.0, -2.5) is True   # Quarantine Gate
    assert grid.is_free(8.8, 0.0) is True    # East Cross-Aisle

    # Central vertical pillar & horizontal lane divider must be occupied
    assert grid.is_free(0.0, 0.0) is False   # Central shielding wall between gates
    assert grid.is_free(4.0, -0.3) is False  # Clean/Quarantine horizontal divider

    # Every patrol waypoint and robot spawn point must be in free space
    sx, sy, _ = zones["robots"]["patrol_carter"]["spawn_xyz"]
    assert grid.is_free(sx, sy) is True
    for wx, wy in zones["robots"]["patrol_carter"]["patrol_waypoints_xy"]:
        assert grid.is_free(wx, wy) is True, f"Waypoint ({wx}, {wy}) hit obstacle in 2D map"


def test_patrol_route_inserts_east_cross_aisle_between_clean_and_quarantine(configs):
    zones, specs = configs
    planner = PatrolPlanner(zones, specs)

    # Start in Quarantine Lane ([1.2, -2.5]), patrol Clean Bays A->B->C then Quarantine Q2->Q1
    route = planner.build_route(["A", "B", "C", "Q2", "Q1"], start_xy=(1.2, -2.5))
    ids = [w.zone_id for w in route]

    # Must cross via East Cross-Aisle going South->North and again going North->South
    assert "CROSS_AISLE_MID" in ids
    assert ids.index("CROSS_AISLE_MID") < ids.index("A")
    assert ids.index("C") < ids.index("Q2")
    # Ensure a transition waypoint sits between C (CLEAN) and Q2 (QUARANTINE)
    between_c_q2 = ids[ids.index("C") + 1 : ids.index("Q2")]
    assert "CROSS_AISLE_MID" in between_c_q2


def test_forklift_right_of_way_yield_in_shared_aisle_and_gate(configs):
    zones, specs = configs
    planner = PatrolPlanner(zones, specs)

    # 1. Forklift B inside Clean Gate while Nova Carter approaches -> must yield
    yld_gate = planner.evaluate_forklift_yield(patrol_xy=(1.8, 2.2), forklift_xy=(0.2, 2.2))
    assert yld_gate.should_yield is True
    assert "YIELD_GATE_LOCK:clean_gate" in yld_gate.reason

    # 2. Forklift B close ahead in same Clean Lane -> must yield
    yld_lane = planner.evaluate_forklift_yield(patrol_xy=(3.0, 2.2), forklift_xy=(5.0, 2.2))
    assert yld_lane.should_yield is True
    assert "YIELD_SAME_LANE:CLEAN" in yld_lane.reason

    # 3. Forklift B on opposite Quarantine Lane (separated by shielding divider) -> clear
    yld_clear = planner.evaluate_forklift_yield(patrol_xy=(3.0, 2.2), forklift_xy=(3.0, -2.5))
    assert yld_clear.should_yield is False

    # 4. Aisle Lock: Forklift B active anywhere east of gate in Clean Lane -> patrol yields even >2.6m away
    yld_aisle = planner.evaluate_forklift_yield(patrol_xy=(1.2, 2.2), forklift_xy=(6.5, 2.2))
    assert yld_aisle.should_yield is True
    assert "YIELD_AISLE_LOCK:CLEAN" in yld_aisle.reason

    # 5. Aisle Lock hold at East Cross-Aisle when next waypoint enters occupied Clean Lane
    wp_a = planner.zone_waypoints["A"]
    yld_hold = planner.evaluate_forklift_yield(patrol_xy=(8.8, 0.0), forklift_xy=(3.5, 2.2), next_wp=wp_a)
    assert yld_hold.should_yield is True
    assert "YIELD_AISLE_LOCK:CLEAN" in yld_hold.reason


def test_blocked_lane_triggers_cross_aisle_detour_and_dose_spike_alert(configs):
    zones, specs = configs
    planner = PatrolPlanner(zones, specs)

    # Dose spike threshold is 1.0 mSv/h (from drum_specs.yaml)
    assert planner.check_dose_spike("A", 0.35).triggered is False
    mid_alert = planner.check_dose_spike("A", 1.25)
    assert mid_alert.triggered is True
    assert mid_alert.severity == "MEDIUM"
    high_alert = planner.check_dose_spike("Q1", 2.40)
    assert high_alert.triggered is True
    assert high_alert.severity == "HIGH"

    # Full blockage on Bay B while Q2/Q1 remain -> reroute via East Cross-Aisle instead of freezing
    route = planner.build_route(["A", "B", "Q2", "Q1"], start_xy=(2.2, 2.2))
    idx_b = [w.zone_id for w in route].index("B")
    detour = planner.plan_detour_on_block(route[idx_b], route[idx_b + 1 :], patrol_xy=(2.2, 2.2))
    assert detour.action == "DETOUR_VIA_CROSS_AISLE"
    detour_ids = [w.zone_id for w in detour.detour_waypoints]
    assert "CROSS_AISLE_MID" in detour_ids
    assert "Q2" in detour_ids and "Q1" in detour_ids


def test_canonical_facility_map_and_airlock_q_safe_retreat():
    facility_cfg = yaml.safe_load((PKG_ROOT / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
    drum_specs = yaml.safe_load((PKG_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))

    grid = build_facility_map(facility_cfg, resolution=0.05)
    assert grid.width == 590   # 29.5m / 0.05m
    assert grid.height == 356  # 17.8m / 0.05m
    for wp in facility_cfg["robots"]["patrol_carter"]["patrol_waypoints_xy"]:
        assert grid.is_free(wp[0], wp[1]), f"Waypoint blocked on facility map: {wp}"

    # Floor-marked Load A/B, Buffer A/B, Empty Stack & side-entry approach points must stay FREE
    pz = facility_cfg["pallet_zones"]
    for key in ("load_a", "load_b", "buffer_a", "buffer_b", "empty_pallet_stack"):
        xy = pz[key]["center_xy"]
        assert grid.is_free(xy[0], xy[1]), f"Pallet zone blocked on 2D map: {key} {xy}"
    assert grid.is_free(*pz["load_a"]["refill_approach_xy"])
    assert grid.is_free(*pz["load_b"]["refill_approach_xy"])

    planner = PatrolPlanner(facility_cfg, drum_specs)
    safety = PatrolSafetyMonitor(facility_cfg, drum_specs)

    assert planner.has_patrol_airlock and safety.has_patrol_airlock
    assert planner.home_safe_xy == (27.55, 12.20)
    route = planner.build_route(["B", "A", "Q2", "Q1", "B"], start_xy=planner.home_safe_xy)
    zids = [wp.zone_id for wp in route]
    assert "AIRLOCK_NORTH_WAIT" in zids and "AIRLOCK_INSIDE" in zids and "AIRLOCK_SOUTH_EXIT" in zids
    return_airlocks = [wp for wp in route if wp.zone_id == "AIRLOCK_INSIDE" and wp.decon_dwell_sec >= 3.0]
    assert len(return_airlocks) == 1

    t_q, xy_q = safety.select_safe_retreat_target((22.0, 2.2))
    assert t_q == "Q_SAFE" and xy_q == (27.55, 2.20)
    t_c, xy_c = safety.select_safe_retreat_target((22.0, 11.4))
    assert t_c == "HOME_SAFE" and xy_c == (27.55, 12.20)

    # 29.5m Forklift yield & speed-limit alignment checks:
    # Forklift in West Hall (16.10, 9.50 < central_wall_x 18.60) must NOT lock East Clean Storage
    assert planner.evaluate_forklift_yield((25.25, 11.40), (16.10, 9.50)).should_yield is False
    # Forklift inside East Clean Storage (21.35, 11.40 >= 18.60) MUST trigger YIELD_AISLE_LOCK:CLEAN
    yld_east = planner.evaluate_forklift_yield((25.25, 11.40), (21.35, 11.40))
    assert yld_east.should_yield is True and "YIELD_AISLE_LOCK:CLEAN" in yld_east.reason
    assert planner.yield_standoff_points["CROSS_AISLE"] == (27.55, 8.40)

    # Straight East Clean Lane cruises at 1.10 m/s; near gate/airlock/bay slows to 0.45 m/s
    assert safety.compute_zone_speed_limit(23.0, 11.40) == pytest.approx(1.10)
    assert safety.compute_zone_speed_limit(19.5, 11.40) == pytest.approx(0.45)
    assert safety.compute_zone_speed_limit(27.0, 11.40) == pytest.approx(0.45)
    assert safety.compute_zone_speed_limit(23.0, 12.50) == pytest.approx(0.45)
