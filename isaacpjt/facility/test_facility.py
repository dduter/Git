"""Comprehensive CPU unit tests for Nuclear Waste Facility (Locked Spec)."""

from __future__ import annotations

import json
from pathlib import Path
import urllib.request
import yaml

from isaacpjt.facility.auto_door_controller import AutoDoorController
from isaacpjt.facility.conveyor_router import DrumSpecInput, FacilityConveyorRouter
from isaacpjt.facility.layout_spec import (
    compute_facility_walls,
    find_repo_root,
    load_facility_config,
    validate_facility_layout,
)
from nuclear_fleet_nav.map_generator import build_facility_map
from nuclear_fleet_nav.patrol_planner import PatrolPlanner
from nuclear_fleet_nav.patrol_safety import PatrolSafetyMonitor
from nuclear_manager.dashboard_server import DashboardServer


REPO_ROOT = find_repo_root()


def test_facility_layout_geometry_and_nav2_map():
    cfg = load_facility_config()
    m = validate_facility_layout(cfg)
    assert m["arm1_pickup_m"] <= 2.0
    assert m["arm1_load_a_m"] <= 2.0
    assert m["arm1_load_b_m"] <= 2.0
    assert m["forklift_corridor_m"] >= 5.0
    assert len(compute_facility_walls(cfg)) >= 40

    grid = build_facility_map(cfg, resolution=0.05)
    for wp in cfg["robots"]["patrol_carter"]["patrol_waypoints_xy"]:
        assert grid.is_free(wp[0], wp[1]), f"Waypoint blocked on facility map: {wp}"


def test_auto_door_interlocks_and_decon_dwell():
    ctrl = AutoDoorController()

    # 1. RPM radiation alarm blocks Clean Auto-Door
    ctrl.set_rpm_alarm(True)
    res = ctrl.request_open("clean_auto_door", "forklift_b")
    assert not res.approved and "RPM" in res.reason
    ctrl.set_rpm_alarm(False)
    assert ctrl.request_open("clean_auto_door", "forklift_b").approved
    ctrl.step(3.0)
    assert ctrl.doors["clean_auto_door"].is_open

    # 2. Patrol Airlock strict mutual exclusion (ZERO simultaneous open)
    assert ctrl.request_open("patrol_airlock_north", "nova_carter").approved
    ctrl.step(2.5)
    assert ctrl.doors["patrol_airlock_north"].is_open
    blocked = ctrl.request_open("patrol_airlock_south", "nova_carter")
    assert not blocked.approved and "INTERLOCK" in blocked.reason
    assert ctrl.check_airlock_invariant()

    # Close North -> open South -> enter -> close South -> exit Quarantine (mandatory 3s decon!)
    ctrl.request_close("patrol_airlock_north", "nova_carter")
    ctrl.step(3.0)
    assert ctrl.doors["patrol_airlock_north"].is_closed
    assert ctrl.request_open("patrol_airlock_south", "nova_carter").approved
    ctrl.step(3.0)
    ctrl.request_close("patrol_airlock_south", "nova_carter")
    ctrl.step(3.0)

    exit_res = ctrl.request_open("patrol_airlock_north", "nova_carter", from_quarantine=True)
    assert exit_res.approved and exit_res.action == "DECON_DWELL"
    ctrl.step(1.5)
    assert ctrl.doors["patrol_airlock_north"].is_closed  # Still dwelling
    ctrl.step(2.0)
    ctrl.step(2.5)
    assert ctrl.doors["patrol_airlock_north"].is_open
    assert ctrl.check_airlock_invariant()

    # 3. Hot Cell Exit Airlock requires lid_sealed=True AND decon_fail_shutter closed
    assert not ctrl.request_open("hotcell_exit_airlock", "arm2", lid_sealed=False).approved
    assert ctrl.request_open("hotcell_exit_airlock", "arm2", lid_sealed=True).approved

    # 4. Global E-Stop closes every door & rejects opens
    ctrl.set_estop(True)
    ctrl.step(5.0)
    assert all(d.is_closed for d in ctrl.doors.values())
    assert not ctrl.request_open("clean_auto_door", "forklift_b").approved


def test_conveyor_4_drum_cases_and_cross_transfer_interlock():
    router = FacilityConveyorRouter()
    initial_lids = router.lid_magazine.remaining_lids

    drums = [
        DrumSpecInput("D_HIGH", legal_grade="A", dose_msvh=3.2, surface_bq_cm2=0.8),
        DrumSpecInput("D_DMG", legal_grade="B", dose_msvh=0.4, surface_bq_cm2=0.5, damaged=True),
        DrumSpecInput("D_PASS_A", legal_grade="A", dose_msvh=0.7, surface_bq_cm2=12.0, post_decon_bq_cm2=1.0),
        DrumSpecInput("D_PASS_B", legal_grade="B", dose_msvh=0.3, surface_bq_cm2=9.5, post_decon_bq_cm2=2.0),
        DrumSpecInput("D_FAIL", legal_grade="B", dose_msvh=0.6, surface_bq_cm2=15.0, post_decon_bq_cm2=6.5),
        DrumSpecInput("D_CLEAN_A1", legal_grade="A", dose_msvh=0.6, surface_bq_cm2=0.3),
        DrumSpecInput("D_CLEAN_A2", legal_grade="A", dose_msvh=0.5, surface_bq_cm2=0.2),
        DrumSpecInput("D_CLEAN_A3", legal_grade="A", dose_msvh=0.4, surface_bq_cm2=0.1),
    ]
    for d in drums:
        router.inject_drum(d)

    saw_cross_interlock = False
    for _ in range(1200):
        router.step(0.1)
        assert router.doors.check_airlock_invariant()
        if router.lane_b_feed_paused:
            saw_cross_interlock = True
        if len(router.completed_drums) == len(drums) and not router.lane_b_feed_paused:
            break

    by_id = {c["drum_id"]: c for c in router.completed_drums}
    assert len(by_id) == len(drums)
    assert by_id["D_HIGH"]["route"] == "HIGH_DOSE_BYPASS" and by_id["D_HIGH"]["delivered_target"] == "SEALED_EXIT_DOCK"
    assert by_id["D_DMG"]["route"] == "HIGH_DOSE_BYPASS" and by_id["D_DMG"]["delivered_target"] == "SEALED_EXIT_DOCK"
    # Decon PASS keeps original legal grade (A -> LOAD_A, B -> LOAD_B)!
    assert by_id["D_PASS_A"]["route"] == "DECON_PASS" and by_id["D_PASS_A"]["delivered_target"] == "LOAD_A"
    assert by_id["D_PASS_B"]["route"] == "DECON_PASS" and by_id["D_PASS_B"]["delivered_target"] == "LOAD_B"
    # Decon FAIL goes directly into Hot Cell with zero open-air exposure
    assert by_id["D_FAIL"]["route"] == "DECON_FAIL" and by_id["D_FAIL"]["delivered_target"] == "SEALED_EXIT_DOCK"
    assert not by_id["D_FAIL"]["exposed_to_open_air_while_contam"]
    # 3 overpacks sealed -> 3 lids consumed from internal Lid Magazine
    assert router.lid_magazine.remaining_lids == initial_lids - 3
    assert len(router.outfeed_sealed_320l) == 3
    # 4 MID drums (D_PASS_A + D_CLEAN_A1..3) filled Load A -> triggered East Cross-Transfer interlock!
    assert len(router.outfeed_bay_a) == 1
    assert saw_cross_interlock


def test_patrol_airlock_route_and_q_safe_retreat():
    facility_cfg = load_facility_config()
    drum_specs = yaml.safe_load((REPO_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))

    planner = PatrolPlanner(facility_cfg, drum_specs)
    safety = PatrolSafetyMonitor(facility_cfg, drum_specs)

    assert planner.has_patrol_airlock and safety.has_patrol_airlock
    route = planner.build_route(["B", "A", "Q2", "Q1", "B"], start_xy=planner.home_safe_xy)
    zids = [wp.zone_id for wp in route]
    assert "AIRLOCK_NORTH_WAIT" in zids and "AIRLOCK_INSIDE" in zids and "AIRLOCK_SOUTH_EXIT" in zids
    # Return Q1 -> B must enforce 3.0s decon inside Patrol Airlock
    return_airlocks = [wp for wp in route if wp.zone_id == "AIRLOCK_INSIDE" and wp.decon_dwell_sec >= 3.0]
    assert len(return_airlocks) == 1

    # ALARA anti-cross-contamination retreat: inside Quarantine -> Q_SAFE; inside Clean -> HOME_SAFE
    t_q, xy_q = safety.select_safe_retreat_target((20.0, 2.2))
    assert t_q == "Q_SAFE" and xy_q == tuple(facility_cfg["robots"]["patrol_carter"]["q_safe_xy"])
    t_c, xy_c = safety.select_safe_retreat_target((20.0, 11.4))
    assert t_c == "HOME_SAFE" and xy_c == tuple(facility_cfg["robots"]["patrol_carter"]["home_safe_xy"])


def test_scada_facility_endpoints_and_rbac(tmp_path: Path):
    snap_png = tmp_path / "snap_test.png"
    snap_png.write_bytes(b"\x89PNG\r\n\x1a\nTEST")

    gate_calls = []
    snap_calls = []
    srv = DashboardServer(
        host="127.0.0.1",
        port=0,
        get_status_cb=lambda: {"safety_state": "NORMAL", "facility_automation": {"doors": {}, "conveyor": {}, "snapshots": []}},
        estop_cb=lambda r, o: (True, "ok"),
        reset_cb=lambda o, n, a="": (True, "ok"),
        patrol_cb=lambda z, s, o: (True, "ok"),
        clear_lanes_cb=lambda o: (True, "ok"),
        mock_drum_cb=lambda p, o: (True, "ok"),
        facility_gate_cb=lambda g, a, o, fq, ls: (gate_calls.append((g, a)), (True, "gate_ok"))[1],
        facility_snapshot_cb=lambda r, o: (snap_calls.append(r), (True, "snap_ok"))[1],
        facility_conveyor_cb=lambda b, o: (True, "conv_ok"),
        facility_snapshot_file_cb=lambda fn: snap_png.read_bytes() if fn == "snap_test.png" else None,
    )
    srv.start()
    port = srv._server.server_address[1]
    try:
        # Operator POST /api/facility/gate & /api/facility/snapshot
        for ep, payload in (
            ("/api/facility/gate", {"gate_id": "patrol_airlock_north", "action": "OPEN", "operator_id": "MGR-001"}),
            ("/api/facility/snapshot", {"reason": "UNIT_TEST", "operator_id": "MGR-001"}),
        ):
            req = urllib.request.Request(
                f"http://127.0.0.1:{port}{ep}",
                data=json.dumps(payload).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with urllib.request.urlopen(req, timeout=3) as resp:
                assert resp.status == 200
        assert gate_calls == [("patrol_airlock_north", "OPEN")]
        assert snap_calls == ["UNIT_TEST"]

        # GET /api/facility/snapshot_file/snap_test.png
        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/facility/snapshot_file/snap_test.png", timeout=3) as resp:
            assert resp.status == 200
            assert resp.read().startswith(b"\x89PNG")
    finally:
        srv.stop()
