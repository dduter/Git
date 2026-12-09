"""Unit tests for FacilitySafetyEngine, Gate Zone Lock tracking, E-Stop escalation, and Dashboard HTTP API."""

import json
from pathlib import Path
import urllib.request
import yaml
import pytest

from nuclear_manager.dashboard_server import DashboardServer
from nuclear_manager.facility_safety import FacilitySafetyEngine
from nuclear_manager.rule_validator import InspectionInput, RuleValidator
from nuclear_manager.safety_guard import SafetyGuard

REPO_ROOT = Path(__file__).resolve().parents[3]


@pytest.fixture
def safety_setup():
    drum_specs = yaml.safe_load((REPO_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))
    facility_zones = yaml.safe_load((REPO_ROOT / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
    guard = SafetyGuard(drum_specs)
    validator = RuleValidator(drum_specs, facility_zones, guard)
    engine = FacilitySafetyEngine(drum_specs, facility_zones, guard, validator)
    return engine, validator, guard


def test_facility_estop_latch_and_reset(safety_setup):
    engine, validator, _ = safety_setup
    assert engine.safety_state == "NORMAL"
    assert engine.estop_latched is False

    assert engine.trigger_estop("TEST_OPERATOR_STOP") is True
    assert engine.estop_latched is True
    assert engine.safety_state == "EMERGENCY_STOP"
    assert validator.intake_interlock_active is True

    ok, msg = engine.reset_all()
    assert ok is True
    assert engine.estop_latched is False
    assert validator.intake_interlock_active is False
    assert engine.safety_state == "NORMAL"


def test_patrol_alert_escalation_and_lane_blocking(safety_setup):
    engine, validator, _ = safety_setup

    # LANE_BLOCKED sets warning + blocked_lanes without full E-Stop
    assert engine.handle_patrol_alert("LANE_BLOCKED", "A", "HIGH", "Clean lane obstructed") is False
    assert "CLEAN_LANE" in engine.blocked_lanes
    assert engine.estop_latched is False

    # HIGH_DOSE_RETREAT engages intake interlock while letting Nova Carter complete safe retreat
    assert engine.handle_patrol_alert("HIGH_DOSE_RETREAT", "A", "HIGH", "2.6 mSv/h anomaly", dose_msvh=2.6) is False
    assert validator.intake_interlock_active is True
    assert engine.safety_state == "INTERLOCK_HOLD"

    # KEEPOUT_VIOLATION escalates to immediate Facility E-Stop
    assert engine.handle_patrol_alert("KEEPOUT_VIOLATION", "KUKA", "HIGH", "Crossed X<0.35m") is True
    assert engine.estop_latched is True
    assert engine.safety_state == "EMERGENCY_STOP"


def test_severe_collision_and_conveyor_overload_trigger_estop(safety_setup):
    engine, _, _ = safety_setup

    # Minor bump (< 50N) logged without E-Stop
    assert engine.handle_collision_event({"event_type": "COLLISION", "robot_id": "kuka1", "contact_force_n": 15.0}) is False
    assert engine.estop_latched is False

    # Severe collision (>= 50N) triggers E-Stop
    assert engine.handle_collision_event({"event_type": "COLLISION", "robot_id": "kuka2", "contact_force_n": 120.0}) is True
    assert engine.estop_latched is True

    engine.reset_all()
    # Conveyor weight within limits
    assert engine.update_conveyor_weight(165.0) is False
    # Overload (> 180kg) triggers E-Stop
    assert engine.update_conveyor_weight(192.0) is True
    assert engine.estop_latched is True


def test_automatic_gate_zone_lock_and_zone_dose_integration(safety_setup):
    engine, _, guard = safety_setup

    # Forklift enters Clean Gate (0.0, 2.2) -> acquires lock
    engine.update_robot_position("forklift_b", 0.3, 2.1)
    assert "forklift_b@clean_gate" in engine.get_active_gate_holder()
    assert guard.acquire_gate_lock("clean_gate", "nova_carter").approved is False

    # Forklift leaves gate -> lock released -> Nova Carter can acquire
    engine.update_robot_position("forklift_b", 4.5, 2.2)
    assert engine.get_active_gate_holder() == ""
    engine.update_robot_position("nova_carter", 0.5, 2.2)
    assert "nova_carter@clean_gate" in engine.get_active_gate_holder()

    # Zone cumulative dose integration
    engine.update_zone_dose("A", 1.8, now_sec=0.0)
    engine.update_zone_dose("A", 1.8, now_sec=10.0)
    assert engine.zone_cumulative_msv["A"] == pytest.approx(0.005, abs=1e-5)


def test_dashboard_http_server_endpoints(safety_setup):
    engine, validator, _ = safety_setup
    patrol_calls = []

    srv = DashboardServer(
        host="127.0.0.1",
        port=0,  # OS assigns an ephemeral free port
        get_status_cb=lambda: engine.build_dashboard_snapshot(0.45),
        estop_cb=lambda r: (engine.trigger_estop(r) or True, f"E-Stop: {r}"),
        reset_cb=engine.reset_all,
        patrol_cb=lambda z: (patrol_calls.append(z) or True, f"Dispatched {z}"),
        clear_lanes_cb=lambda: (engine.clear_blocked_lanes() or True, "Cleared"),
        mock_drum_cb=lambda p: (True, f"Mock {p}"),
    )
    srv.start()
    port = srv._server.server_address[1]
    base = f"http://127.0.0.1:{port}"
    try:
        # GET / returns SCADA HTML
        html = urllib.request.urlopen(f"{base}/").read().decode("utf-8")
        assert "원자력 폐기물 처리시설 통합 관제" in html

        # GET /api/status returns valid JSON snapshot
        st = json.loads(urllib.request.urlopen(f"{base}/api/status").read().decode("utf-8"))
        assert st["safety_state"] == "NORMAL"
        assert st["human_dose_saved_msv"] == pytest.approx(0.45)

        # POST /api/estop -> latches E-Stop
        req = urllib.request.Request(
            f"{base}/api/estop",
            data=json.dumps({"reason": "UNIT_TEST"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        resp = json.loads(urllib.request.urlopen(req).read().decode("utf-8"))
        assert resp["ok"] is True
        assert engine.estop_latched is True

        # POST /api/reset -> clears E-Stop
        req_r = urllib.request.Request(
            f"{base}/api/reset", data=b"{}", headers={"Content-Type": "application/json"}, method="POST"
        )
        resp_r = json.loads(urllib.request.urlopen(req_r).read().decode("utf-8"))
        assert resp_r["ok"] is True
        assert engine.estop_latched is False

        # POST /api/patrol -> invokes patrol callback
        req_p = urllib.request.Request(
            f"{base}/api/patrol",
            data=json.dumps({"zones": ["A", "Q1"]}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        resp_p = json.loads(urllib.request.urlopen(req_p).read().decode("utf-8"))
        assert resp_p["ok"] is True
        assert patrol_calls == [["A", "Q1"]]
    finally:
        srv.stop()
