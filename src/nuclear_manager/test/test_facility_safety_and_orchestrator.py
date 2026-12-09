"""Unit tests for FacilitySafetyEngine, all 7 SCADA hardening layers, and Dashboard HTTP API."""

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
def safety_setup(tmp_path):
    drum_specs = yaml.safe_load((REPO_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))
    facility_zones = yaml.safe_load((REPO_ROOT / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
    guard = SafetyGuard(drum_specs)
    validator = RuleValidator(drum_specs, facility_zones, guard)
    engine = FacilitySafetyEngine(drum_specs, facility_zones, guard, validator, log_dir=tmp_path)
    return engine, validator, guard, tmp_path


def test_facility_estop_latch_and_reset(safety_setup):
    engine, validator, _, tmp_path = safety_setup
    assert engine.safety_state == "NORMAL"
    assert engine.estop_latched is False

    assert engine.trigger_estop("TEST_OPERATOR_STOP", operator_id="OP-07") is True
    assert engine.estop_latched is True
    assert engine.safety_state == "EMERGENCY_STOP"
    assert validator.intake_interlock_active is True

    ok, msg = engine.reset_all(operator_id="OP-07", note="Verified clear")
    assert ok is True
    assert engine.estop_latched is False
    assert validator.intake_interlock_active is False
    assert engine.safety_state == "NORMAL"

    # Verify immutable operator_audit.jsonl recorded both E-Stop and Reset
    audit_lines = (tmp_path / "operator_audit.jsonl").read_text(encoding="utf-8").strip().splitlines()
    assert len(audit_lines) == 2
    assert json.loads(audit_lines[0])["operator_id"] == "OP-07"
    assert json.loads(audit_lines[1])["action"] == "RESET_ALL"
    assert json.loads(audit_lines[1])["approved"] is True


def test_pre_reset_refuses_when_hazards_unresolved(safety_setup):
    engine, _, _, _ = safety_setup

    # 1. Conveyor overload > 180 kg still present -> reset MUST be refused
    assert engine.update_conveyor_weight(195.0) is True
    ok, msg = engine.reset_all(operator_id="OP-01")
    assert ok is False
    assert "Conveyor overload" in msg
    assert engine.estop_latched is True

    # Clear overload -> reset succeeds
    engine.update_conveyor_weight(0.0)
    ok2, _ = engine.reset_all(operator_id="OP-01")
    assert ok2 is True

    # 2. Patrol robot still inside KUKA keepout or critical radiation -> reset MUST be refused
    engine.trigger_estop("KEEP_OUT")
    engine.update_patrol_status({"in_keepout": True, "latest_dose_msvh": 2.8, "fsm_state": "FAULT"}, now_sec=10.0)
    ok3, msg3 = engine.reset_all(operator_id="OP-01")
    assert ok3 is False
    assert "keepout" in msg3.lower() and "radiation" in msg3.lower()

    # Clear both hazards -> reset succeeds
    engine.update_patrol_status({"in_keepout": False, "latest_dose_msvh": 0.001, "fsm_state": "IDLE"}, now_sec=11.0)
    ok4, _ = engine.reset_all(operator_id="OP-01")
    assert ok4 is True


def test_patrol_alert_escalation_and_lane_blocking(safety_setup):
    engine, validator, _, _ = safety_setup

    assert engine.handle_patrol_alert("LANE_BLOCKED", "A", "HIGH", "Clean lane obstructed") is False
    assert "CLEAN_LANE" in engine.blocked_lanes
    assert engine.estop_latched is False

    assert engine.handle_patrol_alert("HIGH_DOSE_RETREAT", "A", "HIGH", "2.6 mSv/h anomaly", dose_msvh=2.6) is False
    assert validator.intake_interlock_active is True
    assert engine.safety_state == "INTERLOCK_HOLD"

    assert engine.handle_patrol_alert("KEEPOUT_VIOLATION", "KUKA", "HIGH", "Crossed X<0.35m") is True
    assert engine.estop_latched is True
    assert engine.safety_state == "EMERGENCY_STOP"


def test_severe_collision_triggers_estop(safety_setup):
    engine, _, _, _ = safety_setup
    assert engine.handle_collision_event({"event_type": "COLLISION", "robot_id": "kuka1", "contact_force_n": 15.0}) is False
    assert engine.estop_latched is False
    assert engine.handle_collision_event({"event_type": "COLLISION", "robot_id": "kuka2", "contact_force_n": 120.0}) is True
    assert engine.estop_latched is True


def test_iso10218_dock_interlock_and_gate_zone_lock(safety_setup):
    engine, _, guard, _ = safety_setup

    # Forklift enters Clean Gate (0.0, 2.2) -> acquires gate lock
    engine.update_robot_position("forklift_b", 0.3, 2.1)
    assert "forklift_b@clean_gate" in engine.get_active_gate_holder()
    assert guard.acquire_gate_lock("clean_gate", "nova_carter").approved is False

    # Forklift enters Overpack Dock (-2.2, -2.5) -> ISO 10218-2 blocks KUKA #2 motion
    engine.update_robot_position("forklift_b", -2.1, -2.4)
    assert guard.can_kuka_move("overpack_pallet_dock").approved is False
    assert guard.can_kuka_move("clean_pallet_dock_A").approved is True

    # Forklift moves away to storage aisle -> both gate & dock clear
    engine.update_robot_position("forklift_b", 4.5, -2.5)
    assert engine.get_active_gate_holder() == ""
    assert guard.can_kuka_move("overpack_pallet_dock").approved is True

    # Zone cumulative dose integration
    engine.update_zone_dose("A", 1.8, now_sec=0.0)
    engine.update_zone_dose("A", 1.8, now_sec=10.0)
    assert engine.zone_cumulative_msv["A"] == pytest.approx(0.005, abs=1e-5)


def test_patrol_heartbeat_comm_lost_and_recovery(safety_setup):
    engine, _, _, _ = safety_setup

    # Before first heartbeat: no false alarm
    assert engine.check_heartbeats(now_sec=100.0) is False
    assert engine.patrol_comm_ok is True

    # Heartbeat arrives at t=100s
    engine.update_patrol_status({"fsm_state": "PATROLLING", "position_xy": [2.0, -2.5]}, now_sec=100.0)
    assert engine.check_heartbeats(now_sec=103.0) is False

    # Silent > 5.0s -> COMM_LOST + WARNING
    assert engine.check_heartbeats(now_sec=106.0) is True
    assert engine.patrol_comm_ok is False
    assert engine.patrol_status["fsm_state"] == "COMM_LOST"
    assert engine.safety_state == "WARNING"

    # Heartbeat resumes -> recovers cleanly
    engine.update_patrol_status({"fsm_state": "IDLE", "position_xy": [2.0, -2.5]}, now_sec=107.0)
    assert engine.patrol_comm_ok is True
    assert engine.patrol_status["fsm_state"] == "IDLE"


def test_duplicate_drum_guard_slot_rollback_and_isa182_alarm_dedup(safety_setup):
    engine, validator, _, _ = safety_setup

    # 1. Duplicate drum ID guard
    assert engine.is_duplicate_drum("DRUM_001") is False
    out = validator.evaluate(InspectionInput("DRUM_001", "drum_leaking", "A", 150.0, 1.5), reserve=True)
    engine.record_drum_decision("DRUM_001", out.result, out.target_lane, out.target_zone, out.decision_note, 1.5)
    assert engine.is_duplicate_drum("DRUM_001") is True
    assert validator.zone_slots["Q1"][0] == "DRUM_001"

    # 2. Slot rollback clears ghost occupancy and releases drum_id for retry
    rolled = engine.rollback_slot("Q1", 0, "DRUM_001", "QUARANTINE", "KUKA2_GRASP_FAIL")
    assert rolled is True
    assert validator.zone_slots["Q1"][0] is None
    assert engine.is_duplicate_drum("DRUM_001") is False
    assert validator.intake_interlock_active is True

    # 3. ISA-18.2 alarm flooding deduplication: 5 rapid identical alerts -> merged into 1 entry with count=5
    before_len = len(engine.alerts)
    for i in range(5):
        engine.record_alert("PATROL", "DOSE_SPIKE", "MEDIUM", "A", f"spike {i}", dose_msvh=1.4, now_sec=200.0 + i * 0.4)
    assert len(engine.alerts) == before_len + 1
    assert engine.alerts[0].count == 5


def test_state_snapshot_persistence_and_restore(safety_setup):
    engine, validator, _, tmp_path = safety_setup
    drum_specs = engine.drum_specs
    facility_zones = engine.facility_zones

    out1 = validator.evaluate(InspectionInput("PERSIST_A1", "drum_normal", "A", 150.0, 1.2), reserve=True)
    engine.record_drum_decision("PERSIST_A1", out1.result, out1.target_lane, out1.target_zone, out1.decision_note, 1.2)
    outq = validator.evaluate(InspectionInput("PERSIST_Q1", "drum_leaking", "A", 155.0, 1.6), reserve=True)
    engine.record_drum_decision("PERSIST_Q1", outq.result, outq.target_lane, outq.target_zone, outq.decision_note, 1.6)

    snap_file = engine.save_state_snapshot(human_dose_saved_msv=0.54)
    assert snap_file is not None and snap_file.is_file()

    # Load into a brand-new engine simulating a restart
    guard2 = SafetyGuard(drum_specs)
    val2 = RuleValidator(drum_specs, facility_zones, guard2)
    eng2 = FacilitySafetyEngine(drum_specs, facility_zones, guard2, val2, log_dir=tmp_path)
    loaded, restored_saved = eng2.load_state_snapshot()
    assert loaded is True
    assert restored_saved == pytest.approx(0.54)
    assert val2.clean_pallet_buffers["A"] == ["PERSIST_A1"]
    assert val2.zone_slots["Q1"][0] == "PERSIST_Q1"
    assert eng2.is_duplicate_drum("PERSIST_Q1") is True
    assert eng2.total_drums_processed == 2


def test_dashboard_http_server_endpoints(safety_setup):
    engine, _, _, _ = safety_setup
    patrol_calls = []

    srv = DashboardServer(
        host="127.0.0.1",
        port=0,
        get_status_cb=lambda: engine.build_dashboard_snapshot(0.45),
        estop_cb=lambda r, op="OP": (engine.trigger_estop(r, operator_id=op) or True, f"E-Stop: {r}"),
        reset_cb=lambda op="OP", note="": engine.reset_all(operator_id=op, note=note),
        patrol_cb=lambda z, _s=False, op="OP": (patrol_calls.append((z, op)) or True, f"Dispatched {z}"),
        clear_lanes_cb=lambda op="OP": (engine.clear_blocked_lanes(operator_id=op) or True, "Cleared"),
        mock_drum_cb=lambda p, op="OP": (True, f"Mock {p} by {op}"),
    )
    srv.start()
    port = srv._server.server_address[1]
    base = f"http://127.0.0.1:{port}"
    try:
        html = urllib.request.urlopen(f"{base}/").read().decode("utf-8")
        assert "원자력 폐기물 처리시설 통합 관제" in html
        assert "ISO 10218-2" in html

        st = json.loads(urllib.request.urlopen(f"{base}/api/status").read().decode("utf-8"))
        assert st["safety_state"] == "NORMAL"
        assert st["patrol_comm_ok"] is True

        req = urllib.request.Request(
            f"{base}/api/estop",
            data=json.dumps({"reason": "UNIT_TEST", "operator_id": "OP-99"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        assert json.loads(urllib.request.urlopen(req).read().decode("utf-8"))["ok"] is True
        assert engine.estop_latched is True

        req_r = urllib.request.Request(
            f"{base}/api/reset",
            data=json.dumps({"operator_id": "OP-99", "note": "Clear verified"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        assert json.loads(urllib.request.urlopen(req_r).read().decode("utf-8"))["ok"] is True
        assert engine.estop_latched is False

        req_p = urllib.request.Request(
            f"{base}/api/patrol",
            data=json.dumps({"zones": ["A", "Q1"], "operator_id": "OP-99"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        assert json.loads(urllib.request.urlopen(req_p).read().decode("utf-8"))["ok"] is True
        assert patrol_calls == [(["A", "Q1"], "OP-99")]
    finally:
        srv.stop()
