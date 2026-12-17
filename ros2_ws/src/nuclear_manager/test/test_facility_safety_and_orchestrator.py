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

PKG_ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def safety_setup(tmp_path):
    drum_specs = yaml.safe_load((PKG_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))
    facility_zones = yaml.safe_load((PKG_ROOT / "config" / "facility_2lane_zones.yaml").read_text(encoding="utf-8"))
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

    out1 = validator.evaluate(InspectionInput("PERSIST_A1", "drum_normal", "A", 150.0, 0.25), reserve=True)
    engine.record_drum_decision("PERSIST_A1", out1.result, out1.target_lane, out1.target_zone, out1.decision_note, 0.25)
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

    cam_frame = {"data": None}
    cam_quality = {"value": "medium"}
    snap_store = {"INC_TEST_001.jpg": b"\xff\xd8\xff\xe0MOCKSNAPSHOT"}
    incident_log = [
        {
            "incident_id": "INC_TEST_001",
            "alert_type": "FACILITY_ESTOP",
            "severity": "HIGH",
            "zone_id": "FACILITY",
            "summary": "테스트 비상정지",
            "snapshot_file": "INC_TEST_001.jpg",
            "snapshot_source": "TELEMETRY_FALLBACK",
        }
    ]

    def _set_quality(q: str):
        if q not in ("low", "medium", "high"):
            return False, f"invalid: {q}"
        cam_quality["value"] = q
        return True, f"quality={q}"

    srv = DashboardServer(
        host="127.0.0.1",
        port=0,
        get_status_cb=lambda: engine.build_dashboard_snapshot(0.45),
        estop_cb=lambda r, op="OP": (engine.trigger_estop(r, operator_id=op) or True, f"E-Stop: {r}"),
        reset_cb=lambda op="OP", note="", approver="": engine.reset_all(operator_id=op, note=note, approver_id=approver),
        patrol_cb=lambda z, _s=False, op="OP": (patrol_calls.append((z, op)) or True, f"Dispatched {z}"),
        clear_lanes_cb=lambda op="OP": (engine.clear_blocked_lanes(operator_id=op) or True, "Cleared"),
        mock_drum_cb=lambda p, op="OP": (True, f"Mock {p} by {op}"),
        get_camera_jpeg_cb=lambda: cam_frame["data"],
        set_camera_quality_cb=_set_quality,
        get_snapshot_cb=lambda fn: snap_store.get(fn),
        get_incidents_cb=lambda: list(incident_log),
    )
    srv.start()
    port = srv._server.server_address[1]
    base = f"http://127.0.0.1:{port}"
    try:
        html = urllib.request.urlopen(f"{base}/").read().decode("utf-8")
        assert "방사성폐기물 인수·저장시설 제어시스템" in html
        assert "ISO 10218-2" in html
        assert "function escHtml" in html
        assert "순찰로봇 전방 실시간 화면" in html
        assert "중앙 관제실 출입 인증" in html
        assert "숫자 5자리 사번 입력" in html
        assert "예: 10051" not in html
        assert "다크 모드" in html and "라이트 모드" in html and "고대비 모드" in html
        assert "기능 안내" in html and "시연·시험 도구" in html and "저장 이력 조회" in html
        assert "배치 초기화" not in html and "너비 전환" not in html
        assert 'id="liveAlertPopup"' in html
        assert 'id="camQualitySelect"' in html
        assert 'id="snapshotModal"' in html
        assert 'id="guideModal"' in html
        assert 'id="resetModal"' in html
        assert 'id="testToolsModal"' in html
        assert 'value="cb"' in html
        # Ensure zero emojis anywhere in the HMI HTML
        for ch in html:
            cp = ord(ch)
            assert not (0x1F300 <= cp <= 0x1FAFF or 0x2600 <= cp <= 0x27BF), f"Unexpected emoji/symbol U+{cp:04X}"

        # Authorized login succeeds for all 5 full-control team members + 3 role accounts
        role_cases = [
            ("10051", "김용수", "FULL_ADMIN", True),
            ("10217", "고민진", "FULL_ADMIN", True),
            ("10087", "송현석", "FULL_ADMIN", True),
            ("10124", "최원준", "FULL_ADMIN", True),
            ("10164", "남현진", "FULL_ADMIN", True),
            ("20001", "김안전", "SAFETY_SUPERVISOR", False),
            ("30001", "박운전", "OPERATOR", False),
            ("40001", "최감시", "VIEWER", False),
        ]
        for eid, nm, expected_role, can_test in role_cases:
            req_ok = urllib.request.Request(
                f"{base}/api/login",
                data=json.dumps({"emp_id": eid, "name": nm}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            login_ok = json.loads(urllib.request.urlopen(req_ok).read().decode("utf-8"))
            assert login_ok["ok"] is True and login_ok["emp_id"] == eid and login_ok["name"] == nm
            assert login_ok["role"] == expected_role
            assert login_ok["permissions"]["can_test_tools"] is can_test

        # Wrong ID/name pair is rejected with 401
        req_bad = urllib.request.Request(
            f"{base}/api/login",
            data=json.dumps({"emp_id": "10051", "name": "최원준"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with pytest.raises(urllib.error.HTTPError) as exc_info:
            urllib.request.urlopen(req_bad)
        assert exc_info.value.code == 401

        # Camera quality endpoint accepts valid presets and rejects invalid values
        for q_val in ("low", "high", "medium"):
            req_q = urllib.request.Request(
                f"{base}/api/camera_quality",
                data=json.dumps({"quality": q_val}).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            res_q = json.loads(urllib.request.urlopen(req_q).read().decode("utf-8"))
            assert res_q["ok"] is True and cam_quality["value"] == q_val

        req_q_bad = urllib.request.Request(
            f"{base}/api/camera_quality",
            data=json.dumps({"quality": "ultra"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with pytest.raises(urllib.error.HTTPError) as exc_q:
            urllib.request.urlopen(req_q_bad)
        assert exc_q.value.code == 400

        # Incident archival list & snapshot retrieval endpoints
        inc_resp = json.loads(urllib.request.urlopen(f"{base}/api/incidents").read().decode("utf-8"))
        assert inc_resp["ok"] is True and len(inc_resp["incidents"]) == 1
        assert inc_resp["incidents"][0]["snapshot_file"] == "INC_TEST_001.jpg"

        with urllib.request.urlopen(f"{base}/api/snapshot/INC_TEST_001.jpg") as snap_res:
            assert snap_res.status == 200
            assert snap_res.headers.get("Content-Type") == "image/jpeg"
            assert snap_res.read() == b"\xff\xd8\xff\xe0MOCKSNAPSHOT"

        with pytest.raises(urllib.error.HTTPError) as exc_snap:
            urllib.request.urlopen(f"{base}/api/snapshot/NO_SUCH_FILE.jpg")
        assert exc_snap.value.code == 404

        # Camera endpoint returns 204 when no frame is available (zero overhead mode)
        with urllib.request.urlopen(f"{base}/api/camera.jpg") as cam_empty:
            assert cam_empty.status == 204

        # When camera frame is present, returns 200 image/jpeg
        cam_frame["data"] = b"\xff\xd8\xff\xe0MOCKJPEG"
        with urllib.request.urlopen(f"{base}/api/camera.jpg?t=123") as cam_live:
            assert cam_live.status == 200
            assert cam_live.headers.get("Content-Type") == "image/jpeg"
            assert cam_live.read() == b"\xff\xd8\xff\xe0MOCKJPEG"

        st = json.loads(urllib.request.urlopen(f"{base}/api/status").read().decode("utf-8"))
        assert st["safety_state"] == "NORMAL"
        assert st["patrol_comm_ok"] is True

        # RBAC checks: VIEWER blocked on control actions, non-FULL_ADMIN blocked on test tools
        req_viewer_estop = urllib.request.Request(
            f"{base}/api/estop",
            data=json.dumps({"emp_id": "40001", "operator_id": "40001 최감시", "reason": "VIEWER_TRY"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with pytest.raises(urllib.error.HTTPError) as exc_v:
            urllib.request.urlopen(req_viewer_estop)
        assert exc_v.value.code == 403

        req_sup_mock = urllib.request.Request(
            f"{base}/api/inject_mock_drum",
            data=json.dumps({"emp_id": "20001", "operator_id": "20001 김안전", "preset": "PASS_A"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with pytest.raises(urllib.error.HTTPError) as exc_m:
            urllib.request.urlopen(req_sup_mock)
        assert exc_m.value.code == 403

        req_admin_mock = urllib.request.Request(
            f"{base}/api/inject_mock_drum",
            data=json.dumps({"emp_id": "10051", "operator_id": "10051 김용수", "preset": "PASS_A"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        assert json.loads(urllib.request.urlopen(req_admin_mock).read().decode("utf-8"))["ok"] is True

        req = urllib.request.Request(
            f"{base}/api/estop",
            data=json.dumps({"emp_id": "10051", "reason": "UNIT_TEST", "operator_id": "10051 김용수"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        assert json.loads(urllib.request.urlopen(req).read().decode("utf-8"))["ok"] is True
        assert engine.estop_latched is True

        # Two-Person Rule reset checks: self-approval & OPERATOR co-approval MUST be rejected (403)
        for bad_reset in (
            {"emp_id": "10051", "operator_id": "10051 김용수", "note": "self", "approver_emp_id": "10051", "approver_name": "김용수"},
            {"emp_id": "10051", "operator_id": "10051 김용수", "note": "op", "approver_emp_id": "30001", "approver_name": "박운전"},
            {"emp_id": "10051", "operator_id": "10051 김용수", "note": "none"},
        ):
            req_bad_r = urllib.request.Request(
                f"{base}/api/reset",
                data=json.dumps(bad_reset).encode("utf-8"),
                headers={"Content-Type": "application/json"},
                method="POST",
            )
            with pytest.raises(urllib.error.HTTPError) as exc_r:
                urllib.request.urlopen(req_bad_r)
            assert exc_r.value.code == 403
        assert engine.estop_latched is True

        # Valid Two-Person Rule co-approval by Safety Supervisor (20001 김안전) succeeds
        req_r = urllib.request.Request(
            f"{base}/api/reset",
            data=json.dumps({
                "emp_id": "10051",
                "operator_id": "10051 김용수",
                "note": "Clear verified",
                "approver_emp_id": "20001",
                "approver_name": "김안전",
            }).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        assert json.loads(urllib.request.urlopen(req_r).read().decode("utf-8"))["ok"] is True
        assert engine.estop_latched is False

        req_p = urllib.request.Request(
            f"{base}/api/patrol",
            data=json.dumps({"emp_id": "10051", "zones": ["A", "Q1"], "operator_id": "10051 김용수"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        assert json.loads(urllib.request.urlopen(req_p).read().decode("utf-8"))["ok"] is True
        assert patrol_calls == [(["A", "Q1"], "10051 김용수")]
    finally:
        srv.stop()


def test_four_drum_batch_rollback_clears_all_batch_drum_ids(safety_setup):
    from nuclear_manager.rule_validator import InspectionInput

    engine, val, _, _ = safety_setup

    # Fill 4-drum Clean batch A -> reserves Bay A[0] and dispatches Forklift B
    batch_ids = [f"BATCH_A_{i}" for i in range(4)]
    last_out = None
    for did in batch_ids:
        out = val.evaluate(InspectionInput(did, "drum_normal", "A", 150.0, 1.0, apriltag_id=10))
        engine.record_drum_decision(did, out.result, out.target_lane, out.target_zone, out.decision_note, 1.0)
        last_out = out
    assert last_out is not None and last_out.dispatch_forklift_now is True
    assert val.zone_slots["A"][0] is not None
    assert all(engine.is_duplicate_drum(did) for did in batch_ids)

    # Forklift failure rolls back Bay A[0] and discards ALL 4 batch_drum_ids
    rolled = engine.rollback_slot(
        zone=last_out.target_zone,
        slot_idx=last_out.target_slot_index,
        drum_id=last_out.drum_id,
        lane=last_out.target_lane,
        reason="FORKLIFT_FAILED:PATH_BLOCKED",
        batch_drum_ids=last_out.batch_drum_ids,
    )
    assert rolled is True
    assert val.zone_slots["A"][0] is None
    assert all(not engine.is_duplicate_drum(did) for did in batch_ids)


def test_robot_yaw_and_alert_snapshot_attachment(safety_setup):
    import math

    engine, _, _, _ = safety_setup
    # Explicit yaw from quaternion
    engine.update_robot_position("nova_carter", 2.0, -2.5, yaw_rad=1.57)
    snap = engine.build_dashboard_snapshot(0.1)
    assert snap["robots"]["yaws_rad"]["nova_carter"] == pytest.approx(1.57, abs=1e-3)

    # Displacement-inferred yaw when yaw_rad is omitted (moving +Y -> +pi/2)
    engine.update_robot_position("forklift_b", 1.0, 0.0)
    engine.update_robot_position("forklift_b", 1.0, 1.5)
    snap2 = engine.build_dashboard_snapshot(0.1)
    assert snap2["robots"]["yaws_rad"]["forklift_b"] == pytest.approx(math.pi / 2.0, abs=1e-2)

    # Alert snapshot attachment links filename to latest matching alert
    engine.record_alert("MANAGER", "FACILITY_ESTOP", "HIGH", "FACILITY", "비상정지 시험")
    engine.attach_latest_alert_snapshot("FACILITY_ESTOP", "INC_20261210_001.jpg")
    snap3 = engine.build_dashboard_snapshot(0.1)
    assert snap3["alerts"][0]["snapshot_file"] == "INC_20261210_001.jpg"


def test_telemetry_snapshot_fallback_renders_valid_jpeg(safety_setup):
    engine, _, _, _ = safety_setup
    engine.update_robot_position("nova_carter", 3.5, 2.2, yaw_rad=0.5)
    snap = engine.build_dashboard_snapshot(0.25)

    try:
        from nuclear_manager.manager_node import NuclearManagerNode
    except Exception:
        pytest.skip("rclpy/nuclear_interfaces not sourced in bare Python env")

    jpeg_bytes = NuclearManagerNode._render_telemetry_snapshot_jpeg(
        None, "FACILITY_ESTOP", "HIGH", "FACILITY", "비상정지 스냅샷 검증", snap
    )
    assert jpeg_bytes is not None
    assert jpeg_bytes[:2] == b"\xff\xd8"
    assert len(jpeg_bytes) > 2000


def test_decon_three_way_routing_tilt_interlock_and_automated_gates(safety_setup):
    engine, val, _, _ = safety_setup

    # 1. Intact shell + surface contamination (>4.0 Bq/cm^2) & <= 2.0 mSv/h -> DECON_REQUIRED (NOT KUKA #1 Clean)
    out_decon = val.evaluate(
        InspectionInput("DRUM_SURF_01", "drum_contaminated", "B", 150.0, 0.35, apriltag_id=20, surface_bq_cm2=18.5)
    )
    assert out_decon.result == "DECON_REQUIRED"
    assert out_decon.target_lane == "DECON_BOOTH"
    assert out_decon.dispatch_forklift_now is False

    # 2. Damaged OR > 2.0 mSv/h drum MUST bypass decon booth directly to 320L Overpack FAIL
    out_bypass = val.evaluate(
        InspectionInput("DRUM_LEAK_01", "drum_leaking", "A", 155.0, 1.4, apriltag_id=10, surface_bq_cm2=25.0)
    )
    assert out_bypass.result == "FAIL"
    assert out_bypass.target_lane == "QUARANTINE"

    # 3. Conveyor drum tilt > 10 deg triggers DRUM_TIPPED intake interlock
    assert engine.update_conveyor_drum_tilt(5.0) is False
    assert engine.update_conveyor_drum_tilt(14.5) is True
    assert val.intake_interlock_active is True
    assert engine.alerts[0].alert_type == "DRUM_TIPPED"

    # 4. Automated shielding gate commands follow Zone Lock and close on E-Stop
    engine.update_robot_position("forklift_b", 0.1, 2.2)
    gates_open = engine.compute_automated_gate_commands()
    assert gates_open["central_rpm_gate"] == "OPEN"
    engine.trigger_estop("GATE_LOCK_TEST")
    gates_estop = engine.compute_automated_gate_commands()
    assert gates_estop["central_rpm_gate"] == "CLOSED"
    assert gates_estop["isolation_gate"] == "CLOSED"

    # 5. Decon booth live telemetry updates 5th robot status & sump high-level alert
    engine.update_decon_status({
        "stage": "CHEM_SPRAY",
        "drum_id": "DRUM_SURF_01",
        "max_bq_cm2": 14.2,
        "coverage_pct": 35.0,
        "sump_level_pct": 92.0,
        "sump_interlock_active": True,
    })
    assert engine.pipeline_jobs["decon_arm"]["state"] == "RUNNING"
    assert any(a.alert_type == "SUMP_HIGH_LEVEL" for a in engine.alerts)


def test_post_decon_auto_dispatch_idempotency_backpressure_and_layout(safety_setup):
    engine, _, _, _ = safety_setup

    # 1. Backpressure hold turns ON while decon_arm is running, OFF once done
    assert engine.compute_backpressure_hold()[0] is False
    engine.register_decon_drum("DECON_D1", {"drum_id": "DECON_D1", "label_grade": "B", "measured_weight_kg": 150.0, "measured_dose_msvh": 0.3})
    assert engine.update_decon_status({"stage": "CHEM_SPRAY", "drum_id": "DECON_D1", "max_bq_cm2": 12.0}) is None
    bp_on, bp_msg = engine.compute_backpressure_hold()
    assert bp_on is True and "제염부스" in bp_msg

    # 2. DECON_PASS fires completion callback ONCE (5Hz repeats are ignored by idempotency guard)
    res1 = engine.update_decon_status({"stage": "DECON_PASS", "verdict": "DECON_PASS", "drum_id": "DECON_D1", "max_bq_cm2": 1.4})
    res2 = engine.update_decon_status({"stage": "DECON_PASS", "verdict": "DECON_PASS", "drum_id": "DECON_D1", "max_bq_cm2": 1.4})
    assert res1 is not None and res1[0] == "DECON_PASS" and res1[1]["drum_id"] == "DECON_D1"
    assert res2 is None
    assert engine.compute_backpressure_hold()[0] is False

    # 3. DECON_FAIL_OVERPACK fires completion callback ONCE
    engine.register_decon_drum("DECON_F1", {"drum_id": "DECON_F1", "label_grade": "A", "measured_weight_kg": 155.0, "measured_dose_msvh": 1.1})
    f1 = engine.update_decon_status({"stage": "DECON_FAIL_OVERPACK", "verdict": "DECON_FAIL_OVERPACK", "drum_id": "DECON_F1", "max_bq_cm2": 7.2})
    f2 = engine.update_decon_status({"stage": "DECON_FAIL_OVERPACK", "verdict": "DECON_FAIL_OVERPACK", "drum_id": "DECON_F1", "max_bq_cm2": 7.2})
    assert f1 is not None and f1[0] == "DECON_FAIL_OVERPACK"
    assert f2 is None

    # 4. Dashboard snapshot exposes YAML-driven facility_layout and backpressure flags
    snap = engine.build_dashboard_snapshot(0.5)
    assert "facility_layout" in snap
    assert "decon_booth_rect" in snap["facility_layout"]
    assert "automated_gates" in snap
    assert snap["backpressure_hold"] is False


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

        with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/facility/snapshot_file/snap_test.png", timeout=3) as resp:
            assert resp.status == 200
            assert resp.read().startswith(b"\x89PNG")
    finally:
        srv.stop()


def test_independent_configs_remain_synced_across_packages():
    """Ensure independent package configs stay aligned across ROS 2 packages (and isaacsim/ when co-located)."""
    mgr_cfg = PKG_ROOT / "config"
    fleet_cfg = PKG_ROOT.parent / "nuclear_fleet_nav" / "config"
    isaac_cfg = PKG_ROOT.parents[2] / "isaacsim" / "scene" / "facility" / "config"

    for fname in ("facility_zones.yaml", "drum_specs.yaml"):
        base_data = yaml.safe_load((mgr_cfg / fname).read_text(encoding="utf-8"))
        if (fleet_cfg / fname).is_file():
            assert yaml.safe_load((fleet_cfg / fname).read_text(encoding="utf-8")) == base_data, (
                f"nuclear_fleet_nav/config/{fname} drifted from nuclear_manager/config/{fname}"
            )
        if (isaac_cfg / fname).is_file():
            assert yaml.safe_load((isaac_cfg / fname).read_text(encoding="utf-8")) == base_data, (
                f"isaacsim/scene/facility/config/{fname} drifted from nuclear_manager/config/{fname}"
            )


def _fresh_engine(tmp_path, strict=False):
    drum_specs = yaml.safe_load((PKG_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))
    facility_zones = yaml.safe_load((PKG_ROOT / "config" / "facility_2lane_zones.yaml").read_text(encoding="utf-8"))
    guard = SafetyGuard(drum_specs)
    validator = RuleValidator(drum_specs, facility_zones, guard)
    return (
        FacilitySafetyEngine(
            drum_specs, facility_zones, guard, validator, log_dir=tmp_path, strict_estop_latch=strict
        ),
        validator,
    )


def test_estop_latch_survives_manager_restart_until_reset(safety_setup):
    engine, _, _, tmp_path = safety_setup
    engine.trigger_estop("RESTART_TEST")
    assert (tmp_path / "facility_estop_latch.json").is_file()

    restarted, val2 = _fresh_engine(tmp_path)
    assert restarted.estop_latched is True and "RESTART_TEST" in restarted.estop_reason
    assert val2.intake_interlock_active is True

    ok, _ = restarted.reset_all(operator_id="OP")
    assert ok is True and not (tmp_path / "facility_estop_latch.json").exists()
    assert _fresh_engine(tmp_path)[0].estop_latched is False


def test_unreadable_latch_file_keeps_estop(tmp_path):
    (tmp_path / "facility_estop_latch.json").write_text("{broken", encoding="utf-8")
    engine, _ = _fresh_engine(tmp_path)
    assert engine.estop_latched is True and "LATCH_FILE_UNREADABLE" in engine.estop_reason


def test_reset_refused_when_latch_file_cannot_be_cleared(safety_setup, monkeypatch):
    engine, _, _, _ = safety_setup
    engine.trigger_estop("UNLINK_FAIL")
    monkeypatch.setattr(engine, "_clear_estop_latch_file", lambda: False)
    ok, _ = engine.reset_all(operator_id="OP")
    assert ok is False and engine.estop_latched is True


def test_reset_blockers_report_full_storage(safety_setup):
    engine, validator, _, _ = safety_setup
    assert engine.reset_blockers() == []
    for zone, slots in validator.zone_slots.items():
        for i in range(len(slots)):
            slots[i] = f"FULL_{zone}_{i}"
    assert any("full" in b for b in engine.reset_blockers())


def test_strict_latch_starts_stopped_across_restarts(tmp_path):
    engine, _ = _fresh_engine(tmp_path, strict=True)
    assert engine.estop_latched is True and "STARTUP_RESET_REQUIRED" in engine.estop_reason
    ok, _ = engine.reset_all(operator_id="OP")
    assert ok is True and engine.estop_latched is False
    # 엄격 모드는 재시작 시 이전 해제 표시를 신뢰하지 않고 항상 정지 상태로 올라온다 (fail-closed)
    restarted, _ = _fresh_engine(tmp_path, strict=True)
    assert restarted.estop_latched is True and "STARTUP_RESET_REQUIRED" in restarted.estop_reason


def test_strict_latch_holds_after_restart_even_when_both_delete_and_write_fail(tmp_path, monkeypatch):
    engine, _ = _fresh_engine(tmp_path, strict=True)
    engine.reset_all(operator_id="OP")
    monkeypatch.setattr(engine, "_remove_clear_marker", lambda: False)
    monkeypatch.setattr(engine, "_write_estop_latch", lambda: False)
    engine.trigger_estop("DOUBLE_WRITE_FAIL")
    assert engine.estop_persist_ok is False
    assert any(a.alert_type == "ESTOP_PERSIST_FAILED" for a in engine.alerts)
    assert not (tmp_path / "facility_estop_latch.json").exists()
    # 삭제·기록 둘 다 실패해 해제 표시가 남아 있어도 재시작 시 반드시 비상정지 상태 유지
    assert _fresh_engine(tmp_path, strict=True)[0].estop_latched is True


def test_estop_and_reset_state_change_survives_logging_failure(safety_setup, monkeypatch):
    engine, validator, _, tmp_path = safety_setup

    def boom(*_a, **_k):
        raise OSError("audit disk full")

    monkeypatch.setattr(engine, "record_alert", boom)
    monkeypatch.setattr(engine.operator_audit, "record", boom)
    engine.trigger_estop("LOG_FAIL")
    assert engine.estop_latched is True and (tmp_path / "facility_estop_latch.json").is_file()
    ok, _ = engine.reset_all(operator_id="OP")
    assert ok is True and engine.estop_latched is False and validator.intake_interlock_active is False
