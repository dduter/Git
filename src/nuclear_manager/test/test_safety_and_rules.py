"""Unit tests for 2x2 Clean batching, immediate Quarantine dispatch, SafetyGuard interlocks, and ALARA logging."""

from pathlib import Path
import json
import yaml
import pytest

from nuclear_manager.audit_logger import AuditLogger
from nuclear_manager.debug_logger import SystemDebugLogger
from nuclear_manager.rule_validator import InspectionInput, RuleValidator
from nuclear_manager.safety_guard import SafetyGuard

REPO_ROOT = Path(__file__).resolve().parents[3]


@pytest.fixture
def configs():
    drum_specs = yaml.safe_load((REPO_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))
    facility_zones = yaml.safe_load((REPO_ROOT / "config" / "facility_2lane_zones.yaml").read_text(encoding="utf-8"))
    return drum_specs, facility_zones


def test_clean_2x2_batch_dispatch_on_fourth_drum(configs):
    drum_specs, zones = configs
    guard = SafetyGuard(drum_specs)
    val = RuleValidator(drum_specs, zones, guard)

    # First 3 grade-A drums (0.5~2.0 mSv/h, 105~180kg) stage onto Clean pallet A without dispatching forklift
    for i in range(3):
        r = val.evaluate(InspectionInput(f"A_{i}", "drum_normal", "A", 160.0, 1.2))
        assert r.result == "PASS"
        assert r.target_lane == "CLEAN"
        assert r.target_zone == "A"
        assert r.pallet_slot_index == i
        assert r.dispatch_forklift_now is False
        assert r.target_slot_index == -1

    # Mixed grade C drum (0.0~0.1 mSv/h) goes to its own separate Clean pallet C (no grade mixing)
    rc = val.evaluate(InspectionInput("C_0", "drum_normal", "C", 130.0, 0.05))
    assert rc.target_zone == "C"
    assert rc.pallet_slot_index == 0
    assert rc.dispatch_forklift_now is False

    # 4th grade-A drum completes 2x2 batch -> dispatches Forklift with all 4 drums
    r4 = val.evaluate(InspectionInput("A_3", "drum_normal", "A", 170.0, 1.5))
    assert r4.result == "PASS"
    assert r4.pallet_slot_index == 3
    assert r4.dispatch_forklift_now is True
    assert r4.target_slot_index == 0
    assert r4.batch_drum_ids == ["A_0", "A_1", "A_2", "A_3"]
    assert val.clean_pallet_buffers["A"] == []


def test_label_dose_mismatch_reclassifies_bidirectionally_by_measured_dose(configs):
    drum_specs, zones = configs
    guard = SafetyGuard(drum_specs)
    val = RuleValidator(drum_specs, zones, guard)

    # 1) Labeled Low-Level (B) but measured Intermediate-Level (A: 1.4 mSv/h <= 2.0) -> reclassify to Bay A (no overpack)
    res_up = val.evaluate(InspectionInput("D_UP", "drum_normal", "B", 150.0, 1.4))
    assert res_up.result == "RECLASSIFIED_PASS"
    assert "LABEL_MISMATCH_RECLASSIFIED:B->A" in res_up.fail_reasons
    assert res_up.target_lane == "CLEAN"
    assert res_up.target_zone == "A"
    assert res_up.pallet_slot_index == 0
    assert res_up.dispatch_forklift_now is False
    assert res_up.safety_guard_approved is True

    # 2) Labeled Intermediate-Level (A) but measured Low-Level (B: 0.3 mSv/h) -> reclassify to Bay B (no overpack)
    res_down = val.evaluate(InspectionInput("D_DOWN", "drum_normal", "A", 145.0, 0.3))
    assert res_down.result == "RECLASSIFIED_PASS"
    assert "LABEL_MISMATCH_RECLASSIFIED:A->B" in res_down.fail_reasons
    assert res_down.target_lane == "CLEAN"
    assert res_down.target_zone == "B"
    assert res_down.pallet_slot_index == 0
    assert res_down.dispatch_forklift_now is False
    assert res_down.safety_guard_approved is True


def test_dose_exceeds_korad_2msvh_limit_routes_to_overpack(configs):
    drum_specs, zones = configs
    guard = SafetyGuard(drum_specs)
    val = RuleValidator(drum_specs, zones, guard)

    # High-dose ILW filter (AprilTag 12 -> 5.0e6 Bq/g = ILW A, but surface dose 4.5 mSv/h > 2.0 mSv/h)
    # Classified as ILW A via NSSC 2025-11 Bq/g, yet immediately routed to 320L shielded overpack Quarantine
    res = val.evaluate(InspectionInput("D_HOT", "drum_normal", "A", 150.0, 4.5, apriltag_id=12))
    assert res.dose_grade == "A"
    assert res.result == "FAIL"
    assert "DOSE_EXCEEDS_2MSVH_LIMIT" in res.fail_reasons
    assert res.target_lane == "QUARANTINE"
    assert res.target_zone == "Q1"
    assert res.dispatch_forklift_now is True


def test_nssc_2025_11_activity_classification_via_apriltag_manifest(configs):
    drum_specs, zones = configs
    guard = SafetyGuard(drum_specs)
    val = RuleValidator(drum_specs, zones, guard)

    # Exact NSSC Notice No. 2025-11 Cs-137 Bq/g boundaries: <0.1 CLEARANCE, 0.1~10 C, 10~1.11e6 B, >=1.11e6 A
    assert val.classify_activity_grade(0.05) == "CLEARANCE"
    assert val.classify_activity_grade(0.1) == "C"
    assert val.classify_activity_grade(9.99) == "C"
    assert val.classify_activity_grade(10.0) == "B"
    assert val.classify_activity_grade(1_109_999.0) == "B"
    assert val.classify_activity_grade(1_110_000.0) == "A"

    # Low-gamma ILW drum (beta/alpha-dominant: AprilTag 10 -> 2.5e6 Bq/g = A, surface dose only 0.2 mSv/h <= 2.0)
    # Even though surface dose is low (0.2 mSv/h), authoritative legal classification puts it into Bay A (ILW)
    res_ilw = val.evaluate(InspectionInput("D_ILW_LOW_GAMMA", "drum_normal", "A", 150.0, 0.2, apriltag_id=10))
    assert res_ilw.result == "PASS"
    assert res_ilw.dose_grade == "A"
    assert res_ilw.target_lane == "CLEAN"
    assert res_ilw.target_zone == "A"

    # Painted yellow (B) but AprilTag 11 manifest is ILW (1.5e6 Bq/g) & <= 2.0 mSv/h -> RECLASSIFIED_PASS to Bay A
    res_mis = val.evaluate(InspectionInput("D_MIS_MANIFEST", "drum_normal", "B", 140.0, 0.4, apriltag_id=11))
    assert res_mis.result == "RECLASSIFIED_PASS"
    assert "LABEL_MISMATCH_RECLASSIFIED:B->A" in res_mis.fail_reasons
    assert res_mis.target_zone == "A"

    # VLLW drum (AprilTag 30 -> 2.5 Bq/g, ultra-low surface dose 0.004 mSv/h) -> PASS to Bay C
    res_vllw = val.evaluate(InspectionInput("D_VLLW", "drum_normal", "C", 120.0, 0.004, apriltag_id=30))
    assert res_vllw.result == "PASS"
    assert res_vllw.dose_grade == "C"
    assert res_vllw.target_zone == "C"


def test_overload_triggers_safety_stop(configs):
    drum_specs, zones = configs
    guard = SafetyGuard(drum_specs)
    val = RuleValidator(drum_specs, zones, guard)

    # >180kg exceeds KUKA KR210 net payload (210kg - ~30kg rim clamp) -> SAFETY_STOP
    res = val.evaluate(InspectionInput("D04", "drum_normal", "B", 195.0, 0.3))
    assert res.result == "SAFETY_STOP"
    assert "OVERLOAD" in res.fail_reasons
    assert val.intake_interlock_active is True


def test_q1_full_spillover_to_q2_and_global_interlock(configs):
    drum_specs, zones = configs
    guard = SafetyGuard(drum_specs)
    val = RuleValidator(drum_specs, zones, guard)

    for i in range(4):
        r = val.evaluate(InspectionInput(f"Q1_{i}", "drum_dented_corroded", "B", 150.0, 0.3))
        assert r.target_zone == "Q1"
        assert r.target_slot_index == i
        assert r.dispatch_forklift_now is True

    r5 = val.evaluate(InspectionInput("Q2_0", "drum_leaking", "A", 160.0, 1.5))
    assert r5.result == "FAIL"
    assert r5.target_zone == "Q2"
    assert r5.target_slot_index == 0
    assert r5.dispatch_forklift_now is True

    for i in range(1, 4):
        r = val.evaluate(InspectionInput(f"Q2_{i}", "drum_leaking", "A", 160.0, 1.5))
        assert r.target_zone == "Q2"

    r_full = val.evaluate(InspectionInput("Q_FULL", "drum_leaking", "A", 160.0, 1.5))
    assert r_full.result == "SAFETY_STOP"
    assert "QUARANTINE_FULL" in r_full.fail_reasons
    assert val.intake_interlock_active is True


def test_safety_guard_interlocks_grade_purity_and_speed_limit(configs):
    drum_specs, _ = configs
    guard = SafetyGuard(drum_specs)

    # Cross-contamination & grade mixing blocked
    assert guard.validate_sort_decision("FAIL", "CLEAN", "B", 180.0).approved is False
    assert guard.validate_pallet_grade_purity("A", "B").approved is False
    assert guard.validate_pallet_grade_purity("A", "A").approved is True

    # Gate single-occupancy Zone Lock
    assert guard.acquire_gate_lock("clean_gate", "forklift_b").approved is True
    assert guard.acquire_gate_lock("clean_gate", "patrol_carter").approved is False
    assert guard.release_gate_lock("clean_gate", "forklift_b") is True
    assert guard.acquire_gate_lock("clean_gate", "patrol_carter").approved is True

    # ISO 10218 handoff interlock per grade dock
    assert guard.can_kuka_move("clean_pallet_dock_A").approved is True
    guard.set_dock_occupant("clean_pallet_dock_A", "forklift_b")
    assert guard.can_kuka_move("clean_pallet_dock_A").approved is False
    guard.set_dock_occupant("clean_pallet_dock_A", None)
    assert guard.can_kuka_move("clean_pallet_dock_A").approved is True

    # Forklift loaded speed clamping (empty 1.0 m/s, 4-drum ~745kg pallet 0.5 m/s)
    assert guard.compute_forklift_speed_limit(0.0) == pytest.approx(1.0)
    assert guard.compute_forklift_speed_limit(745.0) == pytest.approx(0.5)


def test_audit_logger_and_alara(configs, tmp_path):
    drum_specs, zones = configs
    guard = SafetyGuard(drum_specs)
    val = RuleValidator(drum_specs, zones, guard)
    logger = AuditLogger(tmp_path)

    inp = InspectionInput("D_AUDIT", "drum_dented_corroded", "A", 160.0, 1.5)
    out = val.evaluate(inp)
    saved = logger.record(inp, out)

    assert saved == pytest.approx(0.45)
    assert logger.jsonl_path.exists()
    assert logger.csv_path.exists()


def test_system_debug_and_collision_logger(tmp_path):
    dbg = SystemDebugLogger(tmp_path, "test_arm_node")
    dbg.log_debug("ERROR", "Overpack rim contact detected", robot_id="kuka_overpack", state_phase="DESCENT")
    rec = dbg.log_event(
        event_type="COLLISION",
        robot_id="kuka_overpack",
        object_pair="drum_04 <-> overpack_wall_03",
        contact_force_n=142.5,
        pose_world=[-2.2, -2.5, 0.45],
        joint_positions=[0.1, -0.5, 0.8, 0.0, 0.2, 0.0],
        snapshot_path="logs/snap_04.png",
        detail="Radial clearance violation during low-speed seating",
    )

    assert dbg.debug_log_path.exists()
    assert "Overpack rim contact detected" in dbg.debug_log_path.read_text(encoding="utf-8")
    assert dbg.collision_jsonl_path.exists()
    parsed = json.loads(dbg.collision_jsonl_path.read_text(encoding="utf-8").strip())
    assert parsed["event_type"] == "COLLISION"
    assert parsed["object_pair"] == rec["object_pair"]
    assert parsed["contact_force_n"] == pytest.approx(142.5)
