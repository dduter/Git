"""Unit tests for 2x2 Clean batching, immediate Quarantine dispatch, SafetyGuard interlocks, and ALARA logging."""

from pathlib import Path
import yaml
import pytest

from nuclear_manager.audit_logger import AuditLogger
from nuclear_manager.rule_validator import InspectionInput, RuleValidator
from nuclear_manager.safety_guard import SafetyGuard

REPO_ROOT = Path(__file__).resolve().parents[3]


@pytest.fixture
def configs():
    drum_specs = yaml.safe_load((REPO_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))
    facility_zones = yaml.safe_load((REPO_ROOT / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
    return drum_specs, facility_zones


def test_clean_2x2_batch_dispatch_on_fourth_drum(configs):
    drum_specs, zones = configs
    guard = SafetyGuard(drum_specs)
    val = RuleValidator(drum_specs, zones, guard)

    # First 3 grade-A drums stage onto Clean pallet A (slots 0, 1, 2) without dispatching forklift
    for i in range(3):
        r = val.evaluate(InspectionInput(f"A_{i}", "drum_normal", "A", 180.0, 12.0))
        assert r.result == "PASS"
        assert r.target_lane == "CLEAN"
        assert r.target_zone == "A"
        assert r.pallet_slot_index == i
        assert r.dispatch_forklift_now is False
        assert r.target_slot_index == -1

    # Mixed grade C drum goes to its own separate Clean pallet C (no grade mixing)
    rc = val.evaluate(InspectionInput("C_0", "drum_normal", "C", 150.0, 0.2))
    assert rc.target_zone == "C"
    assert rc.pallet_slot_index == 0
    assert rc.dispatch_forklift_now is False

    # 4th grade-A drum completes 2x2 batch -> dispatches Forklift with all 4 drums
    r4 = val.evaluate(InspectionInput("A_3", "drum_normal", "A", 185.0, 11.5))
    assert r4.result == "PASS"
    assert r4.pallet_slot_index == 3
    assert r4.dispatch_forklift_now is True
    assert r4.target_slot_index == 0
    assert r4.batch_drum_ids == ["A_0", "A_1", "A_2", "A_3"]
    assert val.clean_pallet_buffers["A"] == []


def test_label_dose_mismatch_dispatches_quarantine_immediately(configs):
    drum_specs, zones = configs
    guard = SafetyGuard(drum_specs)
    val = RuleValidator(drum_specs, zones, guard)

    # Green (C) label with Intermediate-Level (A) dose -> immediate 1-drum Quarantine dispatch
    res = val.evaluate(InspectionInput("D03", "drum_normal", "C", 180.0, 10.5))
    assert res.result == "FAIL"
    assert "DOSE_MISMATCH" in res.fail_reasons
    assert res.target_lane == "QUARANTINE"
    assert res.target_zone == "Q1"
    assert res.dispatch_forklift_now is True
    assert res.batch_drum_ids == ["D03"]
    assert res.safety_guard_approved is True


def test_overload_triggers_safety_stop(configs):
    drum_specs, zones = configs
    guard = SafetyGuard(drum_specs)
    val = RuleValidator(drum_specs, zones, guard)

    res = val.evaluate(InspectionInput("D04", "drum_normal", "B", 265.0, 1.2))
    assert res.result == "SAFETY_STOP"
    assert "OVERLOAD" in res.fail_reasons
    assert val.intake_interlock_active is True


def test_q1_full_spillover_to_q2_and_global_interlock(configs):
    drum_specs, zones = configs
    guard = SafetyGuard(drum_specs)
    val = RuleValidator(drum_specs, zones, guard)

    for i in range(4):
        r = val.evaluate(InspectionInput(f"Q1_{i}", "drum_dented_corroded", "B", 180.0, 1.5))
        assert r.target_zone == "Q1"
        assert r.target_slot_index == i
        assert r.dispatch_forklift_now is True

    r5 = val.evaluate(InspectionInput("Q2_0", "drum_leaking", "A", 190.0, 8.0))
    assert r5.result == "FAIL"
    assert r5.target_zone == "Q2"
    assert r5.target_slot_index == 0
    assert r5.dispatch_forklift_now is True

    for i in range(1, 4):
        r = val.evaluate(InspectionInput(f"Q2_{i}", "drum_leaking", "A", 190.0, 8.0))
        assert r.target_zone == "Q2"

    r_full = val.evaluate(InspectionInput("Q_FULL", "drum_leaking", "A", 190.0, 8.0))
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

    inp = InspectionInput("D_AUDIT", "drum_dented_corroded", "A", 185.0, 10.0)
    out = val.evaluate(inp)
    saved = logger.record(inp, out)

    assert saved == pytest.approx(3.0)
    assert logger.jsonl_path.exists()
    assert logger.csv_path.exists()
