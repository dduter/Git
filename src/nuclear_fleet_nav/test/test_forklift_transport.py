"""CPU unit tests for Forklift B logistics planner: 2-lane isolation, 0.5 m/s loaded limit, Gate Zone Lock, 3s decon."""

from pathlib import Path
import yaml
import pytest

from nuclear_fleet_nav.forklift_planner import ForkliftPlanner

REPO_ROOT = Path(__file__).resolve().parents[3]


@pytest.fixture
def planner():
    zones = yaml.safe_load((REPO_ROOT / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
    specs = yaml.safe_load((REPO_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))
    return ForkliftPlanner(zones, specs)


def test_clean_4drum_batch_plan_enforces_loaded_speed_and_clean_gate(planner):
    plan = planner.build_transport_plan(
        lane="CLEAN",
        target_zone="A",
        target_slot_index=0,
        payload_mass_kg=745.0,
        strap_lock_required=True,
    )
    assert plan.valid is True
    assert plan.error_code == "OK"
    assert plan.loaded_speed_mps == pytest.approx(0.5)
    assert plan.empty_speed_mps == pytest.approx(1.0)

    phases = [s.phase for s in plan.steps]
    assert "STRAP_LOCK" in phases
    assert "WAIT_GATE" in phases
    assert "DROP_PALLET" in phases

    loaded_steps = [s for s in plan.steps if s.is_loaded]
    assert all(s.max_speed_mps == pytest.approx(0.5) for s in loaded_steps)
    gate_steps = [s for s in plan.steps if s.requires_gate is not None]
    assert all(s.requires_gate == "clean_gate" for s in gate_steps)
    assert all(s.label != "DECON_CHECKPOINT" for s in plan.steps)


def test_quarantine_overpack_plan_includes_3s_decon_checkpoint(planner):
    plan = planner.build_transport_plan(
        lane="QUARANTINE",
        target_zone="Q1",
        target_slot_index=0,
        payload_mass_kg=240.0,
        strap_lock_required=True,
    )
    assert plan.valid is True
    decon_steps = [s for s in plan.steps if s.label == "DECON_CHECKPOINT"]
    assert len(decon_steps) == 1
    assert decon_steps[0].dwell_sec == pytest.approx(3.0)
    assert decon_steps[0].requires_gate == "quarantine_gate"
    assert decon_steps[0].x == pytest.approx(-0.8)
    assert decon_steps[0].y == pytest.approx(-2.5)


def test_cross_lane_contamination_and_overload_trigger_safety_stop(planner):
    bad_clean_to_q1 = planner.build_transport_plan(lane="CLEAN", target_zone="Q1", payload_mass_kg=240.0)
    assert bad_clean_to_q1.valid is False
    assert bad_clean_to_q1.error_code == "SAFETY_STOP"

    bad_q_to_a = planner.build_transport_plan(lane="QUARANTINE", target_zone="A", payload_mass_kg=240.0)
    assert bad_q_to_a.valid is False
    assert bad_q_to_a.error_code == "SAFETY_STOP"

    overload = planner.build_transport_plan(lane="CLEAN", target_zone="A", payload_mass_kg=980.0)
    assert overload.valid is False
    assert overload.error_code == "SAFETY_STOP"


def test_gate_zone_lock_blocks_when_nova_carter_near_gate(planner):
    # Nova Carter inside Clean Gate -> Forklift B must wait
    blocked = planner.check_gate_zone_lock("clean_gate", patrol_xy=(0.5, 2.2))
    assert blocked.can_enter is False
    assert "GATE_LOCK_WAIT:clean_gate" in blocked.reason

    # Nova Carter far away in Quarantine Lane -> Clean Gate clear
    clear = planner.check_gate_zone_lock("clean_gate", patrol_xy=(6.4, -2.5))
    assert clear.can_enter is True
