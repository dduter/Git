"""CPU-only unit tests for Nova Carter industrial safety features (ISO 3691-4 / IEC 61508 / ALARA)."""

import json
from pathlib import Path
import sys
import yaml
import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from nuclear_fleet_nav.patrol_planner import PatrolPlanner  # noqa: E402
from nuclear_fleet_nav.patrol_safety import PatrolAuditLogger, PatrolSafetyMonitor  # noqa: E402


@pytest.fixture
def configs():
    zones = yaml.safe_load((PKG_ROOT / "config" / "facility_2lane_zones.yaml").read_text(encoding="utf-8"))
    specs = yaml.safe_load((PKG_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))
    return zones, specs


def test_latching_estop_and_facility_interlock(configs):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs)

    assert mon.is_motion_blocked() == (False, "OK")

    # External E-Stop latches until explicit reset
    ev = mon.trigger_estop("OPERATOR_BUTTON")
    assert ev.event_type == "ESTOP_TRIGGERED"
    assert ev.requires_stop is True
    assert mon.estop_latched is True
    assert mon.fsm_state == "ESTOP"
    blocked, reason = mon.is_motion_blocked()
    assert blocked is True and "ESTOP" in reason

    # Facility interlock blocks reset while active
    mon.set_facility_interlock(True)
    ok, msg = mon.reset_estop()
    assert ok is False
    assert mon.estop_latched is True

    # Clearing facility interlock allows explicit reset
    mon.set_facility_interlock(False)
    ok, msg = mon.reset_estop()
    assert ok is True
    assert mon.estop_latched is False
    assert mon.fsm_state == "IDLE"
    assert mon.is_motion_blocked() == (False, "OK")


def test_kuka_workcell_keepout_zone(configs):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs, keepout_x_max_m=0.35)

    assert mon.check_position_keepout(1.2, -2.5) is None
    assert mon.in_keepout is False

    ev = mon.check_position_keepout(0.20, 2.2)
    assert ev is not None
    assert ev.event_type == "KEEPOUT_VIOLATION"
    assert ev.requires_stop is True
    assert mon.in_keepout is True
    blocked, reason = mon.is_motion_blocked()
    assert blocked is True and "KEEPOUT_VIOLATION" in reason


def test_sensor_and_localization_watchdogs_no_false_positives(configs):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs, lidar_timeout_sec=3.0, amcl_timeout_sec=5.0, amcl_max_cov_m2=1.5)

    # Before any sensor messages arrive, watchdogs must NOT trigger false positives
    assert mon.check_watchdogs(now_sec=100.0, require_sensors=True) == []
    assert mon.is_forklift_odom_stale(now_sec=100.0) is False

    # Normal heartbeats
    mon.heartbeat_scan(100.0)
    assert mon.heartbeat_amcl(100.0, cov_xx=0.05, cov_yy=0.05) is None
    mon.heartbeat_forklift(100.0)
    assert mon.check_watchdogs(now_sec=102.0, require_sensors=True) == []
    assert mon.is_forklift_odom_stale(now_sec=102.0) is False

    # LiDAR silent > 3.0s -> SENSOR_FAULT
    evs = mon.check_watchdogs(now_sec=103.5, require_sensors=True)
    assert any(e.event_type == "SENSOR_FAULT" and e.requires_stop for e in evs)
    assert mon.lidar_ok is False
    assert mon.is_motion_blocked()[0] is True

    # AMCL silent > 5.0s -> LOCALIZATION_LOST & Forklift stale > 4.0s
    evs2 = mon.check_watchdogs(now_sec=105.5, require_sensors=True)
    assert any(e.event_type == "LOCALIZATION_LOST" and e.requires_stop for e in evs2)
    assert mon.amcl_ok is False
    assert mon.is_forklift_odom_stale(now_sec=105.5) is True

    # AMCL high covariance (> 1.5 m^2) -> LOCALIZATION_LOST
    ev_cov = mon.heartbeat_amcl(106.0, cov_xx=1.0, cov_yy=0.8)
    assert ev_cov is not None
    assert ev_cov.event_type == "LOCALIZATION_LOST"
    assert mon.amcl_ok is False


def test_live_alara_dose_spike_high_dose_retreat_and_cumulative_integration(configs):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs)

    # Baseline dose integrates cumulative mSv
    assert mon.update_dose(0.0002, now_sec=0.0, zone_hint="Q1") is None
    assert mon.update_dose(0.5, now_sec=36.0, zone_hint="Q1") is None
    # 0.5 mSv/h over 10s (clamped dt) = 0.5 * 10 / 3600 = 0.001389 mSv
    assert mon.cumulative_msv > 0.001

    # Moderate spike (>= 1.0 mSv/h) -> DOSE_SPIKE with 10s cooldown
    ev1 = mon.update_dose(1.35, now_sec=40.0, zone_hint="A")
    assert ev1 is not None and ev1.event_type == "DOSE_SPIKE" and ev1.requires_retreat is False
    # Within 10s cooldown -> suppressed
    assert mon.update_dose(1.40, now_sec=45.0, zone_hint="A") is None
    # After 10s cooldown -> triggers again
    ev2 = mon.update_dose(1.45, now_sec=51.0, zone_hint="A")
    assert ev2 is not None and ev2.event_type == "DOSE_SPIKE"

    # High dose (>= 2.0 mSv/h) -> immediate HIGH_DOSE_RETREAT
    ev_hi = mon.update_dose(2.60, now_sec=52.0, zone_hint="A")
    assert ev_hi is not None
    assert ev_hi.event_type == "HIGH_DOSE_RETREAT"
    assert ev_hi.requires_stop is True
    assert ev_hi.requires_retreat is True
    assert mon.fsm_state == "RETREATING"

    # High-dose retreat latches normal patrol motion until explicit reset,
    # while allowing safe retreat motion itself (allow_retreat_motion=True)
    blocked_normal, reason_normal = mon.is_motion_blocked()
    assert blocked_normal is True and "HIGH_DOSE_RETREAT" in reason_normal
    assert mon.is_motion_blocked(allow_retreat_motion=True) == (False, "OK")
    ok, _ = mon.reset_estop()
    assert ok is True
    assert mon.high_dose_retreat_active is False
    assert mon.is_motion_blocked() == (False, "OK")


def test_fleet_nav_package_is_pure_ros2_without_isaacsim_deps():
    """ROS 2 nuclear_fleet_nav package must remain 100% decoupled from Isaac Sim / pxr / omni."""
    import ast
    import py_compile

    forbidden = {"isaacsim", "omni", "pxr", "isaacpjt"}
    py_files = sorted(p for p in PKG_ROOT.rglob("*.py") if "__pycache__" not in p.parts)
    assert len(py_files) >= 6
    for py_path in py_files:
        py_compile.compile(str(py_path), doraise=True)
        tree = ast.parse(py_path.read_text(encoding="utf-8"), filename=str(py_path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    assert alias.name.split(".")[0] not in forbidden, f"{py_path} imports {alias.name}"
            elif isinstance(node, ast.ImportFrom) and node.module:
                assert node.module.split(".")[0] not in forbidden, f"{py_path} imports {node.module}"


def test_quarantine_to_clean_decon_dwell_disabled_by_default_and_configurable(configs):
    import copy

    zones, specs = configs
    # Default config: wheel decon temporarily disabled (0.0s) pending robot-arm decon zone spec
    planner = PatrolPlanner(zones, specs)
    route = planner.build_route(["A", "Q2"], start_xy=(1.2, -2.5))
    mid_wps = [w for w in route if w.zone_id == "CROSS_AISLE_MID"]
    assert len(mid_wps) == 2
    assert mid_wps[0].decon_dwell_sec == pytest.approx(0.0)
    assert mid_wps[1].decon_dwell_sec == pytest.approx(0.0)

    # When explicitly enabled via config, only QUARANTINE -> CLEAN applies decon dwell
    specs_enabled = copy.deepcopy(specs)
    specs_enabled["safety_rules"]["quarantine_decon_checkpoint_sec"] = 3.0
    planner_on = PatrolPlanner(zones, specs_enabled)
    route_on = planner_on.build_route(["A", "Q2"], start_xy=(1.2, -2.5))
    mid_on = [w for w in route_on if w.zone_id == "CROSS_AISLE_MID"]
    assert mid_on[0].decon_dwell_sec == pytest.approx(3.0)
    assert mid_on[1].decon_dwell_sec == pytest.approx(0.0)


def test_zone_based_dynamic_speed_limit(configs):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs, corner_speed_mps=0.45, cruise_speed_mps=1.10)

    # Open straight Clean Lane middle -> cruise speed 1.10 m/s
    assert mon.compute_zone_speed_limit(4.5, 2.2, in_transition=False) == pytest.approx(1.10)
    # Near East Cross-Aisle -> 0.45 m/s
    assert mon.compute_zone_speed_limit(8.2, 2.2, in_transition=False) == pytest.approx(0.45)
    # Near Shielded Gate -> 0.45 m/s
    assert mon.compute_zone_speed_limit(1.2, 2.2, in_transition=False) == pytest.approx(0.45)
    # Near Bay Entry (|y| >= 2.8) -> 0.45 m/s
    assert mon.compute_zone_speed_limit(4.5, 3.0, in_transition=False) == pytest.approx(0.45)
    # Elevated ambient dose (>= 1.0 mSv/h) even in straight aisle -> 0.45 m/s
    mon.update_dose(1.2, now_sec=10.0)
    assert mon.compute_zone_speed_limit(4.5, 2.2, in_transition=False) == pytest.approx(0.45)


def test_low_battery_rtb_and_audit_logger(configs, tmp_path):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs, low_battery_pct=20.0)

    assert mon.update_battery(battery_pct=45.0) is None
    ev = mon.update_battery(battery_pct=18.0)
    assert ev is not None
    assert ev.event_type == "LOW_BATTERY"
    assert ev.requires_retreat is True
    assert mon.fsm_state == "LOW_BATTERY_RTB"

    # Recharging above hysteresis (> 25%) resets trigger
    assert mon.update_battery(battery_pct=80.0) is None
    assert mon.low_battery_triggered is False

    # Audit logger & 1Hz JSON status dict
    audit = PatrolAuditLogger(tmp_path)
    audit.record(
        event="DECON_COMPLETE",
        zone_id="CROSS_AISLE_MID",
        position_xy=(8.8, 0.0),
        dose_msvh=0.12,
        cumulative_msv=0.0005,
        battery_pct=80.0,
        fsm_state="PATROLLING",
        detail="3.0s decon verified",
    )
    lines = audit.audit_path.read_text(encoding="utf-8").strip().splitlines()
    assert len(lines) == 1
    row = json.loads(lines[0])
    assert row["event"] == "DECON_COMPLETE"
    assert row["zone_id"] == "CROSS_AISLE_MID"

    status = mon.to_status_dict((4.5, 2.2), alerts_total=2)
    assert status["robot_id"] == "nova_carter"
    assert status["alerts_total"] == 2
    assert "cumulative_msv" in status
