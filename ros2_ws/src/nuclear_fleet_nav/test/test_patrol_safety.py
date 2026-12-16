"""CPU-only unit tests for Nova Carter industrial safety features on the 36.0m x 20.0m facility."""

import json
from pathlib import Path
import sys
import yaml
import pytest

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from nuclear_fleet_nav.patrol_planner import PatrolPlanner  # noqa: E402
from nuclear_fleet_nav.patrol_safety import (  # noqa: E402
    PatrolAuditLogger,
    PatrolSafetyMonitor,
    SimClockWatch,
    SimReadinessState,
    evaluate_sim_readiness,
)


@pytest.fixture
def configs():
    zones = yaml.safe_load((PKG_ROOT / "config" / "facility_zones.yaml").read_text(encoding="utf-8"))
    specs = yaml.safe_load((PKG_ROOT / "config" / "drum_specs.yaml").read_text(encoding="utf-8"))
    return zones, specs


def test_latching_estop_and_facility_interlock(configs):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs)

    assert mon.is_motion_blocked() == (False, "OK")

    ev = mon.trigger_estop("OPERATOR_BUTTON")
    assert ev.event_type == "ESTOP_TRIGGERED"
    assert ev.requires_stop is True
    assert mon.estop_latched is True
    assert mon.fsm_state == "ESTOP"
    blocked, reason = mon.is_motion_blocked()
    assert blocked is True and "ESTOP" in reason

    mon.set_facility_interlock(True)
    ok, _ = mon.reset_estop()
    assert ok is False
    assert mon.estop_latched is True

    mon.set_facility_interlock(False)
    ok, _ = mon.reset_estop()
    assert ok is True
    assert mon.estop_latched is False
    assert mon.fsm_state == "IDLE"
    assert mon.is_motion_blocked() == (False, "OK")


def test_workcell_keepout_zone_on_36x20m_facility(configs):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs)  # auto-computes central_wall_x (27.60) + 1.00/2 = 28.10m

    assert mon.keepout_x_max_m == pytest.approx(28.10)
    assert mon.check_position_keepout(31.50, 14.82) is None
    assert mon.in_keepout is False

    ev = mon.check_position_keepout(27.40, 14.82)
    assert ev is not None
    assert ev.event_type == "KEEPOUT_VIOLATION"
    assert ev.requires_stop is True
    assert mon.in_keepout is True
    blocked, reason = mon.is_motion_blocked()
    assert blocked is True and "KEEPOUT_VIOLATION" in reason


def test_sensor_and_localization_watchdogs_no_false_positives(configs):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs, lidar_timeout_sec=3.0, amcl_timeout_sec=5.0, amcl_max_cov_m2=1.5)

    assert mon.check_watchdogs(now_sec=100.0, require_sensors=True) == []
    assert mon.is_forklift_odom_stale(now_sec=100.0) is False

    mon.heartbeat_scan(100.0)
    assert mon.heartbeat_amcl(100.0, cov_xx=0.05, cov_yy=0.05) is None
    mon.heartbeat_forklift(100.0)
    assert mon.check_watchdogs(now_sec=102.0, require_sensors=True) == []
    assert mon.is_forklift_odom_stale(now_sec=102.0) is False

    evs = mon.check_watchdogs(now_sec=103.5, require_sensors=True)
    assert any(e.event_type == "SENSOR_FAULT" and e.requires_stop for e in evs)
    assert mon.lidar_ok is False
    assert mon.is_motion_blocked()[0] is True

    evs2 = mon.check_watchdogs(now_sec=105.5, require_sensors=True)
    assert any(e.event_type == "LOCALIZATION_LOST" and e.requires_stop for e in evs2)
    assert mon.amcl_ok is False
    assert mon.is_forklift_odom_stale(now_sec=105.5) is True

    ev_cov = mon.heartbeat_amcl(106.0, cov_xx=1.0, cov_yy=0.8)
    assert ev_cov is not None and ev_cov.event_type == "LOCALIZATION_LOST"
    assert mon.amcl_ok is False


def test_live_alara_dose_spike_high_dose_retreat_and_cumulative_integration(configs):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs)

    assert mon.update_dose(0.0002, now_sec=0.0, zone_hint="Q1") is None
    assert mon.update_dose(0.5, now_sec=36.0, zone_hint="Q1") is None
    assert mon.cumulative_msv > 0.001

    ev1 = mon.update_dose(1.35, now_sec=40.0, zone_hint="A")
    assert ev1 is not None and ev1.event_type == "DOSE_SPIKE" and ev1.requires_retreat is False
    assert mon.update_dose(1.40, now_sec=45.0, zone_hint="A") is None
    ev2 = mon.update_dose(1.45, now_sec=51.0, zone_hint="A")
    assert ev2 is not None and ev2.event_type == "DOSE_SPIKE"

    ev_hi = mon.update_dose(2.60, now_sec=52.0, zone_hint="A")
    assert ev_hi is not None and ev_hi.event_type == "HIGH_DOSE_RETREAT"
    assert ev_hi.requires_stop is True and ev_hi.requires_retreat is True
    assert mon.fsm_state == "RETREATING"

    blocked_normal, reason_normal = mon.is_motion_blocked()
    assert blocked_normal is True and "HIGH_DOSE_RETREAT" in reason_normal
    assert mon.is_motion_blocked(allow_retreat_motion=True) == (False, "OK")
    ok, _ = mon.reset_estop()
    assert ok is True and mon.high_dose_retreat_active is False


def test_fleet_nav_package_is_pure_ros2_and_synced_with_scene_config():
    """ROS 2 nuclear_fleet_nav package must remain 100% decoupled from Isaac Sim and synced with scene config."""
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

    scene_cfg_dir = PKG_ROOT.parents[2] / "isaacsim" / "scene" / "facility" / "config"
    if scene_cfg_dir.is_dir():
        for fname in ("facility_zones.yaml", "drum_specs.yaml"):
            assert yaml.safe_load((PKG_ROOT / "config" / fname).read_text(encoding="utf-8")) == yaml.safe_load(
                (scene_cfg_dir / fname).read_text(encoding="utf-8")
            ), f"{fname} drifted between ros2_ws/src/nuclear_fleet_nav and isaacsim/scene/facility!"


def test_patrol_airlock_3stage_decon_dwell_on_quarantine_exit(configs):
    zones, specs = configs
    planner = PatrolPlanner(zones, specs)
    route = planner.build_route(["A", "Q2", "B"], start_xy=(33.60, 13.20))
    inside_wps = [w for w in route if w.zone_id == "AIRLOCK_INSIDE"]
    assert len(inside_wps) == 2
    assert inside_wps[0].decon_dwell_sec == pytest.approx(0.0)   # Clean -> Quarantine
    assert inside_wps[1].decon_dwell_sec == pytest.approx(4.0)   # Quarantine -> Clean (60s @ 15x = 4.0s!)


def test_zone_based_dynamic_speed_limit_36x20m(configs):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs, corner_speed_mps=0.45, cruise_speed_mps=1.10)

    # Open straight East Clean Lane middle (33.6, 14.82) -> cruise speed 1.10 m/s
    assert mon.compute_zone_speed_limit(33.6, 14.82, in_transition=False) == pytest.approx(1.10)
    # Near Patrol Airlock (west side x=29.20m) -> 0.45 m/s
    assert mon.compute_zone_speed_limit(29.2, 14.82, in_transition=False) == pytest.approx(0.45)
    # Near Central Shielding Auto-Door (x <= 29.10) -> 0.45 m/s
    assert mon.compute_zone_speed_limit(28.5, 14.82, in_transition=False) == pytest.approx(0.45)
    # Deviation into Bay Entry (|y - 14.82| >= 0.6) -> 0.45 m/s
    assert mon.compute_zone_speed_limit(33.6, 15.60, in_transition=False) == pytest.approx(0.45)
    # Elevated ambient dose (>= 1.0 mSv/h) even in straight aisle -> 0.45 m/s
    mon.update_dose(1.2, now_sec=10.0)
    assert mon.compute_zone_speed_limit(33.6, 14.82, in_transition=False) == pytest.approx(0.45)


def test_mcr_emergency_remote_teleop_override_clamps_and_keepout(configs):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs)

    # Disabled override -> zero velocity
    assert mon.clamp_remote_teleop_cmd(0.8, 0.5, (28.0, 12.35), manual_override_enabled=False) == (0.0, 0.0)

    # Enabled override in safe East lane -> clamped to <= 0.45 m/s and <= 0.80 rad/s
    lin, ang = mon.clamp_remote_teleop_cmd(1.20, -1.50, (28.0, 12.35), manual_override_enabled=True)
    assert lin == pytest.approx(0.45)
    assert ang == pytest.approx(-0.80)

    # Near Central Shielding Wall keepout (28.10 + 0.45 = 28.55m): westward reverse blocked, eastward escape allowed
    assert mon.clamp_remote_teleop_cmd(-0.30, 0.0, (28.40, 14.82), manual_override_enabled=True) == (0.0, 0.0)
    assert mon.clamp_remote_teleop_cmd(0.30, 0.0, (28.40, 14.82), manual_override_enabled=True)[0] == pytest.approx(0.30)

    # E-Stop overrides even MCR manual teleop
    mon.trigger_estop("MCR_BUTTON")
    assert mon.clamp_remote_teleop_cmd(0.30, 0.20, (28.0, 12.35), manual_override_enabled=True) == (0.0, 0.0)


def test_low_battery_rtb_and_audit_logger(configs, tmp_path):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs, low_battery_pct=20.0)

    assert mon.update_battery(battery_pct=45.0) is None
    ev = mon.update_battery(battery_pct=18.0)
    assert ev is not None and ev.event_type == "LOW_BATTERY" and ev.requires_retreat is True
    assert mon.fsm_state == "LOW_BATTERY_RTB"

    assert mon.update_battery(battery_pct=80.0) is None
    assert mon.low_battery_triggered is False

    audit = PatrolAuditLogger(tmp_path)
    audit.record(
        event="DECON_COMPLETE",
        zone_id="AIRLOCK_INSIDE",
        position_xy=(33.60, 9.60),
        dose_msvh=0.12,
        cumulative_msv=0.0005,
        battery_pct=80.0,
        fsm_state="PATROLLING",
        detail="3-stage airlock decon verified (60s @ 15x = 4s)",
    )
    lines = audit.audit_path.read_text(encoding="utf-8").strip().splitlines()
    assert len(lines) == 1
    row = json.loads(lines[0])
    assert row["event"] == "DECON_COMPLETE"
    assert row["zone_id"] == "AIRLOCK_INSIDE"

    status = mon.to_status_dict((31.5, 14.82), alerts_total=2)
    assert status["robot_id"] == "nova_carter"
    assert status["home_safe_xy"] == [29.0, 26.45]  # 2026-12-16 북쪽 4 m 확장 맵
    assert status["q_safe_xy"] == [29.2, 6.2]


def test_scan_freshness_readiness_latch_and_nav2_bounds(configs):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs, lidar_timeout_sec=10.0)
    assert mon.is_scan_fresh(100.0) is False

    # 미션 중 require_scan_received=True 인데 스캔을 한 번도 못 받았으면 즉시 SENSOR_FAULT
    evs_never = mon.check_watchdogs(now_sec=100.0, require_sensors=True, require_scan_received=True)
    assert any(e.event_type == "SENSOR_FAULT" and e.requires_stop for e in evs_never)
    mon.reset_estop()

    mon.heartbeat_scan(100.0)
    assert mon.is_scan_fresh(109.5) is True
    assert mon.is_scan_fresh(110.5) is False

    # 워밍업 중에는 clock/nav2 전까지 scan_stream_ready 가 래치되지 않고 require_sensors=False 유지
    st = SimReadinessState()
    ready, req = evaluate_sim_readiness(
        st, wait_for_sim_ready=True, use_sim_time=True, sim_clock_ns=0, nav_server_ready=False, scan_fresh=False
    )
    assert (ready, req, st.scan_stream_ready) == (False, False, False)

    # clock > 0 + nav2 + fresh scan 이 동시에 만족되면 READY 및 scan_stream_ready 래치
    ready, req = evaluate_sim_readiness(
        st, wait_for_sim_ready=True, use_sim_time=True, sim_clock_ns=1_000_000, nav_server_ready=True, scan_fresh=True
    )
    assert (ready, req, st.scan_stream_ready) == (True, True, True)

    # READY 이후에는 스캔이 끊겨도 require_sensors=True 유지 (워치독 우회 금지)
    ready, req = evaluate_sim_readiness(
        st, wait_for_sim_ready=True, use_sim_time=True, sim_clock_ns=2_000_000, nav_server_ready=True, scan_fresh=False
    )
    assert (ready, req) == (True, True)

    # 하지만 Nav2 서버가 내려가거나 /clock 이 0 으로 초기화되면 실시간으로 READY 해제
    ready_nav_down, req_nav_down = evaluate_sim_readiness(
        st, wait_for_sim_ready=True, use_sim_time=True, sim_clock_ns=2_000_000, nav_server_ready=False, scan_fresh=True
    )
    assert (ready_nav_down, req_nav_down) == (False, True)
    ready_clk_zero, req_clk_zero = evaluate_sim_readiness(
        st, wait_for_sim_ready=True, use_sim_time=True, sim_clock_ns=0, nav_server_ready=True, scan_fresh=True
    )
    assert (ready_clk_zero, req_clk_zero) == (False, True)

    # 기본 nav2_patrol.yaml(실물) 엄격 상한 및 시뮬레이션 override 분리 검증
    nav2_cfg = yaml.safe_load((PKG_ROOT / "config" / "nav2_patrol.yaml").read_text(encoding="utf-8"))
    assert float(nav2_cfg["amcl"]["ros__parameters"]["transform_tolerance"]) <= 0.5
    assert float(nav2_cfg["collision_monitor"]["ros__parameters"]["transform_tolerance"]) <= 0.8
    assert float(nav2_cfg["controller_server"]["ros__parameters"]["controller_frequency"]) >= 20.0
    assert float(nav2_cfg["docking_server"]["ros__parameters"]["controller"]["transform_tolerance"]) <= 0.2

    sim_ovr = yaml.safe_load((PKG_ROOT / "config" / "nav2_patrol_sim_override.yaml").read_text(encoding="utf-8"))
    assert "collision_monitor" not in sim_ovr
    assert "docking_server" not in sim_ovr
    assert 1.0 <= float(sim_ovr["amcl"]["ros__parameters"]["transform_tolerance"]) <= 1.5
    assert 1000 <= int(sim_ovr["bt_navigator"]["ros__parameters"]["default_server_timeout"]) <= 3000
    assert 8.0 <= float(sim_ovr["controller_server"]["ros__parameters"]["controller_frequency"]) <= 15.0


def test_sim_clock_watch_start_stop_resume_restart():
    """/clock 이 흐르기 시작 · 멈춤 · 다시 흐름 · 뒤로 감 (Isaac Sim 을 다시 띄움) 을 벽시계로 가립니다."""
    w = SimClockWatch(stall_sec=2.0)
    assert w.update(0, 0.0) is None and not w.running                  # ROS 가 먼저 뜸: /clock 없음
    assert w.update(1_000_000, 1.0) is None and not w.running          # 첫 값만으로는 흐르는지 모름
    assert w.update(2_000_000, 1.5) == "STARTED" and w.running
    assert w.update(2_000_000, 3.0) is None and w.running              # 1.5 s 멈춤은 멈춤 아님 (프레임 튐)
    assert w.update(2_000_000, 3.6) == "STOPPED" and not w.running     # 2 s 넘게 안 흐름: 시뮬레이터가 멈춤 · 꺼짐
    assert w.stopped_since == 3.6
    assert w.update(3_000_000, 10.0) == "RESUMED" and w.running
    assert w.running_for(14.0) == pytest.approx(4.0)
    assert w.update(500_000, 15.0) == "RESTARTED" and not w.running    # 시각이 뒤로 감: 다시 띄움
    assert w.update(600_000, 16.0) == "RESUMED" and w.running


def test_stopped_sim_is_not_sensor_fault():
    """시뮬레이터가 멈추면 READY 도 아니고 센서 워치독도 쉽니다 (LiDAR 공백을 SENSOR_FAULT 로 래치하지 않음)."""
    st = SimReadinessState()
    ready, req = evaluate_sim_readiness(
        st, wait_for_sim_ready=True, use_sim_time=True, sim_clock_ns=1_000_000, nav_server_ready=True,
        scan_fresh=True, clock_advancing=True,
    )
    assert (ready, req, st.scan_stream_ready) == (True, True, True)
    ready, req = evaluate_sim_readiness(
        st, wait_for_sim_ready=True, use_sim_time=True, sim_clock_ns=1_000_000, nav_server_ready=True,
        scan_fresh=False, mission_active=True, clock_advancing=False,
    )
    assert (ready, req) == (False, False)
    # 실물 (use_sim_time=False) 은 /clock 과 상관없이 예전대로
    ready, req = evaluate_sim_readiness(
        SimReadinessState(), wait_for_sim_ready=False, use_sim_time=False, sim_clock_ns=1,
        nav_server_ready=True, scan_fresh=False, clock_advancing=False,
    )
    assert (ready, req) == (True, True)


def test_rearm_watchdogs_forgives_sim_pause(configs):
    zones, specs = configs
    mon = PatrolSafetyMonitor(zones, specs, lidar_timeout_sec=10.0)
    mon.heartbeat_scan(100.0)
    mon.update_dose(0.001, 100.0)
    mon.rearm_watchdogs(160.0)                                          # 60 s 멈췄다가 다시 흐름
    assert mon.check_watchdogs(165.0, require_sensors=True, check_amcl_timeout=False) == []
    assert mon.lidar_ok and mon.dosimeter_ok
    events = mon.check_watchdogs(171.0, require_sensors=True, check_amcl_timeout=False)
    assert [e.event_type for e in events] == ["SENSOR_FAULT"]           # 다시 흐른 뒤에도 안 오면 고장
    mon.rearm_watchdogs(200.0, forget=True)                             # 다시 띄움: 받은 적 없는 상태로
    assert mon._last_scan_t is None and mon._last_dose_t is None
