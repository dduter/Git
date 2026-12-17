"""시설 비상정지 중 순찰 출발 금지, 에어록 문 확인 실패 시 정지 (안전 리뷰 회귀 시험)."""

import json
import time
from types import SimpleNamespace

import pytest

rclpy = pytest.importorskip("rclpy")
from std_msgs.msg import Bool, String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from nuclear_fleet_nav.patrol_manager_node import PatrolManagerNode  # noqa: E402
from nuclear_fleet_nav.patrol_navigator_node import PatrolNavigatorNode  # noqa: E402
from nuclear_fleet_nav.patrol_planner import PatrolWaypoint  # noqa: E402


@pytest.fixture
def ros():
    rclpy.init()
    nodes = []
    yield nodes
    for n in nodes:
        n.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def _ready(mgr):
    mgr._on_nav_status(String(data=json.dumps({"state": "READY", "reason": "OK", "fsm_state": "IDLE"})))
    mgr._on_inspect_status(String(data=json.dumps({"state": "READY", "reason": "OK"})))


def test_facility_estop_blocks_start_even_after_patrol_reset(ros):
    mgr = PatrolManagerNode()
    ros.append(mgr)
    _ready(mgr)
    sent = []
    mgr.nav_cmd_pub = SimpleNamespace(publish=lambda m: sent.append(json.loads(m.data)))

    assert mgr._srv_start(Trigger.Request(), Trigger.Response()).success is True
    mgr._on_facility_estop(Bool(data=True))
    assert mgr.run_active is False and mgr.pending_mission is None
    assert sent[-1]["run"] is False and sent[-1]["mode"] == "STOP" and sent[-1]["facility_estop"] is True

    # 시설 정지 중에는 순찰 리셋도 거부 (늦게 도착한 리셋이 순찰을 풀지 못함), 출발·귀환·자동 배차 모두 거부
    resp = mgr._srv_reset(Trigger.Request(), Trigger.Response())
    assert resp.success is False and "FACILITY_ESTOP_ACTIVE" in resp.message
    assert mgr._srv_start(Trigger.Request(), Trigger.Response()).success is False
    assert mgr.request_return_home()[0] is False
    mgr.auto_start, mgr._auto_started_once = True, False
    mgr._publish_control_now()
    assert sent[-1]["run"] is False

    mgr._on_facility_estop(Bool(data=False))
    assert mgr._srv_start(Trigger.Request(), Trigger.Response()).success is True
    assert sent[-1]["run"] is True and sent[-1]["mode"] == "RUN"


def _nav(ros):
    nav = PatrolNavigatorNode()
    ros.append(nav)
    events = []
    nav._send_gate_cmd = lambda gate_id, action, from_quarantine=False: events.append(("cmd", gate_id, action))
    nav._publish_event = lambda kind, *a, **k: events.append(("event", kind))
    nav._audit = lambda kind, *a, **k: events.append(("audit", kind))
    return nav, events


def _gate_state(nav, gate_id, status, substage="IDLE", decon_pass=False, decon_pass_seq=None):
    door = {
        "status": status,
        "decon_substage": substage,
        "decon_progress_str": "",
        "decon_completed_pass": decon_pass,
    }
    if decon_pass_seq is not None:
        door["decon_pass_seq"] = int(decon_pass_seq)
    nav._on_gates_state(String(data=json.dumps({"doors": {gate_id: door}})))


HANDLE = SimpleNamespace(is_cancel_requested=False)


def test_door_wait_fails_without_fresh_state(ros):
    nav, _ = _nav(ros)
    # 상태 보고가 아예 없으면 실패 (예전에는 2.5 초 뒤 통과)
    assert nav._wait_for_door_status("patrol_airlock_north", "OPEN", HANDLE, timeout_sec=0.4) is False
    # 호출 전에 받은 옛 상태로는 통과하지 않음 (시뮬레이터가 멈춘 경우)
    _gate_state(nav, "patrol_airlock_north", "OPEN")
    time.sleep(0.01)
    assert nav._wait_for_door_status("patrol_airlock_north", "OPEN", HANDLE, timeout_sec=0.4) is False


def test_airlock_handshake_stops_on_unconfirmed_door_and_skips_decon_record(ros):
    nav, events = _nav(ros)
    wp = PatrolWaypoint("AIRLOCK_INSIDE", 0.0, 0.0, 0.0, "QUARANTINE", decon_dwell_sec=4.0)

    def feed_closed_only():
        # 남문은 닫힘 보고, 북문은 끝까지 열리지 않음
        for _ in range(8):
            _gate_state(nav, "patrol_airlock_south", "CLOSED")
            _gate_state(nav, "patrol_airlock_north", "CLOSED")
            time.sleep(0.05)

    import threading

    t = threading.Thread(target=feed_closed_only)
    t.start()
    orig = nav._wait_for_door_status
    nav._wait_for_door_status = lambda g, d, h, timeout_sec=12.0, **kw: orig(
        g, d, h, timeout_sec=0.3, **kw)
    why = nav._airlock_handshake(wp, HANDLE)
    t.join()
    assert "patrol_airlock_north" in why
    assert ("event", "DECON_COMPLETE") not in events and ("audit", "DECON_COMPLETE") not in events


def test_decon_open_requires_observed_decon_stage(ros):
    nav, _ = _nav(ros)
    import threading

    def open_without_decon():
        time.sleep(0.05)
        _gate_state(nav, "patrol_airlock_north", "OPEN")

    threading.Thread(target=open_without_decon).start()
    assert nav._wait_for_door_status(
        "patrol_airlock_north", "OPEN", HANDLE, timeout_sec=0.4, require_decon=True) is False

    # 제염 도중 일반 열림으로 OPEN 이 됐지만 통과 기록이 없음 → 실패 (Codex 리뷰 사례)
    def open_mid_wash():
        time.sleep(0.05)
        _gate_state(nav, "patrol_airlock_north", "DECON_DWELL", "WASH")
        time.sleep(0.05)
        _gate_state(nav, "patrol_airlock_north", "OPEN", "WASH", decon_pass=False)

    threading.Thread(target=open_mid_wash).start()
    assert nav._wait_for_door_status(
        "patrol_airlock_north", "OPEN", HANDLE, timeout_sec=0.4, require_decon=True) is False

    def open_after_decon():
        time.sleep(0.05)
        _gate_state(nav, "patrol_airlock_north", "DECON_DWELL", "WASH", decon_pass_seq=0)
        time.sleep(0.05)
        _gate_state(nav, "patrol_airlock_north", "OPEN", "PASS", decon_pass=True, decon_pass_seq=1)

    threading.Thread(target=open_after_decon).start()
    assert nav._wait_for_door_status(
        "patrol_airlock_north", "OPEN", HANDLE, timeout_sec=1.0, require_decon=True) is True

    # 이전 통과 때의 OPEN/PASS/decon_pass=True/seq=1 보고를 새로 다시 받아도 다음 요청의 제염으로 인정하면 안 됨 (Codex #8)
    def repeat_stale_pass():
        for _ in range(5):
            time.sleep(0.04)
            _gate_state(nav, "patrol_airlock_north", "OPEN", "PASS", decon_pass=True, decon_pass_seq=1)

    t_stale = threading.Thread(target=repeat_stale_pass)
    t_stale.start()
    assert nav._wait_for_door_status(
        "patrol_airlock_north", "OPEN", HANDLE, timeout_sec=0.35, require_decon=True, baseline_decon_seq=1
    ) is False
    t_stale.join()


def test_reset_refused_while_navigator_offline(ros):
    mgr = PatrolManagerNode()
    ros.append(mgr)
    mgr._on_facility_estop(Bool(data=False))
    mgr.trigger_estop("TEST")
    resp = mgr._srv_reset(Trigger.Request(), Trigger.Response())
    assert resp.success is False and "navigator OFFLINE" in resp.message
    _ready(mgr)
    assert mgr._srv_reset(Trigger.Request(), Trigger.Response()).success is True


def test_unknown_facility_state_holds_when_required(ros):
    mgr = PatrolManagerNode()
    ros.append(mgr)
    _ready(mgr)
    sim_estops = []
    sim_drives = []
    mgr.sim_estop_pub = SimpleNamespace(publish=lambda m: sim_estops.append(bool(m.data)))
    mgr.sim_drive_cmd_pub = SimpleNamespace(publish=lambda m: sim_drives.append(json.loads(m.data)))
    # 기본: 퍼블리셔가 없으면 단독 시연 허용
    assert mgr._facility_hold_locked() is False
    mgr.require_facility_estop = True
    mgr._publish_control_now()
    # 엄격 모드 미수신 중에는 시뮬레이터 경계에도 estop=True 를 내려 주행 그래프를 차단한다 (Codex #3)
    assert sim_estops[-1] is True and sim_drives[-1]["estop"] is True and sim_drives[-1]["mode"] == "ESTOP"
    assert mgr._srv_start(Trigger.Request(), Trigger.Response()).success is False
    mgr._on_facility_estop(Bool(data=False))
    assert sim_estops[-1] is False and sim_drives[-1]["estop"] is False
    assert mgr._srv_start(Trigger.Request(), Trigger.Response()).success is True


def test_patrol_manager_persists_estop_blocks_keepout_reset_and_dedups_echo(ros, tmp_path):
    mgr = PatrolManagerNode()
    ros.append(mgr)
    mgr.estop_latch_path = tmp_path / "patrol_estop_latch.json"
    _ready(mgr)
    mgr._on_facility_estop(Bool(data=False))

    alerts = []
    mgr.alerts_pub = SimpleNamespace(publish=lambda m: alerts.append(json.loads(m.data)))

    # 1) 중복 trigger_estop 및 FACILITY_MANAGER 소스는 ESTOP_TRIGGERED 반향을 반복 발행하지 않음 (Codex #7)
    mgr.trigger_estop("FIRST_STOP", source="OPERATOR")
    mgr.trigger_estop("SECOND_STOP", source="OPERATOR")
    mgr.trigger_estop("FROM_FACILITY", source="FACILITY_MANAGER")
    estop_alerts = [a for a in alerts if a["alert_type"] == "ESTOP_TRIGGERED"]
    assert len(estop_alerts) == 1
    assert mgr.estop_latch_path.is_file()

    # 2) 재시작 시 patrol_estop_latch.json 으로 정지 상태 복구 (Codex #5)
    mgr2 = PatrolManagerNode()
    ros.append(mgr2)
    mgr2.estop_latch_path = mgr.estop_latch_path
    mgr2._restore_estop_latch()
    assert mgr2.estop_latched is True and mgr2.mode == "ESTOP"

    # 3) 금지구역(in_keepout=True) 상태는 build_status_snapshot 에 포함되고 reset 을 거부함 (Codex #6)
    mgr2._on_facility_estop(Bool(data=False))
    mgr2._on_nav_status(
        String(data=json.dumps({"state": "READY", "reason": "OK", "fsm_state": "ESTOP", "in_keepout": True}))
    )
    mgr2._on_inspect_status(String(data=json.dumps({"state": "READY", "reason": "OK"})))
    snap = mgr2.build_status_snapshot()
    assert snap["devices"]["navigator"]["in_keepout"] is True
    r_keep = mgr2.reset_estop()
    assert r_keep[0] is False and "KEEPOUT_ACTIVE" in r_keep[1]

    # 금지구역 벗어나면 reset 성공 및 reset_seq 증가, 래치 파일 삭제
    mgr2._on_nav_status(
        String(data=json.dumps({"state": "READY", "reason": "OK", "fsm_state": "ESTOP", "in_keepout": False}))
    )
    r_ok = mgr2.reset_estop()
    assert r_ok[0] is True and mgr2._reset_seq == 1 and not mgr2.estop_latch_path.exists()


def test_unknown_facility_state_holds_when_manager_publisher_seen(ros):
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    mgr = PatrolManagerNode()
    ros.append(mgr)
    _ready(mgr)
    other = rclpy.create_node("fake_central_manager")
    ros.append(other)
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    other.create_publisher(Bool, mgr._facility_estop_topic, qos)
    deadline = time.monotonic() + 3.0
    while mgr.count_publishers(mgr._facility_estop_topic) == 0 and time.monotonic() < deadline:
        time.sleep(0.05)
    assert mgr._srv_start(Trigger.Request(), Trigger.Response()).success is False


def test_control_publish_order_matches_seq_across_threads(ros):
    import threading

    mgr = PatrolManagerNode()
    ros.append(mgr)
    seqs = []
    mgr.sim_drive_cmd_pub = SimpleNamespace(publish=lambda m: (time.sleep(0.001), seqs.append(json.loads(m.data)["seq"])))
    threads = [threading.Thread(target=lambda: [mgr._publish_control_now() for _ in range(20)]) for _ in range(4)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert seqs == sorted(seqs)


def test_navigator_rejects_run_before_sim_ready_and_launch_sim_override(ros, tmp_path):
    import importlib.util
    from pathlib import Path
    import yaml

    nav, events = _nav(ros)
    nav.wait_for_sim_ready = True
    nav._execute_mission_worker = lambda _h: events.append(("mission_started", True))
    nav._on_nav_cmd(String(data=json.dumps({"mode": "RUN", "run": True, "mission_id": "M_WARMUP"})))
    assert ("mission_started", True) not in events
    assert nav._last_dispatched_mission_id == ""
    assert ("audit", "RUN_REJECTED") in events

    pkg_dir = Path(__file__).resolve().parents[1]
    launch_path = pkg_dir / "launch" / "patrol.launch.py"
    spec = importlib.util.spec_from_file_location("patrol_launch_mod", str(launch_path))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)

    default_yaml = str(pkg_dir / "config" / "nav2_patrol.yaml")
    assert mod.resolve_nav2_params_file(pkg_dir, False, default_yaml) == default_yaml
    sim_yaml = mod.resolve_nav2_params_file(pkg_dir, True, default_yaml)
    assert sim_yaml != default_yaml
    merged = yaml.safe_load(Path(sim_yaml).read_text(encoding="utf-8"))
    Path(sim_yaml).unlink(missing_ok=True)
    assert float(merged["amcl"]["ros__parameters"]["transform_tolerance"]) == 1.5
    assert float(merged["collision_monitor"]["ros__parameters"]["transform_tolerance"]) == 0.8
    assert float(merged["docking_server"]["ros__parameters"]["controller"]["transform_tolerance"]) == 0.2


def test_patrol_manager_sim_time_clears_stale_estop_latch(ros, tmp_path):
    from rclpy.parameter import Parameter

    latch = tmp_path / "patrol_estop_latch.json"
    latch.write_text(json.dumps({"estop_latched": True, "estop_reason": "STALE_PREV_RUN"}), encoding="utf-8")
    mgr = PatrolManagerNode(
        parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True),
            Parameter("log_dir", Parameter.Type.STRING, str(tmp_path)),
        ]
    )
    ros.append(mgr)
    assert mgr.estop_latched is False
    assert mgr.mode == "IDLE"
    assert not latch.exists()
