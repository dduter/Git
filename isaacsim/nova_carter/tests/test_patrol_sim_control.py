"""`PatrolRuntime` 및 `PatrolSimControlLink` (`/patrol/sim/*`) CPU 단위 테스트."""

import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
import yaml

HERE = Path(__file__).resolve().parents[1]
ISAACSIM_DIR = HERE.parent
SCENE_DIR = ISAACSIM_DIR / "scene"
for p in (ISAACSIM_DIR, SCENE_DIR):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

from nova_carter.patrol_runtime import PatrolRuntime  # noqa: E402
from nova_carter.ros_control import (  # noqa: E402
    LatencyMeter,
    PatrolSimControlLink,
    control_parts,
    load_config,
    parse_drive_cmd,
    parse_patrol_control,
)

DEMO = yaml.safe_load((SCENE_DIR / "facility" / "config" / "facility_zones_patrol_demo.yaml").read_text(encoding="utf-8"))


class _DummyCapture:
    def cancel(self) -> None:
        pass

    def acquire(self, step_idx: int):
        if step_idx >= 1:
            return (True, None)
        return (False, None)


def test_parse_patrol_control_modes():
    assert control_parts("local") == ()
    assert control_parts("ros") == ("drive", "cam", "dose", "gates")
    assert parse_patrol_control("all") == frozenset({"drive", "cam", "dose", "gates"})
    assert parse_patrol_control("none") == frozenset()
    assert parse_patrol_control("cam,dose") == frozenset({"cam", "dose"})
    with pytest.raises(ValueError):
        parse_patrol_control("cam,unknown_part")

    cfg = load_config()
    assert cfg.namespace == "/patrol/sim"
    assert cfg.topic("cam/request") == "/patrol/sim/cam/request"
    dcmd = parse_drive_cmd('{"seq": 7, "run": true, "estop": false, "mode": "RUN"}')
    assert dcmd.seq == 7 and dcmd.run is True and dcmd.estop is False

    meter = LatencyMeter()
    meter.sent(7, 1.0)
    assert meter.applied(7, 1.15) == pytest.approx(0.15)
    assert meter.summary()["samples"] == 1


def test_patrol_sim_control_link_queues_commands_watchdog_estop_and_captures():
    rt = PatrolRuntime(
        DEMO,
        pose_provider=lambda: (40.20, 19.30),
        capture_backend=_DummyCapture(),
    )
    stops = []
    stop_pub = SimpleNamespace(publish=lambda msg: stops.append(msg))
    link = PatrolSimControlLink(None, control="all", watchdog_timeout_sec=0.5, cmd_vel_stop_pub=stop_pub)

    # 1. 주행 하트비트 정상 수신 -> watchdog_hold False, 2채널 선량 샘플 발행
    link.enqueue_drive_cmd({"mode": "RUN", "run": True, "estop": False})
    out0 = link.step(rt, 0.05, 1.00)
    assert out0["estop"] is False and out0["watchdog_hold"] is False
    assert out0["dose"] is not None
    assert "dose_msvh" in out0["dose"] and "upper_dose_msvh" in out0["dose"]

    # 2. drive_cmd 가 0.5s 이상 끊기면 watchdog_hold 작동 + 정지 Twist 1회 발행
    out_wd = link.step(rt, 0.05, 1.70)
    assert out_wd["watchdog_hold"] is True
    assert rt.watchdog_hold is True
    assert len(stops) == 1

    # 3. 하트비트 복구 시 watchdog_hold 즉시 해제
    link.enqueue_drive_cmd({"mode": "RUN", "run": True, "estop": False})
    out_rec = link.step(rt, 0.05, 1.75)
    assert out_rec["watchdog_hold"] is False

    # 4. 2단 Pan-Tilt 촬영 요청 -> 다음 물리 스텝들에서 각도 반영 후 캡처 이벤트 반환
    link.enqueue_cam_request(
        {
            "request_id": "CAP_01",
            "viewpoint": "B1_FRONT",
            "zone_id": "B",
            "tier": 2,
            "camera_pan_deg": -90.0,
            "_mock_path": "/tmp/mock_b1_t2.png",
        }
    )
    link.step(rt, 0.02, 1.80)
    assert rt.last_pan_deg == pytest.approx(-90.0)
    assert rt.last_pitch_deg == pytest.approx(35.0)
    caps = []
    for k in range(4):
        res = link.step(rt, 0.02, 1.82 + 0.02 * k)
        caps.extend(res["captures"])
    assert len(caps) == 1
    assert caps[0]["request_id"] == "CAP_01"
    assert caps[0]["path"] == "/tmp/mock_b1_t2.png"
    assert caps[0]["tier"] == 2
    assert "upper_dose_msvh" in caps[0]

    # 5. 에어록 문 명령 & 비상정지 시 전체 문 닫힘
    link.enqueue_gate_cmd({"gate_id": "patrol_airlock_north", "action": "OPEN", "robot_id": "nova_carter"})
    gev = link.step(rt, 0.05, 2.00)["gate_events"]
    assert len(gev) == 1 and gev[0]["approved"] is True

    link.enqueue_estop(True)
    out_es = link.step(rt, 0.05, 2.05)
    assert out_es["estop"] is True and rt.estop_active is True
    assert rt.door_ctrl.estop_active is True

    # A restarted patrol manager publishes IDLE, but cannot clear a facility stop.
    link._on_facility_estop_msg(SimpleNamespace(data=True))
    link.enqueue_estop(False)
    link.enqueue_drive_cmd({"run": False, "estop": False})
    assert link.step(rt, 0.05, 2.10)["estop"]
    link.enqueue_estop(True)
    link._on_facility_estop_msg(SimpleNamespace(data=False))
    assert link.step(rt, 0.05, 2.15)["estop"]
    link.enqueue_estop(False)
    assert not link.step(rt, 0.05, 2.20)["estop"]


def test_stale_drive_cmd_cannot_override_newer_stop():
    rt = PatrolRuntime(DEMO, pose_provider=lambda: (40.20, 19.30), capture_backend=_DummyCapture())
    link = PatrolSimControlLink(None, control="all", watchdog_timeout_sec=5.0)
    link.enqueue_drive_cmd({"seq": 2, "mode": "STOP", "run": False})
    link.enqueue_drive_cmd({"seq": 1 + 0, "mode": "RUN", "run": True})  # seq 1 = 재시작으로 인정
    link.enqueue_drive_cmd({"seq": 5, "mode": "STOP", "run": False})
    link.enqueue_drive_cmd({"seq": 4, "mode": "RUN", "run": True})   # 늦게 온 옛 RUN → 버림
    out = link.step(rt, 0.05, 1.0)
    assert out["mode"] == "STOP" and link._drive_run_requested is False
    assert link._stale_drive_cmds == 1
    link.enqueue_drive_cmd({"seq": 3, "mode": "ESTOP", "run": False, "estop": True})  # 정지는 순번 무관하게 받음
    assert link.step(rt, 0.05, 1.05)["estop"] is True


def test_facility_estop_unknown_holds_when_publisher_present():
    rt = PatrolRuntime(DEMO, pose_provider=lambda: (40.20, 19.30), capture_backend=_DummyCapture())
    link = PatrolSimControlLink(None, control="all", watchdog_timeout_sec=5.0)
    link.ros_node = SimpleNamespace(count_publishers=lambda _topic: 1)
    assert link.step(rt, 0.05, 1.0)["estop"] is True
    link._on_facility_estop_msg(SimpleNamespace(data=False))
    assert link.step(rt, 0.05, 1.05)["estop"] is False
    # 퍼블리셔가 없으면(단독 시연) 모름 상태로도 정지하지 않음
    link2 = PatrolSimControlLink(None, control="all", watchdog_timeout_sec=5.0)
    link2.ros_node = SimpleNamespace(count_publishers=lambda _topic: 0)
    assert link2.step(rt, 0.05, 1.10)["estop"] is False


def test_local_mode_with_ros_still_subscribes_estop_topics():
    subs = []
    node = SimpleNamespace(
        create_publisher=lambda *a, **k: SimpleNamespace(publish=lambda m: None),
        create_subscription=lambda msg_type, topic, *a, **k: subs.append(topic),
    )
    pytest.importorskip("rclpy")
    PatrolSimControlLink(node, control="local")
    assert "/patrol/sim/estop" in subs and "/patrol/sim/facility_estop" in subs


def test_normal_open_cannot_skip_patrol_airlock_decon():
    from facility.auto_door_controller import AutoDoorController
    from nova_carter.standalone_patrol_driver import StandalonePatrolPlanner

    ctrl = AutoDoorController(DEMO)
    gid = "patrol_airlock_north"
    if gid not in ctrl.doors or ctrl.doors[gid].decon_dwell_sec <= 0.0:
        pytest.skip("patrol airlock north has no decon dwell in this config")
    ctrl.request_close("patrol_airlock_south")
    assert ctrl.request_open(gid, "nova_carter", from_quarantine=True).approved
    res = ctrl.request_open(gid, "operator")
    assert res.approved is False and "DECON_IN_PROGRESS" in res.reason
    st = ctrl.get_status_dict()["doors"][gid]
    assert st["decon_completed_pass"] is False and st["status"] == "DECON_DWELL"

    # 로컬 경로: 일반 열림으로 이미 북문이 완전히 열려 있어도 제염 없이 격리구역 출구를 통과할 수 없음 (Codex #8)
    ctrl2 = AutoDoorController(DEMO)
    ctrl2.request_close("patrol_airlock_south")
    assert ctrl2.request_open(gid, "operator", from_quarantine=False).approved
    ctrl2.step(5.0)
    assert ctrl2.doors[gid].is_open and ctrl2.doors[gid].decon_completed_pass is False
    planner = StandalonePatrolPlanner(DEMO)
    assert planner._gate_ready_to_leave("EXIT_AIRLOCK_TO_NORTH_DECON", ctrl2) is False
    assert ctrl2.doors[gid].decon_timer_remaining > 0.0
    assert ctrl2.doors[gid].target_open is False
    # 제염 완료 및 재개방 이후에만 통과 허용 + decon_pass_seq 증가
    ctrl2.step(ctrl2.doors[gid].decon_dwell_sec + 5.0)
    assert ctrl2.doors[gid].decon_completed_pass is True
    assert ctrl2.get_status_dict()["doors"][gid]["decon_pass_seq"] == 1
    assert planner._gate_ready_to_leave("EXIT_AIRLOCK_TO_NORTH_DECON", ctrl2) is True


def test_restarted_patrol_manager_seq1_cannot_clear_sim_estop_without_reset():
    rt = PatrolRuntime(DEMO, pose_provider=lambda: (40.20, 19.30), capture_backend=_DummyCapture())
    link = PatrolSimControlLink(None, control="all", watchdog_timeout_sec=5.0)
    link.enqueue_drive_cmd({"seq": 3, "session_id": "sessA", "reset_seq": 0, "mode": "ESTOP", "run": False, "estop": True})
    assert link.step(rt, 0.05, 1.0)["estop"] is True

    # 순찰 매니저 재시작으로 seq=1, estop=False, reset_seq=0 이 들어와도 정지가 풀리면 안 됨 (Codex #5)
    link.enqueue_drive_cmd({"seq": 1, "session_id": "sessB", "reset_seq": 0, "mode": "IDLE", "run": False, "estop": False})
    link.enqueue_estop(False)
    assert link.step(rt, 0.05, 1.05)["estop"] is True

    # 운전원이 실제로 reset_estop 을 실행해 reset_seq=1 을 보내야 해제됨
    link.enqueue_drive_cmd({"seq": 2, "session_id": "sessB", "reset_seq": 1, "mode": "IDLE", "run": False, "estop": False})
    assert link.step(rt, 0.05, 1.10)["estop"] is False


def test_drive_gate_partial_disconnect_failure_falls_back_to_graph_disable(monkeypatch):
    import types
    from nova_carter.carter_usd_setup import CarterDriveGate

    class _Attr:
        def __init__(self, conns=None):
            self._conns = list(conns or [])

        def GetConnections(self):
            return list(self._conns)

        def Get(self):
            return self._conns[0] if self._conns else ""

    class _Prim:
        def __init__(self, path, type_name="OmniGraphNode", attrs=None, parent=None):
            self._path = path
            self._type = type_name
            self._attrs = dict(attrs or {})
            self._parent = parent
            self._active = True

        def GetPath(self):
            return self._path

        def GetName(self):
            return self._path.rsplit("/", 1)[-1]

        def GetTypeName(self):
            return self._type

        def GetParent(self):
            return self._parent

        def IsValid(self):
            return True

        def IsActive(self):
            return self._active

        def SetActive(self, val):
            self._active = bool(val)

        def GetAttribute(self, name):
            return self._attrs.get(name)

    root = _Prim("/World/Robots/NovaCarter", "Xform")
    graph = _Prim("/World/Robots/NovaCarter/differential_drive", "OmniGraph", parent=root)
    diff = _Prim(
        "/World/Robots/NovaCarter/differential_drive/differential_controller",
        "OmniGraphNode",
        attrs={
            "node:type": _Attr(["isaacsim.robot.wheeled_robots.DifferentialController"]),
            "inputs:linearVelocity": _Attr(["/World/Robots/NovaCarter/differential_drive/break_lin.outputs:x"]),
            "inputs:angularVelocity": _Attr(["/World/Robots/NovaCarter/differential_drive/break_ang.outputs:z"]),
        },
        parent=graph,
    )
    stage_prims = {p.GetPath(): p for p in (root, graph, diff)}

    class _Stage:
        def GetPrimAtPath(self, path):
            return stage_prims.get(str(path))

        def GetAttributeAtPath(self, path):
            p, a = str(path).split(".", 1)
            prim = stage_prims.get(p)
            return prim.GetAttribute(a) if prim else None

    fake_pxr = types.ModuleType("pxr")
    fake_pxr.Usd = types.SimpleNamespace(PrimRange=lambda _r: [root, graph, diff])
    fake_pxr.Sdf = types.SimpleNamespace(Path=str)
    fake_pxr.UsdPhysics = types.SimpleNamespace(DriveAPI=types.SimpleNamespace(Get=lambda *_a: None))
    fake_og_core = types.ModuleType("omni.graph.core")
    fake_og_core.Controller = types.SimpleNamespace(
        disconnect=lambda *_a: (_ for _ in ()).throw(RuntimeError("disconnect denied")),
        connect=lambda *_a: None,
        set=lambda *_a: None,
        attribute=lambda p: p,
    )
    monkeypatch.setitem(sys.modules, "pxr", fake_pxr)
    monkeypatch.setitem(sys.modules, "omni", types.ModuleType("omni"))
    monkeypatch.setitem(sys.modules, "omni.graph", types.ModuleType("omni.graph"))
    monkeypatch.setitem(sys.modules, "omni.graph.core", fake_og_core)

    gate = CarterDriveGate(_Stage(), "/World/Robots/NovaCarter")
    assert gate.engage() is True
    assert gate.fallback_engaged is True and graph.IsActive() is False
    assert gate.release() is True
    assert gate.engaged is False and gate.fallback_engaged is False and graph.IsActive() is True


def test_configure_carter_ros2_namespace_default_lidar_frame_skip_zero():
    import inspect
    from nova_carter.carter_usd_setup import configure_carter_ros2_namespace

    sig = inspect.signature(configure_carter_ros2_namespace)
    assert sig.parameters["lidar_frame_skip"].default == 0


def test_patrol_runtime_query_xy_prefers_physx_under_fabric(monkeypatch):
    """INTAKE_PHYSX_FABRIC=on 환경에서 USD XformCache 대신 PhysX 실시간 강체 좌표를 우선 읽는지 확인합니다."""
    import sys
    import types

    class _FakePhysx:
        def get_rigidbody_transformation(self, path):
            if path == "/World/Robots/NovaCarter/chassis_link":
                return {"ret_val": True, "position": (33.25, 22.15, 0.25), "rotation": (0.0, 0.0, 0.0, 1.0)}
            return {"ret_val": False}

    class _DummyStage:
        def GetPrimAtPath(self, _path):
            return None

    fake_omni = types.ModuleType("omni")
    fake_physx_mod = types.ModuleType("omni.physx")
    fake_physx_mod.get_physx_interface = lambda: _FakePhysx()
    fake_omni.physx = fake_physx_mod
    monkeypatch.setitem(sys.modules, "omni", fake_omni)
    monkeypatch.setitem(sys.modules, "omni.physx", fake_physx_mod)

    rt = PatrolRuntime(DEMO, stage=_DummyStage())
    assert rt.query_xy() == pytest.approx((33.25, 22.15))


def test_patrol_checkpoint_save_and_load_with_bounds(tmp_path):
    """체크포인트 JSON 을 원자적으로 저장/로드하고 시설 경계 밖 좌표는 무시해야 합니다."""
    from nova_carter.patrol_runtime import load_patrol_checkpoint, save_patrol_checkpoint

    ckpt = tmp_path / "patrol_checkpoint.json"
    save_patrol_checkpoint(ckpt, xy=[35.12, 14.82], yaw_deg=-90.0, sim_time=142.5)
    bounds = {"x_min": 0.0, "x_max": 56.0, "y_min": 0.0, "y_max": 28.0}
    loaded = load_patrol_checkpoint(ckpt, bounds_m=bounds)
    assert loaded == {"xy": [35.12, 14.82], "yaw_deg": -90.0, "sim_time": 142.5, "snapped_safe": False}

    # 에어록 내부 좌표는 안전 대기 위치로 스냅
    save_patrol_checkpoint(ckpt, xy=[29.2, 11.52], yaw_deg=180.0, sim_time=200.0)
    snapped = load_patrol_checkpoint(
        ckpt,
        bounds_m=bounds,
        airlock_center_xy=[29.2, 11.52],
        safe_fallback_xy=[29.2, 14.82],
    )
    assert snapped == {"xy": [29.2, 14.82], "yaw_deg": 180.0, "sim_time": 200.0, "snapped_safe": True}

    save_patrol_checkpoint(ckpt, xy=[-5.0, 14.82], yaw_deg=0.0, sim_time=10.0)
    assert load_patrol_checkpoint(ckpt, bounds_m=bounds) is None
