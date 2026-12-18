"""3노드 순찰 ROS 2 아키텍처(`/patrol/{manager, navigator, inspector}`) 단위·통합 테스트."""

import ast
import json
from pathlib import Path
import sys
from types import SimpleNamespace

import pytest
import yaml

PKG_ROOT = Path(__file__).resolve().parents[1]
if str(PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(PKG_ROOT))

from nuclear_fleet_nav.inspector_engine import PatrolInspectorEngine  # noqa: E402
from nuclear_fleet_nav.pallet_inspection import (  # noqa: E402
    STORAGE_SENSOR_Z_M,
    STORAGE_UPPER_SENSOR_Z_M,
    ManagerSlotManifestProvider,
    build_viewpoints,
    parse_patrol_targets,
)
from nuclear_fleet_nav.patrol_safety import PatrolDependencyEngine, PatrolSafetyMonitor  # noqa: E402

CFG_DIR = PKG_ROOT / "config"
ZONES = yaml.safe_load((CFG_DIR / "facility_zones.yaml").read_text(encoding="utf-8"))
DEMO = yaml.safe_load((CFG_DIR / "facility_zones_patrol_demo.yaml").read_text(encoding="utf-8"))
SPECS = yaml.safe_load((CFG_DIR / "drum_specs.yaml").read_text(encoding="utf-8"))


def test_package_has_zero_dependency_on_other_team_packages():
    """`ros2_ws/src/nuclear_fleet_nav` 는 타 공정 패키지(`nuclear_interfaces`, `nuclear_manager` 등)를 전혀 import 하지 않아야 합니다."""
    forbidden = {
        "nuclear_interfaces",
        "nuclear_manager",
        "nuclear_facility_bridge",
        "nuclear_vision",
        "isaacsim",
        "omni",
        "pxr",
    }
    for py_path in sorted(
        p for p in PKG_ROOT.rglob("*.py")
        if "__pycache__" not in p.parts and "scripts" not in p.parts
    ):
        tree = ast.parse(py_path.read_text(encoding="utf-8"), filename=str(py_path))
        for node in ast.walk(tree):
            if isinstance(node, ast.Import):
                for alias in node.names:
                    assert alias.name.split(".")[0] not in forbidden, f"{py_path} imports {alias.name}"
            elif isinstance(node, ast.ImportFrom) and node.module:
                assert node.module.split(".")[0] not in forbidden, f"{py_path} imports {node.module}"

    # project 브랜치 nuclear_intake 와 동일한 logic/ 서브패키지 및 config/patrol.yaml 구성 확인
    from nuclear_fleet_nav import logic

    assert hasattr(logic, "PatrolPlanner") and hasattr(logic, "PatrolInspectorEngine")
    patrol_cfg = yaml.safe_load((CFG_DIR / "patrol.yaml").read_text(encoding="utf-8"))
    assert set(patrol_cfg.keys()) == {"/patrol/manager", "/patrol/navigator", "/patrol/inspector"}


def test_patrol_dependency_engine_blocks_and_recovers_cleanly():
    dep = PatrolDependencyEngine(offline_timeout_sec=3.0)
    # 1. 초기(하트비트 미수신) -> OFFLINE 차단
    ok, gate, why = dep.check_task("patrol_route", 10.0)
    assert ok is False and gate == "BLOCKED" and "navigator:OFFLINE" in why

    # 2. navigator 만 READY, inspector 가 FAULT -> inspector 때문에 BLOCKED
    dep.update_device("navigator", {"state": "READY", "reason": "OK"}, 10.5)
    dep.update_device("inspector", {"state": "FAULT", "reason": "READER_ERROR"}, 10.5)
    ok, gate, why = dep.check_task("patrol_route", 11.0)
    assert ok is False and gate == "BLOCKED" and "inspector:FAULT" in why
    # 그러나 inspector 불필요 작업(return_home)은 실행 가능!
    assert dep.check_task("return_home", 11.0)[0] is True

    # 3. 두 하위 노드 모두 READY -> 실행 가능
    dep.update_device("inspector", {"state": "READY", "reason": "OK"}, 11.2)
    assert dep.check_task("patrol_route", 11.5) == (True, "READY", "OK")

    # 4. 비상정지 또는 타임아웃(>3s) -> 즉시 차단
    assert dep.check_task("patrol_route", 11.5, estop_latched=True) == (False, "BLOCKED", "MANAGER_ESTOP_LATCHED")
    ok_to, gate_to, why_to = dep.check_task("patrol_route", 15.0)
    assert ok_to is False and gate_to == "BLOCKED" and "OFFLINE" in why_to

    # 5. Isaac Sim 스캔·Nav2 액션 서버 준비 전에는 navigator 가 WAITING_FOR_SIM_AND_NAV2(BLOCKED) 보고
    from nuclear_fleet_nav.patrol_safety import PatrolSafetyMonitor

    specs = yaml.safe_load((CFG_DIR / "drum_specs.yaml").read_text(encoding="utf-8"))
    mon = PatrolSafetyMonitor(DEMO, specs)
    assert mon.compute_device_state(sim_ready=False) == ("BLOCKED", "WAITING_FOR_SIM_AND_NAV2")
    assert mon.compute_device_state(sim_ready=True) == ("READY", "OK")


def test_inspector_engine_two_tier_2channel_dose_and_hot_drum_localization(tmp_path):
    sys.path.insert(0, str(PKG_ROOT.parents[2] / "isaacsim" / "scene"))
    from facility.radiation_overlay import (
        collect_facility_radiation_sources,
        evaluate_dose_msvh_at_xy,
        extract_shielding_walls,
    )

    centers, strengths = collect_facility_radiation_sources(DEMO, include_storage_background=True)
    walls = extract_shielding_walls(DEMO)
    views = {v.vid: v for v in build_viewpoints(DEMO)}
    a1 = views["A1_FRONT"]

    current_xy = [a1.stand_xy[0], a1.stand_xy[1]]

    def live_dose():
        lo = evaluate_dose_msvh_at_xy(current_xy, centers, strengths, sensor_z_m=STORAGE_SENSOR_Z_M, shielding_walls=walls)
        hi = evaluate_dose_msvh_at_xy(current_xy, centers, strengths, sensor_z_m=STORAGE_UPPER_SENSOR_Z_M, shielding_walls=walls)
        return (lo, hi, (current_xy[0], current_xy[1]))

    def capture_fn(req):
        lo, hi, xy = live_dose()
        return {
            "request_id": req["request_id"],
            "path": f"/tmp/{req['viewpoint']}_t{req['tier']}.png",
            "ambient_dose_msvh": lo,
            "upper_dose_msvh": hi,
            "xy": list(xy),
        }

    def read_fn(path, view):
        tier = 2 if "_t2.png" in path else 1
        return (
            [{"status": "PASS", "serial": d.serial, "kind": d.level, "label_px": 80, "reason": ""} for d in view.drums if d.tier == tier],
            {},
        )

    engine = PatrolInspectorEngine(
        DEMO, SPECS, tmp_path, capture_fn=capture_fn, live_dose_fn=live_dose, read_fn=read_fn
    )
    step = engine.step_viewpoint(
        session_id="S_A1",
        viewpoint_id="A1_FRONT",
        offset_m=0.0,
        max_shots_per_tier=1,
        robot_pose_map=(a1.stand_xy[0], a1.stand_xy[1], 3.14159),
        docking={"ok": True, "mid_dist_m": 1.16},
    )
    assert step["complete"] is True and step["photos"] == 2

    # 1차 finalize: 선량 이상 감지 -> 좌·우(-0.34, +0.34 m) 추가 선량 샘플 요청 반환
    fin1 = engine.finalize_viewpoint(session_id="S_A1", viewpoint_id="A1_FRONT", allow_dose_localize_request=True)
    assert fin1["need_dose_localize"] is True

    for dx in fin1["offsets_m"]:
        current_xy = [a1.stand_xy[0] + dx, a1.stand_xy[1]]
        engine.record_dose_sample(session_id="S_A1", viewpoint_id="A1_FRONT", offset_m=dx, robot_pose_map=(*current_xy, 3.14159))

    # 2차 finalize: 단일 이상 드럼 2026100011 (2단) 정확히 특정
    fin2 = engine.finalize_viewpoint(session_id="S_A1", viewpoint_id="A1_FRONT", allow_dose_localize_request=False)
    assert fin2["need_dose_localize"] is False and fin2["alarm"] == 1
    rep = fin2["report"]
    assert rep["verdict"] == "GRADE_MISMATCH"
    assert rep["localized_drum"]["serial"] == "2026100011"
    assert rep["localized_drum"]["tier"] == 2
    assert (tmp_path / "inspections.jsonl").is_file()


def test_navigator_runner_delegates_to_remote_inspector_without_local_cv2(tmp_path):
    pytest.importorskip("geometry_msgs")
    from nuclear_fleet_nav.pallet_inspect_runner import PalletInspectRunner

    engine = PatrolInspectorEngine(
        DEMO,
        SPECS,
        tmp_path,
        capture_fn=lambda req: {
            "request_id": req["request_id"],
            "path": f"{req['viewpoint']}_t{req['tier']}.png",
            "ambient_dose_msvh": 0.024,
            "upper_dose_msvh": 0.021,
            "xy": [35.20, 19.30],
        },
        live_dose_fn=lambda: (0.024, 0.021, (35.20, 19.30)),
        read_fn=lambda path, view: (
            [{"status": "PASS", "serial": d.serial, "kind": d.level, "label_px": 80, "reason": ""} for d in view.drums],
            {},
        ),
    )

    def rpc_bridge(req):
        kind = req["kind"]
        if kind == "VIEWPOINT_STEP":
            return engine.step_viewpoint(
                session_id=req["session_id"],
                viewpoint_id=req["viewpoint"],
                offset_m=req["offset_m"],
                max_shots_per_tier=req["max_shots_per_tier"],
                robot_pose_map=req["robot_pose_map"],
                docking=req["docking"],
            )
        if kind == "FINALIZE_VIEWPOINT":
            return engine.finalize_viewpoint(
                session_id=req["session_id"],
                viewpoint_id=req["viewpoint"],
                revisited=req["revisited"],
                fail=req["fail"],
                docking=req["docking"],
                allow_dose_localize_request=req["allow_dose_localize"],
            )
        return {"ok": False}

    alerts = []
    node = SimpleNamespace(
        create_publisher=lambda *a, **kw: SimpleNamespace(publish=lambda m: None),
        get_logger=lambda: SimpleNamespace(info=lambda m: None, warn=lambda m: None),
        safety=PatrolSafetyMonitor(DEMO, SPECS),
        planner=SimpleNamespace(classify_lane=lambda x, y: "CLEAN"),
        patrol_xy=(35.20, 19.30),
        manual_teleop_override=False,
        _pending_retreat_reason=None,
        _audit=lambda *a: None,
        _publish_patrol_alert=lambda *a: alerts.append(a),
        _drive_to_waypoint=lambda wp, gh: True,
    )
    runner = PalletInspectRunner(node, DEMO, reader_dir=None, out_dir=tmp_path, drum_specs=SPECS, inspector_rpc=rpc_bridge)
    assert runner.reader is None  # navigator 쪽에는 OpenCV 리더를 로드하지 않음!
    runner.dock_to = lambda view, gh, offset=0.0: {"ok": True, "mid_dist_m": 1.15}

    handle = SimpleNamespace(is_cancel_requested=False)
    assert runner.inspect_zones(["A"], handle, viewpoint_filter={"A2_FRONT"}) == 0
    assert alerts == []
    assert engine.inspected_count == 1


def test_ros2_three_nodes_start_stop_estop_reset_and_manifest_sync(tmp_path):
    rclpy = pytest.importorskip("rclpy")
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from nuclear_fleet_nav.patrol_inspector_node import PatrolInspectorNode
    from nuclear_fleet_nav.patrol_manager_node import PatrolManagerNode
    from nuclear_fleet_nav.patrol_navigator_node import PatrolNavigatorNode

    rclpy.init()
    mgr = nav = insp = None
    try:
        mgr = PatrolManagerNode()
        nav = PatrolNavigatorNode()
        insp = PatrolInspectorNode()

        # 하위 노드 상태 READY 수신 시 매니저 start / stop / estop / reset 전이 검증
        mgr._on_nav_status(String(data=json.dumps({"state": "READY", "reason": "OK", "fsm_state": "IDLE"})))
        mgr._on_inspect_status(String(data=json.dumps({"state": "READY", "reason": "OK", "manifest_source": "yaml"})))

        r_start = mgr._srv_start(Trigger.Request(), Trigger.Response())
        assert r_start.success is True and mgr.mode == "RUN" and mgr.run_active is True

        r_stop = mgr._srv_stop(Trigger.Request(), Trigger.Response())
        assert r_stop.success is True and mgr.mode == "STOP" and mgr.run_active is False

        r_es = mgr._srv_estop(Trigger.Request(), Trigger.Response())
        assert r_es.success is True and mgr.estop_latched is True

        # 비상정지 중 start 거부 확인 후 reset -> 재시작 성공 확인
        assert mgr._srv_start(Trigger.Request(), Trigger.Response()).success is False
        assert mgr._srv_reset(Trigger.Request(), Trigger.Response()).success is True
        assert mgr.estop_latched is False

        # 매니저에 슬롯 매니페스트 주입 시 inspector / navigator 양쪽 매니페스트 동기화 확인
        manifest_msg = String(
            data=json.dumps({"slots": [{"zone": "A", "slot_index": 1, "occupied": True, "tiers": 1}]})
        )
        insp._on_manifest(manifest_msg)
        nav._on_inspect_manifest(manifest_msg)
        assert insp.engine.manifest_source == "manager"
        assert set(insp.engine.viewpoints.keys()) == {"A2_FRONT", "A2_REAR"}
        assert len(nav._manager_manifest.occupied_slots(("A", "B"))) == 1
    finally:
        for n in (insp, nav, mgr):
            if n is not None:
                n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_single_frame_barcode_and_gamma_misreads_do_not_trigger_false_label_mismatch(tmp_path):
    """실제 B1_REAR(단발 UNREGISTERED 8991895302) 및 A1_REAR(감마 2.2 CODE_CONFLICT 2023105313) 오인식 회귀 검증."""
    from nuclear_fleet_nav.inspector_engine import PatrolInspectorEngine, merge_single_photo_reads
    from nuclear_fleet_nav.pallet_inspection import build_viewpoints, evaluate

    views = {v.vid: v for v in build_viewpoints(ZONES)}
    b1_rear = views["B1_REAR"]
    a1_rear = views["A1_REAR"]

    # 1. 동일 라벨 박스에서 원본이 UNREGISTERED 오인식이어도 감마 보정(0.6)에서 PASS 가 나오면 PASS 로 병합
    merged = merge_single_photo_reads(
        [
            {"status": "UNREGISTERED", "serial": "8991895302", "kind": "intermediate", "box": [875, 184, 209, 118], "kind_score": 0.72},
            {"status": "PASS", "serial": "2026200002", "kind": "intermediate", "box": [875, 184, 209, 118], "kind_score": 0.75},
        ],
        [d.serial for d in b1_rear.drums],
    )
    assert len(merged) == 1 and merged[0]["status"] == "PASS" and merged[0]["serial"] == "2026200002"

    # 2. 1단 첫 촬영에서 단발 UNREGISTERED 만 나와도 2단 촬영을 중단하지 않고 끝까지 읽어 4/4 PASS 시 transient_reads 로 흡수
    shots = []

    def cap_fn(req):
        shots.append((req["tier"], len(shots)))
        return {"request_id": req["request_id"], "path": f"b1_t{req['tier']}_{len(shots)}.png", "ambient_dose_msvh": 0.35}

    def read_fn(path, view):
        if path.endswith("_1.png"):
            return ([{"status": "UNREGISTERED", "serial": "8991895302", "kind": "intermediate", "label_px": 188.0, "reason": "DB에 없는 번호"}], {})
        tier = 1 if "_t1_" in path else 2
        return (
            [{"status": "PASS", "serial": d.serial, "kind": d.level, "label_px": 170.0, "reason": "확인"} for d in view.drums if d.tier == tier],
            {},
        )

    engine = PatrolInspectorEngine(ZONES, SPECS, tmp_path, capture_fn=cap_fn, read_fn=read_fn)
    step = engine.step_viewpoint(
        session_id="S_B1R", viewpoint_id="B1_REAR", offset_m=0.0, max_shots_per_tier=2, robot_pose_map=None, docking={"ok": True}
    )
    assert step["complete"] is True and [t for t, _ in shots] == [1, 1, 2]
    fin = engine.finalize_viewpoint(session_id="S_B1R", viewpoint_id="B1_REAR", allow_dose_localize_request=False)
    assert fin["alarm"] == 0 and fin["verdict"] == "OK"
    assert fin["report"]["confirmed"] == 4 and fin["report"]["problems"] == []

    # 3. A1_REAR: 4개 등록 드럼이 모두 PASS 인 상태에서 1장의 CODE_CONFLICT(바코드 오독 2023105313, 숫자 2026100013)가 섞여도 정상(OK)
    a1_reads = [
        {"status": "PASS", "serial": d.serial, "kind": "low", "photo": idx // 2}
        for idx, d in enumerate(a1_rear.drums)
    ] + [
        {"status": "CODE_CONFLICT", "serial": "2023105313", "digits": "2026100013", "kind": "low", "photo": 1}
    ]
    rep_a1 = evaluate(a1_rear, a1_reads)
    assert rep_a1["status"] == "OK" and rep_a1["problems"] == []
    assert "CODE_CONFLICT 2023105313" in rep_a1.get("transient_reads", [])

    # 반대로 실제 미등록 드럼이 서로 다른 2장 이상에서 반복 검출되면 정상적으로 ALARM 발생
    rep_real_unreg = evaluate(
        b1_rear,
        [{"status": "PASS", "serial": d.serial, "kind": "intermediate", "photo": 0} for d in b1_rear.drums]
        + [
            {"status": "UNREGISTERED", "serial": "9999999999", "kind": "intermediate", "photo": 0},
            {"status": "UNREGISTERED", "serial": "9999999999", "kind": "intermediate", "photo": 1},
        ],
    )
    assert rep_real_unreg["status"] == "ALARM" and "UNREGISTERED 9999999999" in rep_real_unreg["problems"]


def test_amcl_divergence_while_stationary_resyncs_without_false_keepout_estop():
    """정차 대기 중 지게차 LiDAR 가림으로 AMCL 공분산이 폭주(549 m^2, x=3.66)해도 거짓 KEEPOUT_VIOLATION 을 내지 않음."""
    rclpy = pytest.importorskip("rclpy")
    import time
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nuclear_fleet_nav.patrol_navigator_node import PatrolNavigatorNode

    rclpy.init()
    nav = None
    try:
        nav = PatrolNavigatorNode()
        alerts = []
        reseeded = []
        nav._publish_patrol_alert = lambda *a: alerts.append(a)
        nav._publish_initial_pose = lambda xy=None, yaw_rad=0.0: reseeded.append(xy)
        nav._amcl_synced = True
        nav._robot_is_moving = False
        nav.patrol_xy = (33.98, 3.23)
        nav.latest_dose_xy = (33.98, 3.23)
        nav._last_raw_dose_t = time.monotonic()

        bad_msg = PoseWithCovarianceStamped()
        bad_msg.pose.pose.position.x = 3.657  # keepout(< 28.10m) 안쪽으로 튄 가짜 AMCL 좌표
        bad_msg.pose.pose.position.y = 4.197
        bad_msg.pose.pose.orientation.w = 1.0
        cov = [0.0] * 36
        cov[0], cov[7] = 300.0, 249.0         # cov = 549.0 > 1.5 m^2
        bad_msg.pose.covariance = cov

        nav._on_amcl_pose(bad_msg)
        assert nav.patrol_xy == (33.98, 3.23)
        assert nav.safety.in_keepout is False
        assert alerts == []
        assert reseeded == [(33.98, 3.23)]
    finally:
        if nav is not None:
            nav.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
