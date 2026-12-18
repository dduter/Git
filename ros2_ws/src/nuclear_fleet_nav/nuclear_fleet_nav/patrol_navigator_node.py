"""ROS 2 `/patrol/navigator` 노드 (`patrol_navigator_node.py`).

역할 ("ROS 2 노드가 판단하고, Isaac Sim 이 움직입니다"):
- `/patrol/manager` 의 제어 명령(`/patrol/nav/cmd`)만 받아 움직입니다 (자체 반복 루프 없음).
- Nav2 경로 주행, 2D LiDAR 정차·도킹, 빈 구획 미등록 적재물 LiDAR 스캔,
  순찰 에어록 이중문 통과(`/patrol/sim/gates/*`), ALARA 선량 감시(`/patrol/sim/dose`) 및 안전 감시기를 담당합니다.
- 촬영·바코드 판독·2채널 선량 역산은 직접 수행하지 않고 `/patrol/inspector` 에 위임합니다.
- 타 공정 패키지(`nuclear_interfaces`, `nuclear_manager` 등)에 전혀 의존하지 않습니다.
"""

from __future__ import annotations

from datetime import datetime, timezone
import json
import math
from pathlib import Path
import threading
import time
from typing import Any, Dict, List, Optional, Tuple
import yaml

import rclpy
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String

from nuclear_fleet_nav.pallet_inspect_runner import PalletInspectRunner
from nuclear_fleet_nav.pallet_inspection import (
    ManagerSlotManifestProvider,
    parse_patrol_targets,
)
from nuclear_fleet_nav.patrol_planner import PatrolPlanner, PatrolWaypoint
from nuclear_fleet_nav.patrol_safety import (
    PatrolAuditLogger,
    PatrolSafetyMonitor,
    SafetyEvent,
    SimClockWatch,
    SimReadinessState,
    evaluate_sim_readiness,
)
from nuclear_fleet_nav import patrol_topics as pt


def _find_workspace_root() -> Path:
    candidates = [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]
    for candidate in candidates:                    # 저장소 루트 (isaacsim/ 와 ros2_ws/ 가 함께 있는 곳)
        if (candidate / "isaacsim").is_dir() and (candidate / "ros2_ws").is_dir():
            return candidate
    for candidate in candidates:
        if (candidate / "src" / "nuclear_fleet_nav").is_dir() or (candidate / ".git").exists():
            return candidate
    return Path.cwd()


def _default_config_dir() -> Path:
    src_cfg = Path(__file__).resolve().parents[1] / "config"
    if (src_cfg / "facility_zones.yaml").is_file():
        return src_cfg
    try:
        from ament_index_python.packages import get_package_share_directory

        share_cfg = Path(get_package_share_directory("nuclear_fleet_nav")) / "config"
        if (share_cfg / "facility_zones.yaml").is_file():
            return share_cfg
    except Exception:
        pass
    return src_cfg


def _yaw_to_quat_zw(yaw_rad: float) -> Tuple[float, float]:
    return math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0)


def _qos(depth: int, latched: bool = False) -> QoSProfile:
    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE,
    )


class _MissionHandle:
    """매니저가 하달한 순찰/귀환 미션 1건을 표현하는 취소 가능 핸들."""

    def __init__(
        self,
        mission_id: str,
        target_zones: List[str],
        laps: int = 1,
        stop_on_alert: bool = False,
    ) -> None:
        self.mission_id = str(mission_id)
        self.target_zones = list(target_zones)
        self.laps = max(1, int(laps))
        self.stop_on_alert = bool(stop_on_alert)
        self.is_cancel_requested: bool = False


class PatrolNavigatorNode(Node):
    def __init__(self) -> None:
        super().__init__("navigator", namespace="/patrol")

        ws_root = _find_workspace_root()
        self.declare_parameter("sim_namespace", pt.DEFAULT_SIM_NAMESPACE)
        self.declare_parameter("manager_mode_topic", pt.TOPIC_MANAGER_MODE)
        self.declare_parameter("status_hz", 2.0)
        self.declare_parameter("config_dir", str(_default_config_dir()))
        self.declare_parameter("facility_zones_file", "facility_zones.yaml")
        self.declare_parameter("log_dir", str(ws_root / "logs"))
        self.declare_parameter("nav_timeout_sec", 120.0)
        self.declare_parameter("bay_dwell_sec", 0.0)
        self.declare_parameter("default_zones", ["B", "A", "Q2", "Q1"])
        self.declare_parameter("default_laps", 1)
        self.declare_parameter("max_goal_reject_retries", 15)
        self.declare_parameter("max_detour_attempts", 3)
        # 지게차 양보 대기 상한 (시뮬레이션 시계 초, /clock). 넘으면 그 구역을 보류하고 다른 구역부터 돈 뒤 다시 옵니다.
        # 레인 잠금이 지게차 위치 기준이라 한 번 지나가는 시간(짐 들고 약 60~90 s)의 1.5 배 남짓.
        self.declare_parameter("yield_max_wait_sec", 120.0)
        self.declare_parameter("yield_max_deferrals", 1)        # 구역마다 보류 뒤 다시 시도하는 횟수 (넘으면 이번 순찰에서 생략)
        # 지게차 위치를 모를 때(상태 토픽 끊김) 매니저 임무 레인 잠금을 따르는 최대 시간 (시뮬레이션 초)
        self.declare_parameter("forklift_unknown_lock_ttl_sec", 60.0)
        self.declare_parameter("pallet_inspection_enabled", True)
        self.declare_parameter("inspector_rpc_timeout_sec", 45.0)
        self.declare_parameter("nav2_action_name", "/nova_carter/navigate_to_pose")
        use_sim_time_on = bool(self.get_parameter("use_sim_time").value)
        self.declare_parameter("wait_for_sim_ready", use_sim_time_on)
        # /clock 이 이만큼 (벽시계 초) 안 흐르면 시뮬레이터가 멈춘 것으로 보고 센서 워치독을 쉽니다 (비상정지 아님).
        # 그 상태가 sim_offline_cancel_sec 넘게 이어지면 진행 중인 순찰을 취소합니다.
        self.declare_parameter("sim_stall_sec", 2.0)
        self.declare_parameter("sim_offline_cancel_sec", 10.0)

        sim_ns = str(self.get_parameter("sim_namespace").value)
        manager_mode_topic = str(self.get_parameter("manager_mode_topic").value)
        self.status_period_sec = 1.0 / max(0.2, float(self.get_parameter("status_hz").value))

        cfg_dir = Path(str(self.get_parameter("config_dir").value))
        zones_file = str(self.get_parameter("facility_zones_file").value)
        log_dir = Path(str(self.get_parameter("log_dir").value))
        self.nav_timeout_sec = float(self.get_parameter("nav_timeout_sec").value)
        self.bay_dwell_sec = float(self.get_parameter("bay_dwell_sec").value)
        self.default_zones: List[str] = list(self.get_parameter("default_zones").value)
        self.default_laps = max(1, int(self.get_parameter("default_laps").value))
        self.max_goal_reject_retries = int(self.get_parameter("max_goal_reject_retries").value)
        self.max_detour_attempts = int(self.get_parameter("max_detour_attempts").value)
        self.inspector_rpc_timeout_sec = float(self.get_parameter("inspector_rpc_timeout_sec").value)
        self.wait_for_sim_ready = bool(self.get_parameter("wait_for_sim_ready").value)
        nav2_action_name = str(self.get_parameter("nav2_action_name").value)
        self.yield_wait_limit_sec = 20.0
        self.yield_max_wait_sec = max(1.0, float(self.get_parameter("yield_max_wait_sec").value))
        self.yield_max_deferrals = max(0, int(self.get_parameter("yield_max_deferrals").value))
        self.forklift_unknown_lock_ttl_sec = max(1.0, float(self.get_parameter("forklift_unknown_lock_ttl_sec").value))

        self.facility_zones = yaml.safe_load((cfg_dir / zones_file).read_text(encoding="utf-8"))
        self.drum_specs = yaml.safe_load((cfg_dir / "drum_specs.yaml").read_text(encoding="utf-8"))
        self.planner = PatrolPlanner(self.facility_zones, self.drum_specs)
        self.safety = PatrolSafetyMonitor(
            self.facility_zones, self.drum_specs, lidar_timeout_sec=10.0, amcl_timeout_sec=10.0
        )
        # 멈춤 판정은 LiDAR 타임아웃보다 먼저 와야 시뮬레이터 종료가 센서 고장으로 잡히지 않습니다
        sim_stall_sec = min(float(self.get_parameter("sim_stall_sec").value), self.safety.lidar_timeout_sec / 2.0)
        self.sim_offline_cancel_sec = max(sim_stall_sec, float(self.get_parameter("sim_offline_cancel_sec").value))
        self._sim_clock = SimClockWatch(stall_sec=sim_stall_sec)
        self._sim_offline_cancelled: bool = False
        self.audit_logger = PatrolAuditLogger(log_dir)

        carter_cfg = self.facility_zones["robots"]["patrol_carter"]
        home_xy = carter_cfg.get("home_safe_xy") or carter_cfg["spawn_xyz"][:2]
        self.patrol_xy: Tuple[float, float] = (float(home_xy[0]), float(home_xy[1]))
        self._last_valid_yaw: float = 0.0
        self.forklift_xy: Optional[Tuple[float, float]] = None
        self.forklift_carrying: bool = False
        self._forklift_stopped_since: Optional[float] = None    # 지게차가 서 있기 시작한 벽시계 (hold 또는 |v| < 0.05)
        self._forklift_unknown_since: Optional[float] = None    # 지게차 위치를 잃은 시각 (ROS 시계)
        self._forklift_unknown_lock_dropped: bool = False
        self._yield_timeout: Optional[Dict[str, Any]] = None     # 양보 대기 상한을 넘은 구역 (미션 루프가 보류 처리)
        # 보관 구역별 양보 대기 누적 (시뮬레이션 초): 구역 안 웨이포인트를 옮겨 가며 짧게 여러 번 기다려도 합쳐서 상한을 셉니다
        self._yield_spent_by_zone: Dict[str, Dict[str, float]] = {}
        self._forklift_active_lanes: Tuple[str, ...] = ()
        self._forklift_lanes_t: float = 0.0
        self.current_zone_hint: str = "HOME"
        self.latest_upper_dose_msvh: Optional[float] = None
        self.latest_dose_xy: Optional[Tuple[float, float]] = None
        self._last_raw_dose_t: float = 0.0
        self.manual_teleop_override: bool = False

        self._stop_event = threading.Event()
        self._mission_lock = threading.Lock()
        self._nav_handle_lock = threading.Lock()
        self._active_nav_handle = None
        self._active_mission: Optional[_MissionHandle] = None
        self._current_mission_id: str = ""
        self._mission_state: str = "IDLE"
        self._last_dispatched_mission_id: str = ""
        self._pending_retreat_reason: Optional[str] = None
        self._robot_is_moving: bool = False
        self._moving_since_t: Optional[float] = None
        self._has_map_pose: bool = False
        self._amcl_synced: bool = False
        self._first_scan_received: bool = False
        self._sim_readiness = SimReadinessState()
        self._sim_ready_logged: bool = False
        self._last_initialpose_t: float = 0.0
        self._last_published_speed_limit: float = -1.0
        self._alert_seq: int = 0
        self._rpc_seq: int = 0
        self._rpc_lock = threading.Lock()
        self._pending_rpcs: Dict[str, Tuple[threading.Event, Dict[str, Any]]] = {}
        self._door_states: Dict[str, str] = {}
        self._door_state_t: Dict[str, float] = {}       # 마지막 gates/state 수신 시각 (monotonic)
        self._door_decon_info: Dict[str, Tuple[str, str]] = {}
        self._door_decon_pass: Dict[str, bool] = {}
        self._door_decon_seq: Dict[str, int] = {}
        self._manager_manifest = ManagerSlotManifestProvider(self.facility_zones)
        self._manifest_source: str = "yaml"

        self.cb_group = ReentrantCallbackGroup()

        # Publishers
        self.sim_layout: Optional[Dict[str, Any]] = None
        self.nav_status_pub = self.create_publisher(String, "~/status", _qos(5))
        self.nav_events_pub = self.create_publisher(String, "~/events", _qos(50))
        self.inspect_req_pub = self.create_publisher(String, pt.TOPIC_INSPECT_REQUEST, _qos(20))
        self.gates_cmd_pub = self.create_publisher(String, pt.sim_topic("gates/cmd", sim_ns), _qos(20))
        self.speed_limit_pub = self.create_publisher(SpeedLimit, "/nova_carter/speed_limit", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/nova_carter/cmd_vel", 10)
        self._initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/nova_carter/initialpose", 10)

        self.pallet_runner: Optional[PalletInspectRunner] = None
        if bool(self.get_parameter("pallet_inspection_enabled").value):
            self.pallet_runner = PalletInspectRunner(
                self,
                self.facility_zones,
                reader_dir=None,
                out_dir=log_dir / "snapshots" / "pallet_inspection",
                drum_specs=self.drum_specs,
                inspector_rpc=self._call_inspector_rpc,
            )

        # Subscriptions (TRANSIENT_LOCAL latched for manager patrol_mode, manifest, and sim layout)
        self.create_subscription(
            String, manager_mode_topic, self._on_nav_cmd, _qos(1, latched=True), callback_group=self.cb_group
        )
        self.create_subscription(
            String, pt.TOPIC_INSPECT_RESPONSE, self._on_inspect_response, _qos(50), callback_group=self.cb_group
        )
        self.create_subscription(
            String, pt.TOPIC_INSPECT_MANIFEST, self._on_inspect_manifest, _qos(1, latched=True), callback_group=self.cb_group
        )
        self.create_subscription(
            String, pt.sim_topic("layout", sim_ns), self._on_sim_layout, _qos(1, latched=True), callback_group=self.cb_group
        )
        self.create_subscription(
            String, pt.sim_topic("dose", sim_ns), self._on_sim_dose, _qos(10), callback_group=self.cb_group
        )
        self.create_subscription(
            String, pt.sim_topic("gates/state", sim_ns), self._on_gates_state, _qos(10), callback_group=self.cb_group
        )
        self.create_subscription(
            LaserScan, "/nova_carter/scan", self._on_lidar_scan, qos_profile_sensor_data, callback_group=self.cb_group
        )
        self.create_subscription(
            PoseWithCovarianceStamped, "/nova_carter/amcl_pose", self._on_amcl_pose, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Odometry, "/nova_carter/odom", self._on_patrol_odom, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Float32, "/nova_carter/battery_pct", self._on_battery_msg, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Bool, "/nova_carter/manual_override", self._on_manual_override, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Twist, "/nova_carter/teleop_cmd_vel", self._on_teleop_cmd_vel, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/intake/sim/forklift/state", self._on_forklift_state, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/intake/manager/status", self._on_intake_manager_status, 5, callback_group=self.cb_group
        )

        self.nav_client = ActionClient(self, NavigateToPose, nav2_action_name, callback_group=self.cb_group)

        self._watchdog_thread = threading.Thread(
            target=self._watchdog_and_status_worker, name="patrol_navigator_watchdog", daemon=True
        )
        self._watchdog_thread.start()
        self.get_logger().info(f"/patrol/navigator ready (zones={zones_file}, nav2={nav2_action_name})")

    def destroy_node(self) -> None:
        self._stop_event.set()
        super().destroy_node()

    # ------------------------------------------------------------------
    # Inspector RPC & Event / Alert Emission
    # ------------------------------------------------------------------
    def _call_inspector_rpc(self, payload: Dict[str, Any]) -> Optional[Dict[str, Any]]:
        self._rpc_seq += 1
        req_id = f"NAV_RPC_{self._rpc_seq:05d}"
        ev = threading.Event()
        holder: Dict[str, Any] = {}
        with self._rpc_lock:
            self._pending_rpcs[req_id] = (ev, holder)
        try:
            body = {"req_id": req_id, **payload}
            self.inspect_req_pub.publish(String(data=json.dumps(body, ensure_ascii=False)))
            if not ev.wait(timeout=self.inspector_rpc_timeout_sec):
                self.get_logger().warn(f"[NAVIGATOR] /patrol/inspector 응답 시간 초과 ({req_id}, kind={payload.get('kind')})")
                return None
            return dict(holder)
        finally:
            with self._rpc_lock:
                self._pending_rpcs.pop(req_id, None)

    def _on_inspect_response(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(data, dict):
            return
        req_id = str(data.get("req_id") or "")
        with self._rpc_lock:
            entry = self._pending_rpcs.get(req_id)
            if entry is not None:
                ev, holder = entry
                holder.update(data)
                ev.set()

    def _on_inspect_manifest(self, msg: String) -> None:
        try:
            payload = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(payload, dict):
            return
        if "slots" in payload:
            self._manager_manifest.update_from_manifest_json(payload)
        elif "zones" in payload:
            self._manager_manifest.update_from_manager_status_json(payload)
        else:
            return
        self._manifest_source = "manager"
        if self.pallet_runner is not None:
            self.pallet_runner.set_manifest_provider(self._manager_manifest, "manager")

    def _audit(self, event: str, zone_id: str, detail: str = "") -> None:
        self.audit_logger.record(
            event=event,
            zone_id=zone_id,
            position_xy=self.patrol_xy,
            dose_msvh=self.safety.latest_dose_msvh,
            cumulative_msv=self.safety.cumulative_msv,
            battery_pct=self.safety.battery_pct,
            fsm_state=self.safety.fsm_state,
            detail=detail,
        )

    def _publish_event(self, event_type: str, zone_id: str, severity: str = "INFO", summary: str = "", **extra: Any) -> None:
        payload = {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "event_type": event_type,
            "zone_id": zone_id,
            "severity": severity,
            "summary": summary,
            "mission_id": self._current_mission_id,
            "position_xy": [round(self.patrol_xy[0], 3), round(self.patrol_xy[1], 3)],
            "dose_msvh": round(self.safety.latest_dose_msvh, 5),
            "upper_dose_msvh": (
                round(float(self.latest_upper_dose_msvh), 5) if self.latest_upper_dose_msvh is not None else None
            ),
            **extra,
        }
        self.nav_events_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _publish_patrol_alert(
        self, alert_type: str, zone_id: str, severity: str, summary: str, snapshot_path: str = ""
    ) -> None:
        self._alert_seq += 1
        self.get_logger().warn(f"[{alert_type}] zone={zone_id} severity={severity} | {summary}")
        self._publish_event(
            alert_type,
            zone_id,
            severity=severity,
            summary=summary,
            is_alert=True,
            alert_id=f"PATROL_{alert_type}_{self._alert_seq:04d}",
            snapshot_path=str(snapshot_path or ""),
        )

    def _publish_inspection_report(self, report: Dict[str, Any]) -> None:
        self._publish_event(
            str(report.get("verdict") or "INSPECTION_REPORT"),
            str(report.get("zone_id") or self.current_zone_hint),
            severity="HIGH" if report.get("status") == "ALARM" else "INFO",
            summary=str(report.get("summary") or ""),
            report=report,
        )

    # ------------------------------------------------------------------
    # Motion Stop / Safety Helpers
    # ------------------------------------------------------------------
    def _now_sec(self) -> float:
        ros_ns = self.get_clock().now().nanoseconds
        return (ros_ns * 1e-9) if ros_ns > 0 else time.monotonic()

    def _cancel_active_nav_goal(self) -> None:
        with self._nav_handle_lock:
            if self._active_nav_handle is not None:
                try:
                    self._active_nav_handle.cancel_goal_async()
                except Exception:
                    pass

    def _publish_zero_cmd_vel(self) -> None:
        self.cmd_vel_pub.publish(Twist())
        if self.pallet_runner is not None and hasattr(self.pallet_runner, "_stop"):
            try:
                self.pallet_runner._stop()
            except Exception:
                pass

    def _cancel_current_mission(self) -> None:
        active = self._active_mission
        if active is not None:
            active.is_cancel_requested = True
        self._cancel_active_nav_goal()
        self._publish_zero_cmd_vel()

    def _handle_safety_event(self, ev: SafetyEvent, zone_id: Optional[str] = None) -> None:
        zid = zone_id or self.current_zone_hint
        self._publish_patrol_alert(ev.event_type, zid, ev.severity, ev.summary)
        self._audit(ev.event_type, zid, ev.summary)
        if ev.requires_stop:
            self._cancel_active_nav_goal()
            self._publish_zero_cmd_vel()
            self.get_logger().error(f"[SAFETY HALT] {ev.summary}")
        if ev.requires_retreat:
            self._pending_retreat_reason = ev.event_type

    def _publish_speed_limit_if_changed(self, speed_mps: float) -> None:
        if abs(speed_mps - self._last_published_speed_limit) < 0.02:
            return
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.percentage = False
        msg.speed_limit = float(speed_mps)
        self.speed_limit_pub.publish(msg)
        self._last_published_speed_limit = float(speed_mps)

    # ------------------------------------------------------------------
    # Manager Command Handler (/patrol/nav/cmd)
    # ------------------------------------------------------------------
    def _on_nav_cmd(self, msg: String) -> None:
        try:
            cmd = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(cmd, dict):
            return

        mode = str(cmd.get("mode") or "IDLE").upper()
        run_flag = bool(cmd.get("run", False))
        estop_flag = bool(cmd.get("estop", False)) or mode == "ESTOP"
        mission_id = str(cmd.get("mission_id") or "")

        if estop_flag:
            if not self.safety.estop_latched:
                ev = self.safety.trigger_estop(str(cmd.get("reason") or "MANAGER_ESTOP"))
                self._handle_safety_event(ev)
            self._cancel_current_mission()
            return

        if mode == "RESET" or (not estop_flag and self.safety.estop_latched and mode == "IDLE"):
            ok, note = self.safety.reset_estop()
            self._pending_retreat_reason = None
            self._audit("ESTOP_RESET", self.current_zone_hint, note)
            if not ok:
                return

        if mode == "STOP" or not run_flag:
            if self._active_mission is not None:
                self._cancel_current_mission()
            return

        if mode == "RETURN_HOME" and mission_id and mission_id != self._last_dispatched_mission_id:
            if not self._is_sim_and_nav2_ready():
                self._audit("RETURN_HOME_REJECTED", self.current_zone_hint, f"mission={mission_id} reason=WAITING_FOR_SIM_AND_NAV2")
                return
            self._last_dispatched_mission_id = mission_id
            self._cancel_current_mission()
            handle = _MissionHandle(mission_id, [], laps=1)
            threading.Thread(
                target=self._execute_return_home_worker, args=(handle,), name="nav_return_home", daemon=True
            ).start()
            return

        if mode == "RUN" and run_flag and mission_id and mission_id != self._last_dispatched_mission_id:
            blocked, _ = self.safety.is_motion_blocked()
            if blocked or self._mission_lock.locked():
                return
            if not self._is_sim_and_nav2_ready():
                self._audit("RUN_REJECTED", self.current_zone_hint, f"mission={mission_id} reason=WAITING_FOR_SIM_AND_NAV2")
                return
            self._last_dispatched_mission_id = mission_id
            raw_zones = cmd.get("target_zones") or self.default_zones
            laps = int(cmd.get("laps") or self.default_laps)
            stop_on_alert = bool(cmd.get("stop_on_alert", False))
            handle = _MissionHandle(mission_id, list(raw_zones), laps=laps, stop_on_alert=stop_on_alert)
            threading.Thread(
                target=self._execute_mission_worker, args=(handle,), name="nav_mission_worker", daemon=True
            ).start()

    # ------------------------------------------------------------------
    # Sensor & Sim Boundary Callbacks
    # ------------------------------------------------------------------
    def _on_sim_layout(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(data, dict):
            self.sim_layout = data

    def _on_forklift_state(self, msg: String) -> None:
        """Forklift C 실시간 위치(/intake/sim/forklift/state)를 받아 순찰 양보 판단에 반영합니다."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(data, dict):
            return
        origin = data.get("origin") or data.get("ref")
        if isinstance(origin, (list, tuple)) and len(origin) >= 2:
            try:
                self.forklift_xy = (float(origin[0]), float(origin[1]))
                self.safety.heartbeat_forklift(time.monotonic())
            except (TypeError, ValueError):
                return
            self.forklift_carrying = bool(data.get("carried", False))
            ref = data.get("ref")
            try:
                speed = abs(float(ref[3])) if isinstance(ref, (list, tuple)) and len(ref) >= 4 else None
            except (TypeError, ValueError):
                speed = None
            stopped = bool(data.get("hold", False)) or (speed is not None and speed < 0.05)
            if not stopped:
                self._forklift_stopped_since = None
            elif self._forklift_stopped_since is None:
                self._forklift_stopped_since = time.monotonic()

    def _on_intake_manager_status(self, msg: String) -> None:
        """중앙 매니저(/intake/manager/status)의 지게차 활성 임무 레인(`active_lanes`)을 받아 선제 구역 양보에 반영합니다."""
        try:
            data = json.loads(msg.data)
        except ValueError:
            return
        if not isinstance(data, dict):
            return
        fk = data.get("forklift")
        if isinstance(fk, dict):
            lanes = fk.get("active_lanes")
            if isinstance(lanes, list):
                self._forklift_active_lanes = tuple(str(x).upper() for x in lanes if x)
                self._forklift_lanes_t = time.monotonic()

    def _active_forklift_lanes(self) -> Tuple[str, ...]:
        if (time.monotonic() - self._forklift_lanes_t) > 8.0:
            return ()
        return self._forklift_active_lanes

    def _forklift_stopped(self, now_m: float, settle_sec: float = 1.5) -> bool:
        return self._forklift_stopped_since is not None and (now_m - self._forklift_stopped_since) >= settle_sec

    def _lanes_for_unknown_forklift(self, lanes: Tuple[str, ...]) -> Tuple[str, ...]:
        """지게차 위치를 모르면 임무 레인 잠금을 forklift_unknown_lock_ttl_sec 동안만 따릅니다 (끝 이벤트 유실 · 토픽 끊김 대비)."""
        now_s = self._now_sec()
        if self._forklift_unknown_since is None:
            self._forklift_unknown_since = now_s
        if (now_s - self._forklift_unknown_since) <= self.forklift_unknown_lock_ttl_sec:
            return lanes
        if not self._forklift_unknown_lock_dropped:
            self._forklift_unknown_lock_dropped = True
            self.get_logger().warn(
                f"[YIELD] 지게차 위치를 {self.forklift_unknown_lock_ttl_sec:.0f} s 넘게 받지 못해 임무 레인 잠금 {list(lanes)} 을 더 따르지 않습니다"
            )
        return ()

    def _eval_forklift_yield(self, next_wp: Optional[PatrolWaypoint] = None):
        now_m = time.monotonic()
        fk_xy = None if (self.forklift_xy is None or self.safety.is_forklift_odom_stale(now_m)) else self.forklift_xy
        lanes = self._active_forklift_lanes()
        if fk_xy is None:
            if lanes:
                lanes = self._lanes_for_unknown_forklift(lanes)
        else:
            self._forklift_unknown_since = None
            self._forklift_unknown_lock_dropped = False
        return self.planner.evaluate_forklift_yield(
            self.patrol_xy,
            fk_xy,
            next_wp=next_wp,
            active_forklift_lanes=lanes,
            forklift_carrying=bool(fk_xy is not None and self.forklift_carrying),
            forklift_stopped=bool(fk_xy is not None and self._forklift_stopped(now_m)),
        )

    def _on_sim_dose(self, msg: String) -> None:
        now_m = time.monotonic()
        try:
            payload = json.loads(msg.data)
            dose_val = float(payload["dose_msvh"])
        except (KeyError, TypeError, ValueError):
            return
        raw_upper = payload.get("upper_dose_msvh")
        if raw_upper is not None:
            try:
                self.latest_upper_dose_msvh = float(raw_upper)
            except (TypeError, ValueError):
                pass
        raw_xy = payload.get("xy")
        if isinstance(raw_xy, (list, tuple)) and len(raw_xy) >= 2:
            try:
                self.latest_dose_xy = (float(raw_xy[0]), float(raw_xy[1]))
            except (TypeError, ValueError):
                pass
        self._last_raw_dose_t = now_m
        ev = self.safety.update_dose(dose_val, now_m, zone_hint=self.current_zone_hint)
        if ev is not None:
            self._handle_safety_event(ev)

    def _on_gates_state(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            doors = data.get("doors", {})
            for gid, info in doors.items():
                if isinstance(info, dict):
                    self._door_states[gid] = str(info.get("status", "UNKNOWN"))
                    self._door_state_t[gid] = time.monotonic()
                    self._door_decon_info[gid] = (
                        str(info.get("decon_substage", "IDLE")),
                        str(info.get("decon_progress_str", "")),
                    )
                    # 시뮬레이터가 제염 통과를 명시적으로 보고할 때만 True (필드가 없으면 통과로 보지 않음)
                    self._door_decon_pass[gid] = info.get("decon_completed_pass") is True
                    if info.get("decon_pass_seq") is not None:
                        try:
                            self._door_decon_seq[gid] = int(info["decon_pass_seq"])
                        except (TypeError, ValueError):
                            pass
        except Exception:
            pass

    def _send_gate_cmd(self, gate_id: str, action: str, from_quarantine: bool = False) -> None:
        payload = json.dumps(
            {
                "gate_id": gate_id,
                "action": action,
                "robot_id": "nova_carter",
                "from_quarantine": bool(from_quarantine),
            },
            ensure_ascii=False,
        )
        self.gates_cmd_pub.publish(String(data=payload))

    def _wait_for_door_status(
        self,
        gate_id: str,
        desired: str,
        goal_handle: _MissionHandle,
        timeout_sec: float = 12.0,
        require_decon: bool = False,
        baseline_decon_seq: Optional[int] = None,
    ) -> bool:
        """문이 `desired` 상태임을 시뮬레이터 보고로 확인합니다. 확인하지 못하면 False (실패 시 통과하지 않음).

        호출 이후에 새로 받은 `gates/state` 만 인정하므로 시뮬레이터가 멈춘 경우 옛 값으로 통과하지 않습니다.
        `require_decon` 이면 이번 요청 이후 진행 중인 제염 단계(DECON_DWELL / WASH / AIR_DRY / RPM_VERIFY)를
        실제로 관측하고, 열린 상태와 함께 문 제어기의 `decon_completed_pass=True` 및 증가한 `decon_pass_seq` 를
        새 보고에서 받아야 통과합니다.
        """
        t0 = time.monotonic()
        base_seq = self._door_decon_seq.get(gate_id, 0) if baseline_decon_seq is None else int(baseline_decon_seq)
        last_sub = ""
        decon_seen = False
        ok = False
        while (time.monotonic() - t0) < timeout_sec and not self._stop_event.is_set():
            if goal_handle.is_cancel_requested:
                break
            fresh = self._door_state_t.get(gate_id, 0.0) > t0
            if fresh:
                status = self._door_states.get(gate_id, "UNKNOWN")
                substage, prog_str = self._door_decon_info.get(gate_id, ("IDLE", ""))
                # 이전 통과 때의 PASS 보고를 이번 제염으로 오인하지 않도록 진행 중 단계만 인정합니다.
                if status == "DECON_DWELL" or substage in ("WASH", "AIR_DRY", "RPM_VERIFY"):
                    decon_seen = True
                if substage != "IDLE" and substage != last_sub:
                    last_sub = substage
                    if substage in ("WASH", "AIR_DRY", "RPM_VERIFY"):
                        self.safety.fsm_state = "DECON"
                    if prog_str:
                        self.get_logger().info(f"[3-STAGE DECON] {gate_id}: {prog_str}")
                seq_advanced = self._door_decon_seq.get(gate_id, 0) > base_seq
                decon_ok = (not require_decon) or (
                    decon_seen and self._door_decon_pass.get(gate_id, False) and seq_advanced
                )
                if status == desired and decon_ok:
                    ok = True
                    break
            time.sleep(0.1)
        if self.safety.fsm_state == "DECON":
            self.safety.fsm_state = "PATROLLING"
        return ok

    def _close_behind(self, gate_id: str, goal_handle: _MissionHandle) -> bool:
        for _ in range(2):
            self._send_gate_cmd(gate_id, "CLOSE")
            if self._wait_for_door_status(gate_id, "CLOSED", goal_handle):
                return True
            if goal_handle.is_cancel_requested:
                return False
        return False

    def _door_step(self, gate_id: str, action: str, desired: str, goal_handle: _MissionHandle, **kw: Any) -> str:
        """문 명령 1단계. 성공이면 "", 실패면 실패 사유를 돌려줍니다."""
        if action == "CLOSE":
            if self._close_behind(gate_id, goal_handle):
                return ""
            return f"{gate_id} 닫힘 미확인"
        baseline_seq = self._door_decon_seq.get(gate_id, 0)
        self._send_gate_cmd(gate_id, action, from_quarantine=bool(kw.pop("from_quarantine", False)))
        if kw.get("require_decon"):
            kw.setdefault("baseline_decon_seq", baseline_seq)
        if self._wait_for_door_status(gate_id, desired, goal_handle, **kw):
            return ""
        if kw.get("require_decon"):
            return f"{gate_id} 제염 후 열림 미확인"
        return f"{gate_id} {'열림' if desired == 'OPEN' else '닫힘'} 미확인"

    def _airlock_handshake(self, wp: PatrolWaypoint, goal_handle: _MissionHandle) -> str:
        """에어록 이중문 절차. 모든 단계가 확인되면 "", 아니면 실패 사유. 실패하면 다음 구간으로 가지 않습니다."""
        steps: List[Tuple[str, str, str, Dict[str, Any]]] = []
        decon = False
        if wp.zone_id == "AIRLOCK_NORTH_WAIT":
            steps = [("patrol_airlock_south", "CLOSE", "CLOSED", {}), ("patrol_airlock_north", "OPEN", "OPEN", {})]
        elif wp.zone_id == "AIRLOCK_SOUTH_WAIT":
            steps = [("patrol_airlock_north", "CLOSE", "CLOSED", {}), ("patrol_airlock_south", "OPEN", "OPEN", {})]
        elif wp.zone_id == "AIRLOCK_INSIDE":
            if wp.decon_dwell_sec > 0.0:
                decon = True
                steps = [
                    ("patrol_airlock_south", "CLOSE", "CLOSED", {}),
                    (
                        "patrol_airlock_north",
                        "OPEN",
                        "OPEN",
                        {"from_quarantine": True, "timeout_sec": 75.0, "require_decon": True},
                    ),
                ]
            else:
                steps = [("patrol_airlock_north", "CLOSE", "CLOSED", {}), ("patrol_airlock_south", "OPEN", "OPEN", {})]
        elif wp.zone_id == "AIRLOCK_SOUTH_EXIT":
            steps = [("patrol_airlock_south", "CLOSE", "CLOSED", {})]
        elif wp.zone_id == "AIRLOCK_NORTH_EXIT":
            steps = [("patrol_airlock_north", "CLOSE", "CLOSED", {})]
        for gate_id, action, desired, kw in steps:
            why = self._door_step(gate_id, action, desired, goal_handle, **dict(kw))
            if why:
                return why
        if decon:
            self._audit("DECON_COMPLETE", wp.zone_id, "3stage_wash_dry_rpm_pass")
            self._publish_event("DECON_COMPLETE", wp.zone_id, summary="3-stage airlock decon complete")
        return ""

    def _cross_airlock(self, wp: PatrolWaypoint, goal_handle: _MissionHandle) -> bool:
        center = self.planner.airlock_inside_xy
        if wp.zone_id == "AIRLOCK_INSIDE":
            yaw, exit_u = wp.yaw_rad, None
        else:
            yaw = math.copysign(math.pi / 2.0, wp.y - center[1])
            exit_u = abs(wp.y - center[1])
        self.current_zone_hint = wp.zone_id
        # 에어록 구간 실패는 순찰 전체 중단(ABORT)이라 문 안에 선 채로 끝납니다: 정지 · 취소가 아니면 한 번 더 시도합니다.
        for attempt in range(2):
            if self.pallet_runner.cross_airlock(center, yaw, goal_handle, exit_u):
                return True
            if (attempt or goal_handle.is_cancel_requested or self.safety.is_motion_blocked()[0]
                    or self._pending_retreat_reason or self._yield_timeout is not None):
                break
            self.get_logger().warn(f"[AIRLOCK] {wp.zone_id} 통과 주행 다시 시도")
        return False

    def _expected_spawn_xy(self) -> Tuple[float, float]:
        carter_cfg = self.facility_zones.get("robots", {}).get("patrol_carter", {})
        xy = carter_cfg.get("home_safe_xy") or carter_cfg.get("spawn_xyz") or self.planner.home_safe_xy
        return (float(xy[0]), float(xy[1]))

    def _evaluate_readiness(
        self, now_wall: Optional[float] = None, *, mission_active: bool = False
    ) -> Tuple[bool, bool]:
        now_t = time.monotonic() if now_wall is None else float(now_wall)
        use_sim_time_on = bool(self.get_parameter("use_sim_time").value)
        sim_clock_ns = int(self.get_clock().now().nanoseconds) if use_sim_time_on else 1
        scan_fresh = self._first_scan_received and self.safety.is_scan_fresh(now_t)
        return evaluate_sim_readiness(
            self._sim_readiness,
            wait_for_sim_ready=self.wait_for_sim_ready,
            use_sim_time=use_sim_time_on,
            sim_clock_ns=sim_clock_ns,
            nav_server_ready=bool(self.nav_client.server_is_ready()),
            scan_fresh=scan_fresh,
            mission_active=mission_active,
            clock_advancing=self._sim_clock.running if use_sim_time_on else None,
        )

    def _watch_sim_clock(self, now_wall: float, mission_active: bool) -> bool:
        """/clock 이 흐르는지 보고, 바뀐 때 할 일을 합니다. 센서 워치독이 "받은 적 없음" 을 고장으로 봐도 되는지 돌려줍니다.

        시뮬레이터가 안 떴거나 멈췄거나 꺼지면 센서가 함께 멈춥니다: 그것은 센서 고장이 아니므로 비상정지를 걸지 않고
        (래치 파일도 남지 않음) 순찰만 멈춥니다. 다시 띄우면 (시각이 뒤로 감) 로봇이 출발점에 있으므로 초기 위치부터 다시 맞춥니다.
        """
        if not bool(self.get_parameter("use_sim_time").value):
            return True
        event = self._sim_clock.update(int(self.get_clock().now().nanoseconds), now_wall)
        if event == "STOPPED":
            self._audit("SIM_CLOCK_STOPPED", self.current_zone_hint,
                        f"/clock 이 {self._sim_clock.stall_sec:.1f}s 넘게 멈춤 -> 센서 워치독 쉼 (비상정지 아님)")
            self.get_logger().warn(
                f"[NAVIGATOR] /clock 이 {self._sim_clock.stall_sec:.1f}s 넘게 멈춤: 시뮬레이터가 멈췄거나 꺼진 것으로 보고 "
                "센서 워치독을 쉽니다 (센서 고장 비상정지 아님)"
            )
        elif event == "RESTARTED":
            self._audit("SIM_RESTARTED", self.current_zone_hint, "/clock 이 뒤로 감 -> 순찰 취소, 센서 · 초기 위치 다시 맞춤")
            self.get_logger().warn("[NAVIGATOR] /clock 이 뒤로 감: 시뮬레이터를 다시 띄운 것으로 보고 순찰을 취소하고 초기 위치부터 다시 맞춥니다")
            if mission_active:
                self._cancel_current_mission()
            self._first_scan_received = False         # 다음 첫 스캔에 출발점 초기 위치를 다시 냄
            self._amcl_synced = False
            self._has_map_pose = False
            self._sim_readiness.scan_stream_ready = False
            self.safety.rearm_watchdogs(now_wall, forget=True)
        elif event in ("STARTED", "RESUMED"):
            self._sim_offline_cancelled = False
            self.safety.rearm_watchdogs(now_wall)      # 멈춘 동안의 공백을 센서 고장으로 세지 않음
            if event == "RESUMED":
                self._audit("SIM_CLOCK_RESUMED", self.current_zone_hint, "/clock 이 다시 흐름 -> 센서 워치독 다시 켬")
                self.get_logger().info("[NAVIGATOR] /clock 이 다시 흐름: 센서 워치독을 다시 켭니다")
        stopped_for = (now_wall - self._sim_clock.stopped_since) if self._sim_clock.stopped_since is not None else 0.0
        if (not self._sim_clock.running and mission_active and not self._sim_offline_cancelled
                and stopped_for > self.sim_offline_cancel_sec):
            self._sim_offline_cancelled = True
            self._audit("SIM_OFFLINE_CANCEL", self.current_zone_hint, f"/clock 이 {stopped_for:.0f}s 멈춤 -> 순찰 취소 (비상정지 아님)")
            self.get_logger().warn(f"[NAVIGATOR] /clock 이 {stopped_for:.0f}s 멈춰 진행 중인 순찰을 취소합니다 (비상정지 아님)")
            self._cancel_current_mission()
        # 흐르기 시작한 직후에는 LiDAR 첫 스캔이 아직 없을 수 있습니다: LiDAR 타임아웃만큼 흐른 뒤부터 "받은 적 없음" 을 고장으로 봄
        return self._sim_clock.running_for(now_wall) > self.safety.lidar_timeout_sec

    def _is_sim_and_nav2_ready(self, now_wall: Optional[float] = None) -> bool:
        sim_ready, _ = self._evaluate_readiness(now_wall)
        return sim_ready

    def _on_lidar_scan(self, msg: LaserScan) -> None:
        self.safety.heartbeat_scan(time.monotonic())
        if not self._first_scan_received:
            self._first_scan_received = True
            self._last_initialpose_t = time.monotonic()
            self._publish_initial_pose()
        if self.pallet_runner is not None:
            self.pallet_runner.on_scan(msg)

    def _publish_initial_pose(
        self,
        xy: Optional[Tuple[float, float]] = None,
        yaw_rad: float = 0.0,
    ) -> None:
        sx, sy = self._expected_spawn_xy() if xy is None else (float(xy[0]), float(xy[1]))
        qz, qw = _yaw_to_quat_zw(float(yaw_rad))
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = sx
        msg.pose.pose.position.y = sy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        cov = [0.0] * 36
        cov[0], cov[7], cov[35] = 0.05, 0.05, 0.05
        msg.pose.covariance = cov
        self._initial_pose_pub.publish(msg)

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        now_m = time.monotonic()
        if not self._amcl_synced:
            sx, sy = self._expected_spawn_xy()
            if math.hypot(x - sx, y - sy) > 0.6:
                if now_m - self._last_initialpose_t > 1.0:
                    self._last_initialpose_t = now_m
                    self._publish_initial_pose()
                return
            self._amcl_synced = True

        cov = msg.pose.covariance
        cov_xx = float(cov[0]) if len(cov) > 7 else 0.0
        cov_yy = float(cov[7]) if len(cov) > 7 else 0.0
        sim_xy = self.latest_dose_xy if (now_m - self._last_raw_dose_t) <= 3.0 else None
        unphysical_jump = (
            sim_xy is not None
            and math.hypot(x - sim_xy[0], y - sim_xy[1]) > 3.0
            and not self.safety.is_in_keepout_zone(sim_xy[0], sim_xy[1])
        )

        # 정차/대기 중 동적 장애물(지게차 근접 통과 등)로 LiDAR 가 가려져 AMCL 입자가 발산한 경우:
        # 발산된 가짜 좌표(x < 28.10 m)로 patrol_xy 를 오염시켜 거짓 KEEPOUT_VIOLATION 비상정지를 내지 않고,
        # 시뮬레이터 실측 좌표(sim_xy)로 AMCL 초기 자세를 재동기화합니다.
        if (cov_xx + cov_yy) > self.safety.amcl_max_cov_m2 or unphysical_jump:
            if (not self._robot_is_moving or self._active_mission is None) and sim_xy is not None and not self.safety.is_in_keepout_zone(sim_xy[0], sim_xy[1]):
                if (now_m - self._last_initialpose_t) > 2.0:
                    self._last_initialpose_t = now_m
                    self.get_logger().warn(
                        f"[AMCL] 정차 중 입자 발산 감지(cov={cov_xx + cov_yy:.2f}m^2, amcl=({x:.2f},{y:.2f}), "
                        f"sim=({sim_xy[0]:.2f},{sim_xy[1]:.2f})) -> 실측 위치로 AMCL 재동기화"
                    )
                    self._publish_initial_pose(sim_xy, self._last_valid_yaw)
                self.safety.heartbeat_amcl(now_m, 0.05, 0.05)
                return
            ev_cov = self.safety.heartbeat_amcl(now_m, max(cov_xx, self.safety.amcl_max_cov_m2), cov_yy)
            if ev_cov is not None:
                self._handle_safety_event(ev_cov)
            return

        self._has_map_pose = True
        self.patrol_xy = (x, y)
        self._last_valid_yaw = yaw
        if self.pallet_runner is not None:
            self.pallet_runner.on_amcl(msg)

        ev_cov = self.safety.heartbeat_amcl(now_m, cov_xx, cov_yy)
        if ev_cov is not None:
            self._handle_safety_event(ev_cov)
            return
        ev_keepout = self.safety.check_position_keepout(x, y)
        if ev_keepout is not None:
            self._handle_safety_event(ev_keepout)

    def _on_patrol_odom(self, msg: Odometry) -> None:
        if self.pallet_runner is not None:
            self.pallet_runner.on_odom(msg)
        if not self._has_map_pose and msg.header.frame_id == "map":
            self.patrol_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))
        vx = abs(float(msg.twist.twist.linear.x))
        wz = abs(float(msg.twist.twist.angular.z))
        if vx > 0.08 or wz > 0.12:
            if not self._robot_is_moving:
                self._moving_since_t = time.monotonic()
            self._robot_is_moving = True
        else:
            self._robot_is_moving = False
            self._moving_since_t = None

    def _on_battery_msg(self, msg: Float32) -> None:
        ev = self.safety.update_battery(battery_pct=float(msg.data))
        if ev is not None:
            self._handle_safety_event(ev)

    def _on_manual_override(self, msg: Bool) -> None:
        enabled = bool(msg.data)
        if enabled == self.manual_teleop_override:
            return
        self.manual_teleop_override = enabled
        self._cancel_active_nav_goal()
        self._publish_zero_cmd_vel()

    def _on_teleop_cmd_vel(self, msg: Twist) -> None:
        if not self.manual_teleop_override:
            return
        lin_x, ang_z = self.safety.clamp_remote_teleop_cmd(
            float(msg.linear.x),
            float(msg.angular.z),
            self.patrol_xy,
            manual_override_enabled=self.manual_teleop_override,
        )
        if self.safety.estop_latched:
            self._publish_zero_cmd_vel()
            return
        safe = Twist()
        safe.linear.x = lin_x
        safe.angular.z = ang_z
        self.cmd_vel_pub.publish(safe)

    # ------------------------------------------------------------------
    # Navigation & Mission Workers
    # ------------------------------------------------------------------
    def _sleep_cancelable(self, duration_sec: float, goal_handle: _MissionHandle) -> bool:
        if duration_sec <= 0.0:
            return True
        t_start = self._now_sec()
        wall_start = time.monotonic()
        while rclpy.ok() and not self._stop_event.is_set():
            blocked, _ = self.safety.is_motion_blocked()
            if goal_handle.is_cancel_requested or blocked or self._pending_retreat_reason is not None:
                return False
            if (self._now_sec() - t_start) >= duration_sec or (time.monotonic() - wall_start) >= max(
                duration_sec * 3.0, duration_sec + 5.0
            ):
                return True
            time.sleep(0.1)
        return False

    def _wait_out_forklift_yield(
        self,
        wp: PatrolWaypoint,
        goal_handle: _MissionHandle,
        *,
        allow_retreat_interrupt: bool,
        allow_yield_pulloff: bool,
        budget: Optional[Dict[str, float]] = None,
    ) -> bool:
        """지게차 양보 조건이 걸려 있으면 먼저 공유 통로 밖 안전 포켓으로 대피한 뒤 해제될 때까지 대기합니다.

        대기는 시뮬레이션 시계로 yield_max_wait_sec 까지입니다 (budget["spent"] 에 같은 웨이포인트에서 이미 기다린 시간을
        더해 셈). 넘으면 _yield_timeout 에 구역을 적고 False 를 돌려줍니다 (미션 루프가 그 구역을 보류하고 다음 구역으로)."""
        yld = self._eval_forklift_yield(next_wp=wp)
        if not yld.should_yield:
            return True
        if allow_yield_pulloff and not self.planner.is_in_safe_pocket(self.patrol_xy):
            pull_wp = self.planner.select_pulloff_point(self.patrol_xy, self.forklift_xy)
            if math.hypot(self.patrol_xy[0] - pull_wp.x, self.patrol_xy[1] - pull_wp.y) > 0.45:
                self.get_logger().info(
                    f"[YIELD] {wp.zone_id} 양보 대기 전 안전 대피 포켓({pull_wp.x:.2f}, {pull_wp.y:.2f}) 이동: {yld.reason}"
                )
                self._drive_to_waypoint(
                    pull_wp,
                    goal_handle,
                    allow_retreat_interrupt=allow_retreat_interrupt,
                    allow_yield_pulloff=False,
                )
        yield_logged = False
        spent_before = float((budget or {}).get("spent", 0.0))
        t_wait0 = self._now_sec()
        try:
            while rclpy.ok() and not self._stop_event.is_set():
                if (
                    goal_handle.is_cancel_requested
                    or self.safety.is_motion_blocked(allow_retreat_motion=False)[0]
                    or (allow_retreat_interrupt and self._pending_retreat_reason)
                ):
                    return False
                yld = self._eval_forklift_yield(next_wp=wp)
                if not yld.should_yield:
                    break
                if not yield_logged:
                    yield_logged = True
                    self.get_logger().info(f"[YIELD] {wp.zone_id} 진입 전 안전 구역에서 지게차 양보 대기: {yld.reason}")
                waited = spent_before + max(0.0, self._now_sec() - t_wait0)
                if waited > self.yield_max_wait_sec:
                    self._yield_timeout = {"zone_id": wp.zone_id, "reason": yld.reason, "waited_sec": round(waited, 1)}
                    self.get_logger().warn(
                        f"[YIELD] {wp.zone_id} 양보 대기 {waited:.0f} s 가 상한 {self.yield_max_wait_sec:.0f} s 를 넘음 ({yld.reason}) -> 구역 보류"
                    )
                    return False
                time.sleep(0.1)
        finally:
            if budget is not None:
                budget["spent"] = spent_before + max(0.0, self._now_sec() - t_wait0)
        if yield_logged:
            self.get_logger().info(f"[YIELD] 지게차 통과 확인 -> {wp.zone_id} 이동 재개")
        return True

    def _drive_to_waypoint(
        self,
        wp: PatrolWaypoint,
        goal_handle: _MissionHandle,
        allow_retreat_interrupt: bool = True,
        *,
        allow_yield_pulloff: bool = True,
    ) -> bool:
        allow_retreat_motion = not allow_retreat_interrupt
        if self.safety.is_in_keepout_zone(wp.x, wp.y):
            self._handle_safety_event(
                SafetyEvent(
                    "KEEPOUT_VIOLATION",
                    "HIGH",
                    f"Blocked command to keepout waypoint {wp.zone_id} ({wp.x:.2f}, {wp.y:.2f})",
                    requires_stop=True,
                ),
                zone_id=wp.zone_id,
            )
            return False
        if self.safety.is_motion_blocked(allow_retreat_motion=allow_retreat_motion)[0]:
            return False
        if not allow_retreat_motion and self._yield_timeout is not None:
            return False        # 양보 대기 상한을 넘은 구역: 미션 루프가 보류 처리할 때까지 그 구역의 다음 주행을 하지 않음
        yield_budget = self._zone_yield_budget(wp.zone_id)

        # 기동 직후 AMCL 초기 동기화(map -> odom) 완료 대기: 첫 목표(A1_REAR 등) 조기 실패 방지
        if self.wait_for_sim_ready and not self._amcl_synced:
            t_sync = time.monotonic()
            while not self._amcl_synced and (time.monotonic() - t_sync) < 6.0 and not self._stop_event.is_set():
                if goal_handle.is_cancel_requested or self.safety.is_motion_blocked(allow_retreat_motion=allow_retreat_motion)[0]:
                    return False
                time.sleep(0.1)

        self.current_zone_hint = wp.zone_id
        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Nav2 NavigateToPose server unavailable")
            return False

        for _pulloff_round in range(5):
            # 출발 전 지게차 우선 통행 양보 및 필요 시 안전 대피 포켓 이동
            if not allow_retreat_motion:
                if not self._wait_out_forklift_yield(
                    wp,
                    goal_handle,
                    allow_retreat_interrupt=allow_retreat_interrupt,
                    allow_yield_pulloff=allow_yield_pulloff,
                    budget=yield_budget,
                ):
                    return False

            nav_handle = None
            for _ in range(max(1, self.max_goal_reject_retries)):
                if (
                    goal_handle.is_cancel_requested
                    or self.safety.is_motion_blocked(allow_retreat_motion=allow_retreat_motion)[0]
                    or (allow_retreat_interrupt and self._pending_retreat_reason)
                ):
                    return False
                goal_msg = NavigateToPose.Goal()
                pose = PoseStamped()
                pose.header.frame_id = "map"
                pose.header.stamp = self.get_clock().now().to_msg()
                pose.pose.position.x = wp.x
                pose.pose.position.y = wp.y
                qz, qw = _yaw_to_quat_zw(wp.yaw_rad)
                pose.pose.orientation.z = qz
                pose.pose.orientation.w = qw
                goal_msg.pose = pose

                fut = self.nav_client.send_goal_async(goal_msg)
                t_send = time.monotonic()
                while not fut.done():
                    if goal_handle.is_cancel_requested or (time.monotonic() - t_send) > 10.0:
                        return False
                    time.sleep(0.05)
                cand = fut.result()
                if cand is not None and cand.accepted:
                    nav_handle = cand
                    break
                if not self._sleep_cancelable(1.0, goal_handle):
                    return False

            if nav_handle is None:
                return False
            with self._nav_handle_lock:
                self._active_nav_handle = nav_handle

            t_start_ros = self._now_sec()
            t_start_wall = time.monotonic()
            res_fut = nav_handle.get_result_async()
            interrupted_for_yield = False
            try:
                while not res_fut.done():
                    if goal_handle.is_cancel_requested or self.safety.is_motion_blocked(
                        allow_retreat_motion=allow_retreat_motion
                    )[0]:
                        nav_handle.cancel_goal_async()
                        return False
                    if allow_retreat_interrupt and self._pending_retreat_reason is not None:
                        nav_handle.cancel_goal_async()
                        return False
                    if allow_yield_pulloff and not allow_retreat_motion:
                        yld_mid = self._eval_forklift_yield(next_wp=wp)
                        both_safe = self.planner.is_in_safe_pocket(self.patrol_xy) and self.planner.is_in_safe_pocket((wp.x, wp.y))
                        if yld_mid.should_yield and not both_safe:
                            self.get_logger().info(
                                f"[YIELD] {wp.zone_id} 주행 중 지게차 접근 감지({yld_mid.reason}) -> 주행 일시 중단 및 안전 포켓 대피"
                            )
                            cancel_fut = nav_handle.cancel_goal_async()
                            t_c = time.monotonic()
                            while not cancel_fut.done() and (time.monotonic() - t_c) < 1.0:
                                time.sleep(0.05)
                            self._publish_zero_cmd_vel()
                            interrupted_for_yield = True
                            break
                    if (self._now_sec() - t_start_ros) > self.nav_timeout_sec or (
                        time.monotonic() - t_start_wall
                    ) > max(self.nav_timeout_sec * 2.5, 180.0):
                        nav_handle.cancel_goal_async()
                        return False
                    time.sleep(0.1)
                if not interrupted_for_yield:
                    nav_res = res_fut.result()
                    return nav_res is not None and nav_res.status == 4
            finally:
                with self._nav_handle_lock:
                    if self._active_nav_handle is nav_handle:
                        self._active_nav_handle = None

        return False

    def _execute_safe_retreat(self, reason: str, goal_handle: _MissionHandle) -> bool:
        target_name, (hx, hy) = self.safety.select_safe_retreat_target(self.patrol_xy)
        self._audit("SAFE_RETREAT_START", self.current_zone_hint, f"reason={reason} target={target_name}")
        lane = "QUARANTINE" if target_name == "Q_SAFE" else "CLEAN"
        rwp = PatrolWaypoint(target_name, hx, hy, 0.0, lane, is_transition=True)
        ok = self._drive_to_waypoint(rwp, goal_handle, allow_retreat_interrupt=False)
        self._audit("SAFE_RETREAT_END", target_name, f"reason={reason} ok={ok}")
        return ok

    def _yield_zone_key(self, zone_id: Optional[str]) -> Optional[str]:
        """웨이포인트 이름(Q2_EXIT_REAR 등)이 속한 보관 구역(A · B · Q1 · Q2). 전환 웨이포인트(에어록 등)는 None."""
        zid = str(zone_id or "")
        for z in self.planner.zone_waypoints:
            if zid == z or zid.startswith(z + "_"):
                return z
        return None

    def _zone_yield_budget(self, zone_id: Optional[str]) -> Dict[str, float]:
        """보관 구역이면 그 구역이 함께 쓰는 대기 누적, 아니면 이번 주행만의 새 누적."""
        key = self._yield_zone_key(zone_id)
        if key is None:
            return {"spent": 0.0}
        return self._yield_spent_by_zone.setdefault(key, {"spent": 0.0})

    def _evacuate_home_if_clean_locked(self, goal_handle: _MissionHandle) -> bool:
        """에어록 북쪽 출구(청정 레인 위)로 나왔는데 청정 레인이 지게차로 잠겨 있으면 HOME_SAFE 로 비켜 거기서 기다립니다.

        출구는 청정 차폐문 바로 옆이라 지게차가 드나드는 길입니다. 다음 구역 점검(직접 점검은 제자리에서 양보)으로
        넘어가기 전에 길에서 빠집니다. 대피했으면 True."""
        p = self.planner
        probe = PatrolWaypoint("CLEAN_LANE", p.cross_aisle_x + 3.0, p.clean_lane_y, 0.0, "CLEAN")
        yld = self._eval_forklift_yield(next_wp=probe)
        if not yld.should_yield:
            return False
        hx, hy = p.home_safe_xy
        self.get_logger().info(f"[YIELD] 에어록 북쪽 출구에서 청정 레인 잠금({yld.reason}) -> HOME_SAFE({hx:.2f}, {hy:.2f}) 에서 대기")
        self._audit("CROSSING_TO_HOME", "HOME_SAFE", yld.reason)
        pull = PatrolWaypoint("YIELD_PULLOFF", hx, hy, 0.0, "CLEAN", is_transition=True, patrol_only=True)
        return self._drive_to_waypoint(pull, goal_handle, allow_yield_pulloff=False)

    def _defer_after_yield_timeout(
        self,
        route: List[PatrolWaypoint],
        idx: int,
        zones_now: Optional[List[str]],
        deferred: List[str],
        defer_counts: Dict[str, int],
        skipped: List[str],
        include_rear: bool,
    ) -> Tuple[List[PatrolWaypoint], int]:
        """양보 대기 상한을 넘은 구역을 보류(또는 생략)하고, 남은 구역으로 경로를 현재 위치에서 다시 만듭니다.

        zones_now: 점검하던 구역 (None 이면 route[idx:] 에서 다음 보관 구역). route[idx:] 의 남은 구역 중 zones_now 를 빼고
        에어록 등 전환 웨이포인트는 build_route 가 현재 위치에 맞춰 다시 넣습니다."""
        info = self._yield_timeout or {}
        self._yield_timeout = None
        storage = set(self.planner.zone_waypoints)
        remaining: List[str] = []
        for w in route[idx:]:
            if w.is_transition or w.zone_id not in storage:
                continue
            if not remaining or remaining[-1] != w.zone_id:     # 뒤통로 점검 웨이포인트(같은 구역 이름) 중복 제거
                remaining.append(w.zone_id)
        targets = list(zones_now) if zones_now else remaining[:1]
        # 양보는 레인 단위로 걸리므로 같은 레인의 남은 구역도 함께 미룹니다 (Q1 을 미루고 곧바로 Q2 에서 또 기다리지 않게)
        blocked_lanes = {self.planner.zone_waypoints[z].lane for z in targets if z in self.planner.zone_waypoints}
        targets += [z for z in remaining if z not in targets and self.planner.zone_waypoints[z].lane in blocked_lanes]
        for z in targets:
            self._yield_spent_by_zone.pop(z, None)          # 다시 시도할 때는 상한을 새로 셈
            if z in remaining:
                remaining.remove(z)
            n = defer_counts.get(z, 0)
            why = f"{info.get('reason', 'FORKLIFT')} ({info.get('waited_sec', '?')} s)"
            if n < self.yield_max_deferrals:
                defer_counts[z] = n + 1
                if z not in deferred:
                    deferred.append(z)
                self.get_logger().warn(f"[YIELD] {z} 점검 보류: 지게차 양보 대기 상한 초과 {why} -> 다른 구역 먼저, 나중에 다시")
                self._audit("ZONE_DEFERRED", z, why)
                self._publish_patrol_alert("LANE_BLOCKED", z, "MEDIUM", f"{z} 점검 보류 (지게차 대기 상한 초과): {why}")
            else:
                if z not in skipped:
                    skipped.append(z)
                self.get_logger().warn(f"[YIELD] {z} 점검 생략: 다시 시도해도 지게차로 막힘 {why}")
                self._audit("ZONE_SKIPPED", z, why)
                self._publish_patrol_alert("LANE_BLOCKED", z, "HIGH", f"{z} 이번 순찰에서 점검 생략 (지게차로 계속 막힘): {why}")
        new_route = self.planner.build_route(remaining, self.patrol_xy, include_rear_aisle=include_rear) if remaining else []
        return new_route, 0

    def _execute_return_home_worker(self, handle: _MissionHandle) -> None:
        with self._mission_lock:
            self._active_mission = handle
            self._current_mission_id = handle.mission_id
            self._mission_state = "RUNNING"
            try:
                self.safety.fsm_state = "RETREATING"
                ok = self._execute_safe_retreat("MANAGER_RETURN_HOME", handle)
                self.safety.fsm_state = "IDLE"
                self._mission_state = "SUCCEEDED" if ok else "FAILED"
                self._publish_event(
                    "MISSION_DONE",
                    self.current_zone_hint,
                    summary=f"RETURN_HOME finished (ok={ok})",
                    mission_state=self._mission_state,
                    success=ok,
                )
            finally:
                self._active_mission = None

    def _execute_mission_worker(self, handle: _MissionHandle) -> None:
        with self._mission_lock:
            self._active_mission = handle
            self._current_mission_id = handle.mission_id
            self._mission_state = "RUNNING"
            t0 = time.monotonic()
            alerts_detected = 0
            detour_attempts = 0
            try:
                zones, viewpoint_filter = parse_patrol_targets(handle.target_zones, self.default_zones)
                laps = 1 if viewpoint_filter is not None else handle.laps
                route = self.planner.build_route(
                    zones * laps,
                    self.patrol_xy,
                    include_rear_aisle=self.pallet_runner is None,
                )
                self.safety.fsm_state = "PATROLLING"
                self._publish_event(
                    "MISSION_STARTED",
                    self.current_zone_hint,
                    summary=f"Patrol mission {handle.mission_id} started: zones={zones} filter={sorted(viewpoint_filter) if viewpoint_filter else 'ALL'}",
                    target_zones=zones,
                )
                self._audit("PATROL_START", self.current_zone_hint, f"mission={handle.mission_id} targets={zones}")

                self._yield_timeout = None
                self._yield_spent_by_zone = {}
                include_rear = self.pallet_runner is None
                deferred: List[str] = []            # 양보 대기 상한을 넘어 뒤로 미룬 구역 (남은 구역을 다 돈 뒤 다시)
                defer_counts: Dict[str, int] = {}
                skipped: List[str] = []             # 다시 시도해도 막혀 이번 순찰에서 생략한 구역
                idx = 0
                while True:
                    if idx >= len(route):
                        if (
                            deferred
                            and not handle.is_cancel_requested
                            and not self.safety.is_motion_blocked()[0]
                            and self._pending_retreat_reason is None
                        ):
                            retry, deferred = list(deferred), []
                            self.get_logger().info(f"[YIELD] 보류했던 구역 다시 점검: {retry}")
                            self._audit("ZONE_RETRY", self.current_zone_hint, f"zones={retry}")
                            route, idx = self.planner.build_route(retry, self.patrol_xy, include_rear_aisle=include_rear), 0
                            continue
                        break
                    wp = route[idx]
                    if self._yield_timeout is not None:
                        route, idx = self._defer_after_yield_timeout(
                            route, idx, None, deferred, defer_counts, skipped, include_rear
                        )
                        continue
                    if self._pending_retreat_reason is not None:
                        reason = self._pending_retreat_reason
                        self._pending_retreat_reason = None
                        self._execute_safe_retreat(reason, handle)
                        self.safety.fsm_state = "RETREAT_HOLD" if reason == "HIGH_DOSE_RETREAT" else "IDLE"
                        self._mission_state = "FAILED"
                        self._publish_event(
                            "MISSION_DONE", wp.zone_id, severity="HIGH", summary=reason, mission_state="FAILED", success=False
                        )
                        return

                    blk, blk_reason = self.safety.is_motion_blocked()
                    if blk:
                        self._mission_state = "FAILED"
                        self._publish_event(
                            "MISSION_DONE", wp.zone_id, severity="HIGH", summary=blk_reason, mission_state="FAILED", success=False
                        )
                        return

                    if handle.is_cancel_requested:
                        self.safety.fsm_state = "IDLE"
                        self._mission_state = "CANCELED"
                        self._publish_event(
                            "MISSION_DONE", wp.zone_id, summary="Patrol canceled by manager", mission_state="CANCELED", success=False
                        )
                        return

                    direct_inspect = False
                    if self.pallet_runner is not None and not wp.is_transition:
                        if wp.zone_id in ("A", "B"):
                            direct_inspect = any(
                                v.zone == wp.zone_id and (viewpoint_filter is None or v.vid in viewpoint_filter)
                                for v in self.pallet_runner.viewpoints
                            )
                        elif wp.zone_id in ("Q1", "Q2"):
                            manifest = getattr(self.pallet_runner, "manifest", None)
                            if manifest is not None:
                                direct_inspect = bool(manifest.occupied_slots((wp.zone_id,)))
                            else:
                                direct_inspect = bool(
                                    self.facility_zones.get("storage_zones", {}).get(wp.zone_id, {}).get("slots_xy")
                                )

                    if self.pallet_runner is not None and wp.zone_id in (
                        "AIRLOCK_INSIDE",
                        "AIRLOCK_SOUTH_EXIT",
                        "AIRLOCK_NORTH_EXIT",
                    ):
                        reached = self._cross_airlock(wp, handle)
                    elif direct_inspect:
                        reached = True
                    else:
                        reached = self._drive_to_waypoint(wp, handle)

                    if not reached:
                        if self.safety.is_motion_blocked()[0] or self._pending_retreat_reason or handle.is_cancel_requested:
                            continue
                        if self._yield_timeout is not None:     # 지게차 양보 대기 상한: 이 구역을 보류하고 다음 구역으로
                            route, idx = self._defer_after_yield_timeout(
                                route, idx, None, deferred, defer_counts, skipped, include_rear
                            )
                            continue
                        alerts_detected += 1
                        detour_attempts += 1
                        self._publish_patrol_alert(
                            "LANE_BLOCKED",
                            wp.zone_id,
                            "HIGH",
                            f"Unable to reach {wp.zone_id} ({wp.x:.2f}, {wp.y:.2f})",
                        )
                        detour = self.planner.plan_detour_on_block(wp, route[idx + 1 :], self.patrol_xy)
                        repeated = bool(detour.detour_waypoints) and detour.detour_waypoints[0].zone_id == wp.zone_id
                        if (
                            detour.action == "ABORT"
                            or handle.stop_on_alert
                            or detour_attempts > self.max_detour_attempts
                            or repeated
                        ):
                            self.safety.fsm_state = "IDLE"
                            self._mission_state = "FAILED"
                            self._publish_event(
                                "MISSION_DONE", wp.zone_id, severity="HIGH", summary="PATH_BLOCKED", mission_state="FAILED", success=False
                            )
                            return
                        route = route[: idx + 1] + detour.detour_waypoints
                        idx += 1
                        continue

                    if direct_inspect:
                        self._audit("INSPECTION_DELEGATED", wp.zone_id)
                        self._publish_event("INSPECTION_DELEGATED", wp.zone_id, summary=f"Direct inspection {wp.zone_id}")
                    else:
                        self._audit("WAYPOINT_REACHED", wp.zone_id)
                        self._publish_event("WAYPOINT_REACHED", wp.zone_id, summary=f"Reached {wp.zone_id}")

                    # 에어록 이중문 핸드셰이크: 문 상태를 확인하지 못하면 다음 구간으로 가지 않습니다
                    if self.planner.has_patrol_airlock and wp.zone_id.startswith("AIRLOCK_"):
                        why = self._airlock_handshake(wp, handle)
                        if why:
                            if handle.is_cancel_requested or self.safety.is_motion_blocked()[0]:
                                continue
                            self._cancel_active_nav_goal()
                            self._publish_zero_cmd_vel()
                            self.safety.fsm_state = "IDLE"
                            self._audit("AIRLOCK_FAULT", wp.zone_id, why)
                            self._publish_patrol_alert("LANE_BLOCKED", wp.zone_id, "HIGH", f"에어록 정지: {why}")
                            self._mission_state = "FAILED"
                            self._publish_event(
                                "MISSION_DONE", wp.zone_id, severity="HIGH",
                                summary=f"AIRLOCK_DOOR_UNCONFIRMED: {why}", mission_state="FAILED", success=False,
                            )
                            return
                        if wp.zone_id == "AIRLOCK_NORTH_EXIT":
                            self._evacuate_home_if_clean_locked(handle)

                    # 보관 구역 점검 (/patrol/inspector 위임)
                    if not wp.is_transition and wp.zone_id in ("A", "B") and self.pallet_runner is not None:
                        batch_zones = [wp.zone_id]
                        if self.pallet_runner._single_row():
                            while (
                                idx + 1 < len(route)
                                and not route[idx + 1].is_transition
                                and route[idx + 1].zone_id in ("A", "B")
                                and route[idx + 1].zone_id not in batch_zones
                            ):
                                idx += 1
                                batch_zones.append(route[idx].zone_id)
                        alerts_detected += self.pallet_runner.inspect_zones(
                            batch_zones, handle, viewpoint_filter=viewpoint_filter
                        )
                        if self._yield_timeout is not None:     # 점검 도중 양보 대기 상한: 이 구역들을 보류
                            route, idx = self._defer_after_yield_timeout(
                                route, idx + 1, batch_zones, deferred, defer_counts, skipped, include_rear
                            )
                            continue
                    elif not wp.is_transition and wp.zone_id in ("Q1", "Q2") and self.pallet_runner is not None:
                        alerts_detected += self.pallet_runner.inspect_quarantine_zone(wp.zone_id, handle)
                        if self._yield_timeout is not None:
                            route, idx = self._defer_after_yield_timeout(
                                route, idx + 1, [wp.zone_id], deferred, defer_counts, skipped, include_rear
                            )
                            continue

                    if not wp.is_transition and self.bay_dwell_sec > 0.0:
                        if not self._sleep_cancelable(self.bay_dwell_sec, handle):
                            continue

                    dose_eval = self.planner.check_dose_spike(wp.zone_id, self.safety.latest_dose_msvh)
                    if dose_eval.triggered:
                        alerts_detected += 1
                        self._publish_patrol_alert("DOSE_SPIKE", wp.zone_id, dose_eval.severity, dose_eval.summary)
                        if handle.stop_on_alert:
                            break
                    idx += 1

                # 순찰 루프 완료 후 Q1 등 지게차 주행 통로에 멈춰 길을 막지 않도록(격리 구역이면 3단계 제염 에어록 경유) HOME_SAFE 로 귀환
                if (
                    viewpoint_filter is None
                    and not handle.is_cancel_requested
                    and not self.safety.is_motion_blocked()[0]
                    and self._pending_retreat_reason is None
                ):
                    return_wps = self.planner.build_return_home_route(self.patrol_xy)
                    return_failed = False
                    for rwp in return_wps:
                        if handle.is_cancel_requested or self.safety.is_motion_blocked()[0] or self._pending_retreat_reason is not None:
                            return_failed = True
                            break
                        if self.pallet_runner is not None and rwp.zone_id in (
                            "AIRLOCK_INSIDE",
                            "AIRLOCK_SOUTH_EXIT",
                            "AIRLOCK_NORTH_EXIT",
                        ):
                            ok_r = self._cross_airlock(rwp, handle)
                        else:
                            ok_r = self._drive_to_waypoint(rwp, handle)
                        if not ok_r:
                            return_failed = True
                            break
                        if self.planner.has_patrol_airlock and rwp.zone_id.startswith("AIRLOCK_"):
                            why_r = self._airlock_handshake(rwp, handle)
                            if why_r:
                                self.get_logger().warn(f"[RETURN_HOME] 에어록 귀환 대기/실패({why_r}) -> 안전 포켓 주차로 대체")
                                return_failed = True
                                break
                    if return_failed and not self.planner.is_in_safe_pocket(self.patrol_xy):
                        fallback_wp = self.planner.select_pulloff_point(self.patrol_xy, self.forklift_xy)
                        self._drive_to_waypoint(fallback_wp, handle, allow_yield_pulloff=False)

                self.safety.fsm_state = "IDLE"
                self._mission_state = "SUCCEEDED"
                elapsed = round(time.monotonic() - t0, 2)
                if skipped:
                    self._audit("ZONES_SKIPPED", "COMPLETE", f"mission={handle.mission_id} zones={skipped}")
                self._audit("PATROL_SUCCEEDED", "COMPLETE", f"mission={handle.mission_id} elapsed={elapsed}s")
                self._publish_event(
                    "MISSION_DONE",
                    "COMPLETE",
                    summary=f"Mission {handle.mission_id} succeeded in {elapsed:.1f}s (alerts={alerts_detected})",
                    mission_state="SUCCEEDED",
                    success=True,
                    alerts_detected=alerts_detected,
                    elapsed_sec=elapsed,
                    skipped_zones=list(skipped),
                )
            finally:
                self._yield_timeout = None
                self._active_mission = None

    def _watchdog_and_status_worker(self) -> None:
        while rclpy.ok() and not self._stop_event.is_set():
            now_wall = time.monotonic()
            mission_active = self._active_mission is not None or self._mission_lock.locked()
            scan_grace_over = self._watch_sim_clock(now_wall, mission_active)
            sim_ready, require_sensors = self._evaluate_readiness(now_wall, mission_active=mission_active)
            if sim_ready and self.wait_for_sim_ready and not self._sim_ready_logged:
                self._sim_ready_logged = True
                self.get_logger().info("[NAVIGATOR] Isaac Sim LiDAR 스캔 및 Nav2 액션 서버 준비 완료 -> READY 전환")

            amcl_should_update = (
                self._robot_is_moving
                and self._moving_since_t is not None
                and (now_wall - self._moving_since_t) > self.safety.amcl_timeout_sec
            )
            for ev in self.safety.check_watchdogs(
                now_wall,
                require_sensors=require_sensors,
                check_amcl_timeout=amcl_should_update,
                require_scan_received=mission_active and scan_grace_over,
            ):
                self._handle_safety_event(ev)

            limit = self.safety.compute_zone_speed_limit(self.patrol_xy[0], self.patrol_xy[1])
            self._publish_speed_limit_if_changed(limit)

            if self.safety.fsm_state == "PATROLLING":
                bat_ev = self.safety.update_battery(drain_delta=0.005)
                if bat_ev is not None:
                    self._handle_safety_event(bat_ev)

            dev_state, dev_reason = self.safety.compute_device_state(
                manual_override=self.manual_teleop_override,
                mission_active=mission_active,
                sim_ready=sim_ready,
            )
            status_payload = {
                "device_id": "navigator",
                "state": dev_state,
                "reason": dev_reason,
                "fsm_state": self.safety.fsm_state,
                "mission_id": self._current_mission_id,
                "mission_state": self._mission_state,
                "active_zone": self.current_zone_hint,
                "manifest_source": self._manifest_source,
                "position_xy": [round(self.patrol_xy[0], 3), round(self.patrol_xy[1], 3)],
                "in_keepout": bool(self.safety.in_keepout or self.safety.is_in_keepout_zone(self.patrol_xy[0], self.patrol_xy[1])),
                "battery_pct": round(self.safety.battery_pct, 1),
                "dose_msvh": round(self.safety.latest_dose_msvh, 5),
                "upper_dose_msvh": (
                    round(float(self.latest_upper_dose_msvh), 5) if self.latest_upper_dose_msvh is not None else None
                ),
                "cumulative_msv": round(self.safety.cumulative_msv, 6),
                "estop_latched": self.safety.estop_latched,
                "lidar_ok": self.safety.lidar_ok,
                "amcl_ok": self.safety.amcl_ok,
                "dosimeter_ok": self.safety.dosimeter_ok,
            }
            try:
                self.nav_status_pub.publish(String(data=json.dumps(status_payload, ensure_ascii=False)))
            except Exception:
                if self._stop_event.is_set() or not rclpy.ok():
                    break
            if self._stop_event.wait(self.status_period_sec):
                break


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PatrolNavigatorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
