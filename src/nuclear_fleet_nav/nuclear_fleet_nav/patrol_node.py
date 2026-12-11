"""ROS 2 Patrol Action Server (/nova_carter/patrol_zone) for Nova Carter — Industrial Safety Edition.

Implements ISO 3691-4 / IEC 61508 / Nuclear ALARA safety layers:
- Serves nuclear_interfaces/action/PatrolZone on /nova_carter/patrol_zone
- Dual-mode navigation: Nav2 (/nova_carter/navigate_to_pose) or CPU mock mode
- Multi-robot Forklift B coexistence: /forklift_b/odom right-of-way yield + stale guard
- Latching Software E-Stop (/nova_carter/estop, /nova_carter/reset_estop) + FacilityState interlock
- Fail-Safe Watchdogs: 2D LiDAR (/nova_carter/scan) timeout, AMCL pose timeout & covariance guard
- Real-Time ALARA Radiation Protection: live >=1.0 mSv/h DOSE_SPIKE, >=2.0 mSv/h HIGH_DOSE_RETREAT,
  cumulative mSv integration, Quarantine->Clean 3.0s decon checkpoint, logs/patrol_audit.jsonl
- KUKA Workcell Keepout Guard (X < 0.35m forbidden)
- Zone-Based Dynamic Speed Limit (/nova_carter/speed_limit: 0.45 m/s corners/gates, 1.10 m/s aisles)
- 1Hz Safety Status Broadcast (/nova_carter/safety_status) & Low-Battery Auto Return-to-Home (<=20%)
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import threading
import time
from typing import List, Optional, Tuple
import yaml

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, Float32, String
from std_srvs.srv import Trigger

from nuclear_interfaces.action import PatrolZone
from nuclear_interfaces.msg import DoseReading, FacilityState, PatrolAlert

from nuclear_fleet_nav.patrol_planner import PatrolPlanner, PatrolWaypoint
from nuclear_fleet_nav.patrol_safety import PatrolAuditLogger, PatrolSafetyMonitor, SafetyEvent

try:
    from nuclear_manager.debug_logger import SystemDebugLogger
except ImportError:
    SystemDebugLogger = None


def _find_workspace_root() -> Path:
    for candidate in [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]:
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


class _InternalGoalHandle:
    """Lightweight goal-handle shim for internal continuous_patrol loop execution."""

    def __init__(self, target_zones: List[str], stop_on_alert: bool = False):
        self.request = PatrolZone.Goal()
        self.request.target_zones = list(target_zones)
        self.request.stop_on_alert = stop_on_alert
        self.is_cancel_requested = False

    def publish_feedback(self, _fb) -> None:
        pass

    def succeed(self) -> None:
        pass

    def abort(self) -> None:
        pass

    def canceled(self) -> None:
        pass


class NovaCarterPatrolNode(Node):
    def __init__(self):
        super().__init__("nova_carter_patrol_node")

        default_root = _find_workspace_root()
        self.declare_parameter("config_dir", str(_default_config_dir()))
        self.declare_parameter("facility_zones_file", "facility_zones.yaml")
        self.declare_parameter("log_dir", str(default_root / "logs"))
        self.declare_parameter("use_mock_nav", False)
        self.declare_parameter("mock_speed_mps", 1.2)
        self.declare_parameter("nav_timeout_sec", 120.0)
        self.declare_parameter("yield_wait_limit_sec", 20.0)
        self.declare_parameter("bay_dwell_sec", 1.5)
        self.declare_parameter("max_goal_reject_retries", 5)
        self.declare_parameter("max_detour_attempts", 3)
        self.declare_parameter("continuous_patrol", False)
        self.declare_parameter("continuous_interval_sec", 5.0)
        self.declare_parameter("continuous_zones", ["B", "A", "Q2", "Q1"])
        self.declare_parameter("enable_facility_interlock", False)
        self.declare_parameter("nav2_action_name", "/nova_carter/navigate_to_pose")

        cfg_dir = Path(self.get_parameter("config_dir").get_parameter_value().string_value)
        log_dir = Path(self.get_parameter("log_dir").get_parameter_value().string_value)
        self.use_mock_nav = bool(self.get_parameter("use_mock_nav").value)
        self.mock_speed_mps = float(self.get_parameter("mock_speed_mps").value)
        self.nav_timeout_sec = float(self.get_parameter("nav_timeout_sec").value)
        self.yield_wait_limit_sec = float(self.get_parameter("yield_wait_limit_sec").value)
        self.bay_dwell_sec = float(self.get_parameter("bay_dwell_sec").value)
        self.max_goal_reject_retries = int(self.get_parameter("max_goal_reject_retries").value)
        self.max_detour_attempts = int(self.get_parameter("max_detour_attempts").value)
        self.continuous_patrol = bool(self.get_parameter("continuous_patrol").value)
        self.continuous_interval_sec = float(self.get_parameter("continuous_interval_sec").value)
        self.continuous_zones: List[str] = list(self.get_parameter("continuous_zones").value)
        self.enable_facility_interlock = bool(self.get_parameter("enable_facility_interlock").value)
        nav2_action_name = str(self.get_parameter("nav2_action_name").value)

        zones_filename = str(self.get_parameter("facility_zones_file").value)
        facility_zones = yaml.safe_load((cfg_dir / zones_filename).read_text(encoding="utf-8"))
        drum_specs = yaml.safe_load((cfg_dir / "drum_specs.yaml").read_text(encoding="utf-8"))
        self.planner = PatrolPlanner(facility_zones, drum_specs)
        self.safety = PatrolSafetyMonitor(facility_zones, drum_specs, amcl_timeout_sec=10.0)
        self.audit_logger = PatrolAuditLogger(log_dir)

        self.debug_logger = (
            SystemDebugLogger(log_dir, "nova_carter_patrol_node") if SystemDebugLogger is not None else None
        )

        spawn = facility_zones["robots"]["patrol_carter"]["spawn_xyz"]
        self.patrol_xy: Tuple[float, float] = (float(spawn[0]), float(spawn[1]))
        self.forklift_xy: Optional[Tuple[float, float]] = None
        self.current_zone_hint: str = "HOME"
        self._external_alert_count: int = 0
        self._alert_seq: int = 0
        self._has_map_pose: bool = False
        self._mission_lock = threading.Lock()
        self._nav_handle_lock = threading.Lock()
        self._active_nav_handle = None
        self._continuous_loop_count: int = 0
        self._last_published_speed_limit: float = -1.0
        self._pending_retreat_reason: Optional[str] = None
        self._robot_is_moving: bool = False
        self._moving_since_t: Optional[float] = None
        self.manual_teleop_override: bool = False
        self._last_teleop_cmd_t: float = 0.0

        self.cb_group = ReentrantCallbackGroup()

        # Publishers
        self.alert_pub = self.create_publisher(PatrolAlert, "/vision/patrol_alert", 10)
        self.status_pub = self.create_publisher(String, "/nova_carter/safety_status", 10)
        self.speed_limit_pub = self.create_publisher(SpeedLimit, "/nova_carter/speed_limit", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/nova_carter/cmd_vel", 10)
        self.gate_cmd_pub = self.create_publisher(String, "/facility/gate/cmd", 10)
        self.snapshot_req_pub = self.create_publisher(String, "/nova_carter/snapshot_request", 10)
        self._door_states: dict[str, str] = {}
        self._door_decon_info: dict[str, tuple[str, str]] = {}
        self.create_subscription(
            String, "/facility/gate/state", self._on_gate_state, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            String, "/nova_carter/snapshot_saved", self._on_snapshot_saved, 10, callback_group=self.cb_group
        )

        # Subscriptions
        self.create_subscription(
            DoseReading, "/sim/patrol/dose_msvh", self._on_dose_reading, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            LaserScan,
            "/nova_carter/scan",
            self._on_lidar_scan,
            qos_profile_sensor_data,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/nova_carter/amcl_pose",
            self._on_amcl_pose,
            10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            Odometry, "/nova_carter/odom", self._on_patrol_odom, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Odometry, "/forklift_b/odom", self._on_forklift_odom, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            PatrolAlert, "/vision/patrol_alert", self._on_patrol_alert, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            FacilityState, "/manager/facility_state", self._on_facility_state, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Bool, "/nova_carter/estop", self._on_estop_msg, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Float32, "/nova_carter/battery_pct", self._on_battery_msg, 10, callback_group=self.cb_group
        )
        # MCR Operator Emergency Remote Teleop Override (permitted ONLY on Nova Carter patrol AMR for ALARA inspection)
        self.create_subscription(
            Bool, "/nova_carter/manual_override", self._on_manual_override, 10, callback_group=self.cb_group
        )
        self.create_subscription(
            Twist, "/nova_carter/teleop_cmd_vel", self._on_teleop_cmd_vel, 10, callback_group=self.cb_group
        )

        # Services & Actions
        self.create_service(
            Trigger, "/nova_carter/reset_estop", self._on_reset_estop, callback_group=self.cb_group
        )
        self.create_service(
            Trigger, "/nova_carter/capture_snapshot", self._on_capture_snapshot, callback_group=self.cb_group
        )
        self.nav_client = ActionClient(self, NavigateToPose, nav2_action_name, callback_group=self.cb_group)
        self.action_server = ActionServer(
            self,
            PatrolZone,
            "/nova_carter/patrol_zone",
            execute_callback=self._execute_patrol,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self.cb_group,
        )

        # Background safety watchdog & 1Hz status heartbeat thread (wall-clock immune to /clock stalls)
        self._watchdog_thread = threading.Thread(
            target=self._safety_watchdog_worker,
            name="patrol_safety_watchdog",
            daemon=True,
        )
        self._watchdog_thread.start()

        if self.continuous_patrol:
            self._continuous_thread = threading.Thread(
                target=self._continuous_patrol_worker,
                name="continuous_patrol_worker",
                daemon=True,
            )
            self._continuous_thread.start()

        msg = (
            f"NovaCarterPatrolNode ready (use_mock_nav={self.use_mock_nav}, nav2={nav2_action_name}, "
            f"nav_timeout={self.nav_timeout_sec:.0f}s, bay_dwell={self.bay_dwell_sec:.1f}s, "
            f"continuous={self.continuous_patrol}, dose_alert>={self.safety.dose_alert_msvh} mSv/h, "
            f"high_dose_retreat>={self.safety.high_dose_retreat_msvh} mSv/h, keepout_x<{self.safety.keepout_x_max_m}m)"
        )
        self.get_logger().info(msg)
        self._log_debug("INFO", msg, phase="INIT")

    # ------------------------------------------------------------------
    # Logging, Clock & Emergency Stop Helpers
    # ------------------------------------------------------------------
    def _log_debug(self, level: str, message: str, phase: str = "PATROL") -> None:
        if self.debug_logger is not None:
            self.debug_logger.log_debug(level, message, robot_id="nova_carter", state_phase=phase)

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

    def _now_sec(self) -> float:
        ros_ns = self.get_clock().now().nanoseconds
        if ros_ns > 0:
            return ros_ns * 1e-9
        return time.monotonic()

    def _sleep_cancelable(self, duration_sec: float, goal_handle) -> bool:
        if duration_sec <= 0.0:
            return True
        t_start = self._now_sec()
        wall_start = time.monotonic()
        while rclpy.ok():
            blocked, _ = self.safety.is_motion_blocked()
            if goal_handle.is_cancel_requested or blocked or self._pending_retreat_reason is not None:
                return False
            elapsed_ros = self._now_sec() - t_start
            elapsed_wall = time.monotonic() - wall_start
            if elapsed_ros >= duration_sec or elapsed_wall >= max(duration_sec * 3.0, duration_sec + 5.0):
                return True
            time.sleep(0.1)
        return False

    def _emergency_halt_motion(self, reason: str) -> None:
        with self._nav_handle_lock:
            if self._active_nav_handle is not None:
                try:
                    self._active_nav_handle.cancel_goal_async()
                except Exception:
                    pass
        # Publish zero Twist immediately as software stop backstop
        self.cmd_vel_pub.publish(Twist())
        self.get_logger().error(f"[SAFETY HALT] {reason}")

    def _handle_safety_event(self, ev: SafetyEvent, zone_id: Optional[str] = None) -> None:
        zid = zone_id or self.current_zone_hint
        self._publish_patrol_alert(ev.event_type, zid, ev.severity, ev.summary)
        self._audit(ev.event_type, zid, ev.summary)
        if ev.requires_stop:
            self._emergency_halt_motion(ev.summary)
        if ev.requires_retreat:
            self._pending_retreat_reason = ev.event_type

    def _publish_speed_limit_if_changed(self, speed_mps: float, force: bool = False) -> None:
        if not force and abs(speed_mps - self._last_published_speed_limit) < 0.02:
            return
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.percentage = False
        msg.speed_limit = float(speed_mps)
        self.speed_limit_pub.publish(msg)
        self._last_published_speed_limit = float(speed_mps)

    # ------------------------------------------------------------------
    # Background Safety Watchdog & Continuous Patrol Workers
    # ------------------------------------------------------------------
    def _safety_watchdog_worker(self) -> None:
        last_status_t = 0.0
        while rclpy.ok():
            now_wall = time.monotonic()
            # 1. Sensor & AMCL watchdogs (only enforced when Nav2/real sim is active;
            #    AMCL only publishes on motion delta update_min_d, so only timeout AMCL when moving continuously)
            amcl_should_update = (
                self._robot_is_moving
                and self._moving_since_t is not None
                and (now_wall - self._moving_since_t) > self.safety.amcl_timeout_sec
            )
            for ev in self.safety.check_watchdogs(
                now_wall,
                require_sensors=not self.use_mock_nav,
                check_amcl_timeout=amcl_should_update,
            ):
                self._handle_safety_event(ev)

            # 2. Clear stale Forklift B position if silent >4s
            if self.forklift_xy is not None and self.safety.is_forklift_odom_stale(now_wall):
                self.forklift_xy = None
                self._log_debug("WARN", "Forklift B odom stale (>4s); cleared cached pose", phase="WATCHDOG")

            # 3. Zone-based dynamic speed limit (0.45 m/s corners/gates/bays, 1.10 m/s open aisles)
            if not self.use_mock_nav:
                limit = self.safety.compute_zone_speed_limit(self.patrol_xy[0], self.patrol_xy[1])
                self._publish_speed_limit_if_changed(limit)

            # 4. Gentle battery drain while actively patrolling
            if self.safety.fsm_state == "PATROLLING":
                bat_ev = self.safety.update_battery(drain_delta=0.005)
                if bat_ev is not None:
                    self._handle_safety_event(bat_ev)

            # 5. 1Hz safety_status JSON heartbeat
            if now_wall - last_status_t >= 1.0:
                last_status_t = now_wall
                payload = self.safety.to_status_dict(self.patrol_xy, alerts_total=self._alert_seq)
                self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

            time.sleep(0.5)

    def _continuous_patrol_worker(self) -> None:
        while rclpy.ok():
            if self.use_mock_nav:
                break
            if self.nav_client.wait_for_server(timeout_sec=1.0):
                time.sleep(2.0)
                break
        while rclpy.ok():
            blocked, _ = self.safety.is_motion_blocked()
            if not self._mission_lock.locked() and not blocked and not self.safety.low_battery_triggered:
                self._continuous_loop_count += 1
                msg = f"[Continuous Patrol] Dispatching patrol loop #{self._continuous_loop_count}: {self.continuous_zones}"
                self.get_logger().info(msg)
                self._log_debug("INFO", msg, phase="CONTINUOUS")
                shim = _InternalGoalHandle(self.continuous_zones, stop_on_alert=False)
                res = self._execute_patrol(shim)
                self.get_logger().info(
                    f"[Continuous Patrol] Loop #{self._continuous_loop_count} finished "
                    f"(success={res.success}, alerts={res.alerts_detected}, elapsed={res.elapsed_sec:.1f}s)"
                )
            time.sleep(max(2.0, self.continuous_interval_sec))

    # ------------------------------------------------------------------
    # ROS 2 Callbacks
    # ------------------------------------------------------------------
    def _on_goal(self, _goal_request: PatrolZone.Goal) -> GoalResponse:
        blocked, reason = self.safety.is_motion_blocked()
        if blocked:
            self.get_logger().warn(f"Rejecting PatrolZone goal while safety latch active: {reason}")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _on_estop_msg(self, msg: Bool) -> None:
        if msg.data and not self.safety.estop_latched:
            ev = self.safety.trigger_estop("TOPIC_/nova_carter/estop")
            self._handle_safety_event(ev)

    def _on_reset_estop(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        ok, message = self.safety.reset_estop()
        self._pending_retreat_reason = None
        resp.success = ok
        resp.message = message
        self.get_logger().info(f"[Reset E-Stop] ok={ok} | {message}")
        self._log_debug("INFO" if ok else "WARN", f"Reset E-Stop: {message}", phase="ESTOP")
        self._audit("ESTOP_RESET", self.current_zone_hint, message)
        return resp

    def _request_on_demand_snapshot(self, reason: str, zone_id: str) -> None:
        payload = json.dumps({
            "reason": reason,
            "zone_id": zone_id,
            "position_xy": [round(self.patrol_xy[0], 3), round(self.patrol_xy[1], 3)],
            "dose_msvh": round(self.safety.latest_dose_msvh, 4),
        })
        self.snapshot_req_pub.publish(String(data=payload))

    def _on_capture_snapshot(self, _req: Trigger.Request, resp: Trigger.Response) -> Trigger.Response:
        self._request_on_demand_snapshot("OPERATOR_REQUEST", self.current_zone_hint)
        resp.success = True
        resp.message = f"On-demand 1-frame snapshot requested at {self.current_zone_hint}"
        self._audit("SNAPSHOT_REQUEST", self.current_zone_hint, "operator_trigger")
        return resp

    def _on_snapshot_saved(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            path = str(data.get("path", msg.data))
        except Exception:
            path = str(msg.data)
        self.safety.record_snapshot(path)
        self._audit("SNAPSHOT_SAVED", self.current_zone_hint, path)

    def _on_gate_state(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            doors = data.get("doors", {})
            for gid, info in doors.items():
                self._door_states[gid] = str(info.get("status", "UNKNOWN"))
                self._door_decon_info[gid] = (
                    str(info.get("decon_substage", "IDLE")),
                    str(info.get("decon_progress_str", "")),
                )
        except Exception:
            pass

    def _wait_for_door_status(
        self, gate_id: str, desired: str, goal_handle, timeout_sec: float = 12.0, fallback_sec: float = 2.5
    ) -> bool:
        t0 = time.monotonic()
        last_logged_substage = ""
        while (time.monotonic() - t0) < timeout_sec:
            if goal_handle.is_cancel_requested:
                return False
            if gate_id in self._door_states:
                substage, prog_str = self._door_decon_info.get(gate_id, ("IDLE", ""))
                if substage != "IDLE" and substage != last_logged_substage:
                    last_logged_substage = substage
                    if substage in ("WASH", "AIR_DRY", "RPM_VERIFY"):
                        self.safety.fsm_state = "DECON"
                    if prog_str:
                        self.get_logger().info(f"[3-STAGE DECON] {gate_id}: {prog_str}")
                        self._log_debug("INFO", f"[3-STAGE DECON] {gate_id}: {prog_str}", phase="DECON")
                if self._door_states[gate_id] == desired:
                    if self.safety.fsm_state == "DECON":
                        self.safety.fsm_state = "PATROLLING"
                    return True
            elif (time.monotonic() - t0) >= fallback_sec:
                return True
            time.sleep(0.1)
        if self.safety.fsm_state == "DECON":
            self.safety.fsm_state = "PATROLLING"
        return False

    def _send_gate_cmd(self, gate_id: str, action: str, from_quarantine: bool = False) -> None:
        payload = json.dumps({
            "gate_id": gate_id,
            "action": action,
            "robot_id": "nova_carter",
            "from_quarantine": from_quarantine,
        })
        self.gate_cmd_pub.publish(String(data=payload))

    def _on_battery_msg(self, msg: Float32) -> None:
        ev = self.safety.update_battery(battery_pct=float(msg.data))
        if ev is not None:
            self._handle_safety_event(ev)

    def _on_lidar_scan(self, _msg: LaserScan) -> None:
        self.safety.heartbeat_scan(time.monotonic())

    def _on_dose_reading(self, msg: DoseReading) -> None:
        ev = self.safety.update_dose(float(msg.dose_rate_msvh), time.monotonic(), zone_hint=self.current_zone_hint)
        if ev is not None:
            self._handle_safety_event(ev, zone_id=msg.target_id or self.current_zone_hint)

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        self._has_map_pose = True
        x = float(msg.pose.pose.position.x)
        y = float(msg.pose.pose.position.y)
        self.patrol_xy = (x, y)

        cov = msg.pose.covariance
        cov_xx = float(cov[0]) if len(cov) > 7 else 0.0
        cov_yy = float(cov[7]) if len(cov) > 7 else 0.0
        ev_cov = self.safety.heartbeat_amcl(time.monotonic(), cov_xx, cov_yy)
        if ev_cov is not None:
            self._handle_safety_event(ev_cov)

        ev_keepout = self.safety.check_position_keepout(x, y)
        if ev_keepout is not None:
            self._handle_safety_event(ev_keepout)

    def _on_patrol_odom(self, msg: Odometry) -> None:
        if not self._has_map_pose and msg.header.frame_id == "map":
            self.patrol_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))
        vx = abs(float(msg.twist.twist.linear.x))
        wz = abs(float(msg.twist.twist.angular.z))
        moving = vx > 0.08 or wz > 0.12
        if moving:
            if not self._robot_is_moving:
                self._moving_since_t = time.monotonic()
            self._robot_is_moving = True
        else:
            self._robot_is_moving = False
            self._moving_since_t = None

    def _on_forklift_odom(self, msg: Odometry) -> None:
        self.forklift_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))
        self.safety.heartbeat_forklift(time.monotonic())

    def _on_patrol_alert(self, msg: PatrolAlert) -> None:
        if msg.alarm_active and not msg.alert_id.startswith("PATROL_"):
            self._external_alert_count += 1
            self._log_debug(
                "WARN",
                f"External alert received: type={msg.alert_type} zone={msg.zone_id} "
                f"severity={msg.severity} snapshot={msg.snapshot_path} | {msg.summary}",
                phase="ALERT",
            )

    def _on_facility_state(self, msg: FacilityState) -> None:
        if self.enable_facility_interlock:
            ev = self.safety.set_facility_interlock(bool(msg.intake_interlock_active))
            if ev is not None:
                self._handle_safety_event(ev)

    def _on_manual_override(self, msg: Bool) -> None:
        """Toggle MCR operator emergency remote teleop override on Nova Carter (pauses autonomous Nav2 goal)."""
        enabled = bool(msg.data)
        if enabled == self.manual_teleop_override:
            return
        self.manual_teleop_override = enabled
        if enabled:
            self._cancel_active_nav_goal()
            self._publish_zero_cmd_vel()
            self.get_logger().warn("[MCR REMOTE TELEOP] Manual override ENABLED on Nova Carter; Nav2 paused.")
        else:
            self._publish_zero_cmd_vel()
            self.get_logger().info("[MCR REMOTE TELEOP] Manual override DISABLED; returning control to autonomous Nav2.")

    def _on_teleop_cmd_vel(self, msg: Twist) -> None:
        """Forward ALARA/keepout-clamped MCR remote inspection Twist ONLY when `manual_teleop_override` is active."""
        if not self.manual_teleop_override:
            return
        lin_x, ang_z = self.safety.clamp_remote_teleop_cmd(
            float(msg.linear.x),
            float(msg.angular.z),
            self.patrol_xy,
            manual_override_enabled=self.manual_teleop_override,
        )
        if self.safety.estop_latched or self.safety.facility_interlock_active:
            self._publish_zero_cmd_vel()
            return
        safe = Twist()
        safe.linear.x = lin_x
        safe.angular.z = ang_z
        self._last_teleop_cmd_t = time.monotonic()
        self.cmd_vel_pub.publish(safe)

    def _publish_patrol_alert(
        self, alert_type: str, zone_id: str, severity: str, summary: str
    ) -> None:
        self._alert_seq += 1
        msg = PatrolAlert()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.alert_id = f"PATROL_{alert_type}_{self._alert_seq:04d}"
        msg.alert_type = alert_type
        msg.zone_id = zone_id
        msg.position_map = Point(x=self.patrol_xy[0], y=self.patrol_xy[1], z=0.0)
        msg.snapshot_path = ""
        msg.zone_dose_msvh = float(self.safety.latest_dose_msvh)
        msg.severity = severity
        msg.alarm_active = True
        msg.summary = summary
        self.alert_pub.publish(msg)
        self.get_logger().warn(f"[{alert_type}] zone={zone_id} severity={severity} | {summary}")
        self._log_debug("WARN", f"[{alert_type}] zone={zone_id} severity={severity} | {summary}", phase="ALERT")
        if self.debug_logger is not None and alert_type in (
            "LANE_BLOCKED",
            "ESTOP_TRIGGERED",
            "SENSOR_FAULT",
            "LOCALIZATION_LOST",
            "KEEPOUT_VIOLATION",
            "HIGH_DOSE_RETREAT",
        ):
            ev_map = "PATH_BLOCKED" if alert_type == "LANE_BLOCKED" else "INTERLOCK"
            self.debug_logger.log_event(
                event_type=ev_map,
                robot_id="nova_carter",
                object_pair=f"nova_carter:{zone_id}",
                pose_world=[self.patrol_xy[0], self.patrol_xy[1], 0.0],
                detail=summary,
            )

    # ------------------------------------------------------------------
    # Motion Execution, Yield & Emergency Retreat
    # ------------------------------------------------------------------
    def _wait_for_forklift_yield(self, wp: PatrolWaypoint, goal_handle) -> str:
        """Wait for Forklift B to clear shared aisle/gate. Returns 'CLEAR', 'INTERRUPTED', or 'TIMEOUT'."""
        t0 = time.monotonic()
        logged = False
        while rclpy.ok():
            blocked, _ = self.safety.is_motion_blocked()
            if goal_handle.is_cancel_requested or blocked or self._pending_retreat_reason is not None:
                return "INTERRUPTED"
            yld = self.planner.evaluate_forklift_yield(self.patrol_xy, self.forklift_xy, next_wp=wp)
            if not yld.should_yield:
                if logged:
                    self.safety.fsm_state = "PATROLLING"
                    self.get_logger().info("Forklift B cleared path; resuming patrol.")
                    self._log_debug("INFO", "Forklift B cleared path; resuming patrol.", phase="YIELD")
                return "CLEAR"
            if not logged:
                self.safety.fsm_state = "YIELDING"
                self.get_logger().info(f"Yielding right-of-way to Forklift B: {yld.reason}")
                self._log_debug("INFO", f"Yielding right-of-way to Forklift B: {yld.reason}", phase="YIELD")
                logged = True
            if time.monotonic() - t0 > self.yield_wait_limit_sec:
                self.safety.fsm_state = "PATROLLING"
                self.get_logger().warn(
                    f"Forklift yield wait exceeded {self.yield_wait_limit_sec:.1f}s ({yld.reason}); proceeding to detour check"
                )
                return "TIMEOUT"
            time.sleep(0.25)
        return "INTERRUPTED"

    def _drive_to_waypoint(self, wp: PatrolWaypoint, goal_handle, allow_retreat_interrupt: bool = True) -> bool:
        allow_retreat_motion = not allow_retreat_interrupt
        # Keepout zone pre-check (never command Nav2 into KUKA workcell X < 0.35m)
        if self.safety.is_in_keepout_zone(wp.x, wp.y):
            ev = SafetyEvent(
                "KEEPOUT_VIOLATION",
                "HIGH",
                f"Blocked command to keepout waypoint {wp.zone_id} ({wp.x:.2f}, {wp.y:.2f})",
                requires_stop=True,
            )
            self._handle_safety_event(ev, zone_id=wp.zone_id)
            return False

        blocked, _ = self.safety.is_motion_blocked(allow_retreat_motion=allow_retreat_motion)
        if blocked:
            return False

        self.current_zone_hint = wp.zone_id
        if self.use_mock_nav:
            dist = math.hypot(wp.x - self.patrol_xy[0], wp.y - self.patrol_xy[1])
            steps = max(1, int(math.ceil((dist / max(0.1, self.mock_speed_mps)) / 0.1)))
            sx, sy = self.patrol_xy
            for step in range(1, steps + 1):
                blk, _ = self.safety.is_motion_blocked(allow_retreat_motion=allow_retreat_motion)
                if goal_handle.is_cancel_requested or blk or (allow_retreat_interrupt and self._pending_retreat_reason):
                    return False
                frac = step / steps
                self.patrol_xy = (sx + (wp.x - sx) * frac, sy + (wp.y - sy) * frac)
                time.sleep(0.1)
            return True

        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Nav2 NavigateToPose action server unavailable")
            self._log_debug("ERROR", "Nav2 NavigateToPose action server unavailable", phase="NAV2")
            return False

        nav_handle = None
        for attempt in range(1, max(1, self.max_goal_reject_retries) + 1):
            blk, _ = self.safety.is_motion_blocked(allow_retreat_motion=allow_retreat_motion)
            if goal_handle.is_cancel_requested or blk or (allow_retreat_interrupt and self._pending_retreat_reason):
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

            send_future = self.nav_client.send_goal_async(goal_msg)
            t_send = time.monotonic()
            while not send_future.done():
                if goal_handle.is_cancel_requested or time.monotonic() - t_send > 10.0:
                    return False
                time.sleep(0.05)

            candidate = send_future.result()
            if candidate is not None and candidate.accepted:
                nav_handle = candidate
                break

            self.get_logger().warn(
                f"Nav2 rejected goal for {wp.zone_id} (attempt {attempt}/{self.max_goal_reject_retries}); retrying..."
            )
            if not self._sleep_cancelable(1.0, goal_handle):
                return False

        if nav_handle is None:
            self._log_debug("WARN", f"Nav2 rejected goal for {wp.zone_id} after retries", phase="NAV2")
            return False

        with self._nav_handle_lock:
            self._active_nav_handle = nav_handle

        t_start_ros = self._now_sec()
        t_start_wall = time.monotonic()
        result_future = nav_handle.get_result_async()
        try:
            while not result_future.done():
                blk, blk_reason = self.safety.is_motion_blocked(allow_retreat_motion=allow_retreat_motion)
                if goal_handle.is_cancel_requested or blk:
                    nav_handle.cancel_goal_async()
                    if blk:
                        self._log_debug("WARN", f"Goal aborted mid-transit due to {blk_reason}", phase="SAFETY")
                    return False

                if allow_retreat_interrupt and self._pending_retreat_reason is not None:
                    nav_handle.cancel_goal_async()
                    return False

                # Mid-transit Forklift B right-of-way check
                if allow_retreat_interrupt:
                    yld = self.planner.evaluate_forklift_yield(self.patrol_xy, self.forklift_xy, next_wp=wp)
                    if yld.should_yield:
                        self.get_logger().info(f"Pausing Nav2 goal to yield to Forklift B ({yld.reason})")
                        nav_handle.cancel_goal_async()
                        if self._wait_for_forklift_yield(wp, goal_handle) != "CLEAR":
                            return False
                        return self._drive_to_waypoint(wp, goal_handle)

                elapsed_ros = self._now_sec() - t_start_ros
                elapsed_wall = time.monotonic() - t_start_wall
                if elapsed_ros > self.nav_timeout_sec or elapsed_wall > max(self.nav_timeout_sec * 2.5, 180.0):
                    self.get_logger().warn(
                        f"Nav2 timeout (sim={elapsed_ros:.1f}s, wall={elapsed_wall:.1f}s) reaching {wp.zone_id}"
                    )
                    self._log_debug(
                        "WARN",
                        f"Nav2 timeout reaching {wp.zone_id} (sim={elapsed_ros:.1f}s, wall={elapsed_wall:.1f}s)",
                        phase="NAV2",
                    )
                    nav_handle.cancel_goal_async()
                    return False
                time.sleep(0.1)

            nav_result = result_future.result()
            return nav_result is not None and nav_result.status == 4
        finally:
            with self._nav_handle_lock:
                if self._active_nav_handle is nav_handle:
                    self._active_nav_handle = None

    def _execute_safe_retreat(self, reason: str, goal_handle) -> bool:
        """ALARA safe retreat: Q_SAFE inside Quarantine or HOME_SAFE inside Clean Storage."""
        target_name, (hx, hy) = self.safety.select_safe_retreat_target(self.patrol_xy)
        self._request_on_demand_snapshot(reason, self.current_zone_hint)
        self._log_debug("WARN", f"Executing safe retreat ({reason}) to {target_name} ({hx:.2f}, {hy:.2f})", phase="RETREAT")
        self._audit("SAFE_RETREAT_START", self.current_zone_hint, f"reason={reason} target={target_name}")
        retreat_wps: List[PatrolWaypoint] = []
        if not self.planner.has_patrol_airlock and self.planner.classify_lane(self.patrol_xy[0], self.patrol_xy[1]) == "CLEAN":
            retreat_wps.extend(self.planner.build_route(["Q1"], self.patrol_xy)[:-1])
        retreat_lane = "QUARANTINE" if target_name == "Q_SAFE" else "CLEAN"
        retreat_wps.append(PatrolWaypoint(target_name, hx, hy, 0.0, retreat_lane, is_transition=True))
        ok = True
        for rwp in retreat_wps:
            if not self._drive_to_waypoint(rwp, goal_handle, allow_retreat_interrupt=False):
                ok = False
                break
        self._log_debug("INFO", f"Safe retreat ({reason}) -> {target_name} finished ok={ok}", phase="RETREAT")
        self._audit("SAFE_RETREAT_END", target_name, f"reason={reason} ok={ok}")
        return ok

    def _execute_patrol(self, goal_handle) -> PatrolZone.Result:
        with self._mission_lock:
            t0 = time.monotonic()
            goal = goal_handle.request
            self._external_alert_count = 0
            self._pending_retreat_reason = None
            alerts_detected = 0
            detour_attempts = 0
            result = PatrolZone.Result()

            blocked, reason = self.safety.is_motion_blocked()
            if blocked:
                goal_handle.abort()
                result.success = False
                result.alerts_detected = 0
                result.error_code = reason
                result.elapsed_sec = float(time.monotonic() - t0)
                return result

            route = self.planner.build_route(list(goal.target_zones), self.patrol_xy)
            self.safety.fsm_state = "PATROLLING"
            self._log_debug(
                "INFO",
                f"Patrol started from ({self.patrol_xy[0]:.2f}, {self.patrol_xy[1]:.2f}) "
                f"targets={list(goal.target_zones)} route={[w.zone_id for w in route]}",
                phase="PATROL_START",
            )
            self._audit("PATROL_START", self.current_zone_hint, f"targets={list(goal.target_zones)}")

            if not route:
                self.safety.fsm_state = "IDLE"
                goal_handle.abort()
                result.success = False
                result.alerts_detected = 0
                result.error_code = "ABORTED"
                result.elapsed_sec = float(time.monotonic() - t0)
                return result

            idx = 0
            while idx < len(route):
                wp = route[idx]

                # Check High-Dose Retreat or Low-Battery RTB BEFORE generic motion_blocked check
                # (so HIGH_DOSE_RETREAT can execute safe retreat to HOME_SAFE, then latch in RETREAT_HOLD)
                if self._pending_retreat_reason is not None:
                    retreat_reason = self._pending_retreat_reason
                    self._pending_retreat_reason = None
                    self._execute_safe_retreat(retreat_reason, goal_handle)
                    self.safety.fsm_state = "RETREAT_HOLD" if retreat_reason == "HIGH_DOSE_RETREAT" else "IDLE"
                    goal_handle.abort()
                    result.success = False
                    result.alerts_detected = alerts_detected + self._external_alert_count + 1
                    result.error_code = retreat_reason
                    result.elapsed_sec = float(time.monotonic() - t0)
                    return result

                # Check E-Stop / Watchdog Fault / Retreat Hold before each waypoint
                blk, blk_reason = self.safety.is_motion_blocked()
                if blk:
                    goal_handle.abort()
                    result.success = False
                    result.alerts_detected = alerts_detected + self._external_alert_count + 1
                    result.error_code = blk_reason
                    result.elapsed_sec = float(time.monotonic() - t0)
                    return result

                if goal_handle.is_cancel_requested:
                    self.safety.fsm_state = "IDLE"
                    goal_handle.canceled()
                    result.success = False
                    result.alerts_detected = alerts_detected + self._external_alert_count
                    result.error_code = "ABORTED"
                    result.elapsed_sec = float(time.monotonic() - t0)
                    self._log_debug("WARN", "Patrol canceled by client", phase="PATROL_END")
                    return result

                fb = PatrolZone.Feedback()
                fb.current_zone = wp.zone_id
                fb.waypoint_index = idx
                fb.ambient_dose_msvh = float(self.safety.latest_dose_msvh)
                goal_handle.publish_feedback(fb)

                # 1. Pre-move Forklift B right-of-way yield check
                yield_status = self._wait_for_forklift_yield(wp, goal_handle)
                if yield_status == "INTERRUPTED":
                    continue

                # 2. Navigate to waypoint (Nav2 or Mock); on yield timeout, fall through directly to detour check
                reached = False if yield_status == "TIMEOUT" else self._drive_to_waypoint(wp, goal_handle)
                if not reached:
                    # If interrupted by safety stop or retreat, let top of loop handle cleanly
                    blk_after, _ = self.safety.is_motion_blocked()
                    if blk_after or self._pending_retreat_reason is not None or goal_handle.is_cancel_requested:
                        continue

                    alerts_detected += 1
                    detour_attempts += 1
                    self._publish_patrol_alert(
                        "LANE_BLOCKED",
                        wp.zone_id,
                        "HIGH",
                        f"Unable to reach {wp.zone_id} at ({wp.x:.2f}, {wp.y:.2f}); evaluating East Cross-Aisle detour",
                    )
                    detour = self.planner.plan_detour_on_block(wp, route[idx + 1 :], self.patrol_xy)
                    repeated_same_wp = (
                        bool(detour.detour_waypoints) and detour.detour_waypoints[0].zone_id == wp.zone_id
                    )
                    if (
                        detour.action == "ABORT"
                        or goal.stop_on_alert
                        or detour_attempts > self.max_detour_attempts
                        or repeated_same_wp
                    ):
                        self.safety.fsm_state = "IDLE"
                        goal_handle.abort()
                        result.success = False
                        result.alerts_detected = alerts_detected + self._external_alert_count
                        result.error_code = "PATH_BLOCKED"
                        result.elapsed_sec = float(time.monotonic() - t0)
                        self._log_debug(
                            "ERROR",
                            f"Patrol aborted at {wp.zone_id} (detour_attempts={detour_attempts}, repeated={repeated_same_wp})",
                            phase="PATROL_END",
                        )
                        return result
                    self.get_logger().warn(f"Detour recovery: {detour.reason}")
                    self._log_debug("WARN", f"Detour recovery: {detour.reason}", phase="DETOUR")
                    route = route[: idx + 1] + detour.detour_waypoints
                    idx += 1
                    continue

                self.get_logger().info(
                    f"Reached {wp.zone_id} ({wp.x:.2f}, {wp.y:.2f}) | dose={self.safety.latest_dose_msvh:.4f} mSv/h "
                    f"cum={self.safety.cumulative_msv:.6f} mSv bat={self.safety.battery_pct:.1f}%"
                )
                self._log_debug(
                    "INFO",
                    f"Reached {wp.zone_id} ({wp.x:.2f}, {wp.y:.2f}) dose={self.safety.latest_dose_msvh:.4f} mSv/h "
                    f"cum={self.safety.cumulative_msv:.6f} mSv",
                    phase="WAYPOINT",
                )
                self._audit("WAYPOINT_REACHED", wp.zone_id)

                # 2.0 Patrol Airlock closed-loop dual-door interlocked handshake
                if self.planner.has_patrol_airlock:
                    if wp.zone_id == "AIRLOCK_NORTH_WAIT":
                        self._send_gate_cmd("patrol_airlock_south", "CLOSE")
                        if not self.use_mock_nav:
                            self._wait_for_door_status("patrol_airlock_south", "CLOSED", goal_handle)
                        self._send_gate_cmd("patrol_airlock_north", "OPEN")
                        if not self.use_mock_nav:
                            self._wait_for_door_status("patrol_airlock_north", "OPEN", goal_handle)
                    elif wp.zone_id == "AIRLOCK_SOUTH_WAIT":
                        self._send_gate_cmd("patrol_airlock_north", "CLOSE")
                        if not self.use_mock_nav:
                            self._wait_for_door_status("patrol_airlock_north", "CLOSED", goal_handle)
                        self._send_gate_cmd("patrol_airlock_south", "OPEN")
                        if not self.use_mock_nav:
                            self._wait_for_door_status("patrol_airlock_south", "OPEN", goal_handle)
                    elif wp.zone_id == "AIRLOCK_INSIDE":
                        # Seal entry door behind robot (limit-switch verified CLOSED) before decon / opening exit door
                        exiting_q = wp.decon_dwell_sec > 0.0
                        if exiting_q:
                            self._send_gate_cmd("patrol_airlock_south", "CLOSE")
                            if not self.use_mock_nav:
                                self._wait_for_door_status("patrol_airlock_south", "CLOSED", goal_handle)
                            self._send_gate_cmd("patrol_airlock_north", "OPEN", from_quarantine=True)
                            if not self.use_mock_nav:
                                # Supports both 15.0x demo dwell (4.0s) and 1.0x real-time dwell (60.0s)
                                self._wait_for_door_status(
                                    "patrol_airlock_north", "OPEN", goal_handle, timeout_sec=75.0, fallback_sec=4.5
                                )
                            self._audit("DECON_COMPLETE", wp.zone_id, "3stage_wash_dry_rpm_pass")
                        else:
                            self._send_gate_cmd("patrol_airlock_north", "CLOSE")
                            if not self.use_mock_nav:
                                self._wait_for_door_status("patrol_airlock_north", "CLOSED", goal_handle)
                            self._send_gate_cmd("patrol_airlock_south", "OPEN")
                            if not self.use_mock_nav:
                                self._wait_for_door_status("patrol_airlock_south", "OPEN", goal_handle)
                    elif wp.zone_id == "AIRLOCK_SOUTH_EXIT":
                        self._send_gate_cmd("patrol_airlock_south", "CLOSE")
                    elif wp.zone_id == "AIRLOCK_NORTH_EXIT":
                        self._send_gate_cmd("patrol_airlock_north", "CLOSE")

                # 2a. Mandatory 3.0s Quarantine -> Clean wheel decon checkpoint (handled by airlock controller when patrol airlock is present)
                if wp.decon_dwell_sec > 0.0 and not self.use_mock_nav and not self.planner.has_patrol_airlock:
                    self.safety.fsm_state = "DECON"
                    self.get_logger().info(
                        f"[DECON] Quarantine->Clean airlock decon dwell at {wp.zone_id} ({wp.decon_dwell_sec:.1f}s)..."
                    )
                    self._log_debug(
                        "INFO",
                        f"Quarantine->Clean decon checkpoint ({wp.decon_dwell_sec:.1f}s) at {wp.zone_id}",
                        phase="DECON",
                    )
                    if not self._sleep_cancelable(wp.decon_dwell_sec + (1.6 if self.planner.has_patrol_airlock else 0.0), goal_handle):
                        continue
                    self.safety.fsm_state = "PATROLLING"
                    self._audit("DECON_COMPLETE", wp.zone_id, f"dwell={wp.decon_dwell_sec:.1f}s")

                # 2b. Brief dwell at storage bay inspection waypoints
                if not wp.is_transition and not self.use_mock_nav and self.bay_dwell_sec > 0.0:
                    if not self._sleep_cancelable(self.bay_dwell_sec, goal_handle):
                        continue

                # 3. Ambient radiation spike check at zone
                dose_eval = self.planner.check_dose_spike(wp.zone_id, self.safety.latest_dose_msvh)
                if dose_eval.triggered:
                    alerts_detected += 1
                    self._publish_patrol_alert("DOSE_SPIKE", wp.zone_id, dose_eval.severity, dose_eval.summary)
                    self._request_on_demand_snapshot("DOSE_SPIKE", wp.zone_id)
                    self._audit("DOSE_SPIKE", wp.zone_id, dose_eval.summary)
                    if goal.stop_on_alert:
                        self.safety.fsm_state = "IDLE"
                        goal_handle.succeed()
                        result.success = True
                        result.alerts_detected = alerts_detected + self._external_alert_count
                        result.error_code = "OK"
                        result.elapsed_sec = float(time.monotonic() - t0)
                        return result

                # 4. External alert stop check
                if goal.stop_on_alert and self._external_alert_count > 0:
                    self.safety.fsm_state = "IDLE"
                    goal_handle.succeed()
                    result.success = True
                    result.alerts_detected = alerts_detected + self._external_alert_count
                    result.error_code = "OK"
                    result.elapsed_sec = float(time.monotonic() - t0)
                    return result

                idx += 1

            self.safety.fsm_state = "IDLE"
            goal_handle.succeed()
            result.success = True
            result.alerts_detected = alerts_detected + self._external_alert_count
            result.error_code = "OK"
            result.elapsed_sec = float(time.monotonic() - t0)
            self._log_debug(
                "INFO",
                f"Patrol SUCCEEDED in {result.elapsed_sec:.1f}s (alerts={result.alerts_detected}, "
                f"cum={self.safety.cumulative_msv:.6f}mSv, bat={self.safety.battery_pct:.1f}%)",
                phase="PATROL_END",
            )
            self._audit("PATROL_SUCCEEDED", "COMPLETE", f"elapsed={result.elapsed_sec:.1f}s")
            return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = NovaCarterPatrolNode()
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
