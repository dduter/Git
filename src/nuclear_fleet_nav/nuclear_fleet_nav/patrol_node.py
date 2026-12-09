"""ROS 2 Patrol Action Server (/nova_carter/patrol_zone) for Nova Carter.

Features:
- Serves nuclear_interfaces/action/PatrolZone on /nova_carter/patrol_zone
- Dual-mode navigation:
  - use_mock_nav=false (default for GPU/Nav2): dispatches goals to /nova_carter/navigate_to_pose
  - use_mock_nav=true (CPU standalone testing): simulates kinematic motion without Isaac Sim
- Multi-robot Forklift B coexistence: subscribes to /forklift_b/odom and yields right-of-way
  before entering shared aisles or shielded gates
- Live hazard monitoring: subscribes to /sim/patrol/dose_msvh (>= 1.0 mSv/h -> DOSE_SPIKE alert)
  and /vision/patrol_alert (FALLEN_DRUM / LANE_BLOCKED), performs bounded East Cross-Aisle detour
  recovery when Nav2 reports an impassable blockage, dwells briefly at each bay for sensor/camera
  inspection, optionally loops in continuous_patrol mode, and writes logs/system_debug.log.
"""

from __future__ import annotations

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

from geometry_msgs.msg import Point, PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from nuclear_interfaces.action import PatrolZone
from nuclear_interfaces.msg import DoseReading, FacilityState, PatrolAlert

from nuclear_fleet_nav.patrol_planner import PatrolPlanner, PatrolWaypoint

try:
    from nuclear_manager.debug_logger import SystemDebugLogger
except ImportError:
    SystemDebugLogger = None


def _find_workspace_root() -> Path:
    for candidate in [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]:
        if (candidate / "config" / "facility_zones.yaml").is_file():
            return candidate
    return Path(__file__).resolve().parents[4]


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
        self.declare_parameter("config_dir", str(default_root / "config"))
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
        self.declare_parameter("continuous_zones", ["A", "B", "C", "Q2", "Q1"])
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
        nav2_action_name = str(self.get_parameter("nav2_action_name").value)

        facility_zones = yaml.safe_load((cfg_dir / "facility_zones.yaml").read_text(encoding="utf-8"))
        drum_specs = yaml.safe_load((cfg_dir / "drum_specs.yaml").read_text(encoding="utf-8"))
        self.planner = PatrolPlanner(facility_zones, drum_specs)

        self.debug_logger = (
            SystemDebugLogger(log_dir, "nova_carter_patrol_node") if SystemDebugLogger is not None else None
        )

        spawn = facility_zones["robots"]["patrol_carter"]["spawn_xyz"]
        self.patrol_xy: Tuple[float, float] = (float(spawn[0]), float(spawn[1]))
        self.forklift_xy: Optional[Tuple[float, float]] = None
        self.latest_dose_msvh: float = float(
            drum_specs.get("radiation_field", {}).get("background_dose_msvh", 0.0002)
        )
        self.intake_interlock_active: bool = False
        self._external_alert_count: int = 0
        self._alert_seq: int = 0
        self._has_map_pose: bool = False
        self._mission_lock = threading.Lock()
        self._continuous_busy: bool = False
        self._continuous_loop_count: int = 0

        self.cb_group = ReentrantCallbackGroup()

        self.alert_pub = self.create_publisher(PatrolAlert, "/vision/patrol_alert", 10)
        self.create_subscription(
            DoseReading, "/sim/patrol/dose_msvh", self._on_dose_reading, 10, callback_group=self.cb_group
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
            f"continuous={self.continuous_patrol}, dose_alert>={self.planner.zone_dose_alert_msvh} mSv/h)"
        )
        self.get_logger().info(msg)
        self._log_debug("INFO", msg, phase="INIT")

    def _log_debug(self, level: str, message: str, phase: str = "PATROL") -> None:
        if self.debug_logger is not None:
            self.debug_logger.log_debug(level, message, robot_id="nova_carter", state_phase=phase)

    def _now_sec(self) -> float:
        """Return ROS clock seconds when available (sim-time friendly), else monotonic wall seconds."""
        ros_ns = self.get_clock().now().nanoseconds
        if ros_ns > 0:
            return ros_ns * 1e-9
        return time.monotonic()

    def _sleep_cancelable(self, duration_sec: float, goal_handle) -> bool:
        """Sleep for duration_sec (in ROS clock time if active), returning False if canceled."""
        if duration_sec <= 0.0:
            return True
        t_start = self._now_sec()
        wall_start = time.monotonic()
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return False
            elapsed_ros = self._now_sec() - t_start
            elapsed_wall = time.monotonic() - wall_start
            if elapsed_ros >= duration_sec or elapsed_wall >= max(duration_sec * 3.0, duration_sec + 5.0):
                return True
            time.sleep(0.1)
        return False

    def _continuous_patrol_worker(self) -> None:
        """Wall-clock worker thread that runs autonomous continuous patrol loops without intra-node action deadlocks."""
        # Wait for Nav2 NavigateToPose server + initial AMCL pose before starting Loop #1
        while rclpy.ok():
            if self.use_mock_nav:
                break
            if self.nav_client.wait_for_server(timeout_sec=1.0):
                time.sleep(2.0)  # brief settle for lifecycle_manager_navigation activation
                break
        while rclpy.ok():
            if not self._mission_lock.locked():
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

    def _on_goal(self, _goal_request: PatrolZone.Goal) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _on_dose_reading(self, msg: DoseReading) -> None:
        self.latest_dose_msvh = float(msg.dose_rate_msvh)

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        self._has_map_pose = True
        self.patrol_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))

    def _on_patrol_odom(self, msg: Odometry) -> None:
        # Isaac Sim /odom starts at (0, 0) relative to spawn; prefer map-frame amcl_pose when active.
        if not self._has_map_pose and msg.header.frame_id == "map":
            self.patrol_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))

    def _on_forklift_odom(self, msg: Odometry) -> None:
        self.forklift_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))

    def _on_patrol_alert(self, msg: PatrolAlert) -> None:
        # Count external vision alerts (e.g., FALLEN_DRUM) not emitted by ourselves
        if msg.alarm_active and not msg.alert_id.startswith("PATROL_"):
            self._external_alert_count += 1
            self._log_debug(
                "WARN",
                f"External alert received: type={msg.alert_type} zone={msg.zone_id} "
                f"severity={msg.severity} snapshot={msg.snapshot_path} | {msg.summary}",
                phase="ALERT",
            )

    def _on_facility_state(self, msg: FacilityState) -> None:
        self.intake_interlock_active = bool(msg.intake_interlock_active)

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
        msg.zone_dose_msvh = float(self.latest_dose_msvh)
        msg.severity = severity
        msg.alarm_active = True
        msg.summary = summary
        self.alert_pub.publish(msg)
        self.get_logger().warn(f"[{alert_type}] zone={zone_id} severity={severity} | {summary}")
        self._log_debug("WARN", f"[{alert_type}] zone={zone_id} severity={severity} | {summary}", phase="ALERT")
        if self.debug_logger is not None and alert_type == "LANE_BLOCKED":
            self.debug_logger.log_event(
                event_type="PATH_BLOCKED",
                robot_id="nova_carter",
                object_pair=f"nova_carter:{zone_id}",
                pose_world=[self.patrol_xy[0], self.patrol_xy[1], 0.0],
                detail=summary,
            )

    def _wait_for_forklift_yield(self, wp: PatrolWaypoint, goal_handle) -> bool:
        """Pause and yield right-of-way whenever Forklift B occupies the path or shared gate."""
        t0 = time.monotonic()
        logged = False
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return False
            yld = self.planner.evaluate_forklift_yield(self.patrol_xy, self.forklift_xy, next_wp=wp)
            if not yld.should_yield:
                if logged:
                    self.get_logger().info("Forklift B cleared path; resuming patrol.")
                    self._log_debug("INFO", "Forklift B cleared path; resuming patrol.", phase="YIELD")
                return True
            if not logged:
                self.get_logger().info(f"Yielding right-of-way to Forklift B: {yld.reason}")
                self._log_debug("INFO", f"Yielding right-of-way to Forklift B: {yld.reason}", phase="YIELD")
                logged = True
            if time.monotonic() - t0 > self.yield_wait_limit_sec:
                self.get_logger().warn(
                    f"Forklift yield wait exceeded {self.yield_wait_limit_sec:.1f}s ({yld.reason}); proceeding to detour check"
                )
                return False
            time.sleep(0.25)
        return False

    def _drive_to_waypoint(self, wp: PatrolWaypoint, goal_handle) -> bool:
        if self.use_mock_nav:
            dist = math.hypot(wp.x - self.patrol_xy[0], wp.y - self.patrol_xy[1])
            steps = max(1, int(math.ceil((dist / max(0.1, self.mock_speed_mps)) / 0.1)))
            sx, sy = self.patrol_xy
            for step in range(1, steps + 1):
                if goal_handle.is_cancel_requested:
                    return False
                frac = step / steps
                self.patrol_xy = (sx + (wp.x - sx) * frac, sy + (wp.y - sy) * frac)
                time.sleep(0.1)
            return True

        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Nav2 NavigateToPose action server unavailable")
            self._log_debug("ERROR", "Nav2 NavigateToPose action server unavailable", phase="NAV2")
            return False

        # Retry briefly if Nav2 is still transitioning lifecycle state (avoids false LANE_BLOCKED)
        nav_handle = None
        for attempt in range(1, max(1, self.max_goal_reject_retries) + 1):
            if goal_handle.is_cancel_requested:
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

        t_start_ros = self._now_sec()
        t_start_wall = time.monotonic()
        result_future = nav_handle.get_result_async()
        while not result_future.done():
            if goal_handle.is_cancel_requested:
                nav_handle.cancel_goal_async()
                return False
            # Mid-transit Forklift B right-of-way check
            yld = self.planner.evaluate_forklift_yield(self.patrol_xy, self.forklift_xy, next_wp=wp)
            if yld.should_yield:
                self.get_logger().info(f"Pausing Nav2 goal to yield to Forklift B ({yld.reason})")
                nav_handle.cancel_goal_async()
                if not self._wait_for_forklift_yield(wp, goal_handle):
                    return False
                return self._drive_to_waypoint(wp, goal_handle)

            elapsed_ros = self._now_sec() - t_start_ros
            elapsed_wall = time.monotonic() - t_start_wall
            # Use ROS clock timeout when sim clock is ticking, plus hard wall-clock safety cap
            if elapsed_ros > self.nav_timeout_sec or elapsed_wall > max(self.nav_timeout_sec * 2.5, 180.0):
                self.get_logger().warn(
                    f"Nav2 timeout (sim={elapsed_ros:.1f}s, wall={elapsed_wall:.1f}s, limit={self.nav_timeout_sec:.0f}s) "
                    f"reaching {wp.zone_id}"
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
        return nav_result is not None and nav_result.status == 4  # GoalStatus.STATUS_SUCCEEDED

    def _execute_patrol(self, goal_handle) -> PatrolZone.Result:
        with self._mission_lock:
            t0 = time.monotonic()
            goal = goal_handle.request
            self._external_alert_count = 0
            alerts_detected = 0
            detour_attempts = 0

            route = self.planner.build_route(list(goal.target_zones), self.patrol_xy)
            self._log_debug(
                "INFO",
                f"Patrol started from ({self.patrol_xy[0]:.2f}, {self.patrol_xy[1]:.2f}) "
                f"targets={list(goal.target_zones)} route={[w.zone_id for w in route]}",
                phase="PATROL_START",
            )
            result = PatrolZone.Result()
            if not route:
                goal_handle.abort()
                result.success = False
                result.alerts_detected = 0
                result.error_code = "ABORTED"
                result.elapsed_sec = float(time.monotonic() - t0)
                return result

            idx = 0
            while idx < len(route):
                wp = route[idx]
                if goal_handle.is_cancel_requested:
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
                fb.ambient_dose_msvh = float(self.latest_dose_msvh)
                goal_handle.publish_feedback(fb)

                # 1. Pre-move Forklift B right-of-way yield check
                if not self._wait_for_forklift_yield(wp, goal_handle):
                    if goal_handle.is_cancel_requested:
                        continue

                # 2. Navigate to waypoint (Nav2 or Mock)
                reached = self._drive_to_waypoint(wp, goal_handle)
                if not reached:
                    alerts_detected += 1
                    detour_attempts += 1
                    self._publish_patrol_alert(
                        "LANE_BLOCKED",
                        wp.zone_id,
                        "HIGH",
                        f"Unable to reach {wp.zone_id} at ({wp.x:.2f}, {wp.y:.2f}); evaluating East Cross-Aisle detour",
                    )
                    detour = self.planner.plan_detour_on_block(wp, route[idx + 1 :], self.patrol_xy)
                    # Guard against infinite detour loops (e.g. if Nav2 repeatedly fails the same transition)
                    repeated_same_wp = (
                        bool(detour.detour_waypoints) and detour.detour_waypoints[0].zone_id == wp.zone_id
                    )
                    if (
                        detour.action == "ABORT"
                        or goal.stop_on_alert
                        or detour_attempts > self.max_detour_attempts
                        or repeated_same_wp
                    ):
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
                    f"Reached {wp.zone_id} ({wp.x:.2f}, {wp.y:.2f}) | dose={self.latest_dose_msvh:.4f} mSv/h"
                )
                self._log_debug(
                    "INFO",
                    f"Reached {wp.zone_id} ({wp.x:.2f}, {wp.y:.2f}) dose={self.latest_dose_msvh:.4f} mSv/h",
                    phase="WAYPOINT",
                )

                # 2b. Brief dwell at storage bay inspection waypoints so camera/dosimeter can inspect
                if not wp.is_transition and not self.use_mock_nav and self.bay_dwell_sec > 0.0:
                    if not self._sleep_cancelable(self.bay_dwell_sec, goal_handle):
                        continue

                # 3. Ambient radiation spike check at zone
                dose_eval = self.planner.check_dose_spike(wp.zone_id, self.latest_dose_msvh)
                if dose_eval.triggered:
                    alerts_detected += 1
                    self._publish_patrol_alert("DOSE_SPIKE", wp.zone_id, dose_eval.severity, dose_eval.summary)
                    if goal.stop_on_alert:
                        goal_handle.succeed()
                        result.success = True
                        result.alerts_detected = alerts_detected + self._external_alert_count
                        result.error_code = "OK"
                        result.elapsed_sec = float(time.monotonic() - t0)
                        return result

                # 4. External vision alert stop check (e.g., FALLEN_DRUM)
                if goal.stop_on_alert and self._external_alert_count > 0:
                    goal_handle.succeed()
                    result.success = True
                    result.alerts_detected = alerts_detected + self._external_alert_count
                    result.error_code = "OK"
                    result.elapsed_sec = float(time.monotonic() - t0)
                    return result

                idx += 1

            goal_handle.succeed()
            result.success = True
            result.alerts_detected = alerts_detected + self._external_alert_count
            result.error_code = "OK"
            result.elapsed_sec = float(time.monotonic() - t0)
            self._log_debug(
                "INFO",
                f"Patrol SUCCEEDED in {result.elapsed_sec:.1f}s (alerts={result.alerts_detected})",
                phase="PATROL_END",
            )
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
