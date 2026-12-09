"""ROS 2 Patrol Action Server (/nova_carter/patrol_zone) for Nova Carter.

Features:
- Serves nuclear_interfaces/action/PatrolZone on /nova_carter/patrol_zone
- Dual-mode navigation:
  - use_mock_nav=false (default for GPU/Nav2): dispatches goals to /nova_carter/navigate_to_pose
  - use_mock_nav=true (CPU standalone testing): simulates kinematic motion without Isaac Sim
- Multi-robot Forklift B coexistence: subscribes to /forklift_b/odom and yields right-of-way
  before entering shared aisles or shielded gates
- Live hazard monitoring: subscribes to /sim/patrol/dose_msvh (>= 1.0 mSv/h -> DOSE_SPIKE alert)
  and /vision/patrol_alert (FALLEN_DRUM / LANE_BLOCKED), and performs East Cross-Aisle detour
  recovery when Nav2 reports an impassable blockage.
"""

from __future__ import annotations

import math
from pathlib import Path
import time
from typing import Optional, Tuple
import yaml

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from nuclear_interfaces.action import PatrolZone
from nuclear_interfaces.msg import DoseReading, FacilityState, PatrolAlert

from nuclear_fleet_nav.patrol_planner import PatrolPlanner, PatrolWaypoint


def _find_workspace_root() -> Path:
    for candidate in [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]:
        if (candidate / "config" / "facility_zones.yaml").is_file():
            return candidate
    return Path(__file__).resolve().parents[4]


def _yaw_to_quat_zw(yaw_rad: float) -> Tuple[float, float]:
    return math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0)


class NovaCarterPatrolNode(Node):
    def __init__(self):
        super().__init__("nova_carter_patrol_node")

        default_root = _find_workspace_root()
        self.declare_parameter("config_dir", str(default_root / "config"))
        self.declare_parameter("use_mock_nav", False)
        self.declare_parameter("mock_speed_mps", 1.2)
        self.declare_parameter("nav_timeout_sec", 45.0)
        self.declare_parameter("yield_wait_limit_sec", 15.0)
        self.declare_parameter("nav2_action_name", "/nova_carter/navigate_to_pose")

        cfg_dir = Path(self.get_parameter("config_dir").get_parameter_value().string_value)
        self.use_mock_nav = bool(self.get_parameter("use_mock_nav").value)
        self.mock_speed_mps = float(self.get_parameter("mock_speed_mps").value)
        self.nav_timeout_sec = float(self.get_parameter("nav_timeout_sec").value)
        self.yield_wait_limit_sec = float(self.get_parameter("yield_wait_limit_sec").value)
        nav2_action_name = str(self.get_parameter("nav2_action_name").value)

        facility_zones = yaml.safe_load((cfg_dir / "facility_zones.yaml").read_text(encoding="utf-8"))
        drum_specs = yaml.safe_load((cfg_dir / "drum_specs.yaml").read_text(encoding="utf-8"))
        self.planner = PatrolPlanner(facility_zones, drum_specs)

        spawn = facility_zones["robots"]["patrol_carter"]["spawn_xyz"]
        self.patrol_xy: Tuple[float, float] = (float(spawn[0]), float(spawn[1]))
        self.forklift_xy: Optional[Tuple[float, float]] = None
        self.latest_dose_msvh: float = float(
            drum_specs.get("radiation_field", {}).get("background_dose_msvh", 0.0002)
        )
        self.intake_interlock_active: bool = False
        self._external_alert_count: int = 0
        self._alert_seq: int = 0

        self.cb_group = ReentrantCallbackGroup()

        self.alert_pub = self.create_publisher(PatrolAlert, "/vision/patrol_alert", 10)
        self.create_subscription(
            DoseReading, "/sim/patrol/dose_msvh", self._on_dose_reading, 10, callback_group=self.cb_group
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
        self.get_logger().info(
            f"NovaCarterPatrolNode ready (use_mock_nav={self.use_mock_nav}, nav2={nav2_action_name}, "
            f"dose_alert>={self.planner.zone_dose_alert_msvh} mSv/h)"
        )

    def _on_goal(self, _goal_request: PatrolZone.Goal) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _on_dose_reading(self, msg: DoseReading) -> None:
        self.latest_dose_msvh = float(msg.dose_rate_msvh)

    def _on_patrol_odom(self, msg: Odometry) -> None:
        self.patrol_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))

    def _on_forklift_odom(self, msg: Odometry) -> None:
        self.forklift_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))

    def _on_patrol_alert(self, msg: PatrolAlert) -> None:
        # Count external vision alerts (e.g., FALLEN_DRUM) not emitted by ourselves
        if msg.alarm_active and not msg.alert_id.startswith("PATROL_"):
            self._external_alert_count += 1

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

    def _wait_for_forklift_yield(self, wp: PatrolWaypoint, goal_handle) -> bool:
        """Pause and yield right-of-way whenever Forklift B occupies the path or shared gate."""
        t0 = time.monotonic()
        logged = False
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return False
            yld = self.planner.evaluate_forklift_yield(self.patrol_xy, self.forklift_xy, next_wp=wp)
            if not yld.should_yield:
                return True
            if not logged:
                self.get_logger().info(f"Yielding right-of-way to Forklift B: {yld.reason}")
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

        if not self.nav_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Nav2 NavigateToPose action server unavailable")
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
        t_start = time.monotonic()
        while not send_future.done():
            if goal_handle.is_cancel_requested or time.monotonic() - t_start > 10.0:
                return False
            time.sleep(0.05)

        nav_handle = send_future.result()
        if nav_handle is None or not nav_handle.accepted:
            self.get_logger().warn(f"Nav2 rejected goal for {wp.zone_id}")
            return False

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
            if time.monotonic() - t_start > self.nav_timeout_sec:
                self.get_logger().warn(f"Nav2 timeout ({self.nav_timeout_sec:.0f}s) reaching {wp.zone_id}")
                nav_handle.cancel_goal_async()
                return False
            time.sleep(0.1)

        nav_result = result_future.result()
        return nav_result is not None and nav_result.status == 4  # GoalStatus.STATUS_SUCCEEDED

    def _execute_patrol(self, goal_handle) -> PatrolZone.Result:
        t0 = time.monotonic()
        goal = goal_handle.request
        self._external_alert_count = 0
        alerts_detected = 0

        route = self.planner.build_route(list(goal.target_zones), self.patrol_xy)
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
                self._publish_patrol_alert(
                    "LANE_BLOCKED",
                    wp.zone_id,
                    "HIGH",
                    f"Unable to reach {wp.zone_id} at ({wp.x:.2f}, {wp.y:.2f}); evaluating East Cross-Aisle detour",
                )
                detour = self.planner.plan_detour_on_block(wp, route[idx + 1 :], self.patrol_xy)
                if detour.action == "ABORT" or goal.stop_on_alert:
                    goal_handle.abort()
                    result.success = False
                    result.alerts_detected = alerts_detected + self._external_alert_count
                    result.error_code = "PATH_BLOCKED"
                    result.elapsed_sec = float(time.monotonic() - t0)
                    return result
                self.get_logger().warn(f"Detour recovery: {detour.reason}")
                route = route[: idx + 1] + detour.detour_waypoints
                idx += 1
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
