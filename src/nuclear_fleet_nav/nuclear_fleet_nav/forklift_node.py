"""ROS 2 Forklift B Transport Action Server (/forklift_b/transport).

Features:
- Serves nuclear_interfaces/action/ForkliftTransport on /forklift_b/transport
- Enforces Clean vs Quarantine lane isolation, payload overload stop, and 0.5 m/s loaded speed limit
- Publishes nav2_msgs/msg/SpeedLimit on /forklift_b/speed_limit whenever switching empty (1.0 m/s) <-> loaded (0.5 m/s)
- Enforces Shielded Gate Zone Lock (waits if Nova Carter is within 2.0m of clean_gate or quarantine_gate)
- Executes mandatory 3.0s Quarantine Gate decontamination checkpoint dwell on Quarantine return
- Supports both use_mock_nav=true (CPU standalone + publishes /forklift_b/odom) and use_mock_nav=false (Nav2 Ackermann)
"""

from __future__ import annotations

import math
from pathlib import Path
import threading
import time
from typing import Optional, Tuple
import yaml

import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from nuclear_interfaces.action import ForkliftTransport

from nuclear_fleet_nav.forklift_planner import ForkliftPlanner, ForkliftStep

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


class ForkliftTransportNode(Node):
    def __init__(self):
        super().__init__("forklift_b_transport_node")

        default_root = _find_workspace_root()
        self.declare_parameter("config_dir", str(default_root / "config"))
        self.declare_parameter("log_dir", str(default_root / "logs"))
        self.declare_parameter("use_mock_nav", False)
        self.declare_parameter("nav_timeout_sec", 120.0)
        self.declare_parameter("gate_lock_timeout_sec", 30.0)
        self.declare_parameter("mock_time_scale", 1.0)
        self.declare_parameter("nav2_action_name", "/forklift_b/navigate_to_pose")

        cfg_dir = Path(self.get_parameter("config_dir").get_parameter_value().string_value)
        log_dir = Path(self.get_parameter("log_dir").get_parameter_value().string_value)
        self.use_mock_nav = bool(self.get_parameter("use_mock_nav").value)
        self.nav_timeout_sec = float(self.get_parameter("nav_timeout_sec").value)
        self.gate_lock_timeout_sec = float(self.get_parameter("gate_lock_timeout_sec").value)
        self.mock_time_scale = max(0.05, float(self.get_parameter("mock_time_scale").value))
        nav2_action_name = str(self.get_parameter("nav2_action_name").value)

        facility_zones = yaml.safe_load((cfg_dir / "facility_zones.yaml").read_text(encoding="utf-8"))
        drum_specs = yaml.safe_load((cfg_dir / "drum_specs.yaml").read_text(encoding="utf-8"))
        self.planner = ForkliftPlanner(facility_zones, drum_specs)

        self.debug_logger = (
            SystemDebugLogger(log_dir, "forklift_b_transport_node") if SystemDebugLogger is not None else None
        )

        spawn = facility_zones["robots"]["forklift_b"]["spawn_xyz"]
        self.forklift_xy: Tuple[float, float] = (float(spawn[0]), float(spawn[1]))
        self.forklift_yaw: float = 0.0
        self.patrol_xy: Optional[Tuple[float, float]] = None
        self._mission_lock = threading.Lock()

        self.cb_group = ReentrantCallbackGroup()

        self.speed_limit_pub = self.create_publisher(SpeedLimit, "/forklift_b/speed_limit", 10)
        self.odom_pub = self.create_publisher(Odometry, "/forklift_b/odom", 10) if self.use_mock_nav else None

        self.create_subscription(
            PoseWithCovarianceStamped,
            "/nova_carter/amcl_pose",
            self._on_patrol_pose,
            10,
            callback_group=self.cb_group,
        )
        self.create_subscription(
            PoseWithCovarianceStamped,
            "/forklift_b/amcl_pose",
            self._on_forklift_amcl,
            10,
            callback_group=self.cb_group,
        )

        if self.use_mock_nav:
            self.create_timer(0.25, self._publish_mock_odom, callback_group=self.cb_group)

        self.nav_client = ActionClient(self, NavigateToPose, nav2_action_name, callback_group=self.cb_group)
        self.action_server = ActionServer(
            self,
            ForkliftTransport,
            "/forklift_b/transport",
            execute_callback=self._execute_transport,
            goal_callback=self._on_goal,
            cancel_callback=self._on_cancel,
            callback_group=self.cb_group,
        )

        msg = (
            f"ForkliftTransportNode ready (use_mock_nav={self.use_mock_nav}, "
            f"empty={self.planner.empty_max_mps:.1f}m/s, loaded={self.planner.loaded_max_mps:.1f}m/s, "
            f"decon={self.planner.decon_dwell_sec:.1f}s)"
        )
        self.get_logger().info(msg)
        self._log_debug("INFO", msg, phase="INIT")

    def _log_debug(self, level: str, message: str, phase: str = "TRANSIT") -> None:
        if self.debug_logger is not None:
            self.debug_logger.log_debug(level, message, robot_id="forklift_b", state_phase=phase)

    def _publish_speed_limit(self, speed_mps: float) -> None:
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.percentage = False
        msg.speed_limit = float(speed_mps)
        self.speed_limit_pub.publish(msg)

    def _publish_mock_odom(self) -> None:
        if self.odom_pub is None:
            return
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.child_frame_id = "forklift_b/base_link"
        msg.pose.pose.position.x = self.forklift_xy[0]
        msg.pose.pose.position.y = self.forklift_xy[1]
        qz, qw = _yaw_to_quat_zw(self.forklift_yaw)
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        self.odom_pub.publish(msg)

    def _on_patrol_pose(self, msg: PoseWithCovarianceStamped) -> None:
        self.patrol_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))

    def _on_forklift_amcl(self, msg: PoseWithCovarianceStamped) -> None:
        self.forklift_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))

    def _on_goal(self, _goal_request: ForkliftTransport.Goal) -> GoalResponse:
        return GoalResponse.ACCEPT

    def _on_cancel(self, _goal_handle) -> CancelResponse:
        return CancelResponse.ACCEPT

    def _wait_gate_lock(self, gate_name: str, goal_handle) -> bool:
        t0 = time.monotonic()
        logged = False
        while rclpy.ok():
            if goal_handle.is_cancel_requested:
                return False
            dec = self.planner.check_gate_zone_lock(gate_name, self.patrol_xy)
            if dec.can_enter:
                if logged:
                    self._log_debug("INFO", f"Gate cleared: {dec.reason}", phase="WAIT_GATE")
                return True
            if not logged:
                self.get_logger().info(f"Waiting for Shielded Gate Zone Lock: {dec.reason}")
                self._log_debug("INFO", f"Waiting for Shielded Gate Zone Lock: {dec.reason}", phase="WAIT_GATE")
                logged = True
            if time.monotonic() - t0 > self.gate_lock_timeout_sec:
                return False
            time.sleep(0.25)
        return False

    def _drive_step(self, step: ForkliftStep, goal_handle) -> bool:
        self._publish_speed_limit(step.max_speed_mps)
        dist = math.hypot(step.x - self.forklift_xy[0], step.y - self.forklift_xy[1])

        fb = ForkliftTransport.Feedback()
        fb.current_phase = step.phase
        fb.distance_remaining_m = float(dist)
        fb.current_speed_mps = float(step.max_speed_mps)
        goal_handle.publish_feedback(fb)

        if self.use_mock_nav:
            if dist > 0.02:
                sim_duration = (dist / max(0.1, step.max_speed_mps)) * self.mock_time_scale
                n_ticks = max(1, int(math.ceil(sim_duration / 0.1)))
                sx, sy = self.forklift_xy
                for i in range(1, n_ticks + 1):
                    if goal_handle.is_cancel_requested:
                        return False
                    frac = i / n_ticks
                    self.forklift_xy = (sx + (step.x - sx) * frac, sy + (step.y - sy) * frac)
                    self.forklift_yaw = step.yaw_rad
                    self._publish_mock_odom()
                    time.sleep(0.1)
            else:
                self.forklift_yaw = step.yaw_rad
                self._publish_mock_odom()

            if step.dwell_sec > 0.0:
                dwell_wall = step.dwell_sec * self.mock_time_scale
                t0 = time.monotonic()
                while time.monotonic() - t0 < dwell_wall:
                    if goal_handle.is_cancel_requested:
                        return False
                    time.sleep(0.1)
            return True

        # Real Nav2 mode
        if dist > 0.15:
            if not self.nav_client.wait_for_server(timeout_sec=10.0):
                self.get_logger().error("Forklift Nav2 NavigateToPose server unavailable")
                return False
            goal_msg = NavigateToPose.Goal()
            pose = PoseStamped()
            pose.header.frame_id = "map"
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = step.x
            pose.pose.position.y = step.y
            qz, qw = _yaw_to_quat_zw(step.yaw_rad)
            pose.pose.orientation.z = qz
            pose.pose.orientation.w = qw
            goal_msg.pose = pose

            send_future = self.nav_client.send_goal_async(goal_msg)
            t_send = time.monotonic()
            while not send_future.done():
                if goal_handle.is_cancel_requested or time.monotonic() - t_send > 10.0:
                    return False
                time.sleep(0.05)

            nav_handle = send_future.result()
            if nav_handle is None or not nav_handle.accepted:
                return False

            res_future = nav_handle.get_result_async()
            t_start = time.monotonic()
            while not res_future.done():
                if goal_handle.is_cancel_requested:
                    nav_handle.cancel_goal_async()
                    return False
                if time.monotonic() - t_start > self.nav_timeout_sec:
                    nav_handle.cancel_goal_async()
                    return False
                time.sleep(0.1)
            nav_res = res_future.result()
            if nav_res is None or nav_res.status != 4:
                return False

        if step.dwell_sec > 0.0:
            t0 = time.monotonic()
            while time.monotonic() - t0 < step.dwell_sec:
                if goal_handle.is_cancel_requested:
                    return False
                time.sleep(0.1)
        return True

    def _execute_transport(self, goal_handle) -> ForkliftTransport.Result:
        with self._mission_lock:
            t0 = time.monotonic()
            req = goal_handle.request
            result = ForkliftTransport.Result()
            result.used_detour_aisle = False

            pickup_xy = None
            if abs(req.pickup_dock_pose.position.x) > 1e-4 or abs(req.pickup_dock_pose.position.y) > 1e-4:
                pickup_xy = (float(req.pickup_dock_pose.position.x), float(req.pickup_dock_pose.position.y))
            dropoff_xy = None
            if abs(req.dropoff_slot_pose.position.x) > 1e-4 or abs(req.dropoff_slot_pose.position.y) > 1e-4:
                dropoff_xy = (float(req.dropoff_slot_pose.position.x), float(req.dropoff_slot_pose.position.y))

            plan = self.planner.build_transport_plan(
                lane=req.lane,
                target_zone=req.target_zone,
                target_slot_index=int(req.target_slot_index),
                payload_mass_kg=float(req.payload_mass_kg),
                strap_lock_required=bool(req.strap_lock_required),
                pickup_xy=pickup_xy,
                dropoff_xy=dropoff_xy,
            )

            if not plan.valid:
                self.get_logger().error(f"Transport rejected [{plan.error_code}]: {plan.reason}")
                self._log_debug("ERROR", f"Transport rejected [{plan.error_code}]: {plan.reason}", phase="SAFETY_STOP")
                if self.debug_logger is not None:
                    self.debug_logger.log_event(
                        event_type="INTERLOCK" if plan.error_code == "SAFETY_STOP" else "NODE_ERROR",
                        robot_id="forklift_b",
                        object_pair=f"forklift_b:{req.lane}->{req.target_zone}",
                        pose_world=[self.forklift_xy[0], self.forklift_xy[1], 0.0],
                        detail=plan.reason,
                    )
                goal_handle.abort()
                result.success = False
                result.error_code = plan.error_code
                result.elapsed_sec = float(time.monotonic() - t0)
                return result

            self._log_debug(
                "INFO",
                f"Transport START drums={list(req.drum_ids)} lane={req.lane} zone={req.target_zone} "
                f"slot={req.target_slot_index} mass={req.payload_mass_kg:.1f}kg loaded_v={plan.loaded_speed_mps:.2f}m/s",
                phase="START",
            )

            for step in plan.steps:
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    result.success = False
                    result.error_code = "SAFETY_STOP"
                    result.elapsed_sec = float(time.monotonic() - t0)
                    return result

                if step.requires_gate:
                    if not self._wait_gate_lock(step.requires_gate, goal_handle):
                        goal_handle.abort()
                        result.success = False
                        result.error_code = "GATE_LOCK_TIMEOUT"
                        result.elapsed_sec = float(time.monotonic() - t0)
                        return result

                ok = self._drive_step(step, goal_handle)
                if not ok and step.phase == "TRANSIT":
                    # Attempt East Cross-Aisle detour
                    result.used_detour_aisle = True
                    self._log_debug("WARN", f"Lane blocked on {step.label}; attempting East Cross-Aisle detour", phase="DETOUR")
                    for dstep in self.planner.build_detour_steps(req.target_zone, float(req.payload_mass_kg)):
                        if not self._drive_step(dstep, goal_handle):
                            goal_handle.abort()
                            result.success = False
                            result.error_code = "PATH_BLOCKED"
                            result.elapsed_sec = float(time.monotonic() - t0)
                            return result
                    continue

                if not ok:
                    goal_handle.abort()
                    result.success = False
                    result.error_code = "PATH_BLOCKED"
                    result.elapsed_sec = float(time.monotonic() - t0)
                    return result

                if step.label == "DECON_CHECKPOINT":
                    self.get_logger().info(
                        f"Quarantine Gate decon checkpoint completed ({step.dwell_sec:.1f}s dwell)."
                    )
                    self._log_debug(
                        "INFO",
                        f"Quarantine Gate decon checkpoint completed ({step.dwell_sec:.1f}s dwell)",
                        phase="DECON",
                    )

            goal_handle.succeed()
            result.success = True
            result.error_code = "OK"
            result.elapsed_sec = float(time.monotonic() - t0)
            self._log_debug(
                "INFO",
                f"Transport SUCCEEDED lane={req.lane} zone={req.target_zone} elapsed={result.elapsed_sec:.1f}s",
                phase="DONE",
            )
            return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ForkliftTransportNode()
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
