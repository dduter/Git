"""Mock Action Servers for KUKA #1, KUKA #2, and Forklift B to verify nuclear_manager E2E without teammate nodes.

Serves exact config/ros_contract.yaml actions:
  - /kuka_sorter/scan_and_sort      (ScanAndSort)
  - /kuka_overpack/execute_overpack (ExecuteOverpack)
  - /forklift_b/transport           (ForkliftTransport)
Also publishes /forklift_b/odom along a simulated gate transit path during transport so
nuclear_manager's real-time Shielded Gate Zone Lock (active_gate_holder) can be verified end-to-end.
"""

from __future__ import annotations

import time
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node

from nav_msgs.msg import Odometry
from nuclear_interfaces.action import ExecuteOverpack, ForkliftTransport, ScanAndSort


class MockFacilityServersNode(Node):
    def __init__(self):
        super().__init__("mock_facility_servers_node")
        self.declare_parameter("step_delay_sec", 0.25)
        self.step_delay_sec = float(self.get_parameter("step_delay_sec").value)
        self.cb_group = ReentrantCallbackGroup()

        self.forklift_odom_pub = self.create_publisher(Odometry, "/forklift_b/odom", 10)
        self.kuka1_count = 0
        self.kuka2_count = 0
        self.forklift_count = 0

        self.kuka1_srv = ActionServer(
            self, ScanAndSort, "/kuka_sorter/scan_and_sort",
            execute_callback=self._exec_kuka1,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )
        self.kuka2_srv = ActionServer(
            self, ExecuteOverpack, "/kuka_overpack/execute_overpack",
            execute_callback=self._exec_kuka2,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )
        self.forklift_srv = ActionServer(
            self, ForkliftTransport, "/forklift_b/transport",
            execute_callback=self._exec_forklift,
            goal_callback=lambda _: GoalResponse.ACCEPT,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.cb_group,
        )
        self.get_logger().info("MockFacilityServersNode ready (KUKA #1, KUKA #2, Forklift B)")

    def _pub_forklift_xy(self, x: float, y: float) -> None:
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.w = 1.0
        self.forklift_odom_pub.publish(msg)

    def _exec_kuka1(self, goal_handle) -> ScanAndSort.Result:
        g = goal_handle.request
        self.kuka1_count += 1
        t0 = time.monotonic()
        for idx, phase in enumerate(("SCAN_TOP", "GRASP", "PLACE"), start=1):
            fb = ScanAndSort.Feedback(current_phase=phase, progress_ratio=idx / 3.0)
            goal_handle.publish_feedback(fb)
            time.sleep(self.step_delay_sec)
        goal_handle.succeed()
        res = ScanAndSort.Result(
            success=True, error_code="OK", final_lane=g.target_lane, elapsed_sec=float(time.monotonic() - t0)
        )
        self.get_logger().info(f"[MOCK KUKA #1] Sorted {g.drum_id} -> {g.target_lane} (total={self.kuka1_count})")
        return res

    def _exec_kuka2(self, goal_handle) -> ExecuteOverpack.Result:
        g = goal_handle.request
        self.kuka2_count += 1
        t0 = time.monotonic()
        for idx, phase in enumerate(("APPROACH_DRUM", "LIFT_DRUM", "INSERT_VERTICAL", "RELEASE"), start=1):
            fb = ExecuteOverpack.Feedback(current_phase=phase, progress_ratio=idx / 4.0)
            goal_handle.publish_feedback(fb)
            time.sleep(self.step_delay_sec)
        goal_handle.succeed()
        res = ExecuteOverpack.Result(
            success=True, error_code="OK", post_shield_dose_msvh=0.18, elapsed_sec=float(time.monotonic() - t0)
        )
        self.get_logger().info(f"[MOCK KUKA #2] Overpack sealed {g.drum_id} (total={self.kuka2_count})")
        return res

    def _exec_forklift(self, goal_handle) -> ForkliftTransport.Result:
        g = goal_handle.request
        self.forklift_count += 1
        t0 = time.monotonic()
        gate_y = 2.2 if g.lane == "CLEAN" else -2.5
        # Simulate transit through shielded gate then to bay slot and return
        for phase, xy in (
            ("APPROACH_DOCK", (-1.5, gate_y)),
            ("WAIT_GATE", (0.1, gate_y)),
            ("TRANSIT", (g.dropoff_slot_pose.position.x, gate_y)),
            ("DROP_PALLET", (g.dropoff_slot_pose.position.x, g.dropoff_slot_pose.position.y)),
            ("RETURN", (-2.5, gate_y)),
        ):
            self._pub_forklift_xy(xy[0], xy[1])
            fb = ForkliftTransport.Feedback(current_phase=phase, distance_remaining_m=1.0, current_speed_mps=0.5)
            goal_handle.publish_feedback(fb)
            time.sleep(self.step_delay_sec)
        goal_handle.succeed()
        res = ForkliftTransport.Result(
            success=True, error_code="OK", used_detour_aisle=False, elapsed_sec=float(time.monotonic() - t0)
        )
        self.get_logger().info(
            f"[MOCK FORKLIFT B] Delivered {list(g.drum_ids)} -> Bay {g.target_zone}[{g.target_slot_index}] "
            f"(mass={g.payload_mass_kg:.0f}kg, total={self.forklift_count})"
        )
        return res


def main(args=None):
    rclpy.init(args=args)
    node = MockFacilityServersNode()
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
