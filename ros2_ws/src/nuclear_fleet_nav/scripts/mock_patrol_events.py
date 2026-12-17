"""Standalone Mock External Topic Injector for Nova Carter Patrol Verification.

Simulates teammate-owned topics from config/ros_contract.yaml without needing
nuclear_sim_bridge (팀원 1), nuclear_vision (팀원 4), or Forklift B Nav2:
  1. --dose <mSv/h>         : Publish fake /sim/patrol/dose_msvh (triggers DOSE_SPIKE when >= 1.0)
  2. --fallen-drum <zone>   : Publish fake /vision/patrol_alert (FALLEN_DRUM from Vision)
  3. --forklift-yield       : Publish fake /forklift_b/odom blocking Clean Lane for --hold-sec,
                              then move Forklift B out so Nova Carter yields & resumes automatically.

Usage (after `ros_set && source install/setup.bash`):
  python3 ros2_ws/src/nuclear_fleet_nav/scripts/mock_patrol_events.py --dose 1.8 --duration 15
  python3 ros2_ws/src/nuclear_fleet_nav/scripts/mock_patrol_events.py --fallen-drum B
  python3 ros2_ws/src/nuclear_fleet_nav/scripts/mock_patrol_events.py --forklift-yield --x 26.2 --y 12.35 --hold-sec 10
"""

from __future__ import annotations

import argparse
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Point
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger
from nuclear_interfaces.msg import DoseReading, PatrolAlert


class MockPatrolEventInjector(Node):
    def __init__(self):
        super().__init__("mock_patrol_event_injector")
        self.dose_pub = self.create_publisher(DoseReading, "/sim/patrol/dose_msvh", 10)
        self.alert_pub = self.create_publisher(PatrolAlert, "/vision/patrol_alert", 10)
        self.forklift_pub = self.create_publisher(Odometry, "/forklift_b/odom", 10)
        self.estop_pub = self.create_publisher(Bool, "/nova_carter/estop", 10)
        self.battery_pub = self.create_publisher(Float32, "/nova_carter/battery_pct", 10)
        self.reset_estop_cli = self.create_client(Trigger, "/nova_carter/reset_estop")

    def wait_for_subscriber(self, pub, topic_name: str, timeout_sec: float = 3.0) -> None:
        t0 = time.monotonic()
        while rclpy.ok() and pub.get_subscription_count() == 0 and (time.monotonic() - t0) < timeout_sec:
            rclpy.spin_once(self, timeout_sec=0.1)
        self.get_logger().info(
            f"Topic {topic_name} matched subscribers: {pub.get_subscription_count()}"
        )

    def publish_dose(self, dose_msvh: float, zone_id: str, duration_sec: float) -> None:
        self.wait_for_subscriber(self.dose_pub, "/sim/patrol/dose_msvh")
        self.get_logger().info(
            f"[MOCK 팀원1] Publishing /sim/patrol/dose_msvh = {dose_msvh:.2f} mSv/h "
            f"(zone={zone_id}) for {duration_sec:.1f}s..."
        )
        t0 = time.monotonic()
        while rclpy.ok() and (time.monotonic() - t0) < duration_sec:
            msg = DoseReading()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "map"
            msg.sensor_id = "patrol_carter"
            msg.target_id = zone_id
            msg.dose_rate_msvh = float(dose_msvh)
            msg.cumulative_msv = float(dose_msvh * 0.01)
            msg.estimated_grade = "OUT_OF_RANGE" if dose_msvh > 2.0 else "A"
            msg.is_shielded_overpack = False
            self.dose_pub.publish(msg)
            time.sleep(0.5)
        # Restore normal background dose before exiting so subsequent runs stay clean
        normal = DoseReading()
        normal.header.stamp = self.get_clock().now().to_msg()
        normal.header.frame_id = "map"
        normal.sensor_id = "patrol_carter"
        normal.target_id = zone_id
        normal.dose_rate_msvh = 0.0002
        normal.estimated_grade = "A"
        self.dose_pub.publish(normal)
        self.get_logger().info("[MOCK 팀원1] Restored background dose (0.0002 mSv/h).")

    def publish_fallen_drum(self, zone_id: str, x: float, y: float) -> None:
        self.wait_for_subscriber(self.alert_pub, "/vision/patrol_alert")
        msg = PatrolAlert()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.alert_id = f"VISION_FALLEN_{int(time.time())}"
        msg.alert_type = "FALLEN_DRUM"
        msg.zone_id = zone_id
        msg.position_map = Point(x=float(x), y=float(y), z=0.0)
        msg.snapshot_path = "logs/mock_fallen_drum.png"
        msg.zone_dose_msvh = 0.30
        msg.severity = "HIGH"
        msg.alarm_active = True
        msg.summary = f"[MOCK Vision] Fallen drum detected near Bay {zone_id} at ({x:.2f}, {y:.2f})"
        self.alert_pub.publish(msg)
        time.sleep(0.2)
        self.get_logger().info(f"[MOCK 팀원4] Published FALLEN_DRUM alert for zone={zone_id}.")

    def publish_forklift_yield(self, block_x: float, block_y: float, hold_sec: float) -> None:
        self.wait_for_subscriber(self.forklift_pub, "/forklift_b/odom")
        self.get_logger().info(
            f"[MOCK 지게차] Blocking lane at ({block_x:.2f}, {block_y:.2f}) for {hold_sec:.1f}s "
            f"to trigger Nova Carter YIELD..."
        )
        t0 = time.monotonic()
        while rclpy.ok() and (time.monotonic() - t0) < hold_sec:
            self._send_forklift_xy(block_x, block_y)
            time.sleep(0.25)

        self.get_logger().info("[MOCK 지게차] Moving Forklift B away to West Hall (16.6, 10.2) so Nova Carter resumes...")
        for _ in range(12):
            self._send_forklift_xy(16.6, 10.2)
            time.sleep(0.25)
        self.get_logger().info("[MOCK 지게차] Yield test complete.")

    def _send_forklift_xy(self, x: float, y: float) -> None:
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.child_frame_id = "forklift_b/base_link"
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.orientation.w = 1.0
        self.forklift_pub.publish(msg)

    def trigger_estop(self) -> None:
        self.wait_for_subscriber(self.estop_pub, "/nova_carter/estop")
        self.estop_pub.publish(Bool(data=True))
        time.sleep(0.3)
        self.get_logger().info("[MOCK SAFETY] Published /nova_carter/estop = True")

    def reset_estop(self) -> None:
        if not self.reset_estop_cli.wait_for_service(timeout_sec=3.0):
            self.get_logger().error("Service /nova_carter/reset_estop unavailable")
            return
        fut = self.reset_estop_cli.call_async(Trigger.Request())
        rclpy.spin_until_future_complete(self, fut, timeout_sec=5.0)
        res = fut.result()
        self.get_logger().info(f"[MOCK SAFETY] /nova_carter/reset_estop -> {res}")

    def set_battery(self, pct: float) -> None:
        self.wait_for_subscriber(self.battery_pub, "/nova_carter/battery_pct")
        self.battery_pub.publish(Float32(data=float(pct)))
        time.sleep(0.3)
        self.get_logger().info(f"[MOCK SAFETY] Published /nova_carter/battery_pct = {pct:.1f}%")


def main() -> None:
    parser = argparse.ArgumentParser(description="Inject mock teammate ROS 2 topics for Nova Carter patrol tests")
    parser.add_argument("--dose", type=float, default=None, help="Inject /sim/patrol/dose_msvh (e.g. 1.8)")
    parser.add_argument("--duration", type=float, default=15.0, help="Duration (s) to publish mock dose")
    parser.add_argument("--zone", type=str, default="B", help="Target zone ID for dose alert metadata")
    parser.add_argument("--fallen-drum", type=str, default=None, help="Inject FALLEN_DRUM alert for zone (e.g. B)")
    parser.add_argument("--forklift-yield", action="store_true", help="Inject Forklift B odom to test yield & resume")
    parser.add_argument("--estop", action="store_true", help="Trigger /nova_carter/estop=True")
    parser.add_argument("--reset-estop", action="store_true", help="Call /nova_carter/reset_estop service")
    parser.add_argument("--battery", type=float, default=None, help="Inject /nova_carter/battery_pct (e.g. 15.0)")
    parser.add_argument("--x", type=float, default=26.2, help="X coordinate for mock fallen drum or forklift")
    parser.add_argument("--y", type=float, default=12.35, help="Y coordinate for mock fallen drum or forklift")
    parser.add_argument("--hold-sec", type=float, default=10.0, help="Seconds Forklift B holds position before clearing")
    args = parser.parse_args()

    if (
        args.dose is None
        and args.fallen_drum is None
        and not args.forklift_yield
        and not args.estop
        and not args.reset_estop
        and args.battery is None
    ):
        parser.error("Specify at least one action flag")

    rclpy.init()
    node = MockPatrolEventInjector()
    time.sleep(0.5)  # allow DDS discovery
    try:
        if args.estop:
            node.trigger_estop()
        if args.reset_estop:
            node.reset_estop()
        if args.battery is not None:
            node.set_battery(args.battery)
        if args.dose is not None:
            node.publish_dose(args.dose, args.zone, args.duration)
        if args.fallen_drum is not None:
            node.publish_fallen_drum(args.fallen_drum, args.x, args.y)
        if args.forklift_yield:
            node.publish_forklift_yield(args.x, args.y, args.hold_sec)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
