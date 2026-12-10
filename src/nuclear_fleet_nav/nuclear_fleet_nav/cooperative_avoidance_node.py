"""ROS 2 Ultra-Lightweight V2V/V2I Cooperative Avoidance Node for Nova Carter.

Subscribes (<1 KB/s total):
- /nova_carter/amcl_pose (geometry_msgs/PoseWithCovarianceStamped)
- /forklift_b/odom (nav_msgs/Odometry)
- /fleet/beacon/forklift_b (std_msgs/String JSON)
- /facility/gate/cmd (std_msgs/String JSON)
- /fleet/drum_beacons (std_msgs/String JSON)
- /vision/patrol_alert (nuclear_interfaces/PatrolAlert, optional if available)

Publishes:
- /nova_carter/virtual_obstacles (sensor_msgs/PointCloud2, frame_id='map', 5 Hz)
- /fleet/beacon/nova_carter (std_msgs/String JSON, 5 Hz)
- /nova_carter/v2x_status (std_msgs/String JSON, 2 Hz)
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String

from nuclear_fleet_nav.cooperative_avoidance import (
    CooperativeAvoidanceEngine,
    pack_xyz_pointcloud2_bytes,
)

try:
    from nuclear_interfaces.msg import PatrolAlert
except Exception:  # pragma: no cover - optional when nuclear_interfaces not sourced
    PatrolAlert = None


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _find_default_zones_yaml() -> Path:
    for p in [*Path(__file__).resolve().parents, Path.cwd(), *Path.cwd().parents]:
        cand = p / "config" / "facility_zones.yaml"
        if cand.is_file():
            return cand
    return Path.home() / "rokey_project_b1_pjt3" / "config" / "facility_zones.yaml"


class CooperativeAvoidanceNode(Node):
    def __init__(self) -> None:
        super().__init__("cooperative_avoidance_node")
        self.declare_parameter("config_dir", str(_find_default_zones_yaml().parent))
        self.declare_parameter("publish_hz", 5.0)
        self.declare_parameter("forklift_ttl_sec", 3.0)
        self.declare_parameter("drum_ttl_sec", 60.0)
        self.declare_parameter("drum_safety_radius_m", 0.42)

        cfg_dir = Path(str(self.get_parameter("config_dir").value))
        zones_yaml = cfg_dir / "facility_zones.yaml"
        self.drum_ttl_sec = float(self.get_parameter("drum_ttl_sec").value)
        pub_hz = max(1.0, float(self.get_parameter("publish_hz").value))

        self.engine = CooperativeAvoidanceEngine.from_yaml(
            zones_yaml,
            forklift_ttl_sec=float(self.get_parameter("forklift_ttl_sec").value),
            drum_safety_radius_m=float(self.get_parameter("drum_safety_radius_m").value),
        )
        self._lock = threading.Lock()
        self._tick_count = 0

        self.pc_pub = self.create_publisher(PointCloud2, "/nova_carter/virtual_obstacles", 10)
        self.beacon_pub = self.create_publisher(String, "/fleet/beacon/nova_carter", 10)
        self.status_pub = self.create_publisher(String, "/nova_carter/v2x_status", 10)

        self.create_subscription(PoseWithCovarianceStamped, "/nova_carter/amcl_pose", self._on_amcl_pose, 10)
        self.create_subscription(Odometry, "/forklift_b/odom", self._on_forklift_odom, 10)
        self.create_subscription(String, "/fleet/beacon/forklift_b", self._on_forklift_beacon, 10)
        self.create_subscription(String, "/facility/gate/cmd", self._on_gate_cmd, 10)
        self.create_subscription(String, "/fleet/drum_beacons", self._on_drum_beacons, 10)
        if PatrolAlert is not None:
            self.create_subscription(PatrolAlert, "/vision/patrol_alert", self._on_patrol_alert, 10)

        self.create_timer(1.0 / pub_hz, self._on_timer)
        self.get_logger().info(
            f"CooperativeAvoidanceNode ready ({pub_hz:.1f} Hz) | "
            "pub=/nova_carter/virtual_obstacles,/fleet/beacon/nova_carter"
        )

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = _yaw_from_quat(q.x, q.y, q.z, q.w)
        with self._lock:
            self.engine.update_self_pose(p.x, p.y, yaw)

    def _on_forklift_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        v = msg.twist.twist.linear
        yaw = _yaw_from_quat(q.x, q.y, q.z, q.w)
        # Convert body-frame twist to approximate map-frame vx/vy
        vx = v.x * math.cos(yaw) - v.y * math.sin(yaw)
        vy = v.x * math.sin(yaw) + v.y * math.cos(yaw)
        with self._lock:
            loaded = self.engine.forklift.loaded if self.engine.forklift is not None else False
            self.engine.update_forklift(p.x, p.y, yaw, vx=vx, vy=vy, loaded=loaded, now_sec=time.monotonic())

    def _on_forklift_beacon(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        if "x" not in d or "y" not in d:
            return
        with self._lock:
            self.engine.update_forklift(
                x=float(d["x"]),
                y=float(d["y"]),
                yaw=float(d.get("yaw", 0.0)),
                vx=float(d.get("vx", 0.0)),
                vy=float(d.get("vy", 0.0)),
                loaded=bool(d.get("loaded", False)),
                now_sec=time.monotonic(),
            )

    def _on_gate_cmd(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        if isinstance(d, dict):
            with self._lock:
                self.engine.update_gate_states(d)

    def _on_drum_beacons(self, msg: String) -> None:
        """Accept JSON list or dict: [{'id': 'D1', 'x': 3.2, 'y': 2.1, 'radius_m': 0.42}, ...]."""
        try:
            payload = json.loads(msg.data)
        except Exception:
            return
        items = payload if isinstance(payload, list) else payload.get("drums", [])
        now = time.monotonic()
        with self._lock:
            for item in items:
                if not isinstance(item, dict) or "x" not in item or "y" not in item:
                    continue
                did = str(item.get("id", f"DRUM_{item['x']:.2f}_{item['y']:.2f}"))
                if item.get("remove"):
                    self.engine.clear_drum(did)
                else:
                    self.engine.register_drum(
                        drum_id=did,
                        x=float(item["x"]),
                        y=float(item["y"]),
                        now_sec=now,
                        radius_m=item.get("radius_m"),
                        ttl_sec=float(item.get("ttl_sec", self.drum_ttl_sec)),
                    )

    def _on_patrol_alert(self, msg) -> None:
        if str(getattr(msg, "alert_type", "")).upper() != "FALLEN_DRUM":
            return
        x = float(getattr(msg, "location_x", 0.0))
        y = float(getattr(msg, "location_y", 0.0))
        did = f"FALLEN_{x:.1f}_{y:.1f}"
        with self._lock:
            self.engine.register_drum(drum_id=did, x=x, y=y, now_sec=time.monotonic(), ttl_sec=self.drum_ttl_sec)

    def _make_pointcloud2(self, points_xyz) -> PointCloud2:
        msg = PointCloud2()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "map"
        msg.height = 1
        msg.width = len(points_xyz)
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(points_xyz)
        msg.is_dense = True
        msg.data = pack_xyz_pointcloud2_bytes(points_xyz)
        return msg

    def _on_timer(self) -> None:
        now = time.monotonic()
        with self._lock:
            pts = self.engine.build_virtual_obstacle_points(now)
            advisory = self.engine.compute_advisory(now)
            pose = self.engine.self_pose

        self.pc_pub.publish(self._make_pointcloud2(pts))

        beacon = {
            "robot_id": "nova_carter",
            "priority": "NORMAL",
            "x": round(pose[0], 3) if pose else None,
            "y": round(pose[1], 3) if pose else None,
            "yaw": round(pose[2], 3) if pose else None,
            "mode": advisory["mode"],
            "recommended_max_mps": advisory["recommended_max_mps"],
            "virtual_obstacle_points": len(pts),
        }
        self.beacon_pub.publish(String(data=json.dumps(beacon, ensure_ascii=False)))

        self._tick_count += 1
        if self._tick_count % 2 == 0:
            advisory["virtual_obstacle_points"] = len(pts)
            self.status_pub.publish(String(data=json.dumps(advisory, ensure_ascii=False)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CooperativeAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
