"""ROS 2 standalone decontamination robot arm controller node (/decon_arm/*).

Works standalone on CPU (mock/dry-run verification) with the exact same ROS 2 contract
as `poc6_decon_arm_sim.py --ros2` in Isaac Sim:
- Subscribes to /nova_carter/estop (Bool) -> aborts ANY active stage & closes both tank valves.
- Subscribes to /decon_arm/command_json (String) -> optional JSON start/abort with drum_id/scenario.
- Publishes /decon_arm/status_json (String, 5 Hz) with real-time 36-cell Bq/cm^2 telemetry.
- Services:
    /decon_arm/start_decon (std_srvs/Trigger)
    /decon_arm/abort_decon (std_srvs/Trigger)
"""

from __future__ import annotations

import time

import rclpy

from nuclear_decon_arm.decon_engine import DeconProcessFSM
from nuclear_decon_arm.decon_ros_bridge import DeconRosBridge


class DeconArmNode(DeconRosBridge):
    def __init__(self) -> None:
        fsm = DeconProcessFSM()
        super().__init__(fsm=fsm, default_scenario="loose", node_name="decon_arm_node", publish_hz=5.0)
        self.declare_parameter("scenario", "loose")
        self.declare_parameter("chem_duration_sec", 8.0)
        self.declare_parameter("rinse_duration_sec", 8.0)
        self.declare_parameter("dry_duration_sec", 2.0)

        self.default_scenario = str(self.get_parameter("scenario").value)
        self.fsm.chem_duration_sec = float(self.get_parameter("chem_duration_sec").value)
        self.fsm.rinse_duration_sec = float(self.get_parameter("rinse_duration_sec").value)
        self.fsm.dry_duration_sec = float(self.get_parameter("dry_duration_sec").value)

        self._last_t = time.monotonic()
        self.create_timer(0.1, self._on_tick)

    def _on_tick(self) -> None:
        now = time.monotonic()
        dt = max(0.0, min(0.25, now - self._last_t))
        self._last_t = now
        with self.lock:
            tel = self.fsm.step(dt)
        self.publish_telemetry(tel, now_sec=now)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DeconArmNode()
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
