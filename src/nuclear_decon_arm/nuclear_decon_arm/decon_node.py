"""ROS 2 standalone decontamination robot arm controller node (/decon_arm/*).

Works both standalone on CPU (mock/dry-run verification) and bridged with Isaac Sim.
- Subscribes to /nova_carter/estop (Bool) so Facility E-Stop immediately closes both tank valves.
- Publishes /decon_arm/status_json (String, 5 Hz) with real-time 32-cell Bq/cm^2 telemetry.
- Services:
    /decon_arm/start_decon (std_srvs/Trigger)
    /decon_arm/abort_decon (std_srvs/Trigger)
"""

from __future__ import annotations

import json
import threading
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from nuclear_decon_arm.decon_engine import DeconProcessFSM


class DeconArmNode(Node):
    def __init__(self):
        super().__init__("decon_arm_node")
        self.declare_parameter("scenario", "loose")
        self.declare_parameter("chem_duration_sec", 8.0)
        self.declare_parameter("rinse_duration_sec", 8.0)
        self.declare_parameter("dry_duration_sec", 2.0)

        self.scenario = str(self.get_parameter("scenario").value)
        self.fsm = DeconProcessFSM(
            chem_duration_sec=float(self.get_parameter("chem_duration_sec").value),
            rinse_duration_sec=float(self.get_parameter("rinse_duration_sec").value),
            dry_duration_sec=float(self.get_parameter("dry_duration_sec").value),
        )
        self._lock = threading.Lock()
        self._estop_active = False
        self._drum_seq = 0
        self._last_t = time.monotonic()

        self.status_pub = self.create_publisher(String, "/decon_arm/status_json", 10)
        self.create_subscription(Bool, "/nova_carter/estop", self._on_estop, 10)
        self.create_service(Trigger, "/decon_arm/start_decon", self._on_start_srv)
        self.create_service(Trigger, "/decon_arm/abort_decon", self._on_abort_srv)

        self.create_timer(0.1, self._on_tick)
        self.get_logger().info(f"DeconArmNode ready (scenario={self.scenario})")

    def _on_estop(self, msg: Bool) -> None:
        with self._lock:
            self._estop_active = bool(msg.data)
            if self._estop_active and self.fsm.stage in ("CHEM_SPRAY", "RINSE_SPRAY", "AIR_DRY"):
                self.fsm.abort("FACILITY_ESTOP")
                self.get_logger().error("Facility E-Stop received -> closed decon tank valves & aborted cycle")

    def _on_start_srv(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        with self._lock:
            if self._estop_active:
                res.success = False
                res.message = "비상정지 작동 중 — 제염 시작 불가"
                return res
            ok_sump, msg_sump = self.fsm.can_start()
            if not ok_sump:
                res.success = False
                res.message = msg_sump
                return res
            self._drum_seq += 1
            did = f"DRUM_DECON_{self._drum_seq:03d}"
            self.fsm.start(drum_id=did, scenario=self.scenario, seed=40 + self._drum_seq)
            res.success = True
            res.message = f"{did} 2액형 습식 제염 개시 (scenario={self.scenario})"
            return res

    def _on_abort_srv(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        with self._lock:
            self.fsm.abort("OPERATOR_ABORT")
            res.success = True
            res.message = "제염 즉시 중단 및 양측 탱크 밸브 차단 완료"
            return res

    def _on_tick(self) -> None:
        now = time.monotonic()
        dt = max(0.0, min(0.25, now - self._last_t))
        self._last_t = now
        with self._lock:
            tel = self.fsm.step(dt)
            payload = tel.to_dict()
            payload["estop_active"] = self._estop_active
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))


def main(args=None):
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
