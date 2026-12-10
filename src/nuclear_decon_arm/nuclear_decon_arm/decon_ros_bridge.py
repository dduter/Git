"""Shared ROS 2 bridge for both CPU standalone decon_node and Isaac Sim PoC 6 (--ros2).

Contract (aligned with config/ros_contract.yaml):
- Publishes : /decon_arm/status_json (std_msgs/String, 5 Hz + immediate on stage/verdict change)
- Subscribes: /nova_carter/estop (std_msgs/Bool) -> aborts ANY active stage & closes both tank valves
- Subscribes: /decon_arm/command_json (std_msgs/String) -> optional JSON {"cmd":"start","drum_id":...,"scenario":...}
- Services  : /decon_arm/start_decon (std_srvs/Trigger)
              /decon_arm/abort_decon (std_srvs/Trigger)
"""

from __future__ import annotations

import json
import threading
import time
from typing import Optional, Tuple

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from nuclear_decon_arm.decon_engine import DeconProcessFSM, DeconTelemetry

ACTIVE_DECON_STAGES = (
    "LOADING",
    "CHEM_SPRAY",
    "RINSE_SPRAY",
    "AIR_DRY",
    "VERIFY",
    "SPOT_RESPRAY",
    "UNLOADING",
)
VALID_SCENARIOS = ("loose", "spot", "fixed")


class DeconRosBridge(Node):
    """Non-blocking ROS 2 interface wrapping a DeconProcessFSM instance."""

    def __init__(
        self,
        fsm: DeconProcessFSM,
        default_scenario: str = "loose",
        node_name: str = "decon_arm_node",
        publish_hz: float = 5.0,
    ) -> None:
        super().__init__(node_name)
        self.fsm = fsm
        self.default_scenario = default_scenario if default_scenario in VALID_SCENARIOS else "loose"
        self.publish_period_sec = 1.0 / max(0.5, float(publish_hz))

        self.lock = threading.Lock()
        self.estop_active = False
        self._drum_seq = 0
        self._last_pub_t = 0.0
        self._last_stage = ""
        self._last_verdict = ""

        self.status_pub = self.create_publisher(String, "/decon_arm/status_json", 10)
        self.create_subscription(Bool, "/nova_carter/estop", self._on_estop, 10)
        self.create_subscription(String, "/decon_arm/command_json", self._on_command_json, 10)
        self.create_service(Trigger, "/decon_arm/start_decon", self._on_start_srv)
        self.create_service(Trigger, "/decon_arm/abort_decon", self._on_abort_srv)

        self.get_logger().info(
            f"{node_name} ready | default_scenario={self.default_scenario} | "
            "srv=/decon_arm/start_decon,/decon_arm/abort_decon | pub=/decon_arm/status_json"
        )

    def start_cycle(self, drum_id: str = "", scenario: str = "") -> Tuple[bool, str]:
        """Attempt to start a 36-cell decon cycle under E-Stop and LRS sump interlocks."""
        with self.lock:
            if self.estop_active:
                return False, "비상정지 작동 중 — 제염 시작 불가"
            if self.fsm.stage in ACTIVE_DECON_STAGES:
                return False, f"제염 진행 중 ({self.fsm.stage}) — 중복 시작 차단"
            ok_sump, msg_sump = self.fsm.can_start()
            if not ok_sump:
                return False, msg_sump

            self._drum_seq += 1
            did = drum_id.strip() if drum_id and drum_id.strip() else f"DRUM_DECON_{self._drum_seq:03d}"
            scen = scenario.strip() if scenario and scenario.strip() in VALID_SCENARIOS else self.default_scenario
            self.fsm.start(drum_id=did, scenario=scen, seed=40 + self._drum_seq)
            msg = f"{did} 36셀 2액형 습식 제염 개시 (scenario={scen})"
            self.get_logger().info(msg)
            return True, msg

    def abort_cycle(self, reason: str = "OPERATOR_ABORT") -> Tuple[bool, str]:
        """Immediately close both tank valves, lock shutters, and abort active cycle."""
        with self.lock:
            if self.fsm.stage in ACTIVE_DECON_STAGES:
                self.fsm.abort(reason)
                msg = f"제염 즉시 중단({reason}) 및 양측 탱크 밸브·셔터 차단 완료"
                self.get_logger().warn(msg)
                return True, msg
            return True, f"제염 대기 상태({self.fsm.stage}) — 밸브 차단 유지"

    def _on_estop(self, msg: Bool) -> None:
        with self.lock:
            self.estop_active = bool(msg.data)
            if self.estop_active and self.fsm.stage in ACTIVE_DECON_STAGES:
                prev_stage = self.fsm.stage
                self.fsm.abort("FACILITY_ESTOP")
                self.get_logger().error(
                    f"Facility E-Stop received during {prev_stage} -> closed decon tank valves & locked shutters"
                )

    def _on_command_json(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"Invalid /decon_arm/command_json payload: {exc}")
            return
        cmd = str(data.get("cmd", "")).strip().lower()
        if cmd == "start":
            self.start_cycle(
                drum_id=str(data.get("drum_id", "")),
                scenario=str(data.get("scenario", "")),
            )
        elif cmd == "abort":
            self.abort_cycle(reason=str(data.get("reason", "COMMAND_ABORT")))

    def _on_start_srv(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ok, message = self.start_cycle()
        res.success = ok
        res.message = message
        return res

    def _on_abort_srv(self, _req: Trigger.Request, res: Trigger.Response) -> Trigger.Response:
        ok, message = self.abort_cycle("OPERATOR_ABORT")
        res.success = ok
        res.message = message
        return res

    def publish_telemetry(self, tel: DeconTelemetry, force: bool = False, now_sec: Optional[float] = None) -> bool:
        """Publish /decon_arm/status_json at publish_hz or immediately on stage/verdict change."""
        now = time.monotonic() if now_sec is None else float(now_sec)
        changed = (tel.stage != self._last_stage) or (tel.verdict != self._last_verdict)
        if not force and not changed and (now - self._last_pub_t) < self.publish_period_sec:
            return False
        payload = tel.to_dict()
        with self.lock:
            payload["estop_active"] = self.estop_active
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        self._last_pub_t = now
        self._last_stage = tel.stage
        self._last_verdict = tel.verdict
        return True

    def spin_once_nonblocking(self) -> None:
        """Pump pending ROS 2 service/topic callbacks without stalling Isaac Sim's physics loop."""
        rclpy.spin_once(self, timeout_sec=0.0)
