"""monitor_bridge 노드 (웹 브리지): ROS 2 제어로 도는 반입 라인의 이벤트와 검사 결과를 검사 모니터(isaacsim/scene/monitoring)로 넘깁니다.

받는 것은 모두 중앙 nuclear_manager 를 거쳐 옵니다 (source_prefix, 기본 /manager/monitor: manager 의 intake_link.py 가 아래
토픽을 그대로 <source_prefix>/sim · layout · <카메라>/inspection_reply · gate_verdict · cam2/verdict 로 넘김).
source_prefix 를 비우면 예전처럼 원래 토픽에서 바로 받습니다 (manager 없이 시험할 때).

ROS 2 제어 (intake_line.sh --control ros) 에서는 Isaac Sim 이 모니터에 직접 붙지 않습니다. Isaac Sim 은 모니터 이벤트를
<sim>/monitor 토픽으로만 내고, 이 노드가 그것과 카메라 노드 · conveyor 노드의 결과를 모니터의 feed (TCP, monitoring/feed.py 와
같은 형식: JSON 한 줄 + 영상) 로 보냅니다. 모니터(monitor_server.py)는 따로 띄웁니다. 이 노드만 모니터에 붙습니다.

INTAKE_CONTROL 에 cams 가 있으면 Isaac Sim 은 영상을 찍어 토픽으로 보내기만 하고 (LiveInspection relay), 판정은
ros2_ws/src/nuclear_intake 의 카메라 노드가 모델을 직접 돌려서 합니다. 그 답과 게이트 판정은 Isaac Sim 이 모르므로 이 노드가 만듭니다.

  받음   <sim>/monitor                             std_msgs/String JSON (Isaac Sim)    -> 그대로 (run · spawn · capture · exit ·
                                                   live · 적재 · 재포장 단계, 영상은 "jpeg" 칸의 base64)
         /intake/<cam1|entrance>/inspection_reply  std_msgs/String JSON (카메라 노드)  -> damage (이상 맵) · label (판독 표시),
                                                   그림은 "jpeg" 칸의 base64 를 이미지로 (모니터가 파일을 읽지 않음)
         /intake/conveyor/gate_verdict             std_msgs/String JSON (conveyor 노드) -> verdict (외형 · 오염 · 라벨 판정, 경로)
         /intake/cam2/verdict                      nuclear_interfaces/DrumVerdict      -> step (적재 탭의 cam2_pickup, stage pickup 만)
         <sim>/layout                              Isaac Sim 라인 배치 (Cam2 허용치, 새 재생 알아채기)
  보냄   검사 모니터 feed (기본 127.0.0.1:47614), ~/status (std_msgs/String JSON, 보낸 · 버린 수)

게이트 판정은 카메라 노드가 판정할 때 (INTAKE_CONTROL 에 cams) Isaac Sim 이 보내지 않으므로 이 노드가 보냅니다
(README 의 "게이트 판정". verdict_resend_s > 0 이면 한 번 더 보냄).
모니터가 떠 있지 않아도 노드와 콜백은 막히지 않습니다 (큐에 쌓다가 넘치면 오래된 것부터 버림).
"""
from __future__ import annotations

import json
import os
import time
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

from nuclear_interfaces.msg import DrumVerdict

from .logic import events
from .logic.sender import FeedSender
from .logic.topics import source_topics

FEED_PORT_ENV = "INTAKE_MONITOR_FEED_PORT"                   # monitoring/feed.py 와 같은 환경 변수 (설정 파일 값보다 먼저)
ENABLE_ENV = "INTAKE_MONITOR"                                # off | 0 | false | no 면 보내지 않음 (monitoring/feed.py 와 같음)
PICKUP_FIELDS = ("drum_index", "camera", "stage", "pickup_measured", "pickup_ok", "pickup_x", "pickup_y", "pickup_offset_m",
                 "pickup_height_error_m", "pickup_tilt_deg", "detail")


def _qos(depth: int, latched: bool = False) -> QoSProfile:
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)


def feed_port(param_port: int) -> int:
    """모니터와 같은 규칙: 환경 변수 INTAKE_MONITOR_FEED_PORT 가 있으면 그 값, 없으면 파라미터."""
    env = os.environ.get(FEED_PORT_ENV, "").strip()
    return int(env) if env else int(param_port)


def disabled_by_env() -> bool:
    return os.environ.get(ENABLE_ENV, "").strip().lower() in ("0", "off", "false", "no")


class MonitorBridgeNode(Node):
    def __init__(self):
        super().__init__("monitor_bridge")
        host = str(self.declare_parameter("host", "127.0.0.1").value)
        port = feed_port(int(self.declare_parameter("port", 47614).value))
        reconnect_s = float(self.declare_parameter("reconnect_s", 2.0).value)
        max_backoff_s = float(self.declare_parameter("max_backoff_s", 10.0).value)
        queue = int(self.declare_parameter("queue", 256).value)
        sim = str(self.declare_parameter("sim_namespace", "/intake/sim").value).rstrip("/")
        cameras = [str(c) for c in self.declare_parameter("camera_nodes", ["cam1", "entrance"]).value]
        gate_topic = str(self.declare_parameter("gate_verdict_topic", "/intake/conveyor/gate_verdict").value)
        pickup_topic = str(self.declare_parameter("pickup_topic", "/intake/cam2/verdict").value)
        prefix = str(self.declare_parameter("source_prefix", "/manager/monitor").value).rstrip("/")
        topics = source_topics(prefix, sim, cameras, gate_topic, pickup_topic)
        self.forward_replies = bool(self.declare_parameter("forward_replies", True).value)
        self.forward_verdict = bool(self.declare_parameter("forward_verdict", True).value)
        self.verdict_resend_s = float(self.declare_parameter("verdict_resend_s", 0.0).value)
        self.forward_pickup = bool(self.declare_parameter("forward_pickup", True).value)
        self.forward_sim = bool(self.declare_parameter("forward_sim", True).value)
        status_hz = float(self.declare_parameter("status_hz", 1.0).value)

        self.counts: Dict[str, int] = dict(damage=0, label=0, verdict=0, step=0, skipped=0, bad=0)
        self.sim_counts: Dict[str, int] = {}                 # Isaac Sim 의 monitor 토픽에서 넘긴 종류별 수
        self._resend: List[Tuple[float, Dict]] = []          # (time.monotonic() 기준 보낼 시각, verdict 이벤트)
        self._pickup_tries: Dict[int, int] = {}
        self._pickup_limits: Optional[Dict] = None
        self._layout_text = ""
        self.session = 0                                     # Isaac Sim 재생 번호 (라인 배치를 받을 때마다)
        self.sender: Optional[FeedSender] = None
        if disabled_by_env():
            self.get_logger().warn(f"{ENABLE_ENV}=off 라 검사 모니터로 보내지 않습니다")
        else:
            self.sender = FeedSender(host, port, queue_size=queue, reconnect_s=reconnect_s, max_backoff_s=max_backoff_s,
                                     log=self.get_logger().info)

        if self.forward_sim:
            self.create_subscription(String, topics["sim"], self._on_sim, _qos(100))
        if self.forward_replies:
            for camera in cameras:
                self.create_subscription(String, topics["replies"][camera], self._on_reply, _qos(100))
        if self.forward_verdict:
            self.create_subscription(String, topics["gate"], self._on_gate, _qos(50))
        if self.forward_pickup:
            self.create_subscription(DrumVerdict, topics["pickup"], self._on_pickup, _qos(50))
        self.create_subscription(String, topics["layout"], self._on_layout, _qos(1, latched=True))
        self.status_pub = self.create_publisher(String, "~/status", _qos(5))
        self.create_timer(0.1, self._flush_resend)
        self.create_timer(1.0 / max(0.1, status_hz), self._publish_status)
        self.get_logger().info(
            f"monitor_bridge: 검사 모니터 feed {host}:{port} 로 보냅니다. 받는 것 "
            f"({'nuclear_manager 를 거쳐' if prefix else '원래 토픽에서 바로'}): "
            + ", ".join(([topics["sim"]] if self.forward_sim else [])
                        + ([topics["replies"][c] for c in cameras] if self.forward_replies else [])
                        + ([topics["gate"]] if self.forward_verdict else []) + ([topics["pickup"]] if self.forward_pickup else [])))

    # ------------------------------------------------------------------ 보내기
    def _send(self, event: Optional[Dict], blob: Optional[bytes] = None) -> None:
        if event is None:
            self.counts["skipped"] += 1
            return
        self.counts[event["type"]] = self.counts.get(event["type"], 0) + 1
        if self.sender is not None:
            self.sender.send(event, blob)

    @staticmethod
    def _json(msg: String) -> Optional[Dict]:
        try:
            data = json.loads(msg.data)
        except ValueError:
            return None
        return data if isinstance(data, dict) else None

    # ------------------------------------------------------------------ 받기
    def _on_layout(self, msg: String) -> None:
        if msg.data == self._layout_text:
            return
        data = self._json(msg)
        if data is None:
            return
        self._layout_text = msg.data
        self.session += 1
        self._resend.clear()                                 # 지난 재생의 판정을 새 화면에 다시 보내지 않게
        self._pickup_tries.clear()
        cams = data.get("cameras") if isinstance(data.get("cameras"), dict) else None
        self._pickup_limits = cams.get("pickup") if cams and isinstance(cams.get("pickup"), dict) else None
        parts = [str(p) for p in data.get("parts") or []]
        if "cams" in parts:
            self.get_logger().info(f"재생 {self.session}: Isaac Sim 의 모니터 이벤트와 카메라 노드의 검사 결과를 모니터로 넘깁니다")
        else:
            self.get_logger().info(f"재생 {self.session}: Isaac Sim 이 검사를 직접 하므로 (parts {parts}) "
                                   "Isaac Sim 의 모니터 이벤트만 넘깁니다")

    def _on_sim(self, msg: String) -> None:
        """Isaac Sim 의 모니터 이벤트를 그대로 넘깁니다. run 은 모니터에 다시 연결할 때마다 먼저 보내도록 기억합니다."""
        item = events.sim_event(self._json(msg))
        if item is None:
            self.counts["bad"] += 1
            return
        event, blob = item
        kind = str(event["type"])
        self.sim_counts[kind] = self.sim_counts.get(kind, 0) + 1
        if self.sender is None:
            return
        if kind == "run":
            self.sender.set_preamble(event)
        if kind == "live" and not self.sender.connected:     # 모니터가 없을 때의 실시간 영상은 쌓지 않음 (지나간 화면)
            return
        self.sender.send(event, blob)

    def _on_reply(self, msg: String) -> None:
        record = self._json(msg)
        if record is None:
            self.counts["bad"] += 1
            return
        self._send(events.reply_event(record), events.reply_image(record))   # 이상 맵 · 판독 표시 그림은 이미지로

    def _on_gate(self, msg: String) -> None:
        gate = self._json(msg)
        if gate is None:
            self.counts["bad"] += 1
            return
        event = events.verdict_event(gate)
        self._send(event)
        if event is not None and self.verdict_resend_s > 0.0:
            self._resend.append((time.monotonic() + self.verdict_resend_s, event))

    def _on_pickup(self, msg: DrumVerdict) -> None:
        if msg.stage != "pickup":
            return
        verdict = {name: getattr(msg, name) for name in PICKUP_FIELDS}
        index = int(msg.drum_index)
        self._pickup_tries[index] = self._pickup_tries.get(index, 0) + 1
        self._send(events.pickup_event(verdict, self._pickup_limits, self._pickup_tries[index]))

    # ------------------------------------------------------------------ 타이머
    def _flush_resend(self) -> None:
        if not self._resend:
            return
        now = time.monotonic()
        due = [event for at, event in self._resend if at <= now]
        if not due:
            return
        self._resend = [(at, event) for at, event in self._resend if at > now]
        for event in due:
            if self.sender is not None:
                self.sender.send(event)

    def _publish_status(self) -> None:
        status = dict(session=self.session, forwarded=dict(self.counts), sim=dict(self.sim_counts), resend_waiting=len(self._resend),
                      feed=None if self.sender is None else self.sender.stats())
        out = String()
        out.data = json.dumps(status, ensure_ascii=False)
        self.status_pub.publish(out)

    def destroy_node(self):
        if self.sender is not None:
            self.sender.close(timeout=1.0)
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = MonitorBridgeNode()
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
