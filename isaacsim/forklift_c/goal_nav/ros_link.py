"""goal_nav 의 ROS 2 연결 (Isaac Sim · 기구학 모델 쪽): TCP 명령 포트와 같은 JSON 을 ROS 2 토픽으로도 주고받습니다.

ROS 2 노드 (ros2_ws/src/forklift_c/nuclear_forklift_goal_nav 의 goal_nav) 가 액션 (nuclear_interfaces/action/ForkliftNavigate) 을 받아
이 토픽으로 명령을 보내고, 진행 상황 · 상태를 받아 액션 피드백 · 결과로 돌려줍니다. 계획 · 추종은 여기 (Isaac Sim) 에서 합니다.
Isaac Sim 의 rclpy (jazzy, 파이썬 3.11) 는 nuclear_interfaces 를 쓰지 못하므로 경계는 std_msgs/String (JSON) 만 씁니다
(반입 라인 conveyor_diverter/ros_control.py 와 같은 방식).

토픽 (config/goal_nav.yaml 의 ros.namespace, 기본 /forklift_c/sim)
  command       ROS -> 여기   명령 한 줄 (command_link.parse_command 와 같은 꼴, JSON 또는 단어):
                              goto · queue (goal | pose, id) · cancel (id) · stop · clear · list · status. req 를 붙이면 답에 그대로 돌려줌
  reply         여기 -> ROS   명령마다 답 (ok, id, req, error ...)
  events        여기 -> ROS   진행 상황: accepted · queued · stopping · planning · planned (+ path) · driving ·
                              arrived · failed · preempted · cancelled (끝난 것에는 pose_err · result)
  state         여기 -> ROS   상태 (ros.state_hz): t, state, pose [x, y, 도], speed_mps, steer_rad, active, queue, remaining_m
  destinations  여기 -> ROS   목적지 목록 (latched: 늦게 붙어도 받음)

ROS_DOMAIN_ID · RMW 는 실행할 때의 환경 변수입니다 (goal_nav.sh --ros 가 정함).
Isaac Sim 에서는 isaacsim.ros2.bridge 를 켠 뒤 (run_isaac.py) 그 확장이 올린 rclpy 를, run_cpu.py 에서는 ROS 2 jazzy 를 source 한
셸의 rclpy 를 씁니다.
"""
from __future__ import annotations

import json
import queue
import threading
from typing import Callable, Dict, List, Optional, Sequence, Tuple

from forklift_c.goal_nav.command_link import parse_command

DEFAULT_NAMESPACE = "/forklift_c/sim"
NODE_NAME = "forklift_c_sim_link"
TOPICS = ("command", "reply", "events", "state", "destinations")


def ros_settings(cfg: Dict, namespace: str = "") -> Dict:
    r = cfg.get("ros") or {}
    ns = str(namespace or r.get("namespace", DEFAULT_NAMESPACE)).rstrip("/")
    if not ns.startswith("/"):
        ns = "/" + ns
    return {"namespace": ns, "state_hz": float(r.get("state_hz", 10.0)), "node_name": str(r.get("node_name", NODE_NAME))}


def topic(namespace: str, name: str) -> str:
    return f"{namespace.rstrip('/')}/{name}"


class RosClient:
    """ROS 2 로 온 명령 하나의 보낸 쪽 (GoalSession 이 conn 으로 넘김). 답에 id · req 를 그대로 붙이려고 둠."""

    def __init__(self, msg: Dict):
        self.id = msg.get("id")
        self.req = msg.get("req")

    def __repr__(self) -> str:
        return f"RosClient(id={self.id!r}, req={self.req!r})"


class RosCommandLink:
    """CommandServer 와 같은 꼴 (poll · send · broadcast · close) + 상태 발행 (state_due · publish_state).

    받기는 따로 도는 executor 스레드에서 큐에 쌓고, poll() 이 시뮬레이션 한 걸음마다 꺼냅니다. 보내기는 부른 스레드에서.
    """

    def __init__(self, namespace: str = DEFAULT_NAMESPACE, *, destinations: Sequence[Dict] = (), state_hz: float = 10.0,
                 node_name: str = NODE_NAME, log: Callable[[str], None] = print):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String

        self.namespace = namespace
        self.log = log
        self._rclpy, self._String = rclpy, String
        self._inbox: "queue.Queue[Tuple[RosClient, Dict]]" = queue.Queue()
        self._state_every = 1.0 / max(1e-3, float(state_hz))
        self._next_state = 0.0
        self._bad = 0
        self._closed = False
        self.received = 0
        self.published = {name: 0 for name in TOPICS if name != "command"}
        self._context = Context()
        # Ctrl+C 는 Isaac Sim (또는 run_cpu) 이 받도록 rclpy 의 시그널 처리기를 걸지 않습니다
        rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        try:
            self._node = rclpy.create_node(node_name, context=self._context)
            reliable = lambda depth: QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth,  # noqa: E731
                                                reliability=ReliabilityPolicy.RELIABLE)
            latched = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self._pub = dict(
                reply=self._node.create_publisher(String, topic(namespace, "reply"), reliable(50)),
                events=self._node.create_publisher(String, topic(namespace, "events"), reliable(200)),
                state=self._node.create_publisher(String, topic(namespace, "state"), reliable(5)),
                destinations=self._node.create_publisher(String, topic(namespace, "destinations"), latched),
            )
            self._node.create_subscription(String, topic(namespace, "command"), self._on_command, reliable(50))
            self._executor = SingleThreadedExecutor(context=self._context)
            self._executor.add_node(self._node)
        except BaseException:
            rclpy.shutdown(context=self._context)
            raise
        self._thread = threading.Thread(target=self._spin, name="goal-nav-ros2", daemon=True)
        self._thread.start()
        self._publish("destinations", {"destinations": list(destinations)})

    # ---------------- 받기 (executor 스레드) ----------------
    def _spin(self) -> None:
        while not self._closed:
            try:
                self._executor.spin_once(timeout_sec=0.05)
            except Exception as exc:                        # 닫는 중이 아니면 알리고 계속
                if self._closed:
                    return
                self.log(f"[goal_nav] ROS 2 받기: {exc!r}")

    def _on_command(self, msg) -> None:
        try:
            d = parse_command(msg.data)
        except (ValueError, TypeError) as exc:
            self._bad += 1
            if self._bad <= 5:
                self.log(f"[goal_nav] ROS 2 명령을 버림: {exc}")
            req = None
            try:
                raw = json.loads(msg.data)
                req = raw.get("req") if isinstance(raw, dict) else None
            except ValueError:
                pass
            self._publish("reply", {"ok": False, "error": f"명령을 읽지 못함: {exc}", "req": req})
            return
        if d:
            self.received += 1
            self._inbox.put((RosClient(d), d))

    # ---------------- CommandServer 와 같은 꼴 ----------------
    def poll(self) -> List[Tuple[RosClient, Dict]]:
        out = []
        while True:
            try:
                out.append(self._inbox.get_nowait())
            except queue.Empty:
                return out

    def send(self, conn, reply: Dict) -> None:
        msg = dict(reply)
        if isinstance(conn, RosClient):
            if conn.id is not None and msg.get("id") is None:
                msg["id"] = conn.id
            if conn.req is not None:
                msg["req"] = conn.req
        self._publish("reply", msg)

    def broadcast(self, event: Dict) -> None:
        self._publish("events", event)

    def state_due(self, t: float) -> bool:
        return t + 1e-9 >= self._next_state

    def publish_state(self, t: float, status: Dict) -> None:
        self._next_state = t + self._state_every
        self._publish("state", dict(status, t=round(float(t), 3)))

    def stats(self) -> Dict:
        return {"namespace": self.namespace, "received": self.received, "published": dict(self.published), "bad": self._bad}

    def _publish(self, name: str, data: Dict) -> None:
        if self._closed:
            return
        m = self._String()
        m.data = json.dumps(data, ensure_ascii=False, default=_plain)
        self._pub[name].publish(m)
        self.published[name] += 1

    def close(self, timeout: float = 2.0) -> None:
        if self._closed:
            return
        self._closed = True
        self._thread.join(timeout)
        try:
            self._executor.shutdown(timeout_sec=timeout)
            self._node.destroy_node()
        finally:
            self._rclpy.shutdown(context=self._context)


def _plain(v):
    """numpy 값 등 JSON 으로 바로 안 되는 것."""
    try:
        return v.item()
    except AttributeError:
        pass
    try:
        return list(v)
    except TypeError:
        return str(v)


def open_ros(args, cfg: Dict, destinations: Dict, log: Callable[[str], None] = print) -> Optional[RosCommandLink]:
    """--ros 면 ROS 2 연결을 엶 (못 열면 끝냄: ROS 2 노드가 기다리다 끊기는 일이 없게)."""
    if not getattr(args, "ros", False):
        return None
    import os

    rs = ros_settings(cfg, getattr(args, "ros_namespace", "") or "")
    try:
        link = RosCommandLink(rs["namespace"], destinations=[d.public() for d in destinations.values()],
                              state_hz=rs["state_hz"], node_name=rs["node_name"], log=log)
    except Exception as exc:
        log(f"[goal_nav] ROS 2 연결을 열지 못했습니다 ({exc!r}).\n"
            "  Isaac Sim: goal_nav.sh --ros 로 띄웠는지 (jazzy 라이브러리 · ROS_DISTRO · RMW), 출력에 'ROS2 Bridge startup failed' 가 있는지\n"
            "  --cpu: ROS 2 jazzy 를 source 한 셸인지 (source /opt/ros/jazzy/setup.bash)")
        raise SystemExit(2)
    log(f"[goal_nav] ROS 2 (도메인 {os.environ.get('ROS_DOMAIN_ID', '0')}): {rs['namespace']}/command 로 명령을 받고 "
        f"events · state · reply 로 알립니다. 액션 노드: ros2 launch nuclear_forklift_goal_nav goal_nav.launch.py")
    return link
