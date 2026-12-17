"""순찰로봇의 ROS 2 제어 연결 (Isaac Sim 쪽): 센서·촬영·문 상태를 내보내고 ROS 2 노드의 명령을 받아 실행부에 씁니다.

`project` 브랜치 반입 라인(`conveyor_diverter/ros_control.py`)과 동일한 규약을 따릅니다:
- `PATROL_CONTROL` (`patrol_sim.sh --control`) 로 어느 부분을 ROS 2 노드가 제어할지 고릅니다:
    `local` (기본 단독)  Isaac Sim 안의 내장 제어기(`StandalonePatrolRig`)가 주행
    `ros` (또는 `all`)   ROS 2 노드(`/patrol/{manager, navigator, inspector}`)가 모든 부분(`drive,cam,dose,gates`) 제어
    `drive,...`         쉼표로 고른 부분
- 격리된 `rclpy.context.Context()` 와 전용 백그라운드 `MultiThreadedExecutor` 스레드를 쓰므로,
  통합 시뮬레이터 안에서 반입 라인의 `SimControlLink` 와 동시에 띄워도 `rclpy.init()` 충돌이 전혀 없습니다.
- `layout` 은 `TRANSIENT_LOCAL` (latched) QoS 로 1회 발행하며, 받은 명령은 스레드 안전 큐를 거쳐 물리 스텝에 반영됩니다.
- `control_parts`, `load_config`, `parse_drive_cmd`, `LatencyMeter`, 그리고 `start_ros=False` 인 `PatrolSimControlLink` 는
  Isaac Sim · `rclpy` 없이 CPU 단위 테스트에서 바로 실행됩니다.
"""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import json
import base64
import os
from pathlib import Path
import queue
import threading
from typing import Any, Callable, Deque, Dict, FrozenSet, List, Optional, Sequence, Tuple

import yaml

FEATURE_DIR = Path(__file__).resolve().parent
CONFIG = FEATURE_DIR / "config" / "ros_control.yaml"

CONTROL_ENV = "PATROL_CONTROL"
PARTS: Tuple[str, ...] = ("drive", "cam", "dose", "gates")
PATROL_CONTROL_PARTS: FrozenSet[str] = frozenset(PARTS)
NODE_NAME = "patrol_sim_link"


def control_parts(text: Optional[str] = None) -> Tuple[str, ...]:
    """`PATROL_CONTROL` 값 -> ROS 2 노드가 맡을 부분 튜플. `()` = 모두 Isaac Sim 내장(`local`)."""
    raw = (os.environ.get(CONTROL_ENV, "") if text is None else str(text)).strip().lower()
    if raw in ("", "local", "off", "none", "0", "false"):
        return ()
    if raw in ("ros", "all", "on", "*"):
        return PARTS
    chosen = tuple(dict.fromkeys(tok.strip() for tok in raw.split(",") if tok.strip()))
    unknown = [p for p in chosen if p not in PATROL_CONTROL_PARTS]
    if not chosen or unknown:
        raise ValueError(f"{CONTROL_ENV} 는 local, ros(all) 또는 쉼표로 고른 {PARTS} 입니다: {text!r}")
    return chosen


def parse_patrol_control(spec: Optional[str] = None) -> FrozenSet[str]:
    """하위 호환 집합 반환 헬퍼 (인자 생략 시 환경변수 없으면 `'ros'` 기본)."""
    if spec is None and CONTROL_ENV not in os.environ:
        return PATROL_CONTROL_PARTS
    return frozenset(control_parts(spec))


@dataclass(frozen=True)
class ControlConfig:
    namespace: str = "/patrol/sim"
    command_timeout_s: float = 1.0
    telemetry_hz: float = 2.0

    def topic(self, relative_name: str) -> str:
        return f"{self.namespace.rstrip('/')}/{relative_name.lstrip('/')}"


def load_config(config_path: Optional[Path] = None) -> ControlConfig:
    path = Path(config_path or CONFIG)
    if not path.is_file():
        return ControlConfig()
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    ns = str(data.get("namespace") or "/patrol/sim").strip()
    timeout_s = max(0.1, float(data.get("command_timeout_s", 1.0)))
    hz = max(0.2, float(data.get("telemetry_hz", 2.0)))
    return ControlConfig(namespace=ns, command_timeout_s=timeout_s, telemetry_hz=hz)


@dataclass(frozen=True)
class DriveCommand:
    seq: int
    mode: str
    run: bool
    estop: bool = False
    session_id: str = ""
    reset_seq: int = 0


def parse_drive_cmd(raw: Dict[str, Any] | str) -> DriveCommand:
    data = raw if isinstance(raw, dict) else json.loads(raw)
    if not isinstance(data, dict):
        raise ValueError("drive_cmd 는 JSON 객체입니다")
    raw_seq = data.get("seq", 0)
    if isinstance(raw_seq, bool) or not isinstance(raw_seq, int) or raw_seq < 0:
        raise ValueError(f"drive_cmd.seq 는 0 이상의 정수입니다: {raw_seq!r}")
    raw_reset_seq = data.get("reset_seq", 0)
    if isinstance(raw_reset_seq, bool) or not isinstance(raw_reset_seq, int) or raw_reset_seq < 0:
        raise ValueError(f"drive_cmd.reset_seq 는 0 이상의 정수입니다: {raw_reset_seq!r}")
    run = bool(data.get("run", False))
    estop = bool(data.get("estop", False))
    mode = str(data.get("mode") or ("ESTOP" if estop else ("RUN" if run else "IDLE"))).upper()
    session_id = str(data.get("session_id") or "")
    return DriveCommand(
        seq=raw_seq, mode=mode, run=run, estop=estop, session_id=session_id, reset_seq=raw_reset_seq
    )


class LatencyMeter:
    """센서 발송 순번/시각 대비 명령 적용 지연 계측기 (시뮬레이션 초)."""

    def __init__(self, keep: int = 1024) -> None:
        self._sent: Dict[int, float] = {}
        self._order: Deque[int] = deque()
        self._keep = int(keep)
        self.samples = 0
        self.total = 0.0
        self.min: Optional[float] = None
        self.max: Optional[float] = None
        self.last: Optional[float] = None

    def sent(self, seq: int, t: float) -> None:
        self._sent[seq] = float(t)
        self._order.append(seq)
        while len(self._order) > self._keep:
            self._sent.pop(self._order.popleft(), None)

    def applied(self, seq: int, t: float) -> Optional[float]:
        start = self._sent.get(seq)
        if start is None:
            return None
        lag = max(0.0, float(t) - start)
        self.samples += 1
        self.total += lag
        self.min = lag if self.min is None else min(self.min, lag)
        self.max = lag if self.max is None else max(self.max, lag)
        self.last = lag
        return lag

    def summary(self) -> Dict[str, Any]:
        if not self.samples:
            return {"samples": 0}
        return {
            "samples": self.samples,
            "mean_s": round(self.total / self.samples, 4),
            "min_s": round(float(self.min), 4),
            "max_s": round(float(self.max), 4),
            "last_s": round(float(self.last), 4),
        }


class PatrolSimControlLink:
    """`/patrol/sim/*` 표준 메시지 경계와 `PatrolRuntime` 물리 스텝을 잇는 링크.

    - `start_ros=True` (또는 `ros_node` 전달) 시 ROS 2 퍼블리셔·구독자를 생성합니다.
    - `ros_node=None, start_ros=True` 이면 `project` 브랜치 `SimControlLink` 와 동일하게
      독립 `rclpy.context.Context()` + 백그라운드 `MultiThreadedExecutor` 스레드를 띄웁니다.
    - `ros_node=None, start_ros=False` (기본) 이면 `rclpy` 없이 순수 인메모리 큐 모드로 동작해 CPU 단위 테스트가 가능합니다.
    """

    def __init__(
        self,
        ros_node: Any = None,
        *,
        config: Optional[ControlConfig] = None,
        control: Optional[str] = "ros",
        zones_file: str = "facility_zones.yaml",
        watchdog_timeout_sec: Optional[float] = None,
        telemetry_period_sec: Optional[float] = None,
        start_ros: bool = False,
        require_facility_estop: bool = False,
        cmd_vel_stop_pub: Any = None,
        on_error: Optional[Callable[[str], None]] = None,
    ) -> None:
        self.config = config or load_config()
        self.parts: Tuple[str, ...] = control_parts("ros" if control is None else control)
        self.control_parts: FrozenSet[str] = frozenset(self.parts)
        self.zones_file = str(zones_file)
        self.watchdog_timeout_sec = (
            max(0.1, float(watchdog_timeout_sec))
            if watchdog_timeout_sec is not None
            else self.config.command_timeout_s
        )
        self.telemetry_period_sec = (
            max(0.05, float(telemetry_period_sec))
            if telemetry_period_sec is not None
            else (1.0 / max(0.2, self.config.telemetry_hz))
        )
        self._on_error = on_error or (lambda text: print(text, flush=True))

        self._lock = threading.Lock()
        self._latest_drive: Optional[DriveCommand] = None
        self._drive_cmd_Dirty: bool = False
        self._cam_queue: "queue.Queue[Dict[str, Any]]" = queue.Queue()
        self._gate_queue: "queue.Queue[Dict[str, Any]]" = queue.Queue()

        self._last_drive_cmd_sim_t: Optional[float] = None
        self._drive_run_requested: bool = False
        self._drive_mode: str = "IDLE"
        self._facility_estop = False
        # 중앙 시설 비상정지 상태를 아직 못 받았으면 '모름'. 필수이거나 퍼블리셔가 보이는데 값이 안 왔으면 정지로 봅니다.
        self._facility_estop_known: bool = False
        self._require_facility_estop: bool = bool(
            require_facility_estop or os.environ.get("PATROL_REQUIRE_FACILITY_ESTOP", "").strip().lower() in ("1", "true", "yes")
        )
        self._facility_estop_sub_topic: str = self.config.topic("facility_estop")
        self._last_drive_seq: Optional[int] = None
        self._stale_drive_cmds: int = 0
        self._topic_estop: bool = False
        self._drive_cmd_estop: bool = False
        self._estop_session_id: str = ""
        self._restart_estop_hold: bool = False
        self._last_telemetry_t: float = -1e9
        self._layout_published: bool = False
        self._bad_messages: int = 0
        self.latency = LatencyMeter()

        self._rclpy = None
        self._context = None
        self._executor = None
        self._thread: Optional[threading.Thread] = None
        self._owns_context: bool = False
        self._closed: bool = False
        self.ros_node = ros_node

        self._pub_captures = None
        self._pub_dose = None
        self._pub_gates_state = None
        self._pub_gates_events = None
        self._pub_layout = None
        self._pub_sim_state = None
        self._pub_cmd_vel_stop = cmd_vel_stop_pub

        # 주행을 Isaac Sim 이 직접 하는 local 모드여도 ROS 가 켜져 있으면 비상정지 토픽은 반드시 구독합니다.
        if ros_node is not None or start_ros:
            self._init_ros(ros_node)

    def _init_ros(self, external_node: Any) -> None:
        import rclpy
        from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
        from rclpy.context import Context
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from geometry_msgs.msg import Twist
        from std_msgs.msg import Bool, String

        self._rclpy = rclpy
        self._String = String
        self._Twist = Twist

        latched = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        reliable = lambda depth: QoSProfile(  # noqa: E731
            history=HistoryPolicy.KEEP_LAST,
            depth=depth,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        if external_node is None:
            self._context = Context()
            rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
            self._owns_context = True
            node = rclpy.create_node(NODE_NAME, context=self._context)
            self.ros_node = node
        else:
            node = external_node

        try:
            cb_group = MutuallyExclusiveCallbackGroup()
            self._pub_layout = node.create_publisher(String, self.config.topic("layout"), latched)
            self._pub_sim_state = node.create_publisher(String, self.config.topic("state"), reliable(5))
            node.create_subscription(
                Bool, self.config.topic("estop"), self._on_estop_msg, reliable(10), callback_group=cb_group
            )

            node.create_subscription(
                Bool, self.config.topic("facility_estop"), self._on_facility_estop_msg, latched, callback_group=cb_group
            )
            if "drive" in self.control_parts:
                node.create_subscription(
                    String, self.config.topic("drive_cmd"), self._on_drive_cmd_msg, reliable(10), callback_group=cb_group
                )
                if self._pub_cmd_vel_stop is None:
                    self._pub_cmd_vel_stop = node.create_publisher(Twist, "/nova_carter/cmd_vel", reliable(10))

            if "cam" in self.control_parts:
                self._pub_captures = node.create_publisher(String, self.config.topic("cam/captures"), reliable(50))
                node.create_subscription(
                    String,
                    self.config.topic("cam/request"),
                    self._on_cam_request_msg,
                    reliable(50),
                    callback_group=cb_group,
                )

            if "dose" in self.control_parts:
                self._pub_dose = node.create_publisher(String, self.config.topic("dose"), reliable(10))

            if "gates" in self.control_parts:
                self._pub_gates_state = node.create_publisher(String, self.config.topic("gates/state"), reliable(5))
                self._pub_gates_events = node.create_publisher(String, self.config.topic("gates/events"), reliable(50))
                node.create_subscription(
                    String,
                    self.config.topic("gates/cmd"),
                    self._on_gates_cmd_msg,
                    reliable(50),
                    callback_group=cb_group,
                )

            if self._owns_context:
                self._executor = MultiThreadedExecutor(num_threads=2, context=self._context)
                self._executor.add_node(node)
                self._thread = threading.Thread(target=self._spin, name="patrol-ros2-control", daemon=True)
                self._thread.start()
        except BaseException:
            if self._owns_context and self._context is not None:
                rclpy.shutdown(context=self._context)
            raise

    def _spin(self) -> None:
        while not self._closed:
            try:
                self._executor.spin_once(timeout_sec=0.05)
            except Exception as exc:
                if self._closed:
                    return
                self._on_error(f"[PatrolSimControlLink] ROS 2 spin error: {exc!r}")

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._thread is not None:
            self._thread.join(timeout=1.5)
        if self._owns_context and self._rclpy is not None and self._context is not None:
            try:
                if self._executor is not None and self.ros_node is not None:
                    self._executor.remove_node(self.ros_node)
                if self.ros_node is not None:
                    self.ros_node.destroy_node()
            finally:
                self._rclpy.shutdown(context=self._context)

    def _bad(self, what: str, exc: Exception) -> None:
        self._bad_messages += 1
        if self._bad_messages <= 5:
            self._on_error(f"[PatrolSimControlLink] 잘못된 {what} 무시 ({exc})")

    # ------------------------------------------------------------------
    # Queue Producers (ROS 2 executor thread or direct CPU test injection)
    # ------------------------------------------------------------------
    def enqueue_estop(self, active: bool) -> None:
        with self._lock:
            self._topic_estop = bool(active)

    def enqueue_drive_cmd(self, payload: Dict[str, Any] | str) -> None:
        try:
            cmd = parse_drive_cmd(payload)
        except Exception as exc:
            self._bad("drive_cmd", exc)
            return
        with self._lock:
            last = self._last_drive_seq
            currently_estopped = bool(self._drive_cmd_estop or self._topic_estop or self._restart_estop_hold)
            session_reset_accepted = False
            if cmd.estop:
                if cmd.session_id:
                    self._estop_session_id = cmd.session_id
            elif currently_estopped:
                # 비상정지 상태에서 순찰 매니저가 재시작해(seq=1 또는 새 session_id) 리셋 없이(reset_seq=0)
                # estop=False 를 보내면 정지를 풀지 않습니다. 운전원 reset_estop(reset_seq>0) 으로만 해제합니다.
                session_changed = bool(self._estop_session_id) and (cmd.session_id != self._estop_session_id)
                restarted_unreset = (cmd.reset_seq <= 0) and (cmd.seq == 1 or session_changed)
                if restarted_unreset:
                    self._restart_estop_hold = True
                    self._stale_drive_cmds += 1
                    return
                if (self._restart_estop_hold or session_changed) and cmd.reset_seq > 0:
                    self._restart_estop_hold = False
                    self._estop_session_id = cmd.session_id
                    session_reset_accepted = True
            # 늦게 도착한 옛 명령(작은 seq)이 최신 정지를 덮지 못하게 합니다.
            # seq 0 은 순번 없음, seq 1 은 (비상정지 중이 아닐 때) 매니저 재시작으로 보고 받습니다.
            # 새 세션의 운전원 리셋(session_reset_accepted)과 비상정지 명령은 항상 받습니다.
            if not cmd.estop and not session_reset_accepted and cmd.seq > 1 and last is not None and cmd.seq <= last:
                self._stale_drive_cmds += 1
                return
            if cmd.seq > 0:
                if session_reset_accepted or last is None or cmd.seq > last or cmd.seq == 1:
                    self._last_drive_seq = cmd.seq
            self._latest_drive = cmd
            self._drive_cmd_Dirty = True

    def enqueue_cam_request(self, payload: Dict[str, Any] | str) -> None:
        try:
            body = payload if isinstance(payload, dict) else json.loads(payload)
            if not isinstance(body, dict):
                raise ValueError("JSON 객체가 아님")
        except Exception as exc:
            self._bad("cam/request", exc)
            return
        self._cam_queue.put(dict(body))

    def enqueue_gate_cmd(self, payload: Dict[str, Any] | str) -> None:
        try:
            body = payload if isinstance(payload, dict) else json.loads(payload)
            if not isinstance(body, dict):
                raise ValueError("JSON 객체가 아님")
        except Exception as exc:
            self._bad("gates/cmd", exc)
            return
        self._gate_queue.put(dict(body))

    def _on_facility_estop_msg(self, msg: Any) -> None:
        with self._lock:
            self._facility_estop = bool(msg.data)
            self._facility_estop_known = True

    def _facility_estop_unknown_hold(self) -> bool:
        """시설 비상정지 값을 아직 못 받았는데 필수이거나 퍼블리셔(중앙 매니저)가 있으면 True (정지 유지)."""
        if self._facility_estop_known:
            return False
        if self._require_facility_estop:
            return True
        if self.ros_node is None:
            return False
        try:
            return int(self.ros_node.count_publishers(self._facility_estop_sub_topic)) > 0
        except Exception:  # noqa: BLE001
            return True

    def _on_estop_msg(self, msg: Any) -> None:
        self.enqueue_estop(bool(msg.data))

    def _on_drive_cmd_msg(self, msg: Any) -> None:
        self.enqueue_drive_cmd(str(msg.data))

    def _on_cam_request_msg(self, msg: Any) -> None:
        self.enqueue_cam_request(str(msg.data))

    def _on_gates_cmd_msg(self, msg: Any) -> None:
        self.enqueue_gate_cmd(str(msg.data))

    # ------------------------------------------------------------------
    # Physics-Step Drain & Latched/Periodic Telemetry Publish
    # ------------------------------------------------------------------
    def _publish_json(self, pub: Any, data: Dict[str, Any]) -> None:
        if pub is None or self._closed:
            return
        text = json.dumps(data, ensure_ascii=False)
        msg_cls = getattr(self, "_String", None)
        pub.publish(msg_cls(data=text) if msg_cls is not None else text)

    def _publish_zero_twist(self) -> None:
        if self._pub_cmd_vel_stop is None or self._closed:
            return
        twist_cls = getattr(self, "_Twist", None)
        self._pub_cmd_vel_stop.publish(twist_cls() if twist_cls is not None else {"linear_x": 0.0, "angular_z": 0.0})

    def publish_layout(self, runtime: Any) -> Dict[str, Any]:
        snap = runtime.build_layout_snapshot(self.zones_file)
        self._publish_json(self._pub_layout, snap)
        self._layout_published = True
        return snap

    def step(self, runtime: Any, dt: float, now: float) -> Dict[str, Any]:
        """최신 `drive_cmd` 와 큐의 카메라·문 명령을 물리 스텝에 적용하고 결과를 발행합니다."""
        if not self._layout_published:
            self.publish_layout(runtime)

        unknown_hold = self._facility_estop_unknown_hold()
        with self._lock:
            topic_estop = self._topic_estop or self._facility_estop or unknown_hold
            if self._drive_cmd_Dirty and self._latest_drive is not None and "drive" in self.control_parts:
                dcmd = self._latest_drive
                self._drive_cmd_Dirty = False
                self._last_drive_cmd_sim_t = float(now)
                self._drive_run_requested = dcmd.run
                self._drive_cmd_estop = dcmd.estop
                self._drive_mode = dcmd.mode
                self.latency.applied(dcmd.seq, float(now))

        while True:
            try:
                creq = self._cam_queue.get_nowait()
            except queue.Empty:
                break
            if "cam" in self.control_parts:
                runtime.submit_capture_request(creq)

        while True:
            try:
                greq = self._gate_queue.get_nowait()
            except queue.Empty:
                break
            if "gates" in self.control_parts:
                runtime.submit_gate_command(greq)

        estop_now = bool(topic_estop or self._drive_cmd_estop or self._restart_estop_hold)
        watchdog_hold = bool(
            "drive" in self.control_parts
            and self._drive_run_requested
            and self._last_drive_cmd_sim_t is not None
            and (float(now) - self._last_drive_cmd_sim_t) > self.watchdog_timeout_sec
        )

        was_halted = bool(runtime.estop_active or runtime.watchdog_hold)
        runtime.set_estop(estop_now)
        runtime.set_watchdog_hold(watchdog_hold)
        if (estop_now or watchdog_hold) and (not was_halted or getattr(runtime, "drive_gate_state", "") == "UNVERIFIED"):
            self._publish_zero_twist()

        rt_state = runtime.step(float(dt), float(now))

        captures: List[Dict[str, Any]] = runtime.pop_completed_captures()
        for cap in captures:
            message = dict(cap)
            path = Path(str(cap.get("path") or ""))
            try:
                if path.is_file() and path.stat().st_size <= 8 * 1024 * 1024:
                    message["png_base64"] = base64.b64encode(path.read_bytes()).decode("ascii")
            except OSError as exc:
                message["image_error"] = str(exc)
            self._publish_json(self._pub_captures, message)

        gate_events: List[Dict[str, Any]] = runtime.pop_gate_events()
        for gev in gate_events:
            self._publish_json(self._pub_gates_events, gev)

        dose_sample = None
        if (float(now) - self._last_telemetry_t) >= self.telemetry_period_sec:
            self._last_telemetry_t = float(now)
            if "dose" in self.control_parts:
                dose_sample = runtime.sample_dose()
                if dose_sample is not None:
                    dose_sample["sim_time"] = round(float(now), 3)
                    self._publish_json(self._pub_dose, dose_sample)
            if "gates" in self.control_parts:
                self._publish_json(self._pub_gates_state, runtime.get_gates_state())
            self._publish_json(
                self._pub_sim_state,
                {
                    "control": list(self.parts),
                    "mode": self._drive_mode,
                    "run": self._drive_run_requested,
                    "estop": estop_now,
                    "watchdog_hold": watchdog_hold,
                    "facility_estop_unknown": bool(unknown_hold),
                    "drive_gate": rt_state.get("drive_gate"),
                    "stale_drive_cmds": self._stale_drive_cmds,
                    "xy": rt_state.get("xy"),
                    "pan_deg": rt_state.get("pan_deg"),
                    "pitch_deg": rt_state.get("pitch_deg"),
                    "latency": self.latency.summary(),
                    "sim_time": round(float(now), 3),
                },
            )

        return {
            "estop": estop_now,
            "watchdog_hold": watchdog_hold,
            "mode": self._drive_mode,
            "captures": captures,
            "gate_events": gate_events,
            "dose": dose_sample,
            "xy": rt_state.get("xy"),
        }


SimControlLink = PatrolSimControlLink
