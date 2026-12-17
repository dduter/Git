"""반입 라인의 ROS 2 발행: 로봇마다 관절 상태, 검사 카메라가 찍은 사진, 시뮬레이션 시각.

intake_line.sh 가 환경 변수로 켜고 (기본 켬, --no-ros 로 끔), 재생을 누르면 line_runtime.py 가 RosBridge 를 만들고
멈추면 닫습니다.

  로봇     config/ros_bridge.yaml 의 robots.root 아래 관절 로봇마다 /<로봇 이름>/joint_states (sensor_msgs/JointState).
           로봇 이름은 root 바로 아래 prim 의 이름입니다 (예: ARM1_Fanuc700E, ARM2_Fanuc700E). 화면 프레임마다 보냅니다.
           Isaac Sim 의 ROS 2 브리지 OmniGraph 노드 (C++) 로 보냅니다.
  카메라   검사 연동(intake_inspection/live_inspection.py)이 장면을 찍을 때마다 그 사진 한 장을 <namespace>/rgb, /depth,
           /camera_info 로 보냅니다 (드럼 하나에 Cam1 3 장: 0.85 · 0.75 · 0.65 m, 입구 1 장: 0.45 m). 모델에 보낸 바로 그 영상입니다.
           ROS 2 제어 (INTAKE_CONTROL 에 cams) 에서는 ROS 2 카메라 노드가 이 영상으로 판정합니다: 검사가 쓰는 카메라는
           INTAKE_ROS_CAMERAS 로 빼도 보내고 (load_plan 의 required), 찍은 일 (<sim>/captures) 의 image_stamp 가 이 영상의
           header.stamp 입니다. 한 카메라에 사진이 잇달아 와도 버리지 않도록 image_qos_depth 장까지 쌓아 둡니다.
           검사 연동의 저장 스레드가 넘긴 영상을 큐에 넣기만 하고, 메시지를 만들어 보내는 일은 따로 도는 스레드(CaptureSender)가
           Isaac Sim 의 ROS 2 브리지가 올린 rclpy (jazzy) 로 합니다. 렌더 루프 · 시뮬레이션 루프에서는 보내지 않습니다.
  시각     /clock (rosgraph_msgs/Clock)

환경 변수 (intake_line.sh 가 넘깁니다)
  INTAKE_ROS             on | off (기본 off)
  INTAKE_ROS_ROBOTS      all (기본) | none | 쉼표로 고른 로봇 이름 (대소문자 무시)
  INTAKE_ROS_CAMERAS     all (기본) | none | 쉼표로 고른 카메라 이름 (config/ros_bridge.yaml 의 cameras)
도메인 · RMW 는 Isaac Sim 을 띄울 때의 ROS_DOMAIN_ID, RMW_IMPLEMENTATION 입니다 (intake_line.sh 가 정함).

load_plan, pick_robots, pick_cameras, graph_spec, camera_info, image_fields, stamp_parts 는 Isaac Sim 없이 씁니다.
RosBridge · CaptureSender 는 Isaac Sim 파이썬에서, 재생 중에만 만듭니다.
"""
from __future__ import annotations

import array
from collections import deque
from dataclasses import dataclass, field
import math
import os
from pathlib import Path
import queue
import re
import sys
import threading
from typing import Callable, Deque, Dict, Iterable, List, Optional, Sequence, Tuple

import yaml

FEATURE_DIR = Path(__file__).resolve().parent
CONFIG = FEATURE_DIR / "config" / "ros_bridge.yaml"

ROS_ENV = "INTAKE_ROS"
ROBOTS_ENV = "INTAKE_ROS_ROBOTS"
CAMERAS_ENV = "INTAKE_ROS_CAMERAS"
STREAMS = ("rgb", "depth", "camera_info")
BRIDGE_EXTENSION = "isaacsim.ros2.bridge"
GRAPH_PATH = "/IntakeRos2"                  # 관절 상태 · /clock 을 보내는 OmniGraph (세션 레이어: 파일에 저장되지 않음)
CAMERA_NODE = "intake_cameras"              # 사진을 보내는 rclpy 노드 이름
SEND_QUEUE = 8                              # 보내기를 기다리는 사진 (넘치면 버리고 dropped 로 셈)
IMAGE_QOS_DEPTH = 6                         # 카메라 토픽의 keep last (설정 image_qos_depth). Cam1 은 드럼 하나에 3 장을 잇달아 보냄
# 사진 · 영상 encoding -> (채널 수, numpy dtype 이름)
ENCODINGS = {"rgb8": (3, "uint8"), "32FC1": (1, "float32")}
_TOKEN = re.compile(r"^[A-Za-z_][A-Za-z0-9_]*$")


# ---------------------------------------------------------------------- 설정 (Isaac Sim 없이)
def enabled() -> bool:
    text = os.environ.get(ROS_ENV, "").strip().lower()
    if text in ("", "0", "off", "false", "no"):
        return False
    if text in ("1", "on", "true", "yes"):
        return True
    raise ValueError(f"{ROS_ENV} 는 on 또는 off 입니다: {text!r}")


def selection(env: str) -> Optional[Tuple[str, ...]]:
    """환경 변수의 목록. None = 모두 (비었거나 all), () = 보내지 않음 (none), 그 밖은 쉼표로 고른 이름들."""
    text = os.environ.get(env, "").strip()
    if text.lower() in ("", "all"):
        return None
    if text.lower() in ("none", "off"):
        return ()
    names = tuple(name.strip() for name in text.split(",") if name.strip())
    if not names or any(not _TOKEN.match(name) for name in names):
        raise ValueError(f"{env} 는 all, none 또는 쉼표로 고른 이름(영문 · 숫자 · _)입니다: {text!r}")
    return names


def check_name(text, what: str) -> str:
    """ROS 2 이름 (토픽 · 네임스페이스): / 로 나눈 마디마다 영문 · 숫자 · _ (숫자로 시작하지 않음)."""
    text = str(text).strip()
    body = text[1:] if text.startswith("/") else text
    if not body or not all(_TOKEN.match(token) for token in body.split("/")):
        raise ValueError(f"{what} 는 ROS 2 이름이어야 합니다 (/ 로 나눈 마디마다 영문 · 숫자 · _): {text!r}")
    return text


@dataclass(frozen=True)
class CameraTopics:
    name: str                               # gate_camera.yaml 의 카메라 이름 (cam1, entrance)
    namespace: str                          # 토픽 앞에 붙는 이름 (/intake/cam1)
    frame_id: str
    streams: Tuple[str, ...]                # STREAMS 중

    def topic(self, stream: str) -> str:
        return f"{self.namespace.rstrip('/')}/{stream}"


@dataclass(frozen=True)
class RosPlan:
    clock_topic: str                        # "" 이면 보내지 않음
    robots_root: str
    joint_state_topic: str                  # 로봇 이름 아래 상대 이름 (joint_states)
    robots: Optional[Tuple[str, ...]]       # 고른 로봇 이름 (None = 스테이지에서 찾은 로봇 모두)
    cameras: Tuple[CameraTopics, ...]       # 고른 카메라 (설정 순서)
    image_qos_depth: int = IMAGE_QOS_DEPTH
    forced: Tuple[str, ...] = ()            # INTAKE_ROS_CAMERAS 에서 뺐지만 검사가 써서 보내는 카메라 (load_plan 의 required)

    def robot_namespace(self, robot: str) -> str:
        return f"/{robot}"

    def joint_state_topic_of(self, robot: str) -> str:
        return f"{self.robot_namespace(robot)}/{self.joint_state_topic}"


def load_plan(config_path: Optional[Path] = None, required: Iterable[str] = ()) -> RosPlan:
    """config/ros_bridge.yaml 과 환경 변수 (INTAKE_ROS_ROBOTS, INTAKE_ROS_CAMERAS).

    required: 고르지 않았어도 보낼 카메라 (ROS 2 카메라 노드가 판정하는 카메라: cam1, entrance). 설정에 없으면 ValueError."""
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8")) or {}
    clock = str(cfg.get("clock_topic") or "").strip()
    if clock:
        check_name(clock, "clock_topic")
    robots = cfg.get("robots") or {}
    root = str(robots.get("root", "")).strip()
    if not root.startswith("/") or root.endswith("/") or "//" in root:
        raise ValueError(f"robots.root 는 / 로 시작하는 prim 경로입니다: {root!r}")
    joint_topic = check_name(robots.get("joint_state_topic", "joint_states"), "robots.joint_state_topic")
    if joint_topic.startswith("/"):
        raise ValueError(f"robots.joint_state_topic 은 로봇 이름 아래에 놓이도록 / 없이 씁니다: {joint_topic!r}")

    cameras: List[CameraTopics] = []
    for name, cam in (cfg.get("cameras") or {}).items():
        name, cam = str(name), cam or {}
        if not _TOKEN.match(name):
            raise ValueError(f"cameras 의 이름은 영문 · 숫자 · _ 입니다: {name!r}")
        streams = tuple(str(s) for s in (cam.get("streams") or STREAMS))
        bad = [s for s in streams if s not in STREAMS]
        if bad or len(set(streams)) != len(streams):
            raise ValueError(f"cameras.{name}.streams 는 {list(STREAMS)} 중에서 겹치지 않게 고릅니다: {list(streams)}")
        namespace = check_name(cam.get("namespace", f"/{name}"), f"cameras.{name}.namespace")
        if not namespace.startswith("/"):
            raise ValueError(f"cameras.{name}.namespace 는 / 로 시작합니다: {namespace!r}")
        frame_id = str(cam.get("frame_id") or name).strip()
        cameras.append(CameraTopics(name=name, namespace=namespace, frame_id=frame_id, streams=streams))
    namespaces = [c.namespace.rstrip("/") for c in cameras]
    if len(set(namespaces)) != len(namespaces):
        raise ValueError(f"cameras 의 namespace 가 겹칩니다: {namespaces}")

    depth = int(cfg.get("image_qos_depth", IMAGE_QOS_DEPTH))
    if depth < 1:
        raise ValueError(f"image_qos_depth 는 1 이상입니다: {depth}")
    known = [c.name for c in cameras]
    required = [str(name) for name in required]
    unknown = [name for name in required if name not in known]
    if unknown:
        raise ValueError(f"검사가 쓰는 카메라 {unknown} 가 config/ros_bridge.yaml 의 cameras 에 없습니다 ({known})")
    forced: List[str] = []
    wanted = selection(CAMERAS_ENV)
    if wanted is not None:
        unknown = [name for name in wanted if name not in known]
        if unknown:
            raise ValueError(f"{CAMERAS_ENV} 의 {unknown} 은 config/ros_bridge.yaml 의 cameras 에 없습니다 ({known})")
        forced = [c.name for c in cameras if c.name in required and c.name not in wanted]
        cameras = [c for c in cameras if c.name in wanted or c.name in required]
    return RosPlan(clock_topic=clock, robots_root=root, joint_state_topic=joint_topic, robots=selection(ROBOTS_ENV),
                   cameras=tuple(cameras), image_qos_depth=depth, forced=tuple(forced))


def image_topics(plan: RosPlan, cameras: Iterable[str]) -> Dict[str, Dict[str, str]]:
    """ROS 2 카메라 노드가 구독할 영상 토픽 {카메라: {rgb: 토픽, depth: 토픽}} (layout 의 cameras.images)."""
    out: Dict[str, Dict[str, str]] = {}
    for cam in plan.cameras:
        if cam.name in set(cameras):
            out[cam.name] = {kind: cam.topic(kind) for kind in ("rgb", "depth") if kind in cam.streams}
    return out


def robot_name(prim_path: str, root: str) -> Optional[str]:
    """root 아래 prim 경로 -> 로봇 이름 (root 바로 아래 prim 의 이름). root 밖이면 None."""
    prefix = root.rstrip("/") + "/"
    if not str(prim_path).startswith(prefix):
        return None
    name = str(prim_path)[len(prefix):].split("/")[0]
    return name if _TOKEN.match(name) else None


def find_robots(plan: RosPlan, articulation_roots: Iterable[str]) -> Dict[str, str]:
    """스테이지의 관절 로봇 (articulation root prim 경로들) -> {로봇 이름: articulation root}.
    로봇 하나에 articulation root 가 여럿이면 첫 번째를 씁니다."""
    found: Dict[str, str] = {}
    for path in articulation_roots:
        name = robot_name(path, plan.robots_root)
        if name is not None and name not in found:
            found[name] = str(path)
    return found


def pick_robots(plan: RosPlan, articulation_roots: Iterable[str]) -> Tuple[Dict[str, str], List[str]]:
    """보낼 로봇 {로봇 이름: articulation root} 과, 고른 이름 중 스테이지에 없는 것 (재포장을 끈 USD 의 ARM2 등)."""
    found = find_robots(plan, articulation_roots)
    if plan.robots is None:
        return found, []
    by_key = {name.casefold(): name for name in found}
    picked: Dict[str, str] = {}
    missing: List[str] = []
    for wanted in plan.robots:
        name = by_key.get(wanted.casefold())
        if name is None:
            missing.append(wanted)
        else:
            picked[name] = found[name]
    return picked, missing


def pick_cameras(plan: RosPlan, available: Iterable[str]) -> Tuple[List[CameraTopics], List[str]]:
    """보낼 카메라 (검사 연동이 찍는 카메라)와, 고른 카메라 중 검사 연동에 없는 것."""
    have = set(available)
    return [c for c in plan.cameras if c.name in have], [c.name for c in plan.cameras if c.name not in have]


def graph_spec(plan: RosPlan, robots: Dict[str, str]) -> Tuple[List[Tuple[str, str]], List[Tuple[str, object]], List[Tuple[str, str]]]:
    """관절 상태 · /clock 을 보내는 OmniGraph (만들 노드, 넣을 값, 연결). 보낼 것이 없으면 모두 빈 목록.
    재생 중 화면 프레임마다(OnPlaybackTick) 시뮬레이션 시각을 찍어 보냅니다. targetPrim 값은 prim 경로 문자열입니다."""
    if not robots and not plan.clock_topic:
        return [], [], []
    nodes = [("tick", "omni.graph.action.OnPlaybackTick"),
             ("context", "isaacsim.ros2.bridge.ROS2Context"),
             ("sim_time", "isaacsim.core.nodes.IsaacReadSimulationTime")]
    values: List[Tuple[str, object]] = [("context.inputs:useDomainIDEnvVar", True)]     # ROS_DOMAIN_ID (intake_line.sh)
    links: List[Tuple[str, str]] = []

    def publisher(node: str, node_type: str) -> None:
        nodes.append((node, node_type))
        links.extend([("tick.outputs:tick", f"{node}.inputs:execIn"),
                      ("context.outputs:context", f"{node}.inputs:context"),
                      ("sim_time.outputs:simulationTime", f"{node}.inputs:timeStamp")])

    if plan.clock_topic:
        publisher("clock", "isaacsim.ros2.bridge.ROS2PublishClock")
        values.append(("clock.inputs:topicName", plan.clock_topic))
    for name, root in robots.items():
        node = f"joints_{name}"
        publisher(node, "isaacsim.ros2.bridge.ROS2PublishJointState")
        values += [(f"{node}.inputs:targetPrim", root),
                   (f"{node}.inputs:nodeNamespace", plan.robot_namespace(name)),
                   (f"{node}.inputs:topicName", plan.joint_state_topic)]
    return nodes, values, links


def camera_info(spec) -> Dict:
    """sensor_msgs/CameraInfo 값: 검사가 쓰는 gate_camera.intrinsics 와 같은 핀홀 (왜곡 없음, 정사각 픽셀)."""
    from intake_inspection import gate_camera as gc

    fx, fy, cx, cy = (float(v) for v in gc.intrinsics(spec))
    width, height = (int(v) for v in getattr(spec, "render_size", spec.resolution))     # 보내는 영상의 크기
    scale = width / float(spec.resolution[0])            # INTAKE_CAMERA_RENDER: 화각은 같고 픽셀만 많음
    fx, fy, cx, cy = fx * scale, fy * scale, cx * scale, cy * scale
    return dict(width=width, height=height, distortion_model="plumb_bob", d=[0.0] * 5,
                k=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
                r=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                p=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0])


def image_fields(image, encoding: str) -> Dict:
    """numpy 영상 -> sensor_msgs/Image 의 필드. data 는 array('B') 입니다 (rclpy 가 원소마다 검사하지 않고 그대로 씀).
    rgb8 은 H x W x 3 uint8, 32FC1 은 H x W float32 (m)."""
    import numpy as np

    channels, dtype = ENCODINGS[encoding]
    data = np.asarray(image)
    if data.dtype != np.dtype(dtype) and not (data.dtype.kind == "f" and np.dtype(dtype).kind == "f"):
        raise ValueError(f"{encoding} 영상은 {dtype} 입니다: {data.dtype}")   # 값을 바꾸는 형 변환은 하지 않음
    shape_ok = data.ndim == 3 and data.shape[2] == channels if channels > 1 else data.ndim == 2
    if not shape_ok or data.size == 0:
        raise ValueError(f"{encoding} 영상의 모양이 맞지 않습니다: {data.shape}")
    data = np.ascontiguousarray(data, dtype=dtype)
    height, width = data.shape[:2]
    buffer = array.array("B")
    buffer.frombytes(memoryview(data).cast("B"))
    return dict(height=int(height), width=int(width), encoding=encoding, is_bigendian=int(sys.byteorder == "big"),
                step=int(width * channels * data.itemsize), data=buffer)


def stamp_parts(t: float) -> Tuple[int, int]:
    """시뮬레이션 시각 (초) -> builtin_interfaces/Time 의 (sec, nanosec)."""
    t = max(0.0, float(t))
    sec = int(math.floor(t))
    nanosec = int(round((t - sec) * 1e9))
    if nanosec >= 1_000_000_000:
        sec, nanosec = sec + 1, nanosec - 1_000_000_000
    return sec, nanosec


# ---------------------------------------------------------------------- 재생 중 (Isaac Sim 파이썬)
class CaptureSender:
    """찍은 사진을 ROS 2 로 보내는 스레드. Isaac Sim 의 ROS 2 브리지가 올린 rclpy (jazzy) 를 씁니다.

    put() 은 큐에 넣기만 합니다 (넘치면 버림). 메시지 만들기 (영상 복사) 와 보내기는 이 스레드가 합니다.
    QoS: reliable, keep last qos_depth, transient local. 늦게 붙은 구독자도 마지막 사진을 받습니다 (volatile 구독자와도 맞음).
    """

    def __init__(self, cameras: Sequence[CameraTopics], infos: Dict[str, Dict], *,
                 on_error: Optional[Callable[[str], None]] = None, queue_size: int = SEND_QUEUE, qos_depth: int = 1):
        import rclpy
        from rclpy.context import Context
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from sensor_msgs.msg import CameraInfo, Image

        self._rclpy, self._Image, self._CameraInfo = rclpy, Image, CameraInfo
        self._on_error = on_error or (lambda text: print(text, flush=True))
        self._topics = {c.name: c for c in cameras}
        self._infos = dict(infos)
        self._context = Context()
        # ROS_DOMAIN_ID 는 환경 변수 (intake_line.sh). Ctrl+C 등은 Isaac Sim 이 받도록 rclpy 의 시그널 처리기를 걸지 않습니다
        rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        try:
            self._node = rclpy.create_node(CAMERA_NODE, context=self._context)
            qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=max(1, int(qos_depth)), reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self._publishers = {c.name: {kind: self._node.create_publisher(CameraInfo if kind == "camera_info" else Image,
                                                                           c.topic(kind), qos) for kind in c.streams}
                                for c in cameras}
        except BaseException:
            rclpy.shutdown(context=self._context)
            raise
        self.published = 0
        self._queue: "queue.Queue" = queue.Queue(maxsize=max(1, int(queue_size)))
        self._closed = False
        self._thread = threading.Thread(target=self._run, name="intake-ros2-cameras", daemon=True)
        self._thread.start()

    def put(self, camera: str, stamp: float, rgb, depth) -> bool:
        """사진 한 장을 보내도록 맡깁니다. 막히지 않습니다. 큐가 차 있거나 닫았으면 False."""
        if self._closed:
            return False
        try:
            self._queue.put_nowait((camera, float(stamp), rgb, depth))
            return True
        except queue.Full:
            return False

    def _run(self) -> None:
        while True:
            item = self._queue.get()
            if item is None:
                return
            try:
                self._publish(*item)
                self.published += 1
            except Exception as exc:                             # 한 장을 못 보내도 다음 사진은 보냄
                self._on_error(f"사진 보내기 ({item[0]}): {exc!r}")

    def _publish(self, camera: str, stamp: float, rgb, depth) -> None:
        topics, publishers = self._topics[camera], self._publishers[camera]
        sec, nanosec = stamp_parts(stamp)

        def stamped(msg):
            msg.header.stamp.sec, msg.header.stamp.nanosec = sec, nanosec
            msg.header.frame_id = topics.frame_id
            return msg

        for kind, encoding, image in (("rgb", "rgb8", rgb), ("depth", "32FC1", depth)):
            if kind in publishers and image is not None:
                msg = stamped(self._Image())
                for key, value in image_fields(image, encoding).items():
                    setattr(msg, key, value)
                publishers[kind].publish(msg)
        if "camera_info" in publishers and camera in self._infos:
            info = self._infos[camera]
            msg = stamped(self._CameraInfo())
            msg.width, msg.height, msg.distortion_model = info["width"], info["height"], info["distortion_model"]
            msg.d, msg.k, msg.r, msg.p = info["d"], info["k"], info["r"], info["p"]
            publishers["camera_info"].publish(msg)

    def close(self, timeout: float = 5.0) -> None:
        """남은 사진을 보낸 뒤 노드를 닫습니다."""
        if self._closed:
            return
        self._closed = True
        try:
            self._queue.put(None, timeout=timeout)
        except queue.Full:
            pass
        self._thread.join(timeout)
        if self._thread.is_alive():                              # 보내기가 막혀 있으면 노드를 닫지 않고 둡니다 (데몬 스레드)
            self._on_error("사진 보내기 스레드가 끝나지 않아 rclpy 노드를 닫지 않았습니다")
            return
        try:
            self._node.destroy_node()
        finally:
            self._rclpy.shutdown(context=self._context)


@dataclass
class _CameraOut:
    topics: CameraTopics
    sent: int = 0                           # 보내도록 맡긴 사진 수
    dropped: int = 0                        # 큐가 차서 버린 사진 수
    duplicates: int = 0                     # 같은 드럼 · 같은 위치 · 같은 프레임의 장면이라 다시 보내지 않은 수 (cam1_075 와 label_075)
    recent: Deque[Tuple] = field(default_factory=lambda: deque(maxlen=16))

    @property
    def name(self) -> str:
        return self.topics.name


def _require_bridge() -> None:
    import omni.kit.app

    if not omni.kit.app.get_app().get_extension_manager().is_extension_enabled(BRIDGE_EXTENSION):
        raise RuntimeError(f"{BRIDGE_EXTENSION} 가 켜져 있지 않습니다. Isaac Sim 출력에 'ROS2 Bridge startup failed' 가 있으면 "
                           "ROS 환경(ROS_DISTRO=jazzy, RMW_IMPLEMENTATION, LD_LIBRARY_PATH 의 Isaac Sim jazzy/lib)을 확인하세요 "
                           "(intake_line.sh --ros 가 맞춰 줍니다)")


class RosBridge:
    """재생 중의 ROS 2 발행. close() 는 멈출 때 (검사 연동을 닫은 뒤에: 남은 사진까지 보내도록) 부릅니다.

    inspection 은 검사 연동 (LiveInspection: cameras.names, plan.cameras, add_capture_listener) 입니다.
    없으면 (None) 카메라는 보내지 않습니다.
    """

    def __init__(self, stage, plan: RosPlan, *, inspection=None, notify: Optional[Callable[[str], None]] = None):
        self.stage, self.plan = stage, plan
        self.notify = notify or (lambda text: print(text, flush=True))
        self.errors: List[str] = []
        self.domain_id = os.environ.get("ROS_DOMAIN_ID", "0")
        self.found_robots: Dict[str, str] = {}
        self.robots: Dict[str, str] = {}
        self.missing_robots: List[str] = []
        self.cameras: List[_CameraOut] = []
        self.missing_cameras: List[str] = []
        self.camera_note = ""
        self._by_name: Dict[str, _CameraOut] = {}
        self._sender: Optional[CaptureSender] = None
        self._closed = False
        _require_bridge()
        try:
            roots = self._articulation_roots()
            self.found_robots = find_robots(plan, roots)
            self.robots, self.missing_robots = pick_robots(plan, roots)
            self._start_graph()
            self._start_cameras(inspection)
        except BaseException:
            self.close()
            raise
        self._announce()

    # ------------------------------------------------------------------ 관절 상태 · /clock
    def _articulation_roots(self) -> List[str]:
        from pxr import Usd, UsdPhysics

        root = self.stage.GetPrimAtPath(self.plan.robots_root)
        if not root:
            return []
        return [p.GetPath().pathString for p in Usd.PrimRange(root) if p.HasAPI(UsdPhysics.ArticulationRootAPI)]

    def _start_graph(self) -> None:
        nodes, values, links = graph_spec(self.plan, self.robots)
        self._remove_graph()                                     # 지난 재생에서 남은 그래프
        if not nodes:
            return
        import omni.graph.core as og
        from pxr import Usd
        import usdrt.Sdf

        values = [(key, [usdrt.Sdf.Path(value)] if key.endswith("inputs:targetPrim") else value) for key, value in values]
        keys = og.Controller.Keys
        with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
            og.Controller.edit({"graph_path": GRAPH_PATH, "evaluator_name": "execution"},
                               {keys.CREATE_NODES: nodes, keys.SET_VALUES: values, keys.CONNECT: links})

    def _remove_graph(self) -> None:
        from pxr import Usd

        for layer in (self.stage.GetSessionLayer(), self.stage.GetRootLayer()):
            if layer.GetPrimAtPath(GRAPH_PATH):
                with Usd.EditContext(self.stage, layer):
                    self.stage.RemovePrim(GRAPH_PATH)

    # ------------------------------------------------------------------ 카메라 (찍은 사진)
    def _start_cameras(self, inspection) -> None:
        if not self.plan.cameras:
            return
        if inspection is None:
            self.camera_note = "검사 연동이 꺼져 있어 (--no-models 이거나 검사 서버 없음) 카메라는 보내지 않습니다"
            return
        picked, self.missing_cameras = pick_cameras(self.plan, inspection.cameras.names)
        if not picked:
            return
        infos = {c.name: camera_info(inspection.plan.cameras[c.name]) for c in picked if "camera_info" in c.streams}
        self._sender = CaptureSender(picked, infos, on_error=self._error, qos_depth=self.plan.image_qos_depth)
        self.cameras = [_CameraOut(topics=c) for c in picked]
        self._by_name = {cam.name: cam for cam in self.cameras}
        inspection.add_capture_listener(self.on_capture)

    def on_capture(self, *, drum, shot, camera, upstream, stamp, rgb, depth) -> None:
        """검사 연동이 장면 하나를 찍었을 때 (저장 스레드에서). 같은 드럼 · 같은 카메라 · 같은 위치 · 같은 프레임의 장면은 한 장만
        보냅니다 (cam1_075 와 label_075 는 같은 영상. 받는 쪽은 찍은 일의 image_stamp 로 영상을 찾음)."""
        cam = self._by_name.get(camera)
        if cam is None or self._sender is None or self._closed:
            return
        key = (int(drum), round(float(upstream), 3), stamp_parts(stamp))
        if key in cam.recent:
            cam.duplicates += 1
            return
        cam.recent.append(key)
        if self._sender.put(camera, stamp, rgb, depth):
            cam.sent += 1
        else:
            cam.dropped += 1

    # ------------------------------------------------------------------ 끝
    def close(self) -> None:
        """사진 보내기 스레드를 닫고 (남은 사진은 보냄) 그래프를 지웁니다."""
        if self._closed:
            return
        self._closed = True
        if self._sender is not None:
            try:
                self._sender.close()
            except Exception as exc:
                self._error(f"사진 보내기 닫기: {exc!r}")
        try:
            self._remove_graph()
        except Exception as exc:
            self._error(f"그래프 지우기: {exc!r}")

    def summary(self) -> Dict:
        return dict(
            enabled=True, domain_id=self.domain_id, rmw=os.environ.get("RMW_IMPLEMENTATION", ""),
            clock=self.plan.clock_topic or None,
            robots={name: self.plan.joint_state_topic_of(name) for name in self.robots},
            missing_robots=list(self.missing_robots),
            cameras={cam.name: dict(topics=[cam.topics.topic(kind) for kind in cam.topics.streams], sent=cam.sent,
                                    dropped=cam.dropped, duplicates=cam.duplicates) for cam in self.cameras},
            published=None if self._sender is None else self._sender.published,
            missing_cameras=list(self.missing_cameras), camera_note=self.camera_note or None,
            errors=list(self.errors),
        )

    def _announce(self) -> None:
        topics = ([self.plan.clock_topic] if self.plan.clock_topic else []) + \
                 [self.plan.joint_state_topic_of(name) for name in self.robots]
        self.notify(f"[intake] ROS 2 발행 (도메인 {self.domain_id}): {', '.join(topics) or '없음'}")
        if self.missing_robots:
            self.notify(f"[intake] ROS 2: 스테이지에 없는 로봇은 건너뜁니다: {', '.join(self.missing_robots)} "
                        f"(있는 로봇: {', '.join(self.found_robots) or '없음'})")
        if self.cameras:
            names = ", ".join(f"{cam.topics.namespace}/{{{','.join(cam.topics.streams)}}}" for cam in self.cameras)
            self.notify(f"[intake] ROS 2 카메라 (검사가 찍은 사진 한 장씩): {names}")
        if self.plan.forced:
            self.notify(f"[intake] ROS 2: ROS 2 카메라 노드가 판정하는 카메라라 INTAKE_ROS_CAMERAS 와 상관없이 보냅니다: "
                        f"{', '.join(self.plan.forced)}")
        if self.missing_cameras:
            self.notify(f"[intake] ROS 2: 검사 연동에 없는 카메라는 건너뜁니다: {', '.join(self.missing_cameras)}")
        if self.camera_note:
            self.notify(f"[intake] ROS 2: {self.camera_note}")

    def _error(self, text: str) -> None:
        if len(self.errors) < 20:
            self.errors.append(text)
