"""camera 노드: 반입 검사 카메라 하나 (conveyor 노드 아래). 파라미터 camera 로 cam1 | entrance | cam2 를 고릅니다.

검사 서버 없이 이 노드가 영상을 토픽으로 받아 판정합니다. Isaac Sim 과는 ROS 2 토픽으로만 이어집니다 (파일 경로 없음).

cam1 · entrance (게이트 앞 검사 카메라)
  받음   <sim>/layout (cams: 장면 · 투표 규칙 · 판정기 설정 · 영상 토픽), <sim>/captures (찍은 일: 드럼 · 장면 · image_stamp),
         <sim>/manifest (반입 목록, latched), 영상 /intake/<camera>/rgb · depth (sensor_msgs/Image, layout 의 cameras.images)
  판정   drum_vision.inspector (검사 서버와 같은 코드: 외형 이상 탐지 모델 + 형상 채널 + OpenCV 라벨 판독기) 를 이 노드 안에서
         돌립니다 (logic/gate_inspection.py, 따로 도는 스레드). 모델 기준은 파라미터 weights_dir (기본: 저장소의
         isaacsim/scene/intake_inspection/models/weights) 에서 읽습니다. torch · timm · OpenCV 와 GPU 가 있어야 하므로
         보통 도커 이미지로 띄웁니다 (docker). 장면별 모델 결과는 투표 규칙(vote)으로 합칩니다.
  보냄   /intake/<camera>/verdict (nuclear_interfaces/DrumVerdict, stage gate): 이 카메라가 찍기로 한 장면의 답이 다 오거나
         마지막 찍은 일 뒤 reply_timeout_s (실제 초) 가 지나면 한 번. 판정기가 준비되지 않았으면 server_ok false.
         /intake/<camera>/inspection_reply (std_msgs/String JSON): 판정 하나마다 (logic/gate_inspection.reply_record: 드럼, 장면,
         답 그대로, 이상 맵 · 판독 표시 그림 base64 JPEG). 판정에는 쓰지 않고 검사 모니터 브리지
         (ros2_ws/src/nuclear_intake_monitor_bridge) 가 받아 모니터에 보여 줍니다.
cam2 (픽업 지점 위 깊이 카메라)
  받음   /intake/cam2/request (conveyor 의 픽업 확인 요청) -> <sim>/cam2/request 로 넘김 (Isaac Sim 이 요청받을 때만 찍음)
         <sim>/captures 의 camera cam2 (찍은 일, image_stamp) 와 깊이 영상 (layout 의 cameras.pickup.depth_topic, 32FC1)
  측정   드럼 윗면 원 맞추기 (logic/pickup.py, 시설 Cam2 와 같은 식) -> 집을 자리 · 높이 · 기울기
  보냄   /intake/cam2/verdict (DrumVerdict, stage pickup)
오염 · 손상은 모델이 판정합니다 (이 노드는 밝기 · 색 규칙을 쓰지 않습니다).
"""
from __future__ import annotations

from collections import deque
import json
import threading
import time
from typing import Dict, List, Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from nuclear_interfaces.msg import DrumVerdict

from .logic.gate_inspection import GateInspection, StampedImages, default_paths, image_array, reply_record, stamp_key
from .logic.layout import CamerasLayout, parse_layout
from .logic.pickup import check_pickup
from .logic.verdicts import best_label, vote

GATE_CAMERAS = ("cam1", "entrance")


def _qos(depth: int, latched: bool = False) -> QoSProfile:
    return QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL if latched else DurabilityPolicy.VOLATILE)


def _image(msg: Image):
    return image_array(msg.height, msg.width, msg.encoding, msg.step, msg.data, bool(msg.is_bigendian))


class CameraNode(Node):
    def __init__(self):
        super().__init__("camera")
        self.camera = str(self.declare_parameter("camera", "cam1").value)
        if self.camera not in GATE_CAMERAS + ("cam2",):
            raise ValueError(f"camera 는 cam1 | entrance | cam2 입니다: {self.camera!r}")
        self.sim = str(self.declare_parameter("sim_namespace", "/intake/sim").value).rstrip("/")
        self.reply_timeout = float(self.declare_parameter("reply_timeout_s", 3.0).value)
        self.match_timeout = float(self.declare_parameter("match_timeout_s", 5.0).value)
        self.image_depth = int(self.declare_parameter("image_qos_depth", 6).value)
        weights = str(self.declare_parameter("weights_dir", "").value)
        textures = str(self.declare_parameter("label_textures", "").value)
        draw = bool(self.declare_parameter("draw_overlays", True).value)
        self.cams: Optional[CamerasLayout] = None
        self.session = 0
        self._layout_text = ""
        self._drums: Dict[int, Dict] = {}
        self._replies: Dict[tuple, Dict] = {}               # (session, drum, shot) -> 답 (판정 스레드가 넣음)
        self._replies_lock = threading.Lock()
        self.published = 0
        self.errors: List[str] = []
        self._outbox: deque = deque(maxlen=500)             # 판정 -> inspection_reply (판정 스레드가 넣고 타이머가 보냄)
        self._image_subs: Dict[str, object] = {}            # 토픽 -> 구독
        self._manifest_sub = None
        self.gate: Optional[GateInspection] = None
        self._cam2_images = StampedImages(keep=8)
        self._cam2_pending: List[tuple] = []

        self.verdict_pub = self.create_publisher(DrumVerdict, f"/intake/{self.camera}/verdict", _qos(50))
        self.reply_pub = None
        if self.camera in GATE_CAMERAS:
            self.reply_pub = self.create_publisher(String, f"/intake/{self.camera}/inspection_reply", _qos(100))
            weights_dir, label_textures = default_paths(weights, textures)
            self.gate = GateInspection(weights_dir=weights_dir, label_textures=label_textures, on_result=self._on_result,
                                       log=self._log_from_thread, match_timeout_s=self.match_timeout, draw=draw)
            self.get_logger().info(f"camera {self.camera}: 기준 폴더 {weights_dir or '(못 찾음: weights_dir 파라미터)'}, "
                                   f"라벨 기준 그림 {label_textures or '(없음)'}")
        self.create_subscription(String, f"{self.sim}/layout", self._on_layout, _qos(1, latched=True))
        self.create_subscription(String, f"{self.sim}/captures", self._on_capture, _qos(100))
        if self.camera == "cam2":
            self.request_pub = self.create_publisher(String, f"{self.sim}/cam2/request", _qos(20))
            self.create_subscription(String, "/intake/cam2/request", self._on_cam2_request, _qos(20))
        self.create_timer(0.1, self._tick)
        self.get_logger().info(f"camera {self.camera}: Isaac Sim 라인 배치를 기다립니다 ({self.sim}/layout)")

    def _log_from_thread(self, text: str) -> None:
        self.get_logger().info(f"camera {self.camera}: {text}")

    # ------------------------------------------------------------------ 배치 · 구독
    def _on_layout(self, msg: String) -> None:
        if msg.data == self._layout_text:
            return
        try:
            layout = parse_layout(msg.data)
        except Exception as exc:
            self.get_logger().error(f"라인 배치를 읽지 못했습니다: {exc}")
            return
        self._layout_text = msg.data
        self.session += 1
        self._drums.clear()
        self._cam2_pending.clear()
        if self.gate is not None:
            self.gate.clear()
        self.cams = layout.cameras
        if self.cams is None:
            self.get_logger().info(f"재생 {self.session}: Isaac Sim 이 카메라를 ROS 2 로 넘기지 않았습니다 (parts {layout.parts})")
            return
        if self.camera == "cam2":
            pickup = self.cams.pickup
            if pickup is not None and pickup.get("depth_topic"):
                self._subscribe_images({"depth": str(pickup["depth_topic"])}, self._cam2_images)
            self.get_logger().info(f"재생 {self.session}: Cam2 픽업 확인 "
                                   f"{'켬 (깊이 ' + str(pickup.get('depth_topic')) + ')' if pickup else '없음 (끝 구간 정지가 없는 라인)'}")
            return
        shots = self.cams.camera_shots(self.camera)
        topics = self.cams.images.get(self.camera, {})
        self._subscribe_images(topics, None)
        if self._manifest_sub is None and self.cams.manifest_topic:
            self._manifest_sub = self.create_subscription(String, self.cams.manifest_topic, self._on_manifest, _qos(1, latched=True))
        self.gate.load(self.cams.inspection)
        self.get_logger().info(f"재생 {self.session}: {self.camera} 장면 {', '.join(s.name for s in shots) or '없음'}, "
                               f"영상 {', '.join(topics.values()) or '없음'}")

    def _subscribe_images(self, topics: Dict[str, str], store: Optional[StampedImages]) -> None:
        """영상 토픽 구독 (layout 이 바뀌어 토픽이 바뀌면 다시)."""
        wanted = {topic: kind for kind, topic in topics.items() if kind in ("rgb", "depth") and topic}
        for topic in [t for t in self._image_subs if t not in wanted]:
            self.destroy_subscription(self._image_subs.pop(topic))
        for topic, kind in wanted.items():
            if topic not in self._image_subs:
                self._image_subs[topic] = self.create_subscription(
                    Image, topic, lambda msg, kind=kind, store=store: self._on_image(kind, msg, store), _qos(self.image_depth))

    def _on_image(self, kind: str, msg: Image, store: Optional[StampedImages]) -> None:
        try:
            image = _image(msg)
        except Exception as exc:
            if len(self.errors) < 20:
                self.errors.append(f"영상 ({kind}): {exc}")
            self.get_logger().warn(f"영상을 읽지 못했습니다 ({kind}): {exc}")
            return
        if store is not None:
            store.put(kind, stamp_key(msg.header.stamp), image)
        elif self.gate is not None:
            self.gate.add_image(kind, msg.header.stamp, image)

    def _on_manifest(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            self.gate.set_manifest(int(data["window"]), data["rows"])
        except Exception as exc:
            self.get_logger().error(f"반입 목록을 읽지 못했습니다: {exc}")

    @property
    def server_ok(self) -> bool:
        """판정기가 준비됐는지 (DrumVerdict.server_ok 로 냄: 검사 서버를 쓰던 때의 이름)."""
        return self.gate is not None and self.gate.ready

    # ------------------------------------------------------------------ 찍은 일
    def _on_capture(self, msg: String) -> None:
        try:
            record = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().error(f"찍은 일을 읽지 못했습니다: {exc}")
            return
        if record.get("camera") != self.camera or self.cams is None:
            return
        if self.camera == "cam2":
            self._cam2_pending.append((time.monotonic(), record))
            self._match_cam2()
            return
        index = int(record["drum"])
        drum = self._drums.setdefault(index, dict(shots=set(), replies={}, last=time.monotonic(), first=time.monotonic(),
                                                  done=False))
        if drum["done"]:
            return
        drum["last"] = time.monotonic()
        drum["shots"].add(str(record["shot"]))
        self.gate.add_capture(self.session, record)

    def _on_result(self, record: Dict, reply: Dict, jpeg: Optional[bytes]) -> None:
        """판정 스레드에서: 답을 모아 두고 모니터용 기록을 큐에 넣습니다 (보내기는 타이머가)."""
        session = int(record.get("session", 0))
        with self._replies_lock:
            self._replies[(session, int(record["drum"]), str(record["shot"]))] = reply
        if session == self.session:                          # 지난 재생의 늦은 답은 넘기지 않음 (드럼 번호가 겹침)
            out = reply_record(record, reply, jpeg, camera=self.camera)
            if out is not None:
                self._outbox.append(out)
        if not reply.get("ok") and reply.get("error") and len(self.errors) < 20:
            self.errors.append(f"드럼 {record.get('drum')} {record.get('shot')}: {reply['error']}")

    def _tick(self) -> None:
        if self.camera == "cam2":
            self._match_cam2()
            return
        if self.gate is None:
            return
        self.gate.poll()
        self._publish_replies()
        if self.cams is None:
            return
        now = time.monotonic()
        expected = {s.name for s in self.cams.camera_shots(self.camera)}
        for index, drum in list(self._drums.items()):
            if drum["done"]:
                if now - drum["last"] > 60.0:
                    self._drums.pop(index, None)
                continue
            for shot in list(drum["shots"]):
                if shot not in drum["replies"]:
                    reply = self._take_reply((self.session, index, shot))
                    if reply is not None:
                        drum["replies"][shot] = reply
            complete = expected <= set(drum["replies"])
            if complete or now - drum["last"] >= self.reply_timeout:
                self._publish_gate(index, drum, now)

    def _publish_replies(self) -> None:
        """판정을 /intake/<camera>/inspection_reply 로 (검사 모니터 브리지가 받음). 게이트 판정과는 따로 갑니다."""
        while self._outbox:
            record = self._outbox.popleft()
            if self.reply_pub is None:
                continue
            out = String()
            out.data = json.dumps(record, ensure_ascii=False, default=str)
            self.reply_pub.publish(out)

    def _take_reply(self, key: tuple) -> Optional[Dict]:
        with self._replies_lock:
            return self._replies.pop(key, None)

    def _publish_gate(self, index: int, drum: Dict, now: float) -> None:
        drum["done"] = True
        msg = DrumVerdict()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.session, msg.drum_index, msg.camera, msg.stage = self.session, index, self.camera, "gate"
        msg.server_ok = self.server_ok
        views, flags, shapes, missing = [], [], [], []
        labels = []
        info = self.gate.info() if self.server_ok else {}
        shape_used = bool(self.server_ok and self.cams.shape_enabled and info.get("shape_channel"))
        for shot in self.cams.camera_shots(self.camera):
            reply = drum["replies"].get(shot.name)
            if shot.kind == "damage":
                if reply and reply.get("ok"):
                    views.append(shot.name)
                    flags.append(vote(self.cams.vote, list((reply.get("flags") or {}).values())))
                    shapes.append(bool((reply.get("shape") or {}).get("flag")) if shape_used else False)
                else:
                    missing.append(shot.name)
            elif reply and reply.get("ok") and reply.get("found"):
                labels.append(reply)
        msg.views, msg.appearance_flags, msg.shape_flags, msg.shape_used, msg.missing = views, flags, shapes, shape_used, missing
        label = best_label(labels)
        if label is not None:
            msg.label_status, msg.label_kind, msg.label_serial = (str(label.get("status") or ""), str(label.get("kind") or ""),
                                                                   str(label.get("serial") or ""))
        msg.waited_s = float(now - drum["first"])
        seen = [v for v, f in zip(views, flags) if f]
        # 형상 채널을 쓰면 conveyor 는 형상 결과로 파손을 정하고 (형상 이상 = 파손), 색 영상 이상만 있으면 겉면 오염으로 봅니다
        # (drum_vision.verdicts.combine_cameras). 그래서 둘을 나눠 적습니다.
        if shape_used:
            bent = [v for v, f in zip(views, shapes) if f]
            found = f"형상 이상 {', '.join(bent) or '없음'}, 색 영상 이상 {', '.join(seen) or '없음'}"
        else:
            found = f"이상 장면 {', '.join(seen) or '없음'}"
        if self.server_ok:
            msg.detail = found + (f", 못 본 장면 {', '.join(missing)}" if missing else "")
        else:
            msg.detail = f"판정기 준비 안 됨 ({self.gate.error or self.gate.state})"
        self.verdict_pub.publish(msg)
        self.published += 1
        self.get_logger().info(f"드럼 #{index} {self.camera} 판정: {msg.detail}"
                               + (f", 라벨 {msg.label_status} {msg.label_kind}" if msg.label_status else ""))

    # ------------------------------------------------------------------ Cam2
    def _on_cam2_request(self, msg: String) -> None:
        try:
            request = json.loads(msg.data)
        except Exception as exc:
            self.get_logger().error(f"Cam2 요청을 읽지 못했습니다: {exc}")
            return
        if self.cams is None or self.cams.pickup is None:
            self._publish_pickup(request, None, "Cam2 픽업 확인이 없는 라인")
            return
        out = String()
        out.data = json.dumps(dict(op="capture", drum=int(request["drum"]), request=int(request.get("request", 0))))
        self.request_pub.publish(out)

    def _match_cam2(self) -> None:
        """Cam2 찍은 일과 깊이 영상 (image_stamp) 을 맞춰 잽니다. match_timeout_s 안에 영상이 안 오면 실패로 냅니다."""
        if not self._cam2_pending or self.cams is None or self.cams.pickup is None:
            return
        now, keep = time.monotonic(), []
        for arrived, record in self._cam2_pending:
            if not record.get("captured", True) or not record.get("image_stamp"):
                self._publish_pickup(record, None, "Cam2 영상을 얻지 못함")
                continue
            depth = self._cam2_images.get(stamp_key(record["image_stamp"])).get("depth")
            if depth is not None:
                self._measure_pickup(record, depth)
            elif now - arrived >= self.match_timeout:
                self._publish_pickup(record, None, f"Cam2 깊이 영상이 {self.match_timeout:g} s 안에 오지 않음")
            else:
                keep.append((arrived, record))
        self._cam2_pending = keep

    def _measure_pickup(self, record: Dict, depth) -> None:
        spec = self.cams.pickup
        result = check_pickup(depth, spec, record.get("camera_xy") or (0.0, 0.0),
                              float(record.get("camera_z", spec["camera_z"])), float(record.get("expected_z", spec["expected_z"])))
        self._publish_pickup(record, result, result["detail"])

    def _publish_pickup(self, record: Dict, result: Optional[Dict], detail: str) -> None:
        msg = DrumVerdict()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.session, msg.drum_index, msg.camera, msg.stage = self.session, int(record.get("drum", 0)), "cam2", "pickup"
        msg.server_ok = True
        if result is not None and result["measured"]:
            msg.pickup_measured, msg.pickup_ok = True, bool(result["ok"])
            msg.pickup_x, msg.pickup_y = float(result["x"]), float(result["y"])
            msg.pickup_offset_m, msg.pickup_height_error_m = float(result["offset_m"]), float(result["height_error_m"])
            msg.pickup_tilt_deg = float(result["tilt_deg"])
        msg.detail = detail
        self.verdict_pub.publish(msg)
        self.published += 1
        if result is not None and result["measured"]:
            self.get_logger().info(f"드럼 #{msg.drum_index} Cam2: 중심 차 {msg.pickup_offset_m * 1000.0:.0f} mm, "
                                   f"높이 차 {msg.pickup_height_error_m * 1000.0:+.0f} mm, 기울기 {msg.pickup_tilt_deg:.1f} 도 ({detail})")
        else:
            self.get_logger().warn(f"드럼 #{msg.drum_index} Cam2: {detail}")

    def destroy_node(self):
        if self.gate is not None:
            self.gate.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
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
