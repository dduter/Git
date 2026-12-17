"""게이트 검사 카메라 노드의 판정 일 (rclpy 없이): 영상 토픽과 찍은 일을 맞추고, 판정기를 따로 도는 스레드에서 돌립니다.

Isaac Sim 은 영상을 sensor_msgs/Image (/intake/<카메라>/rgb · depth, header.stamp = 영상이 그려진 시뮬레이션 시각) 로, 찍은 일을
/intake/sim/captures (JSON: drum, shot, kind, camera, image_stamp [sec, nanosec], 라벨이면 manifest_window) 로 따로 보냅니다.
둘은 순서 없이 오므로 image_stamp 로 맞춥니다 (cam1_075 와 label_075 는 같은 영상 한 장). 반입 목록은 /intake/sim/manifest
(latched, {window, rows}) 로 옵니다.

판정기는 ros2_ws/src/drum_vision 의 drum_vision.inspector (검사 서버와 같은 코드) 입니다. 설정은 Isaac Sim 의 layout
(cameras.inspection) 으로 오고, 모델 기준 (calibration.json · .pt) 과 백본 캐시는 이 PC 의 weights 폴더에서 읽습니다.
처음 layout 을 받을 때 따로 도는 스레드에서 불러오고, 설정이 같으면 다음 재생에도 그대로 씁니다.

    gate = GateInspection(weights_dir=..., label_textures=..., on_result=fn)    # fn(record, reply, jpeg | None)
    gate.load(layout.cameras.inspection)
    gate.add_image("rgb", (sec, nanosec), array) / gate.add_capture(session, record) / gate.set_manifest(window, rows)
    gate.poll()                                     # 타이머에서: 맞춘 일을 판정 큐로, 오래 못 맞춘 일은 오류 답으로
"""
from __future__ import annotations

import base64
from collections import OrderedDict
import json
from pathlib import Path
import queue
import threading
import time
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

# sensor_msgs/Image encoding -> (numpy dtype, 채널 수)
ENCODINGS = {"rgb8": (np.uint8, 3), "bgr8": (np.uint8, 3), "mono8": (np.uint8, 1), "32FC1": (np.float32, 1),
             "16UC1": (np.uint16, 1)}
JPEG_KEY = "jpeg"                                    # inspection_reply 의 이상 맵 · 판독 표시 그림 (base64 JPEG)
WEIGHTS_REL = Path("isaacsim") / "scene" / "intake_inspection" / "models" / "weights"
TEXTURES_REL = Path("isaacsim") / "scene" / "assets" / "drum_overpack_band" / "textures"

Stamp = Tuple[int, int]


def stamp_key(value) -> Stamp:
    """header.stamp 또는 [sec, nanosec] -> (sec, nanosec)."""
    if hasattr(value, "sec"):
        return int(value.sec), int(value.nanosec)
    sec, nanosec = value
    return int(sec), int(nanosec)


def image_array(height: int, width: int, encoding: str, step: int, data, is_bigendian: bool = False) -> np.ndarray:
    """sensor_msgs/Image 의 필드 -> numpy (rgb8 · bgr8 -> H x W x 3 RGB uint8, 32FC1 -> H x W float32 m, 16UC1 -> m 로 바꿈)."""
    if encoding not in ENCODINGS:
        raise ValueError(f"모르는 encoding {encoding!r} ({sorted(ENCODINGS)})")
    dtype, channels = ENCODINGS[encoding]
    item = np.dtype(dtype).newbyteorder(">" if is_bigendian else "<")
    try:
        raw = np.frombuffer(data, np.uint8)
    except TypeError:
        raw = np.asarray(data, np.uint8)
    height, width, step = int(height), int(width), int(step)
    row = width * channels * item.itemsize
    if height <= 0 or width <= 0 or step < row or raw.size < step * height:
        raise ValueError(f"영상 크기가 맞지 않습니다: {width} x {height}, step {step}, data {raw.size} 바이트 ({encoding})")
    rows = np.ascontiguousarray(raw[: step * height].reshape(height, step)[:, :row])
    image = rows.view(item).reshape((height, width, channels) if channels > 1 else (height, width)).astype(dtype)
    if encoding == "bgr8":
        image = np.ascontiguousarray(image[..., ::-1])
    elif encoding == "16UC1":                        # mm -> m (0 = 값 없음)
        image = image.astype(np.float32) / 1000.0
    return image


def find_repo(start: Optional[Path] = None) -> Optional[Path]:
    """기준 폴더가 있는 저장소 (이 파일에서 위로). colcon 의 install 아래에서도, 도커 이미지 (/app) 에서도 찾습니다."""
    for parent in Path(start or __file__).resolve().parents:
        if (parent / WEIGHTS_REL).is_dir() or (parent / TEXTURES_REL).is_dir():
            return parent
    return None


def default_paths(weights_dir: str = "", label_textures: str = "") -> Tuple[Optional[Path], Optional[Path]]:
    """파라미터가 비었으면 저장소 안의 기준 폴더 (models/weights: hub · inspection) 와 라벨 기준 그림 폴더."""
    repo = find_repo()
    weights = Path(weights_dir).expanduser() if weights_dir else (repo / WEIGHTS_REL if repo else None)
    textures = Path(label_textures).expanduser() if label_textures else (repo / TEXTURES_REL if repo else None)
    return weights, textures


def make_inspector(spec: Dict, weights_dir: Path, label_textures: Optional[Path]):
    """판정기 (torch · timm · OpenCV 가 있어야 함). weights_dir = models/weights (백본 캐시 hub 와 기준 inspection 이 든 폴더)."""
    from drum_vision import anomaly
    from drum_vision.inspector import Inspector, Spec

    anomaly.set_weights_dir(weights_dir)
    textures = label_textures if label_textures is not None and Path(label_textures).is_dir() else None
    return Inspector(Spec.from_dict(spec), Path(weights_dir) / "inspection", label_textures=textures)


class StampedImages:
    """카메라 하나의 최근 영상 {stamp: {rgb, depth}} (오래된 것부터 버림)."""

    def __init__(self, keep: int = 12):
        self.keep = max(1, int(keep))
        self._items: "OrderedDict[Stamp, Dict[str, np.ndarray]]" = OrderedDict()
        self._lock = threading.Lock()

    def put(self, kind: str, stamp: Stamp, image: np.ndarray) -> None:
        with self._lock:
            entry = self._items.setdefault(stamp, {})
            entry[kind] = image
            self._items.move_to_end(stamp)
            while len(self._items) > self.keep:
                self._items.popitem(last=False)

    def get(self, stamp: Stamp) -> Dict[str, np.ndarray]:
        with self._lock:
            return dict(self._items.get(stamp, {}))

    def clear(self) -> None:
        with self._lock:
            self._items.clear()

    def __len__(self) -> int:
        with self._lock:
            return len(self._items)


class GateInspection:
    """한 게이트 카메라 (cam1 | entrance) 의 판정. on_result(record, reply, jpeg) 은 판정 스레드에서 부릅니다.

    record = add_capture 로 받은 찍은 일 (session 을 더함). reply = 검사 서버의 답과 같은 dict (ok, scores ... 또는 error).
    """

    def __init__(self, *, weights_dir: Optional[Path], label_textures: Optional[Path],
                 on_result: Callable[[Dict, Dict, Optional[bytes]], None], log: Callable[[str], None] = print,
                 match_timeout_s: float = 5.0, keep_images: int = 12, draw: bool = True,
                 inspector_factory: Callable = make_inspector):
        self.weights_dir = None if weights_dir is None else Path(weights_dir)
        self.label_textures = None if label_textures is None else Path(label_textures)
        self.on_result = on_result
        self.log = log
        self.match_timeout = float(match_timeout_s)
        self.draw = bool(draw)
        self._factory = inspector_factory
        self.images = StampedImages(keep_images)
        self._manifests: "OrderedDict[int, Tuple[Tuple[str, str], ...]]" = OrderedDict()     # window -> 반입 목록 (일련번호, 라벨)
        self._pending: List[Tuple[float, Dict]] = []
        self._lock = threading.Lock()
        self.inspector = None
        self.state = "idle"                          # idle | loading | ready | failed
        self.error: Optional[str] = None
        self._spec_key: Optional[str] = None
        self._loader: Optional[threading.Thread] = None
        self._queues = dict(damage=queue.Queue(), label=queue.Queue())
        self._closed = False
        self.counts = dict(damage=0, label=0, expired=0, failed=0)
        self._workers = [threading.Thread(target=self._work, args=(kind,), name=f"gate-{kind}", daemon=True)
                         for kind in self._queues]
        for worker in self._workers:
            worker.start()

    # ------------------------------------------------------------------ 판정기
    @property
    def ready(self) -> bool:
        return self.state == "ready" and self.inspector is not None

    def load(self, spec: Dict) -> None:
        """layout 의 판정기 설정. 지금 쓰는 것과 같으면 그대로, 다르면 따로 도는 스레드에서 새로 불러옵니다."""
        key = json.dumps(spec, sort_keys=True)
        if key == self._spec_key and self.state in ("loading", "ready"):
            return
        self._spec_key = key
        if self.weights_dir is None:
            self.state, self.error = "failed", "기준 폴더 (models/weights) 를 찾지 못했습니다: 파라미터 weights_dir 를 주세요"
            self.log(self.error)
            return
        self.state, self.error, self.inspector = "loading", None, None
        self.log(f"판정기를 불러옵니다 (기준 {self.weights_dir}): 처음에는 수십 초 걸릴 수 있습니다")

        def run(spec=dict(spec), key=key):
            start = time.monotonic()
            try:
                inspector = self._factory(spec, self.weights_dir, self.label_textures)
            except Exception as exc:
                if key == self._spec_key:
                    self.state, self.error = "failed", f"판정기를 불러오지 못했습니다: {exc}"
                    self.log(self.error)
                return
            if key != self._spec_key:                # 불러오는 동안 설정이 또 바뀜
                return
            self.inspector, self.state = inspector, "ready"
            info = inspector.info() if hasattr(inspector, "info") else {}
            self.log(f"판정기 준비 ({time.monotonic() - start:.1f} s): 모델 {info.get('models')}, "
                     f"형상 채널 {'켬' if info.get('shape_channel') else '끔'}, 라벨 판독 {'있음' if info.get('label_reader') else '없음'}")

        self._loader = threading.Thread(target=run, name="gate-load", daemon=True)
        self._loader.start()

    def info(self) -> Dict:
        if self.ready and hasattr(self.inspector, "info"):
            return dict(self.inspector.info())
        return dict(ok=False, error=self.error or self.state)

    # ------------------------------------------------------------------ 받기
    def add_image(self, kind: str, stamp, image: np.ndarray) -> None:
        self.images.put(kind, stamp_key(stamp), image)

    def set_manifest(self, window: int, rows: Sequence[Sequence[str]]) -> None:
        table = tuple((str(serial), str(label)) for serial, label in rows)
        with self._lock:
            self._manifests[int(window)] = table
            while len(self._manifests) > 2:
                self._manifests.popitem(last=False)

    def add_capture(self, session: int, record: Dict) -> None:
        with self._lock:
            self._pending.append((time.monotonic(), dict(record, session=int(session))))

    def clear(self) -> None:
        """새 재생: 지난 재생의 기다리는 일 · 영상을 버립니다 (판정기 · 반입 목록은 둠)."""
        with self._lock:
            self._pending.clear()
        self.images.clear()
        for q in self._queues.values():
            while True:
                try:
                    q.get_nowait()
                except queue.Empty:
                    break

    # ------------------------------------------------------------------ 맞추기
    def poll(self, now: Optional[float] = None) -> int:
        """맞춘 일을 판정 큐로 넘기고, match_timeout 안에 못 맞춘 일은 오류 답으로 끝냅니다. 큐에 넣은 수."""
        now = time.monotonic() if now is None else now
        sent, keep, expired = 0, [], []
        with self._lock:
            pending, self._pending = self._pending, []
            manifests = dict(self._manifests)
        for arrived, record in pending:
            if self.state == "failed":
                expired.append((record, self.error or "판정기를 쓰지 못합니다"))
                continue
            images = self.images.get(stamp_key(record.get("image_stamp") or (0, 0)))
            kind = record.get("kind")
            waiting = [n for n in (("rgb", "depth") if kind == "damage" else ("rgb",)) if n not in images]
            window = record.get("manifest_window")
            if kind == "label":
                rows = manifests.get(int(window)) if window is not None else (list(manifests.values())[-1] if manifests else None)
                if rows is None:
                    waiting.append("반입 목록")
            else:
                rows = None
            if not waiting and self.ready:
                self._queues["damage" if kind == "damage" else "label"].put((record, images, rows))
                sent += 1
            elif now - arrived >= self.match_timeout:
                why = waiting + ([] if self.ready else ["판정기 준비"])
                expired.append((record, f"{', '.join(why)} 이(가) {self.match_timeout:g} s 안에 오지 않음"))
            else:
                keep.append((arrived, record))
        with self._lock:
            self._pending = keep + self._pending
        for record, why in expired:
            self.counts["expired"] += 1
            self._emit(record, dict(ok=False, error=why), None)
        return sent

    @property
    def pending(self) -> int:
        with self._lock:
            return len(self._pending)

    # ------------------------------------------------------------------ 판정 (스레드)
    def _work(self, kind: str) -> None:
        q = self._queues[kind]
        while True:
            item = q.get()
            if item is None:
                return
            record, images, rows = item
            try:
                reply, overlay = self._judge(record, images, rows)
            except Exception as exc:
                self.counts["failed"] += 1
                reply, overlay = dict(ok=False, error=repr(exc)), None
            jpeg = None
            if overlay is not None:
                try:
                    from drum_vision.inspector import encode_jpeg

                    jpeg = encode_jpeg(overlay)
                except Exception as exc:
                    self.log(f"그림을 JPEG 로 바꾸지 못했습니다: {exc!r}")
            self._emit(record, reply, jpeg)

    def _judge(self, record: Dict, images: Dict[str, np.ndarray], rows):
        from drum_vision.inspector import crop, to_view_size

        inspector = self.inspector
        if record.get("kind") == "damage":
            view = inspector.spec.view(str(record["shot"]))
            intrinsics = inspector.spec.intrinsics.get(view.camera)       # 렌더가 더 크면 (라벨용) 판정 해상도로
            images = dict(images, rgb=to_view_size(intrinsics, images["rgb"]),
                          depth=to_view_size(intrinsics, images.get("depth"), depth=True))
            depth = images.get("depth")
            reply = inspector.damage(view.name, crop(view, images["rgb"]), None if depth is None else crop(view, depth),
                                     draw=self.draw)
            self.counts["damage"] += 1
            return reply
        bgr = np.ascontiguousarray(images["rgb"][..., ::-1])
        reply = inspector.label(bgr, self._database(rows), shot=str(record.get("shot") or "label"), draw=self.draw)
        self.counts["label"] += 1
        return reply

    def _database(self, rows) -> Dict[str, str]:
        """반입 목록 -> 판독기의 DB {일련번호 (10 자리): 라벨 종류}. 같은 목록이면 만든 것을 다시 씀."""
        if getattr(self, "_db_rows", None) is not rows:
            from drum_vision.label_reader import db_from_rows

            self._db_rows, self._db = rows, db_from_rows(rows or ())
        return self._db

    def _emit(self, record: Dict, reply: Dict, jpeg: Optional[bytes]) -> None:
        try:
            self.on_result(record, reply, jpeg)
        except Exception as exc:
            self.log(f"판정 결과를 넘기지 못했습니다: {exc!r}")

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        for q in self._queues.values():
            q.put(None)


def reply_record(record: Dict, reply: Dict, jpeg: Optional[bytes], *, camera: str) -> Optional[Dict]:
    """판정 하나 -> /intake/<카메라>/inspection_reply 의 JSON (검사 모니터 브리지가 받음). 외형 · 라벨이 아니면 None.

    {session, camera, drum, kind (damage | label), shot, stamp, reply (답 그대로), jpeg (이상 맵 · 판독 표시 그림, base64 JPEG)}
    파일 경로는 없습니다 (그림을 메시지에 실음).
    """
    kind = record.get("kind")
    if kind not in ("damage", "label") or record.get("drum") is None:
        return None
    out = dict(session=int(record.get("session", 0)), camera=str(camera), drum=int(record["drum"]), kind=kind,
               shot=str(record.get("shot") or ("label" if kind == "label" else "")), stamp=record.get("image_stamp"),
               reply=dict(reply or {}))
    if jpeg:
        out[JPEG_KEY] = base64.b64encode(jpeg).decode("ascii")
    return out
