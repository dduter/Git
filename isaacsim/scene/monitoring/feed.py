"""시뮬레이터(Isaac Sim) -> 모니터 서버 사이의 메시지 형식과 설정 읽기.

Isaac Sim 쪽(sim_publisher.py)과 모니터 쪽(monitor_server.py)이 같이 import 합니다. PyYAML, numpy 와 표준 라이브러리만
씁니다 (영상 압축은 cv2 가 있으면 cv2, 없으면 PIL).

메시지 하나 = JSON 한 줄 + (있으면) 그 바로 뒤에 이어지는 이미지 바이트.

    {"type": "capture", "drum": 12, "shot": "gate_115", ..., "blob": 183224}\\n<JPEG 183224 바이트>

"blob" 이 없거나 0 이면 이미지가 없는 메시지입니다. 종류(type)와 내용은 README.md 의 "메시지" 표에 있습니다.
"""
from __future__ import annotations

from dataclasses import dataclass
import io
import json
import os
from pathlib import Path
from typing import BinaryIO, Dict, Optional, Tuple

import yaml

FEATURE_DIR = Path(__file__).resolve().parent
SCENE_DIR = FEATURE_DIR.parent
CONFIG = FEATURE_DIR / "config" / "monitoring.yaml"
WEB_DIR = FEATURE_DIR / "web"
ARTIFACTS = SCENE_DIR / "artifacts"
# 반입 라인이 찍은 영상 · 검사 서버가 그린 그림 (intake_inspection/inspection.py 의 LIVE_DIR 와 같은 자리)
LIVE_DIR = ARTIFACTS / "intake_inspection" / "live"

ENABLE_ENV = "INTAKE_MONITOR"                                # off | 0 | false 면 시뮬레이터 쪽이 보내지 않음
FEED_PORT_ENV = "INTAKE_MONITOR_FEED_PORT"
HTTP_PORT_ENV = "INTAKE_MONITOR_HTTP_PORT"

TYPES = ("run", "spawn", "capture", "damage", "label", "verdict", "exit", "live",
         "step", "photo")                                   # step · photo: 적재 · 재포장 단계의 판단 근거와 사진
MAX_HEADER = 1 << 20                                         # JSON 한 줄 최대 1 MB
MAX_BLOB = 32 << 20                                          # 이미지 하나 최대 32 MB


@dataclass(frozen=True)
class Settings:
    feed_enabled: bool
    feed_host: str
    feed_port: int
    reconnect_sec: float
    queue: int
    jpeg_quality: int
    live_enabled: bool
    live_hz: float
    live_width: int
    http_host: str
    http_port: int
    keep_drums: int
    show_truth: bool
    label_size: Tuple[int, int]


def disabled_by_env() -> bool:
    return os.environ.get(ENABLE_ENV, "").strip().lower() in ("0", "off", "false", "no")


def load_settings(path: Optional[Path] = None) -> Settings:
    cfg = yaml.safe_load(Path(path or CONFIG).read_text(encoding="utf-8")) or {}
    feed, live, http, board, label = ((cfg.get(k) or {}) for k in ("feed", "live", "http", "board", "label"))
    size = tuple(int(v) for v in label.get("size", (720, 480)))
    settings = Settings(
        feed_enabled=bool(feed.get("enabled", True)),
        feed_host=str(feed.get("host", "127.0.0.1")),
        feed_port=int(os.environ.get(FEED_PORT_ENV) or feed.get("port", 47614)),
        reconnect_sec=float(feed.get("reconnect_sec", 2.0)),
        queue=int(feed.get("queue", 64)),
        jpeg_quality=int(feed.get("jpeg_quality", 85)),
        live_enabled=bool(live.get("enabled", True)),
        live_hz=float(live.get("hz", 4.0)),
        live_width=int(live.get("width", 640)),
        http_host=str(http.get("host", "127.0.0.1")),
        http_port=int(os.environ.get(HTTP_PORT_ENV) or http.get("port", 47615)),
        keep_drums=int(board.get("keep_drums", 40)),
        show_truth=bool(board.get("show_truth", True)),
        label_size=size,
    )
    if len(size) != 2 or min(size) < 16:
        raise ValueError(f"label.size 는 [가로, 세로] (16 px 이상) 입니다: {list(size)}")
    if settings.reconnect_sec <= 0.0 or settings.queue < 1 or not 1 <= settings.jpeg_quality <= 100:
        raise ValueError("feed: reconnect_sec 는 0 보다 크고, queue 는 1 이상, jpeg_quality 는 1 ~ 100 입니다")
    if settings.live_hz <= 0.0 or settings.live_width < 16 or settings.keep_drums < 1:
        raise ValueError("live.hz 는 0 보다 크고, live.width 는 16 px 이상, board.keep_drums 는 1 이상입니다")
    return settings


# ---------------------------------------------------------------------- 메시지
def _plain(value):
    """json 이 모르는 값 (numpy 수 · 배열, Path) -> 파이썬 값."""
    if hasattr(value, "tolist"):
        return value.tolist()
    if isinstance(value, Path):
        return str(value)
    raise TypeError(f"JSON 으로 보낼 수 없는 값: {type(value).__name__}")


def encode(event: Dict, blob: Optional[bytes] = None) -> bytes:
    if event.get("type") not in TYPES:
        raise ValueError(f"모르는 메시지 종류 {event.get('type')!r}; {TYPES}")
    if blob is not None and len(blob) > MAX_BLOB:
        raise ValueError(f"이미지가 너무 큽니다: {len(blob)} 바이트")
    header = dict(event, blob=len(blob) if blob else 0)
    line = json.dumps(header, ensure_ascii=False, separators=(",", ":"), default=_plain).encode("utf-8")
    if len(line) > MAX_HEADER:
        raise ValueError(f"메시지 머리 줄이 너무 깁니다: {len(line)} 바이트")
    return line + b"\n" + (blob or b"")


def read(stream: BinaryIO) -> Optional[Tuple[Dict, Optional[bytes]]]:
    """스트림에서 메시지 하나를 읽습니다. 연결이 끝났으면 None, 형식이 틀리면 ValueError."""
    while True:
        line = stream.readline(MAX_HEADER + 1)
        if not line:
            return None
        if line.strip():
            break
    if not line.endswith(b"\n"):
        if len(line) > MAX_HEADER:
            raise ValueError("메시지 머리 줄이 너무 깁니다")
        return None                                          # 머리 줄 중간에 끊김
    event = json.loads(line.decode("utf-8"))
    if not isinstance(event, dict) or event.get("type") not in TYPES:
        raise ValueError(f"모르는 메시지: {line[:120]!r}")
    size = int(event.pop("blob", 0) or 0)
    if not 0 <= size <= MAX_BLOB:
        raise ValueError(f"이미지 크기가 맞지 않습니다: {size}")
    if size == 0:
        return event, None
    chunks, left = [], size
    while left:
        chunk = stream.read(left)
        if not chunk:
            return None                                      # 이미지 중간에 끊김
        chunks.append(chunk)
        left -= len(chunk)
    return event, b"".join(chunks)


# ---------------------------------------------------------------------- 영상
def encode_jpeg(rgb, quality: int = 85, width: Optional[int] = None) -> bytes:
    """H x W x 3(또는 4) uint8 RGB -> JPEG 바이트. width 를 주면 그 폭보다 넓을 때 줄입니다."""
    import numpy as np

    rgb = np.asarray(rgb)
    if rgb.ndim != 3 or rgb.shape[2] < 3 or rgb.size == 0:
        raise ValueError(f"RGB 영상이 아닙니다: {rgb.shape}")
    rgb = np.ascontiguousarray(rgb[:, :, :3], dtype=np.uint8)
    height, w = rgb.shape[:2]
    size = None
    if width and w > width:
        size = (int(width), max(1, int(round(height * width / w))))
    try:
        import cv2
    except ImportError:
        cv2 = None
    if cv2 is not None:
        if size is not None:
            rgb = cv2.resize(rgb, size, interpolation=cv2.INTER_AREA)
        ok, data = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, int(quality)])
        if not ok:
            raise ValueError("JPEG 로 압축하지 못했습니다")
        return data.tobytes()
    from PIL import Image

    image = Image.fromarray(rgb)
    if size is not None:
        image = image.resize(size, Image.Resampling.BOX)
    out = io.BytesIO()
    image.save(out, format="JPEG", quality=int(quality))
    return out.getvalue()


def pack_image(event: Dict, image, quality: int = 85, width: Optional[int] = None) -> Tuple[Dict, Optional[bytes]]:
    """이벤트 + numpy 영상 -> (원본 크기를 적은 이벤트, JPEG). 라벨 위치(quad)는 원본 좌표라 원본 크기를 함께 보냅니다."""
    if image is None:
        return event, None
    height, w = image.shape[:2]
    return dict(event, src_w=int(w), src_h=int(height)), encode_jpeg(image, quality, width)
