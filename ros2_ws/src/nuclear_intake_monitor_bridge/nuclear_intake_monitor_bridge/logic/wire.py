"""검사 모니터 feed 의 메시지 형식 (rclpy 없이, 표준 라이브러리만).

isaacsim/scene/monitoring/feed.py 의 encode() · read() 와 같은 형식입니다. src/ 는 isaacsim/ 를 import 하지 않으므로 따로 둡니다
(형식을 바꾸면 두 곳을 함께 고칩니다).

    메시지 하나 = JSON 한 줄 + (있으면) 그 바로 뒤에 이어지는 이미지 바이트
    {"type": "damage", "drum": 12, "view": "gate_115", ..., "blob": 0}\\n

"blob" 이 없거나 0 이면 이미지가 없는 메시지입니다. 이 패키지는 이미지 없는 메시지(damage · label · verdict · step)만 보냅니다.
"""
from __future__ import annotations

import json
from pathlib import Path
from typing import BinaryIO, Dict, Optional, Tuple

TYPES = ("run", "spawn", "capture", "damage", "label", "verdict", "exit", "live",
         "step", "photo")                                   # monitoring/feed.py 의 TYPES 와 같게
MAX_HEADER = 1 << 20                                         # JSON 한 줄 최대 1 MB
MAX_BLOB = 32 << 20                                          # 이미지 하나 최대 32 MB


def _plain(value):
    """json 이 모르는 값 (numpy 수 · 배열, Path) -> 파이썬 값."""
    if hasattr(value, "tolist"):
        return value.tolist()
    if isinstance(value, Path):
        return str(value)
    raise TypeError(f"JSON 으로 보낼 수 없는 값: {type(value).__name__}")


def encode(event: Dict, blob: Optional[bytes] = None) -> bytes:
    """이벤트 (+ 이미지 바이트) -> 모니터 feed 로 보낼 바이트. 모르는 종류 · 너무 큰 메시지는 ValueError."""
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
    """스트림에서 메시지 하나를 읽습니다 (모니터 쪽과 같은 규칙, 테스트에서 씀). 끝났으면 None, 형식이 틀리면 ValueError."""
    while True:
        line = stream.readline(MAX_HEADER + 1)
        if not line:
            return None
        if line.strip():
            break
    if not line.endswith(b"\n"):
        if len(line) > MAX_HEADER:
            raise ValueError("메시지 머리 줄이 너무 깁니다")
        return None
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
            return None
        chunks.append(chunk)
        left -= len(chunk)
    return event, b"".join(chunks)
