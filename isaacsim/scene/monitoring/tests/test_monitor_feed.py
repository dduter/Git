"""시뮬레이터 -> 모니터 메시지 형식과 설정 (Isaac Sim 없이 실행)."""
import io
from pathlib import Path
import sys

import numpy as np
from PIL import Image
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from monitoring import feed  # noqa: E402


def test_roundtrip_with_and_without_image():
    stream = io.BytesIO(feed.encode(dict(type="damage", drum=3, view="gate_115", scores={"anomalydino": np.float32(1.5)}))
                        + feed.encode(dict(type="capture", drum=3, shot="gate_115"), b"\xff\xd8abc")
                        + b"\n"                                       # 빈 줄은 건너뜀
                        + feed.encode(dict(type="exit", drum=3, exit_route="divert")))
    event, blob = feed.read(stream)
    assert event == dict(type="damage", drum=3, view="gate_115", scores={"anomalydino": 1.5}) and blob is None
    event, blob = feed.read(stream)
    assert event["shot"] == "gate_115" and blob == b"\xff\xd8abc"
    assert feed.read(stream)[0]["exit_route"] == "divert"
    assert feed.read(stream) is None


def test_truncated_and_bad_messages():
    data = feed.encode(dict(type="capture", drum=1, shot="x"), b"0123456789")
    assert feed.read(io.BytesIO(data[:-3])) is None                 # 이미지 중간에 끊김
    assert feed.read(io.BytesIO(data[:10])) is None                  # 머리 줄 중간에 끊김
    with pytest.raises(ValueError):
        feed.read(io.BytesIO(b'{"type": "nope"}\n'))
    with pytest.raises(ValueError):
        feed.read(io.BytesIO(b'{"type": "live", "blob": -4}\n'))
    with pytest.raises(ValueError):
        feed.encode(dict(type="nope"))


def test_settings_defaults_and_env(monkeypatch):
    s = feed.load_settings()
    assert s.feed_host == "127.0.0.1" and s.http_host == "127.0.0.1"
    assert s.feed_port != s.http_port and s.label_size == (720, 480)
    monkeypatch.setenv(feed.FEED_PORT_ENV, "50001")
    monkeypatch.setenv(feed.HTTP_PORT_ENV, "50002")
    s = feed.load_settings()
    assert (s.feed_port, s.http_port) == (50001, 50002)
    monkeypatch.setenv(feed.ENABLE_ENV, "off")
    assert feed.disabled_by_env()


def test_encode_jpeg_and_pack_image():
    rgb = np.zeros((800, 1280, 3), np.uint8)
    rgb[:, :640] = (200, 30, 30)
    full = Image.open(io.BytesIO(feed.encode_jpeg(rgb)))
    assert full.size == (1280, 800)
    small = Image.open(io.BytesIO(feed.encode_jpeg(rgb, width=640)))
    assert small.size == (640, 400)
    r, g, b = small.convert("RGB").getpixel((100, 100))
    assert r > 150 and g < 80                                        # RGB 순서가 바뀌지 않음
    event, blob = feed.pack_image(dict(type="live", camera="gate"), rgb, width=640)
    assert (event["src_w"], event["src_h"]) == (1280, 800) and blob[:2] == b"\xff\xd8"
    assert feed.pack_image(dict(type="spawn"), None) == (dict(type="spawn"), None)
