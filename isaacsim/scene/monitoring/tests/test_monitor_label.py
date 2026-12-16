"""라벨 다시 만들기 · 영상 속 라벨 펴기 (Isaac Sim 없이 실행)."""
import io
from pathlib import Path
import sys

import numpy as np
from PIL import Image
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from monitoring import label_render as lr  # noqa: E402


@pytest.fixture(scope="module")
def renderer():
    return lr.LabelRenderer((720, 480))


def _image(data: bytes) -> np.ndarray:
    return np.asarray(Image.open(io.BytesIO(data)).convert("RGB")).astype(np.float32)


def test_format_serial():
    assert lr.format_serial("2026001012") == "2026-001012"
    assert lr.format_serial(None) is None and lr.format_serial("20260010") is None and lr.format_serial("20260010ab") is None


def test_reconstruct_is_the_drum_label_generator(renderer):
    png = renderer.reconstruct("low", "2026001012")
    assert png is not None and Image.open(io.BytesIO(png)).size == (720, 480)
    # 드럼에 붙이는 라벨과 같은 그림 (줄이기만 함)
    tex = lr._load_label_tex()
    expected = tex.compose_label("low", "2026001012", str(lr.TEX_DIR)).convert("RGB").resize((720, 480), Image.Resampling.LANCZOS)
    assert np.abs(_image(png) - np.asarray(expected, np.float32)).max() == 0
    assert renderer.reconstruct("low", "2026001012") is png          # 같은 라벨은 다시 그리지 않음
    other = renderer.reconstruct("intermediate", "2026001012")
    assert other is not None and np.abs(_image(other) - _image(png)).mean() > 1.0
    assert renderer.reconstruct("low", "2026001013") != png          # 번호가 다르면 바코드 · 숫자가 다름


def test_reconstruct_rejects_unknown(renderer):
    assert renderer.reconstruct("recheck", "2026001012") is None     # 오버팩 스티커는 드럼 라벨이 아님
    assert renderer.reconstruct("low", None) is None
    assert renderer.reconstruct("low", "12345") is None


def _homography(src, dst):
    """src 점 -> dst 점 (4 쌍) 의 PIL PERSPECTIVE 계수 (출력 = src, 입력 = dst)."""
    rows, rhs = [], []
    for (x, y), (u, v) in zip(src, dst):
        rows.append([x, y, 1, 0, 0, 0, -u * x, -u * y])
        rows.append([0, 0, 0, x, y, 1, -v * x, -v * y])
        rhs += [u, v]
    return tuple(np.linalg.solve(np.array(rows, float), np.array(rhs, float)))


@pytest.mark.parametrize("scale", [1.0, 0.5])
def test_rectify_recovers_label(renderer, scale):
    label = Image.open(io.BytesIO(renderer.reconstruct("intermediate", "2026000123"))).convert("RGB")
    quad = [(520.0, 300.0), (760.0, 330.0), (750.0, 480.0), (515.0, 470.0)]   # 비스듬히 찍힌 라벨
    corners = [(0, 0), (720, 0), (720, 480), (0, 480)]
    frame = label.transform((1280, 800), Image.Transform.PERSPECTIVE, _homography(quad, corners), Image.Resampling.BICUBIC)
    if scale != 1.0:                                                 # 줄여서 보낸 영상 + 원본 좌표의 quad
        frame = frame.resize((int(1280 * scale), int(800 * scale)), Image.Resampling.LANCZOS)
    buf = io.BytesIO()
    frame.save(buf, format="PNG")
    flat = renderer.rectify(buf.getvalue(), quad, src_size=(1280, 800))
    assert flat is not None
    assert _image(flat).shape == (480, 720, 3)

    def coarse(data_or_image):                                       # 위치가 맞는지만 보려고 줄여서 비교 (선명도 차이 제외)
        image = data_or_image if isinstance(data_or_image, Image.Image) else Image.open(io.BytesIO(data_or_image))
        return np.asarray(image.convert("RGB").resize((180, 120), Image.Resampling.BOX), np.float32)[6:-6, 6:-6]

    diff = np.abs(coarse(flat) - coarse(label)).mean()
    assert diff < 25.0, diff                                         # 맞으면 8 ~ 15
    shifted = renderer.rectify(buf.getvalue(), [(x + 12, y + 8) for x, y in quad], src_size=(1280, 800))
    assert np.abs(coarse(shifted) - coarse(label)).mean() > 50.0     # 사각형이 어긋나면 크게 달라짐 (약 77)
    assert renderer.rectify(None, quad) is None and renderer.rectify(buf.getvalue(), None) is None
    assert renderer.rectify(buf.getvalue(), [(0, 0)] * 4) is None    # 점이 겹친 사각형
