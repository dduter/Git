"""라벨 그림: 판독 결과(종류 + 일련번호)로 라벨 전체를 다시 만들고, 카메라 영상에서 찾은 라벨을 펴서 잘라 냅니다.

다시 만들기는 드럼에 붙이는 라벨을 만드는 함수(assets/drum_overpack_band/label_tex.py 의 compose_label)를 그대로
부릅니다. 판독이 맞으면 카메라에서 찾은 라벨과 바코드 · 숫자가 같아 보이므로 화면에서 나란히 놓고 비교합니다.
numpy, PIL 만 씁니다.

    r = LabelRenderer()
    png = r.reconstruct("low", "2026001012")                 # 라벨 전체 (PNG 바이트), 모르는 종류 · 번호면 None
    jpg = r.rectify(frame_jpeg, quad, src_size=(1280, 800))  # 영상 속 라벨을 정면으로 편 그림 (JPEG 바이트)
"""
from __future__ import annotations

from collections import OrderedDict
import importlib.util
import io
from pathlib import Path
import threading
from typing import Optional, Sequence, Tuple

import numpy as np
from PIL import Image

from .feed import SCENE_DIR

ASSET_DIR = SCENE_DIR / "assets" / "drum_overpack_band"
TEX_DIR = ASSET_DIR / "textures"
LABEL_TEX = ASSET_DIR / "label_tex.py"
KINDS = ("intermediate", "low")                              # 다시 만들 수 있는 라벨 (드럼 라벨 두 종류)
SERIAL_DIGITS = 10


def format_serial(serial) -> Optional[str]:
    """'2026001012' -> '2026-001012' (라벨에 찍히는 모양). 10 자리 숫자가 아니면 None."""
    digits = str(serial or "")
    if len(digits) != SERIAL_DIGITS or not digits.isdigit():
        return None
    return f"{digits[:4]}-{digits[4:]}"


def _load_label_tex():
    """label_tex.py 를 파일 경로로 불러옵니다 (assets 폴더를 sys.path 에 넣으면 다른 모듈 이름을 가릴 수 있어서)."""
    spec = importlib.util.spec_from_file_location("drum_label_tex", LABEL_TEX)
    if spec is None or spec.loader is None:
        raise ImportError(f"라벨 생성 코드를 찾지 못했습니다: {LABEL_TEX}")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def perspective_coeffs(quad: Sequence[Sequence[float]], size: Tuple[int, int]) -> np.ndarray:
    """PIL Image.transform(PERSPECTIVE) 계수: 출력 (w x h) 의 네 모서리가 원본의 quad (왼위, 오른위, 오른아래, 왼아래) 로 갑니다."""
    w, h = size
    q = np.asarray(quad, float).reshape(4, 2)
    rows, rhs = [], []
    for (x, y), (u, v) in zip(((0, 0), (w, 0), (w, h), (0, h)), q):
        rows.append([x, y, 1, 0, 0, 0, -u * x, -u * y])
        rows.append([0, 0, 0, x, y, 1, -v * x, -v * y])
        rhs += [u, v]
    return np.linalg.solve(np.array(rows, float), np.array(rhs, float))


class LabelRenderer:
    def __init__(self, size: Tuple[int, int] = (720, 480), tex_dir: Path = TEX_DIR, cache: int = 128):
        self.size = (int(size[0]), int(size[1]))
        self.tex_dir = Path(tex_dir)
        self._cache: "OrderedDict[Tuple[str, str], bytes]" = OrderedDict()
        self._cache_size = max(1, int(cache))
        self._lock = threading.Lock()
        self._tex = None
        self.error: Optional[str] = None

    def _label_tex(self):
        if self._tex is None:
            self._tex = _load_label_tex()
        return self._tex

    def reconstruct(self, kind: Optional[str], serial) -> Optional[bytes]:
        """판독한 종류 + 일련번호 -> 라벨 전체 그림 (PNG). 드럼 라벨이 아니거나 번호가 10 자리 숫자가 아니면 None."""
        digits = str(serial or "")
        if kind not in KINDS or format_serial(digits) is None:
            return None
        key = (kind, digits)
        with self._lock:
            if key in self._cache:
                self._cache.move_to_end(key)
                return self._cache[key]
            try:
                image = self._label_tex().compose_label(kind, digits, str(self.tex_dir))
            except Exception as exc:                         # 텍스처가 없는 경우 등: 화면에는 "다시 만들지 못함"
                self.error = repr(exc)
                return None
            out = io.BytesIO()
            image.convert("RGB").resize(self.size, Image.Resampling.LANCZOS).save(out, format="PNG", optimize=True)
            data = out.getvalue()
            self._cache[key] = data
            while len(self._cache) > self._cache_size:
                self._cache.popitem(last=False)
            return data

    def rectify(self, image_bytes: Optional[bytes], quad, src_size: Optional[Tuple[int, int]] = None,
                quality: int = 90) -> Optional[bytes]:
        """영상(JPEG/PNG 바이트) 속 라벨 사각형 quad 를 정면으로 편 그림 (JPEG). quad 는 원본 영상(src_size) 좌표입니다."""
        if not image_bytes or quad is None:
            return None
        try:
            q = np.asarray(quad, float).reshape(4, 2)
            image = Image.open(io.BytesIO(image_bytes)).convert("RGB")
        except Exception:
            return None
        if src_size and src_size[0] and src_size[1]:           # 보낸 영상이 원본보다 작게 줄어 있으면 좌표도 줄입니다
            q = q * np.array([image.width / float(src_size[0]), image.height / float(src_size[1])])
        try:
            coeffs = perspective_coeffs(q, self.size)
        except np.linalg.LinAlgError:
            return None
        flat = image.transform(self.size, Image.Transform.PERSPECTIVE, tuple(coeffs), Image.Resampling.BICUBIC)
        out = io.BytesIO()
        flat.save(out, format="JPEG", quality=int(quality))
        return out.getvalue()
