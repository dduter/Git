"""드럼 겉면 오염(얼룩) 그림 (Isaac Sim 없이 실행).

    python3 -m pytest -q isaacsim/scene/intake_inspection/tests/test_contamination.py
"""
from pathlib import Path
import sys

import numpy as np
import pytest

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from intake_inspection import contamination as ct  # noqa: E402
from intake_inspection import drum_mix  # noqa: E402


def test_stain_mask_is_deterministic_and_differs_by_seed():
    a, b, c = ct.stain_mask(3), ct.stain_mask(3), ct.stain_mask(4)
    assert a.shape == (512, 1024) and a.dtype == np.float32
    assert np.array_equal(a, b) and not np.array_equal(a, c)
    assert 0.0 <= a.min() and a.max() <= 1.0


def test_every_pattern_in_the_pool_is_visible_but_local():
    pool = drum_mix.load_mix().contamination_pool
    for seed in range(pool):
        mask = ct.stain_mask(seed, (256, 512))
        assert 0.008 < ct.coverage(mask) < 0.12, seed             # 보이지만 드럼을 덮지는 않음
        assert mask.max() > 0.7


def test_stain_wraps_around_the_drum():
    # 둘레 방향 이음매(u = 0 과 1)에서 끊기지 않음: 가장자리 두 열이 거의 같음
    for seed in range(12):
        mask = ct.stain_mask(seed, (256, 512))
        assert np.abs(mask[:, 0] - mask[:, -1]).max() < 0.2, seed


def test_stained_albedo_darkens_only_the_stain():
    base = np.full((64, 128, 3), (205, 175, 60), np.uint8)
    mask = np.zeros((64, 128), np.float32)
    mask[20:40, 30:60] = 1.0
    out = ct.stained_albedo(base, mask, 5)
    assert out.dtype == np.uint8 and out.shape == base.shape
    assert np.array_equal(out[mask == 0.0], base[mask == 0.0])
    assert out[mask == 1.0].mean() < 0.5 * base.mean()
    assert np.array_equal(out, ct.stained_albedo(base, mask, 5))


def test_texture_file_is_written_once_next_to_the_other_artifacts(tmp_path):
    pytest.importorskip("PIL")
    from PIL import Image

    path = ct.texture_path(2, tmp_path)
    assert path.parent == tmp_path and path.name == "drum200_body_stain_0002.png"
    stamp = path.stat().st_mtime_ns
    assert ct.texture_path(2, tmp_path) == path and path.stat().st_mtime_ns == stamp      # 다시 만들지 않음
    base, stained = Image.open(ct.BODY_TEXTURE), Image.open(path)
    assert stained.size == base.size and stained.mode == "RGB"
    changed = (np.asarray(stained, np.int16) != np.asarray(base.convert("RGB"), np.int16)).any(axis=2).mean()
    assert 0.005 < changed < 0.25
    assert ct.ensure_pool(3, tmp_path) == 2 and ct.ensure_pool(3, tmp_path) == 0
    assert not list(tmp_path.glob(".*"))                                                   # 쓰다 만 파일이 남지 않음


def test_paths_stay_inside_the_scene_and_the_asset_is_not_touched():
    assert ct.BODY_TEXTURE.is_file()
    assert ct.OUT_DIR.relative_to(ct.SCENE_DIR).parts[:2] == ("artifacts", "intake_inspection")
    text = Path(ct.__file__).read_text(encoding="utf-8")
    assert "/home/" not in text and "isaacsim.scene" not in text and "nuclear_" not in text
