import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drum_vision.round_surface import check_pickup, measure_round_surface  # noqa: E402

SPEC = dict(radius_m=0.3, max_offset_m=0.02, max_height_error_m=0.035, max_tilt_deg=3.0, focal_ratio=1.0)


def _top_depth(dx=0.0, dy=0.0, top_z=0.9, camera_z=2.05, size=256, radius=0.3):
    """아래를 보는 카메라 (focal_ratio 1) 앞의 원판 윗면 깊이 영상."""
    rows, cols = np.indices((size, size))
    depth = np.full((size, size), camera_z, dtype=float)                 # 바닥 (z = 0)
    d_top = camera_z - top_z
    x = (cols + 0.5 - size / 2) * d_top / size
    y = (size / 2 - rows - 0.5) * d_top / size
    depth[np.hypot(x - dx, y - dy) <= radius] = d_top
    return depth


def test_measures_offset_and_height():
    dx, dy, z, tilt = measure_round_surface(_top_depth(dx=0.03, dy=-0.02), camera_z=2.05, focal_ratio=1.0, expected_z=0.9,
                                            radius=0.3)
    assert abs(dx - 0.03) < 0.01 and abs(dy + 0.02) < 0.01 and abs(z - 0.9) < 0.01 and tilt < 1.0


def test_float32_and_float64_agree():
    depth = _top_depth(dx=0.02)
    a = measure_round_surface(depth, camera_z=2.05, focal_ratio=1.0, expected_z=0.9, radius=0.3)
    b = measure_round_surface(depth.astype(np.float32), camera_z=2.05, focal_ratio=1.0, expected_z=0.9, radius=0.3)
    assert np.allclose(a, b, atol=1e-4)


def test_check_pickup_tolerances():
    good = check_pickup(_top_depth(), SPEC, (1.0, 2.0), 2.05, 0.9)
    assert good["measured"] and good["ok"] and abs(good["x"] - 1.0) < 0.01 and abs(good["y"] - 2.0) < 0.01
    off = check_pickup(_top_depth(dx=0.05), SPEC, (1.0, 2.0), 2.05, 0.9)
    assert off["measured"] and not off["ok"] and abs(off["x"] - 1.05) < 0.01
    assert not check_pickup(np.full((64, 64), 2.05), SPEC, (0.0, 0.0), 2.05, 0.9)["measured"]
    assert measure_round_surface(None, camera_z=2.05, focal_ratio=1.0, expected_z=0.9, radius=0.3) is None
