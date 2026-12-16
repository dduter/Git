import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from drum_vision import depth_shape as ds  # noqa: E402

cv2 = pytest.importorskip("cv2")


def _cylinder(offset_m=0.0, size=(120, 160), focal=500.0, radius=0.29, distance=1.0):
    """카메라 앞 distance m 에 선 원통 (축이 영상의 세로) 의 깊이 영상과 점 맵 함수."""
    h, w = size
    cx, cy = w / 2.0, h / 2.0
    u = (np.arange(w) + 0.5 - cx) / focal
    # 광선 x = u z 와 원통 (x^2 + (z - c)^2 = r^2) 의 가까운 교점
    c = distance + radius + offset_m
    a = 1.0 + u ** 2
    disc = np.maximum(c ** 2 - a * (c ** 2 - radius ** 2), 0.0)
    z = (c - np.sqrt(disc)) / a
    depth = np.repeat(np.where(disc > 0, z, 0.0)[None, :], h, axis=0).astype(np.float32)

    def points(d):
        v, uu = np.mgrid[0:h, 0:w].astype(np.float32)
        return np.stack([(uu + 0.5 - cx) / focal * d, (v + 0.5 - cy) / focal * d, d], -1)

    return depth, points


def test_normals_barely_change_when_drum_moves_toward_camera():
    near, points = _cylinder(-0.004)
    far, _ = _cylinder(0.0)
    hi = 2.0
    gray = [ds.depth_image(d, 0.9, 1.4, 2.0) for d in (near, far)]
    z_near, ok_near = ds.smooth_depth(near, hi, 2.0)
    z_far, ok_far = ds.smooth_depth(far, hi, 2.0)
    normals = [ds.normal_image(points(z), ok, 3) for z, ok in ((z_near, ok_near), (z_far, ok_far))]
    inner = (ok_near & ok_far)
    inner[:, :50] = inner[:, -50:] = False                       # 원통 가운데 쪽만
    gray_change = np.abs(gray[0].astype(int) - gray[1].astype(int))[..., 0][inner].mean()
    normal_change = np.abs(normals[0].astype(int) - normals[1].astype(int)).max(-1)[inner].mean()
    assert gray_change >= 1.5                                    # 4 mm = 깊이 회색 2 단계쯤
    assert normal_change < 0.5 * gray_change


def test_normals_face_camera_and_flat_plane_is_uniform():
    depth = np.full((40, 50), 1.0, np.float32)
    v, u = np.mgrid[0:40, 0:50].astype(np.float32)
    xyz = np.stack([(u - 25) / 400 * depth, (v - 20) / 400 * depth, depth], -1)
    image = ds.normal_image(xyz, depth > 0, 2)
    core = image[5:-5, 5:-5].reshape(-1, 3)
    assert np.all(core[:, 2] < 10)                               # n_z = -1 (카메라 쪽) -> 0
    assert np.ptp(core[:, 0]) <= 1 and np.ptp(core[:, 1]) <= 1
    assert image[0, 0].sum() == 0                                # 가장자리는 값 없음


def test_residual_removes_offset_and_keeps_dent():
    base = np.full((80, 80), 1.0, np.float32)
    dent = base.copy()
    dent[35:45, 35:45] += 0.008                                  # 8 mm 들어감
    a = ds.residual_image(*ds.smooth_depth(base, 2.0, 1.0), 12.0, 0.01)
    b = ds.residual_image(*ds.smooth_depth(base - 0.005, 2.0, 1.0), 12.0, 0.01)
    c = ds.residual_image(*ds.smooth_depth(dent, 2.0, 1.0), 12.0, 0.01)
    assert np.array_equal(a[20:60, 20:60], b[20:60, 20:60])      # 전체가 5 mm 다가와도 그대로
    assert c[40, 40, 0] < a[40, 40, 0] - 40                      # 들어간 곳은 어둡게
    assert a[40, 40, 0] in (127, 128)


def test_gap_threshold_between_normal_and_damaged():
    thr, info = ds.gap_threshold([1.0, 1.1, 1.2], [10.0, 20.0, 30.0, 40.0], position=0.5, damaged_quantile=0.0)
    assert thr == pytest.approx((1.2 * 10.0) ** 0.5)
    assert info["gap_ratio"] == pytest.approx(10.0 / 1.2)
    none, info = ds.gap_threshold([1.0, 2.0, 5.0], [3.0, 4.0, 6.0])
    assert none is None and info["damaged_low"] < info["normal_max"]
    with pytest.raises(ValueError):
        ds.gap_threshold([1.0], [2.0, 3.0, 4.0])
