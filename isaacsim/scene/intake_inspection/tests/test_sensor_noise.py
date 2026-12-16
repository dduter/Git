"""센서 잡음 모델 (sensor_noise.py) 과 잡음이 든 깊이로 드럼 영역을 구하는 부분. Isaac Sim 없이 실행합니다."""
import dataclasses
import json
from pathlib import Path
import sys

import numpy as np
import pytest
import yaml

SCENE_DIR = Path(__file__).resolve().parents[2]
if str(SCENE_DIR) not in sys.path:
    sys.path.insert(0, str(SCENE_DIR))

from intake_inspection import inspection as ins  # noqa: E402
from intake_inspection import sensor_noise as sn  # noqa: E402

FOCAL = 475.0                                                    # 게이트 카메라 (960 x 600) 의 초점 거리쯤


@pytest.fixture(scope="module")
def noise():
    return sn.load()


def test_config_enables_d455_like_noise(noise):
    assert noise.enabled and noise.color.enabled and noise.depth.enabled
    assert noise.depth.baseline_m == pytest.approx(0.095)        # D455 기선
    # 드럼을 보는 거리에서 mm 단위, 거리의 제곱에 비례
    assert 0.5e-3 < noise.depth.sigma_m(0.8) < 1.5e-3
    assert noise.depth.sigma_m(2.0) == pytest.approx(4.0 * noise.depth.sigma_m(1.0))
    json.dumps(noise.describe())                                 # 기준에 적어 두는 값


def test_missing_section_means_no_noise_and_typos_are_rejected(tmp_path):
    cfg = yaml.safe_load(sn.CONFIG.read_text(encoding="utf-8"))
    path = tmp_path / "gate_camera.yaml"
    cfg["sensor"]["noise"]["depth"]["subpixel_sigma"] = 0.1      # 오타
    path.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")
    with pytest.raises(ValueError):
        sn.load(path)
    del cfg["sensor"]["noise"]
    path.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")
    off = sn.load(path)
    assert not off.enabled and off.describe() == {"enabled": False}
    cfg["sensor"]["noise"] = {"enabled": False, "depth": {"baseline_m": 0.05}}
    path.write_text(yaml.safe_dump(cfg, allow_unicode=True), encoding="utf-8")
    assert not sn.load(path).enabled


def test_same_key_gives_the_same_noise(noise):
    gray = np.full((40, 60, 3), 128, np.uint8)
    a = sn.apply_color(gray, noise.color, sn.generator(noise, 7, 3, "gate_115"))
    b = sn.apply_color(gray, noise.color, sn.generator(noise, 7, 3, "gate_115"))
    c = sn.apply_color(gray, noise.color, sn.generator(noise, 7, 4, "gate_115"))
    assert np.array_equal(a, b) and not np.array_equal(a, c)


def test_color_noise_keeps_the_mean_and_grows_with_brightness(noise):
    rng = sn.generator(noise, "color")
    spread = {}
    for level in (0, 40, 128, 230):
        flat = np.full((200, 300, 3), level, np.uint8)
        out = sn.apply_color(flat, noise.color, rng)
        assert out.dtype == np.uint8 and out.shape == flat.shape
        assert abs(float(out.mean()) - level) < 1.5
        spread[level] = float(out.astype(float).std())
    assert 1.5 < spread[128] < 4.0                               # 중간 회색에서 몇 단계
    assert spread[0] < 3.0                                       # 검은 곳이 들뜨지 않음
    linear = lambda v: ((v / 255 + 0.055) / 1.055) ** 2.4
    slope = lambda v: (1.055 / 2.4) * linear(v) ** (1 / 2.4 - 1)   # d(sRGB) / d(선형)
    ratio = (spread[230] / slope(230)) / (spread[128] / slope(128))
    assert ratio == pytest.approx((linear(230) / linear(128)) ** 0.5, rel=0.25)   # 선형 밝기에서는 제곱근에 비례
    off = dataclasses.replace(noise.color, enabled=False)
    flat = np.full((8, 8, 3), 90, np.uint8)
    assert np.array_equal(sn.apply_color(flat, off, rng), flat)


def test_depth_noise_scales_with_distance_squared_and_is_quantized(noise):
    params = dataclasses.replace(noise.depth, occlusion_shadow=False, edge_dropout_probability=0.0)
    rng = sn.generator(noise, "depth")
    spread = {}
    for z in (1.0, 2.0):
        out = sn.apply_depth(np.full((240, 320), z, np.float32), params, rng, FOCAL)
        assert (out > 0).all()
        assert np.allclose(out / params.depth_unit_m, np.round(out / params.depth_unit_m), atol=1e-3)   # 1 mm 눈금
        assert abs(float(out.mean()) - z) < 0.2 * params.sigma_m(z) + 2e-4
        spread[z] = float(out.std())
        expected = float(np.hypot(params.sigma_m(z), params.depth_unit_m / 12 ** 0.5))
        assert spread[z] == pytest.approx(expected, rel=0.15)
    assert spread[2.0] / spread[1.0] > 3.0


def test_depth_outside_the_range_or_missing_becomes_zero(noise):
    depth = np.full((20, 30), 1.0, np.float32)
    depth[0, :] = np.inf
    depth[1, :] = np.nan
    depth[2, :] = 0.2                                            # 최소 거리보다 가까움
    depth[3, :] = 40.0                                           # 최대 거리보다 멂
    params = dataclasses.replace(noise.depth, occlusion_shadow=False, edge_dropout_probability=0.0)
    out = sn.apply_depth(depth, params, sn.generator(noise, "range"), FOCAL)
    assert (out[:4] == 0).all() and (out[5:] > 0).all() and np.isfinite(out).all()
    off = dataclasses.replace(noise.depth, enabled=False)
    assert np.array_equal(sn.apply_depth(depth, off, sn.generator(noise, "x"), FOCAL)[4:], depth[4:])


def test_near_object_casts_a_shadow_on_its_left_only(noise):
    depth = np.full((60, 400), 3.0, np.float32)
    depth[:, 200:300] = 0.8                                      # 가까운 물체
    params = dataclasses.replace(noise.depth, edge_dropout_probability=0.0, subpixel_sigma_px=0.0)
    out = sn.apply_depth(depth, params, sn.generator(noise, "shadow"), FOCAL)
    width = FOCAL * params.baseline_m * (1 / 0.8 - 1 / 3.0)      # 시차의 차 (이 영상의 픽셀)
    missing = (out == 0)
    assert missing[:, 200:300].sum() == 0                        # 물체 자체는 다 보임
    assert missing[:, 300:].sum() == 0                           # 오른쪽 배경도
    band = missing[30]
    assert band[199] and band[: 200 - int(width) - 2].sum() == 0
    assert band.sum() == pytest.approx(width, abs=1.5)
    assert sn.occluded(np.zeros((4, 50), np.float32)).sum() == 0
    slanted = np.linspace(40.0, 10.0, 50, dtype=np.float32)[None, :]   # 기울어진 한 면은 가리지 않음
    assert sn.occluded(slanted).sum() == 0


def test_edges_lose_some_pixels(noise):
    depth = np.full((80, 200), 3.0, np.float32)
    depth[:, 100:] = 1.0
    params = dataclasses.replace(noise.depth, occlusion_shadow=False, subpixel_sigma_px=0.0)
    out = sn.apply_depth(depth, params, sn.generator(noise, "edge"), FOCAL)
    missing = out == 0
    assert missing[:, :99].sum() == 0 and missing[:, 101:].sum() == 0
    assert 0.25 < missing[:, 99:101].mean() < 0.75


def test_drum_mask_survives_sensor_noise_and_missing_pixels(noise):
    plan = ins.load_plan()
    h, w = 300, 240
    background = np.full((h, w), 4.5, np.float32)                # 먼 배경: 잡음이 수 cm
    background[220:, :] = 1.2                                    # 벨트
    clean = background.copy()
    drum = np.zeros((h, w), bool)
    drum[40:230, 70:170] = True
    clean[drum] = 0.85
    rng = sn.generator(noise, "mask")
    empty = sn.apply_depth(background, noise.depth, rng, FOCAL)
    empty[100:110, 100:110] = 0.0                                # 빈 벨트 영상에 값 없는 곳
    shots = [sn.apply_depth(clean, noise.depth, rng, FOCAL) for _ in range(9)]
    assert (shots[0][drum] == 0).mean() < 0.05 and (shots[0][:, :70] == 0).any()   # 그림자는 드럼 왼쪽 배경에
    mask = ins.depth_mask(plan, shots, empty)
    inner = np.zeros((h, w), bool)
    inner[45:215, 75:165] = True
    assert mask[inner].all()                                     # 드럼은 다 들어 있고
    grown = np.zeros((h, w), bool)
    g = plan.mask_grow_px + 6
    grown[40 - g:230 + g, 70 - g:170 + g] = True
    assert not mask[~grown].any()                                # 잡음 때문에 배경이 붙지 않음
