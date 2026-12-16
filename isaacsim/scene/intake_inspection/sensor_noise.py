"""D455 영상에 넣는 센서 잡음: 컬러(광자 · 읽기 잡음)와 깊이(스테레오 시차 잡음, 가림 그림자, 경계 빠짐).

렌더링한 영상은 잡음이 없어서, 그대로 기준을 만들면 실제 센서에서는 통하지 않는 여유가 나옵니다. 저장하는 영상에만
(드럼마다 몇 장) 잡음을 넣으므로 프레임 시간은 늘지 않습니다. NumPy 만 씁니다 (Isaac Sim 없이 import · 테스트).

  noise = load()                                   # config/gate_camera.yaml 의 sensor.noise
  rng = generator(noise, mix_seed, drum, shot)     # 같은 실행 · 드럼 · 장면이면 같은 잡음
  rgb = apply_color(rgb, noise.color, rng)
  depth = apply_depth(depth, noise.depth, rng, image_focal_px=fx)

깊이 모델은 능동 스테레오(D455)를 흉내 냅니다.
  시차 d = focal_px * baseline_m / z (스테레오 영상 픽셀) 에 표준편차 subpixel_sigma_px 의 잡음을 넣고 다시 거리로
  바꿉니다. 그래서 오차가 거리의 제곱에 비례합니다:  sigma_z = z^2 * subpixel_sigma_px / (focal_px * baseline_m).
  왼쪽 영상기 기준이라 가까운 물체의 왼쪽에 오른쪽 영상기가 못 보는 띠(가림 그림자)가 생기고, 깊이가 끊기는 경계는
  일부가 빠집니다. 값이 없는 픽셀은 0 입니다 (RealSense 와 같음).

Isaac Sim 의 RTX 깊이 센서(OmniSensorDepthSensorSingleViewAPI, DepthSensorDistance)를 쓰지 않는 까닭: 무늬가 있어야 값이
나오는 수동 스테레오 모델이라 단색 드럼 면이 비고, 켜면 같은 렌더 제품의 컬러 출력이 바뀌었습니다 (2026-12-13 확인).
"""
from __future__ import annotations

from dataclasses import dataclass, fields
import os
from pathlib import Path
from typing import Optional
import zlib

import numpy as np
import yaml

CONFIG = Path(__file__).resolve().parent / "config" / "gate_camera.yaml"
NOISE_ENV = "INTAKE_SENSOR_NOISE"       # off 이면 설정과 상관없이 잡음 없음 (conveyor_diverter/intake_line.sh)


@dataclass(frozen=True)
class ColorNoise:
    enabled: bool = True
    shot_noise_at_white: float = 0.02      # 선형 밝기 1.0 에서의 광자 잡음 표준편차 (밝기의 제곱근에 비례)
    read_noise: float = 0.0008             # 밝기와 무관한 읽기 잡음 (선형 밝기 단위)
    correlation_px: float = 0.6            # 이웃 픽셀끼리 닮은 정도 (디모자이크 · 잡음 제거를 흉내). 0 이면 픽셀마다 독립


@dataclass(frozen=True)
class DepthNoise:
    enabled: bool = True
    baseline_m: float = 0.095              # D455 두 적외선 영상기 사이 거리
    focal_px: float = 640.0                # 깊이 영상기의 초점 거리 (1280 폭 기준, 픽셀)
    subpixel_sigma_px: float = 0.08        # 시차 잡음의 표준편차 (스테레오 영상 픽셀)
    correlation_px: float = 1.5            # 잡음이 이웃 픽셀과 닮은 정도 (정합 창 때문에 생김)
    depth_unit_m: float = 0.001            # 출력 눈금 (RealSense z16 = 1 mm). 0 이면 눈금 없음
    min_distance_m: float = 0.52           # 이보다 가까우면 값 없음 (1280 x 720 의 최소 거리)
    max_distance_m: float = 10.0
    occlusion_shadow: bool = True          # 가까운 물체 왼쪽의 가림 그림자
    edge_dropout_probability: float = 0.5  # 깊이가 끊기는 경계 픽셀이 빠질 확률
    edge_step_ratio: float = 0.05          # 이웃과의 깊이 차가 거리의 이 비율을 넘으면 경계

    def sigma_m(self, distance_m):
        """거리 z 에서의 깊이 잡음 표준편차 (m)."""
        return np.asarray(distance_m, float) ** 2 * self.subpixel_sigma_px / (self.focal_px * self.baseline_m)


@dataclass(frozen=True)
class SensorNoise:
    enabled: bool = False
    seed: int = 0
    color: ColorNoise = ColorNoise(enabled=False)
    depth: DepthNoise = DepthNoise(enabled=False)

    def describe(self) -> dict:
        """기준을 만들 때와 쓸 때의 설정이 같은지 비교하는 데 쓰는 값."""
        if not self.enabled:
            return dict(enabled=False)
        return dict(enabled=True, seed=self.seed, color={f.name: getattr(self.color, f.name) for f in fields(ColorNoise)},
                    depth={f.name: getattr(self.depth, f.name) for f in fields(DepthNoise)})


def _section(cls, mapping, enabled):
    mapping = dict(mapping or {})
    unknown = set(mapping) - {f.name for f in fields(cls)}
    if unknown:
        raise ValueError(f"sensor.noise 에 모르는 항목: {sorted(unknown)}")
    values = cls(**mapping)
    for f in fields(cls):
        value = getattr(values, f.name)
        if not isinstance(value, bool) and (not np.isfinite(value) or value < 0):
            raise ValueError(f"sensor.noise 의 {f.name} 은 0 이상이어야 합니다: {value}")
    return cls(**{**mapping, "enabled": bool(enabled and mapping.get("enabled", True))})


def load(config_path: Optional[Path] = None) -> SensorNoise:
    """gate_camera.yaml 의 sensor.noise 를 읽습니다. 항목이 없거나 환경 변수 INTAKE_SENSOR_NOISE=off 이면 잡음 없음."""
    if os.environ.get(NOISE_ENV, "").strip().lower() in ("0", "off", "false", "no"):
        return SensorNoise()
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))
    noise = (cfg.get("sensor") or {}).get("noise")
    if not noise:
        return SensorNoise()
    unknown = set(noise) - {"enabled", "seed", "color", "depth"}
    if unknown:
        raise ValueError(f"sensor.noise 에 모르는 항목: {sorted(unknown)}")
    enabled = bool(noise.get("enabled", True))
    color, depth = _section(ColorNoise, noise.get("color"), enabled), _section(DepthNoise, noise.get("depth"), enabled)
    return SensorNoise(enabled=enabled and (color.enabled or depth.enabled), seed=int(noise.get("seed", 0)), color=color, depth=depth)


def depth_model(config_path: Optional[Path] = None) -> DepthNoise:
    """gate_camera.yaml 의 sensor.noise.depth 를 켠 것 (INTAKE_SENSOR_NOISE · enabled 와 상관없이).
    형상 채널의 기준에 잡음 섞은 사본을 넣을 때 씁니다 (inspection.yaml 의 contamination.shape_model.noise_copies)."""
    cfg = yaml.safe_load(Path(config_path or CONFIG).read_text(encoding="utf-8"))
    depth = dict(((cfg.get("sensor") or {}).get("noise") or {}).get("depth") or {})
    depth["enabled"] = True
    return _section(DepthNoise, depth, True)


def generator(noise: SensorNoise, *key) -> np.random.Generator:
    """key (실행 시드, 드럼 번호, 장면 이름 등)마다 정해진 난수열. 같은 key 면 같은 잡음이 나옵니다."""
    text = "/".join(str(k) for k in (noise.seed,) + key)
    return np.random.default_rng([zlib.crc32(text.encode("utf-8")), len(text)])


def _smooth(field: np.ndarray, sigma_px: float) -> np.ndarray:
    """[1 2 1] / 4 를 거듭 적용한 흐림 (n 번이면 표준편차 sqrt(n / 2) 픽셀). 끝난 뒤 표준편차를 1 로 되돌립니다."""
    passes = int(round(2.0 * sigma_px * sigma_px))
    if passes <= 0:
        return field
    out = field
    for _ in range(passes):
        for axis in (0, 1):
            padded = np.concatenate([out.take([0], axis), out, out.take([-1], axis)], axis)
            n = out.shape[axis]
            out = 0.25 * padded.take(range(0, n), axis) + 0.5 * out + 0.25 * padded.take(range(2, n + 2), axis)
    return out / max(float(out.std()), 1e-12)


# sRGB <-> 선형 밝기 표
_TO_LINEAR = np.where(np.arange(256) / 255.0 <= 0.04045, np.arange(256) / 255.0 / 12.92,
                      ((np.arange(256) / 255.0 + 0.055) / 1.055) ** 2.4).astype(np.float32)
_LEVELS = 4096
_grid = np.arange(_LEVELS + 1) / _LEVELS
_TO_SRGB = np.round(255.0 * np.where(_grid <= 0.0031308, 12.92 * _grid, 1.055 * _grid ** (1 / 2.4) - 0.055)).astype(np.uint8)


def apply_color(rgb: np.ndarray, params: ColorNoise, rng: np.random.Generator) -> np.ndarray:
    """H x W x 3 uint8 (sRGB) 에 광자 잡음과 읽기 잡음을 넣습니다. 선형 밝기에서 더한 뒤 sRGB 로 되돌립니다."""
    rgb = np.asarray(rgb, np.uint8)
    if not params.enabled or (params.shot_noise_at_white <= 0 and params.read_noise <= 0):
        return rgb
    linear = _TO_LINEAR[rgb]
    noise = rng.standard_normal(linear.shape, dtype=np.float32)
    if params.correlation_px > 0:
        noise = _smooth(noise, params.correlation_px).astype(np.float32)
    sigma = np.sqrt(params.shot_noise_at_white ** 2 * linear + params.read_noise ** 2, dtype=np.float32)
    linear = np.clip(linear + sigma * noise, 0.0, 1.0)
    return _TO_SRGB[np.round(linear * _LEVELS).astype(np.int32)]


def occluded(disparity_px: np.ndarray, margin_px: float = 0.5) -> np.ndarray:
    """왼쪽 영상기에는 보이지만 오른쪽 영상기에는 더 가까운 물체에 가려지는 픽셀 (H x W bool).

    왼쪽 영상의 x 는 오른쪽 영상에서 x - d 에 보입니다. 오른쪽에 있는 픽셀이 그보다 왼쪽에 맺히면 가려진 것입니다.
    """
    d = np.asarray(disparity_px, np.float32)
    seen_at = np.arange(d.shape[1], dtype=np.float32)[None, :] - d
    nearest = np.minimum.accumulate(seen_at[:, ::-1], axis=1)[:, ::-1]          # x 와 그 오른쪽 픽셀들 가운데 가장 왼쪽
    right = np.concatenate([nearest[:, 1:], np.full((d.shape[0], 1), np.inf, np.float32)], axis=1)
    return right < seen_at - margin_px


def apply_depth(depth: np.ndarray, params: DepthNoise, rng: np.random.Generator, image_focal_px: float) -> np.ndarray:
    """H x W 깊이 (영상 평면까지 거리 m) 에 스테레오 센서의 잡음과 빠짐을 넣습니다. 값이 없는 픽셀은 0.

    image_focal_px: 이 영상의 초점 거리 (픽셀). 가림 그림자의 폭을 이 영상의 픽셀로 구하는 데 씁니다.
    """
    z = np.asarray(depth, np.float32)
    valid = np.isfinite(z) & (z > 0.0)
    z = np.where(valid, z, 0.0).astype(np.float32)
    if not params.enabled:
        return z
    safe = np.where(valid, z, 1.0)
    scale = params.focal_px * params.baseline_m
    disparity = scale / safe
    if params.subpixel_sigma_px > 0:
        field = _smooth(rng.standard_normal(z.shape, dtype=np.float32), params.correlation_px)
        disparity = disparity + params.subpixel_sigma_px * field
    out = scale / np.maximum(disparity, 1e-6)
    if params.depth_unit_m > 0:
        out = np.round(out / params.depth_unit_m) * params.depth_unit_m
    keep = valid & (out >= params.min_distance_m) & (out <= params.max_distance_m)
    if params.occlusion_shadow:
        keep &= ~occluded(np.where(valid, image_focal_px * params.baseline_m / safe, 0.0))
    if params.edge_dropout_probability > 0:
        far = np.where(valid, z, 1.0e6).astype(np.float32)        # 값 없는 곳은 아주 먼 것으로 (그 둘레도 경계)
        step = params.edge_step_ratio * far
        edge = np.zeros(z.shape, bool)
        dx = np.abs(far[:, 1:] - far[:, :-1]) > np.minimum(step[:, 1:], step[:, :-1])
        dy = np.abs(far[1:, :] - far[:-1, :]) > np.minimum(step[1:, :], step[:-1, :])
        edge[:, 1:] |= dx
        edge[:, :-1] |= dx
        edge[1:, :] |= dy
        edge[:-1, :] |= dy
        keep &= ~(edge & (rng.random(z.shape) < params.edge_dropout_probability))
    return np.where(keep, out, 0.0).astype(np.float32)
