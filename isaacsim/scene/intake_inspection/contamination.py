"""드럼 겉면 오염(얼룩)의 표현: 드럼 몸체 텍스처에 얼룩을 입힌 그림을 만들어 그 드럼에만 붙입니다.

표준 드럼(assets/drum_overpack_band)의 몸체 재질은 원통 UV 를 씁니다: u = 둘레 방향 (0 ~ 1, 라벨이 0), v = 높이 / 전체 높이.
에셋 파일은 건드리지 않고, 만든 그림은 scene/artifacts/intake_inspection/contamination_textures/ 에 둡니다 (Git 제외).
라벨 그림을 드럼마다 바꾸는 것(drum_dent.apply_label)과 같은 방식으로 그 드럼의 Looks/Body/AlbedoTex 만 덮어씁니다.

  mask = stain_mask(seed)                  # 얼룩이 덮은 정도 0 ~ 1 (행 = 높이, 열 = 둘레)
  path = texture_path(seed)                # 얼룩을 입힌 몸체 그림 (없으면 만듦)
  apply_contamination(stage, "/World/Drum", seed)
  remove_contamination(stage, "/World/Drum")   # 제염: 얼룩을 입히기 전 그림으로 되돌림

stain_mask · stained_albedo 는 NumPy 만 쓰고, 그림을 읽고 쓸 때 PIL, USD 에 붙일 때 pxr 을 씁니다.
"""
from __future__ import annotations

import math
import os
from pathlib import Path
from typing import Tuple

import numpy as np

SCENE_DIR = Path(__file__).resolve().parents[1]
BODY_TEXTURE = SCENE_DIR / "assets" / "drum_overpack_band" / "textures" / "drum200_body_albedo.png"
OUT_DIR = SCENE_DIR / "artifacts" / "intake_inspection" / "contamination_textures"
ATTR = "drum:contamination_seed"
CLEAN_ATTR = "drum:clean_body_albedo"            # 얼룩을 입히기 전의 몸체 그림 (지울 때 되돌림)

CIRCUMFERENCE_M = 2.0 * math.pi * 0.2835         # 몸체 둘레 (make_drum_assets.py 의 R_BODY)
HEIGHT_M = 0.884                                 # v = 1 인 높이 (H_TOTAL)
# 얼룩 색 (sRGB): 검게 마른 찌꺼기, 녹슨 갈색, 녹색 기가 도는 침전물
PALETTE = ((34, 28, 22), (78, 44, 24), (50, 56, 32))


def _smoothstep(e0, e1, x):
    t = np.clip((x - e0) / (e1 - e0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def _wavy(rng, u, v, waves=6):
    """둘레 방향으로 이어지는(u 가 0 과 1 에서 같은) 부드러운 무늬, 대략 -1 ~ 1."""
    out = np.zeros(np.broadcast(u, v).shape, np.float32)
    for _ in range(waves):
        m, n = int(rng.integers(1, 9)), float(rng.uniform(-6.0, 6.0))
        out += np.sin(2.0 * np.pi * (m * u + n * v) + rng.uniform(0.0, 2.0 * np.pi)).astype(np.float32)
    return out / waves * 1.8


def stain_mask(seed: int, shape: Tuple[int, int] = (512, 1024)) -> np.ndarray:
    """얼룩이 덮은 정도 (H x W, 0 ~ 1). 번진 얼룩 2 ~ 4 개와 거기서 아래로 흘러내린 줄기들."""
    rng = np.random.default_rng([int(seed), 20261214])
    h, w = shape
    v, u = np.mgrid[0:h, 0:w].astype(np.float32)
    u, v = (u + 0.5) / w, 1.0 - (v + 0.5) / h                    # 그림의 맨 윗줄이 v = 1 (드럼 위쪽)
    wobble = _wavy(rng, u, v)
    mask = np.zeros(shape, np.float32)
    for _ in range(int(rng.integers(2, 5))):
        cu, cv = float(rng.uniform(0.0, 1.0)), float(rng.uniform(0.22, 0.80))
        radius = float(rng.uniform(0.045, 0.10))                 # m
        du = (((u - cu + 0.5) % 1.0) - 0.5) * CIRCUMFERENCE_M
        dv = (v - cv) * HEIGHT_M
        stretch = float(rng.uniform(0.8, 1.5))
        d = np.sqrt(du * du * stretch + dv * dv / stretch) / radius * (1.0 + 0.35 * wobble)
        mask = np.maximum(mask, float(rng.uniform(0.75, 1.0)) * (1.0 - _smoothstep(0.55, 1.0, d)))
        for _ in range(int(rng.integers(1, 4))):                 # 흘러내린 줄기
            su = cu + float(rng.uniform(-0.6, 0.6)) * radius / CIRCUMFERENCE_M
            width, length = float(rng.uniform(0.006, 0.014)), float(rng.uniform(0.08, 0.28))
            lateral = np.abs(((u - su + 0.5) % 1.0) - 0.5) * CIRCUMFERENCE_M + 0.004 * wobble
            below = (cv - v) * HEIGHT_M                          # 얼룩 중심에서 아래로 내려간 길이
            fade = np.clip(1.0 - below / length, 0.0, 1.0) * (below > 0.0)
            mask = np.maximum(mask, 0.8 * fade * (1.0 - _smoothstep(0.5 * width, width, lateral)))
    return np.clip(mask, 0.0, 1.0)


def coverage(mask: np.ndarray, level: float = 0.3) -> float:
    """몸체 옆면에서 얼룩이 차지하는 비율."""
    return float((np.asarray(mask) > level).mean())


def stained_albedo(base_rgb: np.ndarray, mask: np.ndarray, seed: int) -> np.ndarray:
    """몸체 색 그림(H x W x 3 uint8)에 얼룩을 입힙니다. mask 는 같은 크기."""
    rng = np.random.default_rng([int(seed), 77])
    color = np.array(PALETTE[int(rng.integers(len(PALETTE)))], np.float32) + rng.uniform(-6.0, 6.0, 3).astype(np.float32)
    grain = 1.0 + 0.18 * (rng.random(mask.shape, dtype=np.float32) - 0.5)          # 고운 알갱이
    alpha = (np.clip(mask, 0.0, 1.0) * float(rng.uniform(0.80, 0.95)))[..., None]
    out = np.asarray(base_rgb, np.float32) * (1.0 - alpha) + np.clip(color * grain[..., None], 0.0, 255.0) * alpha
    return np.clip(np.round(out), 0, 255).astype(np.uint8)


def texture_path(seed: int, out_dir: Path = OUT_DIR) -> Path:
    """얼룩을 입힌 몸체 그림의 경로. 없으면 만듭니다 (같은 seed 면 같은 그림)."""
    from PIL import Image

    path = Path(out_dir) / f"drum200_body_stain_{int(seed):04d}.png"
    if path.is_file():
        return path
    base = Image.open(BODY_TEXTURE).convert("RGB")
    small = stain_mask(seed)
    mask = np.asarray(Image.fromarray(np.uint8(small * 255)).resize(base.size, Image.BILINEAR), np.float32) / 255.0
    path.parent.mkdir(parents=True, exist_ok=True)
    temp = path.with_name(f".{path.stem}.{os.getpid()}.png")     # 쓰는 중인 파일을 다른 쪽이 읽지 않게
    Image.fromarray(stained_albedo(np.asarray(base), mask, seed)).save(temp, compress_level=3)
    os.replace(temp, path)
    return path


def ensure_pool(pool: int, out_dir: Path = OUT_DIR) -> int:
    """pool 가지 그림을 미리 만들어 둡니다 (재생 중에 만들면 그 프레임이 멈칫합니다). 새로 만든 수를 돌려줍니다."""
    made = 0
    for seed in range(int(pool)):
        if not (Path(out_dir) / f"drum200_body_stain_{seed:04d}.png").is_file():
            texture_path(seed, out_dir)
            made += 1
    return made


def apply_contamination(stage, drum_path: str, seed: int) -> Path:
    """드럼 하나의 몸체에 얼룩을 입힙니다 (그 드럼의 몸체 재질 그림만 바꿈). 그림 경로를 돌려줍니다."""
    from pxr import Sdf

    texture = stage.GetPrimAtPath(f"{drum_path}/Looks/Body/AlbedoTex")
    if not texture:
        raise ValueError(f"{drum_path}: 표준 드럼(assets_drums_packs.usd)의 몸체 재질이 없습니다")
    path = texture_path(seed)
    drum = stage.GetPrimAtPath(drum_path)
    attr = texture.GetAttribute("inputs:file")
    if not drum.HasAttribute(CLEAN_ATTR):                       # 지울 때 되돌릴 원래 그림 (remove_contamination)
        clean = attr.Get()
        drum.CreateAttribute(CLEAN_ATTR, Sdf.ValueTypeNames.Asset, custom=True).Set(
            clean if clean is not None else Sdf.AssetPath(str(BODY_TEXTURE)))
    attr.Set(Sdf.AssetPath(str(path)))
    drum.CreateAttribute(ATTR, Sdf.ValueTypeNames.Int, custom=True).Set(int(seed))
    return path


def remove_contamination(stage, drum_path: str) -> bool:
    """제염 (conveyor_diverter 의 제염 루프): 얼룩을 입히기 전의 몸체 그림으로 되돌립니다. 얼룩이 없던 드럼이면 False."""
    drum = stage.GetPrimAtPath(drum_path)
    texture = stage.GetPrimAtPath(f"{drum_path}/Looks/Body/AlbedoTex")
    if not drum or not texture or not drum.HasAttribute(ATTR):
        return False
    clean = drum.GetAttribute(CLEAN_ATTR).Get() if drum.HasAttribute(CLEAN_ATTR) else None
    if clean is None:
        from pxr import Sdf

        clean = Sdf.AssetPath(str(BODY_TEXTURE))
    texture.GetAttribute("inputs:file").Set(clean)
    drum.RemoveProperty(ATTR)
    drum.RemoveProperty(CLEAN_ATTR)
    return True
