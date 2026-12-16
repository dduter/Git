"""Frozen DINO-family ViT backbones (timm): image -> grid of patch tokens.

One loader shared by the three detectors, so DINO -> DINOv2 -> DINOv3 is a change of name.
Weights are cached in <weights_dir()>/hub instead of ~/.cache.

가중치 폴더 (4.4 GB, Git 제외) 는 라이브러리에 두지 않습니다. 쓰는 쪽이 set_weights_dir() 로 알려 주거나 (반입 검사는
isaacsim/scene/intake_inspection/models/__init__.py 가 그 폴더의 weights 를 줌), 환경 변수 DRUM_VISION_WEIGHTS 로 줍니다.
"""
import os
from pathlib import Path
from typing import NamedTuple

import cv2
import numpy as np
import timm
import torch
from PIL import Image
from torchvision.transforms import InterpolationMode
from torchvision.transforms import functional as TF

WEIGHTS_ENV = "DRUM_VISION_WEIGHTS"
_weights = None


def set_weights_dir(path) -> Path:
    """백본 캐시 (hub) · Point-MAE 가중치를 둘 폴더. 모델을 만들기 전에 부릅니다."""
    global _weights
    _weights = Path(path)
    return _weights


def weights_dir() -> Path:
    if _weights is not None:
        return _weights
    if os.environ.get(WEIGHTS_ENV):
        return Path(os.environ[WEIGHTS_ENV])
    raise RuntimeError(f"가중치 폴더를 모릅니다: set_weights_dir() 를 부르거나 {WEIGHTS_ENV} 를 주세요")


BACKBONES = {  # name -> timm checkpoint
    "dino_vitb8": "vit_base_patch8_224.dino",
    "dinov2_vits14": "vit_small_patch14_dinov2.lvd142m",
    "dinov2_vitb14": "vit_base_patch14_dinov2.lvd142m",
    "dinov2_vitl14": "vit_large_patch14_dinov2.lvd142m",
    "dinov2_vits14_reg": "vit_small_patch14_reg4_dinov2.lvd142m",
    "dinov2_vitb14_reg": "vit_base_patch14_reg4_dinov2.lvd142m",
    "dinov2_vitl14_reg": "vit_large_patch14_reg4_dinov2.lvd142m",
    "dinov3_vits16": "vit_small_patch16_dinov3.lvd1689m",
    "dinov3_vitb16": "vit_base_patch16_dinov3.lvd1689m",
    "dinov3_vitl16": "vit_large_patch16_dinov3.lvd1689m",
}
MEAN, STD = (0.485, 0.456, 0.406), (0.229, 0.224, 0.225)


class Result(NamedTuple):
    score: float            # image-level anomaly score (higher = more anomalous); scales differ between methods
    map: np.ndarray         # H x W float32 anomaly map at the input image resolution
    patches: np.ndarray     # raw per-patch scores on the model grid (masked-out patches are 0)


class Backbone:
    def __init__(self, name, device=None):
        if name not in BACKBONES:
            raise ValueError(f"unknown backbone {name!r}; choose from {sorted(BACKBONES)}")
        self.name = name
        self.device = torch.device(device or ("cuda" if torch.cuda.is_available() else "cpu"))
        model = timm.create_model(BACKBONES[name], pretrained=True, dynamic_img_size=True, cache_dir=weights_dir() / "hub")
        self.model = model.eval().requires_grad_(False).to(self.device)
        self.patch_size = model.patch_embed.patch_size[0]
        self.dim = model.num_features
        self.depth = len(model.blocks)

    def preprocess(self, image, size, square=False):
        """H x W x 3 uint8 RGB (or PIL) -> 1 x 3 x h x w, ImageNet-normalised, cropped to a multiple of the patch.
        square=False resizes the smaller edge to `size` (keeps the aspect ratio); square=True resizes to size x size."""
        pil = Image.fromarray(image) if isinstance(image, np.ndarray) else image.convert("RGB")
        pil = TF.resize(pil, [size, size] if square else size, interpolation=InterpolationMode.BICUBIC, antialias=True)
        x = TF.normalize(TF.to_tensor(pil), MEAN, STD)
        p = self.patch_size
        return x[:, : x.shape[1] - x.shape[1] % p, : x.shape[2] - x.shape[2] % p].unsqueeze(0).to(self.device)

    @torch.no_grad()
    def tokens(self, x, layers=None, norm=True):
        """x: B x 3 x H x W. Patch tokens only (class and register tokens removed).
        layers=None -> B x h x w x D from the last block, after the final norm.
        layers=[...] -> L x B x h x w x D, block indices 0-based (negative counts from the end), in ascending block
        order; `norm` applies the model's final norm to each."""
        b, _, height, width = x.shape
        h, w = height // self.patch_size, width // self.patch_size
        if layers is None:
            return self.model.forward_features(x)[:, self.model.num_prefix_tokens:].reshape(b, h, w, -1)
        blocks = sorted({layer % self.depth for layer in layers})
        outs = self.model.forward_intermediates(x, indices=blocks, norm=norm, output_fmt="NLC", intermediates_only=True)
        return torch.stack([o.reshape(b, h, w, -1) for o in outs])


def as_backbone(backbone, device=None):
    """A Backbone instance is used as is, so several detectors can share one loaded model."""
    return backbone if isinstance(backbone, Backbone) else Backbone(backbone, device)


def grid_mask(mask, grid, device):
    """H x W foreground mask at image resolution -> flat bool over the patch grid (a patch counts if >= half covered).
    mask=None keeps every patch."""
    h, w = grid
    if mask is None:
        return torch.ones(h * w, dtype=torch.bool, device=device)
    small = cv2.resize(np.asarray(mask, np.float32), (w, h), interpolation=cv2.INTER_AREA) >= 0.5
    return torch.from_numpy(small.reshape(-1)).to(device)
