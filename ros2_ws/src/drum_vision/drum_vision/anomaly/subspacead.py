"""SubspaceAD: training-free few-shot anomaly detection; normal patch features span a PCA subspace and the anomaly
score of a patch is its reconstruction residual outside that subspace.

Port of the core of https://github.com/CLendering/SubspaceAD (commit ef56d5c, Apache-2.0, see
licenses/SubspaceAD-LICENSE; Lendering et al., CVPR 2026). Kept: mean of the un-normed middle blocks of DINOv2 with
registers, square resize, PCA keeping 99 % of the variance, squared reconstruction error, score = mean of the top
1 % of the map. Changed: backbone through timm instead of transformers, one-pass covariance, the foreground mask is
passed in by the caller (no attention-saliency masking), the map is returned at the input resolution, and no
augmentation, kernel PCA, alternative scores, tiling, specular filter or benchmark code.
"""
import cv2
import numpy as np
import torch

from .backbone import Result, as_backbone, grid_mask

LAYERS = (-12, -13, -14, -15, -16, -17, -18)       # upstream default (written for the 24-block ViT-L)


class SubspaceAD:
    def __init__(self, backbone="dinov2_vitl14_reg", resolution=448, layers=LAYERS, explained_variance=0.99, device=None):
        """resolution: the image is resized to resolution x resolution (upstream: 256 by default, 672 few-shot)."""
        self.backbone = as_backbone(backbone, device)
        self.resolution, self.layers, self.ev = resolution, tuple(layers), explained_variance
        self.mean = self.components = None      # D and D x k

    def _features(self, image, mask):
        x = self.backbone.preprocess(image, self.resolution, square=True)
        tokens = self.backbone.tokens(x, self.layers, norm=False)[:, 0].float().mean(0)
        grid = tokens.shape[:2]
        return tokens.reshape(-1, tokens.shape[-1]), grid_mask(mask, grid, tokens.device), grid

    def fit(self, images, masks=None):
        """Fit the normal subspace on normal images (H x W x 3 uint8 RGB); masks: optional foreground masks."""
        masks = masks if masks is not None else [None] * len(images)
        dim, device = self.backbone.dim, self.backbone.device
        total = torch.zeros(dim, dtype=torch.float64, device=device)
        outer = torch.zeros(dim, dim, dtype=torch.float64, device=device)
        count = 0
        for image, mask in zip(images, masks):
            tokens, keep, _ = self._features(image, mask)
            tokens = tokens[keep].double()
            total += tokens.sum(0)
            outer += tokens.T @ tokens
            count += len(tokens)
        if count < 2:
            raise ValueError("need at least two normal patches")
        mean = total / count
        cov = (outer - count * torch.outer(mean, mean)) / (count - 1)
        evals, evecs = torch.linalg.eigh(cov)
        evals, evecs = evals.flip(0).clamp_min(0), evecs.flip(1)
        ratio = torch.cumsum(evals, 0) / evals.sum()
        target = torch.tensor([self.ev], dtype=ratio.dtype, device=device)
        k = min(int(torch.searchsorted(ratio, target)) + 1, dim)
        self.mean, self.components = mean.float(), evecs[:, :k].float().contiguous()
        return self

    def score(self, image, mask=None):
        if self.mean is None:
            raise RuntimeError("fit() or load() first")
        tokens, keep, grid = self._features(image, mask)
        centred = tokens - self.mean
        residual = centred - (centred @ self.components) @ self.components.T
        patches = (residual ** 2).sum(1) * keep
        patches = patches.reshape(grid).cpu().numpy().astype(np.float32)
        height, width = np.asarray(image).shape[:2]
        amap = cv2.GaussianBlur(cv2.resize(patches, (width, height), interpolation=cv2.INTER_LINEAR), (3, 3), 4.0)
        top = max(1, int(amap.size * 0.01))
        score = float(np.partition(amap.ravel(), -top)[-top:].mean())
        return Result(score, amap, patches)

    def save(self, path):
        torch.save({"mean": self.mean.cpu(), "components": self.components.cpu(), "backbone": self.backbone.name,
                    "resolution": self.resolution, "layers": list(self.layers)}, path)

    def load(self, path):
        state = torch.load(path, map_location=self.backbone.device, weights_only=True)
        if (state["backbone"], state["resolution"], tuple(state["layers"])) != (self.backbone.name, self.resolution, self.layers):
            raise ValueError(f"subspace was fitted with {state['backbone']} @ {state['resolution']}, layers {state['layers']}")
        self.mean, self.components = state["mean"], state["components"]
        return self
