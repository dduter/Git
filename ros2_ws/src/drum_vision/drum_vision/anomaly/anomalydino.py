"""AnomalyDINO: few-shot anomaly detection by nearest-neighbour matching of frozen DINOv2 patch features.

Port of the detection core of https://github.com/dammsi/AnomalyDINO (commit dd35b0f, Apache-2.0, see
licenses/AnomalyDINO-LICENSE; Damm et al., WACV 2025). Kept: patch memory bank of the normal images, cosine 1-NN
distance per test patch, score = mean of the top 1 % patch distances, map = bilinear upsample + Gaussian (sigma 4).
Changed: backbone through timm (models/backbone.py), exact k-NN in torch instead of faiss, the foreground mask is
passed in by the caller instead of the PCA masking heuristic, no rotation augmentation of the references, and no
MVTec/VisA dataset or evaluation code. The k-NN runs over the memory bank in column chunks (BANK_CHUNK) keeping a running
top-k, so the query x bank similarity matrix (about 2 GB for a 600k-patch bank) is never held at once; the result is the
same as the one-shot product.
"""
import cv2
import numpy as np
import torch
import torch.nn.functional as F
from scipy.ndimage import gaussian_filter

from .backbone import Result, as_backbone, grid_mask

QUERY_CHUNK = 1024        # test patches per product
BANK_CHUNK = 65536        # memory-bank patches per product: 1024 x 65536 float32 = 256 MB at most


def nearest_similarity(queries, memory, k=1, bank_chunk=BANK_CHUNK):
    """Mean of the k largest cosine similarities of each query row against the memory bank (both L2-normalised).

    Exact: the top-k of the whole bank is the top-k of the per-chunk top-k values."""
    k = min(int(k), len(memory))
    best = None
    for part in memory.split(int(bank_chunk)):
        sims = (queries @ part.T).topk(min(k, len(part)), dim=1).values
        if best is not None:
            sims = torch.cat([best, sims], dim=1)
        best = sims.topk(min(k, sims.shape[1]), dim=1).values
    return best.mean(1)


class AnomalyDINO:
    def __init__(self, backbone="dinov2_vits14", resolution=448, layers=None, k_neighbors=1, device=None):
        """resolution: smaller image edge after resizing. layers: blocks to take the features from (None = last block;
        several blocks are averaged after L2 normalisation)."""
        self.backbone = as_backbone(backbone, device)
        self.resolution, self.layers, self.k = resolution, layers, k_neighbors
        self.memory = None        # N x D, L2-normalised patch features of the normal images

    def _features(self, image, mask):
        x = self.backbone.preprocess(image, self.resolution)
        if self.layers is None:
            tokens = self.backbone.tokens(x)[0]
        else:
            stack = self.backbone.tokens(x, self.layers)[:, 0]
            tokens = stack[0] if len(stack) == 1 else F.normalize(stack.float(), dim=-1).mean(0)
        grid = tokens.shape[:2]
        keep = grid_mask(mask, grid, tokens.device)
        return F.normalize(tokens.reshape(-1, tokens.shape[-1]).float()[keep], dim=-1), keep, grid

    def fit(self, images, masks=None):
        """Build the memory bank from normal images (H x W x 3 uint8 RGB); masks: optional foreground masks."""
        masks = masks if masks is not None else [None] * len(images)
        self.memory = torch.cat([self._features(image, mask)[0] for image, mask in zip(images, masks)])
        return self

    def score(self, image, mask=None):
        if self.memory is None:
            raise RuntimeError("fit() or load() first")
        feats, keep, grid = self._features(image, mask)
        dist = [1.0 - nearest_similarity(chunk, self.memory, self.k) for chunk in feats.split(QUERY_CHUNK)]
        patches = torch.zeros(keep.shape[0], device=keep.device)
        if dist:
            patches[keep] = torch.cat(dist).clamp_min(0.0)       # cosine distance to the nearest normal patch
        patches = patches.cpu().numpy()
        top = int(len(patches) * 0.01)
        score = float(np.sort(patches)[::-1][:top].mean()) if top else float(patches.max())
        patches = patches.reshape(grid)
        height, width = np.asarray(image).shape[:2]
        amap = gaussian_filter(cv2.resize(patches, (width, height), interpolation=cv2.INTER_LINEAR), sigma=4)
        return Result(score, amap.astype(np.float32), patches)

    def save(self, path):
        torch.save({"memory": self.memory.cpu(), "backbone": self.backbone.name, "resolution": self.resolution,
                    "layers": self.layers}, path)

    def load(self, path):
        state = torch.load(path, map_location=self.backbone.device, weights_only=True)
        if (state["backbone"], state["resolution"], state["layers"]) != (self.backbone.name, self.resolution, self.layers):
            raise ValueError(f"memory bank was built with {state['backbone']} @ {state['resolution']}, layers {state['layers']}")
        self.memory = state["memory"]
        return self
