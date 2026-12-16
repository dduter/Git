"""CFM (Crossmodal Feature Mapping): RGB + point-cloud anomaly detection. Two small MLPs learn, on normal samples
only, to predict the 3D features from the 2D features and the reverse; a defect shows up where both predictions
disagree with the observed features.

Port of https://github.com/CVLAB-Unibo/crossmodal-feature-mapping (commit 63288af; Costanzino et al., CVPR 2024).
Licence: research and teaching only, no commercial use -- see LICENSE.txt in this folder.
Software developed by Alma Mater Studiorum - University of Bologna (Italy) and SACMI IMOLA S.C. (Italy). Alma Mater
Studiorum - University of Bologna (Italy) and SACMI IMOLA S.C. (Italy), makes no warranties of any kind on the
software and shall in no event be liable for damages of any kind in connection with the use and exploitation of
the software.

Kept: DINO ViT-B/8 and Point-MAE as frozen extractors at 224 x 224, the two 3-layer MLPs, the cosine losses, the
product of both discrepancy maps, the box-filter smoothing and the image score. Changed: both extractors run in
eval mode (upstream leaves them in training mode, so Point-MAE's batch norm and drop-path stay active), no
pointnet2_ops, no wandb, and no MVTec 3D-AD / Eyecandies dataset, preprocessing or metric code.
"""
import numpy as np
import torch
import torch.nn.functional as F

from ..backbone import Result, as_backbone, weights_dir
from .point_mae import PointMAE

SIZE = 224
POINT_MAE_URL = "https://github.com/Pang-Yatian/Point-MAE/releases/download/main/pretrain.pth"


def load_point_mae(device):
    """Frozen Point-MAE encoder. The first call downloads the pre-training checkpoint and keeps only the encoder."""
    model = PointMAE()
    WEIGHTS = weights_dir()
    POINT_MAE_WEIGHTS = WEIGHTS / "point_mae_encoder.pth"
    if not POINT_MAE_WEIGHTS.exists():
        WEIGHTS.mkdir(parents=True, exist_ok=True)
        raw = WEIGHTS / "point_mae_pretrain.pth.download"
        torch.hub.download_url_to_file(POINT_MAE_URL, str(raw))
        checkpoint = torch.load(raw, map_location="cpu", weights_only=True)["base_model"]
        prefix = "MAE_encoder."
        state = {k.replace("module.", "")[len(prefix):]: v for k, v in checkpoint.items()
                 if k.replace("module.", "").startswith(prefix)}
        state = {k: v for k, v in state.items() if k in model.state_dict()}
        model.load_state_dict(state)                # strict: every encoder parameter must come from the checkpoint
        torch.save(state, POINT_MAE_WEIGHTS)
        raw.unlink()
    model.load_state_dict(torch.load(POINT_MAE_WEIGHTS, map_location="cpu", weights_only=True))
    return model.eval().requires_grad_(False).to(device)


class FeatureProjectionMLP(torch.nn.Module):
    def __init__(self, in_features, out_features):
        super().__init__()
        hidden = (in_features + out_features) // 2
        self.act_fcn = torch.nn.GELU()
        self.input = torch.nn.Linear(in_features, hidden)
        self.projection = torch.nn.Linear(hidden, hidden)
        self.output = torch.nn.Linear(hidden, out_features)

    def forward(self, x):
        return self.output(self.act_fcn(self.projection(self.act_fcn(self.input(x)))))


def _box_blur(x, size, repeats):
    weight = torch.ones(1, 1, size, size, device=x.device) / size ** 2
    for _ in range(repeats):
        x = F.conv2d(x, weight, padding=size // 2)
    return x


class CFM:
    def __init__(self, backbone="dino_vitb8", device=None, seed=115):
        self.rgb = as_backbone(backbone, device)
        self.device = self.rgb.device
        self.xyz = load_point_mae(self.device)
        self.seed = seed
        torch.manual_seed(seed)                 # initialisation of the two mapping networks
        self.to_3d = FeatureProjectionMLP(self.rgb.dim, 1152).to(self.device)
        self.to_2d = FeatureProjectionMLP(1152, self.rgb.dim).to(self.device)
        self.fitted = False

    @torch.no_grad()
    def features(self, rgb, xyz):
        """rgb: H x W x 3 uint8; xyz: H x W x 3 float point map aligned with it (an all-zero or non-finite pixel has
        no 3D point). Both are resized to 224 x 224, so pass a square crop of the object. The xyz values go to
        Point-MAE unscaled, as upstream: keep one unit for fitting and scoring.
        -> per-pixel features (224*224 x D_rgb, 224*224 x 1152); the 3D rows are zero where there is no geometry."""
        tokens = self.rgb.tokens(self.rgb.preprocess(rgb, SIZE, square=True))            # 1 x h x w x D
        rgb_patch = F.interpolate(tokens.permute(0, 3, 1, 2).float(), size=(SIZE, SIZE), mode="bilinear",
                                  align_corners=False)
        rgb_patch = rgb_patch.reshape(rgb_patch.shape[1], -1).T

        cloud = torch.nan_to_num(torch.as_tensor(np.asarray(xyz), dtype=torch.float32, device=self.device),
                                 nan=0.0, posinf=0.0, neginf=0.0)
        cloud = F.interpolate(cloud.permute(2, 0, 1)[None], size=(SIZE, SIZE), mode="nearest")[0]
        points = cloud.permute(1, 2, 0).reshape(-1, 3)
        valid = torch.nonzero(torch.all(points != 0, dim=1)).squeeze(1)
        feats, centres = self.xyz(points[valid])                                         # 1152 x G, G x 3
        # every valid pixel gets the inverse-(squared-)distance blend of its 3 nearest group centres
        dist, index = (torch.cdist(points[valid], centres) ** 2).topk(3, dim=1, largest=False)
        weight = 1.0 / (dist + 1e-8)
        weight = weight / weight.sum(1, keepdim=True)
        blended = (feats.T[index] * weight[..., None]).sum(1)                            # Nv x 1152
        full = torch.zeros(SIZE * SIZE, feats.shape[0], device=self.device)
        full[valid] = blended
        full = full.T.reshape(1, -1, SIZE, SIZE)
        full = F.adaptive_avg_pool2d(F.avg_pool2d(full, kernel_size=3, stride=1), (SIZE, SIZE))
        return rgb_patch, full.reshape(full.shape[1], -1).T

    def fit(self, samples, epochs=50, batch_size=4):
        """Train the two mapping MLPs on normal (rgb, xyz) pairs. Returns the mean cosine similarity of the last
        epoch as (3D->2D, 2D->3D)."""
        order = np.random.default_rng(self.seed)
        params = list(self.to_3d.parameters()) + list(self.to_2d.parameters())
        optimizer = torch.optim.Adam(params)
        similarity = (0.0, 0.0)
        for _ in range(epochs):
            self.to_3d.train(), self.to_2d.train()
            history = []
            indices = order.permutation(len(samples))
            for start in range(0, len(indices), batch_size):
                pairs = [self.features(*samples[i]) for i in indices[start:start + batch_size]]
                rgb_patch = torch.cat([p[0] for p in pairs])
                xyz_patch = torch.cat([p[1] for p in pairs])
                has_3d = xyz_patch.sum(-1) != 0
                loss_3d = 1 - F.cosine_similarity(self.to_3d(rgb_patch)[has_3d], xyz_patch[has_3d], dim=-1, eps=1e-6).mean()
                loss_2d = 1 - F.cosine_similarity(self.to_2d(xyz_patch)[has_3d], rgb_patch[has_3d], dim=-1, eps=1e-6).mean()
                if not (torch.isfinite(loss_3d) and torch.isfinite(loss_2d)):
                    raise FloatingPointError("CFM loss is not finite")
                optimizer.zero_grad()
                (loss_3d + loss_2d).backward()
                optimizer.step()
                history.append((1 - loss_2d.item(), 1 - loss_3d.item()))
            similarity = tuple(np.mean(history, axis=0))
        self.to_3d.eval(), self.to_2d.eval()
        self.fitted = True
        return similarity

    @torch.no_grad()
    def score(self, rgb, xyz):
        if not self.fitted:
            raise RuntimeError("fit() or load() first")
        rgb_patch, xyz_patch = self.features(rgb, xyz)
        no_3d = xyz_patch.sum(-1) == 0
        diff_3d = (F.normalize(self.to_3d(rgb_patch), dim=1) - F.normalize(xyz_patch, dim=1)).pow(2).sum(1).sqrt()
        diff_2d = (F.normalize(self.to_2d(xyz_patch), dim=1) - F.normalize(rgb_patch, dim=1)).pow(2).sum(1).sqrt()
        combined = diff_2d * diff_3d
        combined[no_3d] = 0.0
        patches = combined.reshape(SIZE, SIZE)
        smooth = _box_blur(_box_blur(patches[None, None], 5, 5), 7, 3)       # box filters approximating a Gaussian
        nonzero = smooth[smooth != 0]
        score = float((smooth / nonzero.mean().sqrt()).max()) if nonzero.numel() else 0.0
        height, width = np.asarray(rgb).shape[:2]
        amap = F.interpolate(smooth, size=(height, width), mode="bilinear", align_corners=False)[0, 0]
        return Result(score, amap.cpu().numpy(), patches.cpu().numpy())

    def save(self, path):
        torch.save({"to_3d": self.to_3d.state_dict(), "to_2d": self.to_2d.state_dict(), "backbone": self.rgb.name}, path)

    def load(self, path):
        state = torch.load(path, map_location=self.device, weights_only=True)
        if state["backbone"] != self.rgb.name:
            raise ValueError(f"mapping networks were trained with {state['backbone']}")
        self.to_3d.load_state_dict(state["to_3d"])
        self.to_2d.load_state_dict(state["to_2d"])
        self.to_3d.eval(), self.to_2d.eval()
        self.fitted = True
        return self
