"""Point-MAE encoder (frozen 3D feature extractor of CFM): point cloud -> 1152-d features at 1024 group centres.

Pruned from models/full_models.py of https://github.com/CVLAB-Unibo/crossmodal-feature-mapping (commit 63288af,
non-commercial licence, see LICENSE.txt), which follows M3DM and Point-MAE (https://github.com/Pang-Yatian/Point-MAE).
Parameter names are unchanged so the Point-MAE pre-training checkpoint loads. Changed: farthest point sampling in
plain torch (no compiled pointnet2_ops), one cloud per call, and no drop-path (the encoder is only used frozen).
"""
import torch
import torch.nn as nn


def farthest_point_sample(xyz, count):
    """xyz: N x 3 -> indices of `count` points, greedily farthest from those already picked, starting at point 0."""
    picked = torch.zeros(count, dtype=torch.long, device=xyz.device)
    distance = torch.full((xyz.shape[0],), float("inf"), device=xyz.device)
    farthest = torch.zeros((), dtype=torch.long, device=xyz.device)
    for i in range(count):
        picked[i] = farthest
        distance = torch.minimum(distance, ((xyz - xyz[farthest]) ** 2).sum(-1))
        farthest = torch.argmax(distance)
    return picked


class Encoder(nn.Module):
    """Mini-PointNet: one token per group of points."""

    def __init__(self, encoder_channel):
        super().__init__()
        self.first_conv = nn.Sequential(nn.Conv1d(3, 128, 1), nn.BatchNorm1d(128), nn.ReLU(inplace=True),
                                        nn.Conv1d(128, 256, 1))
        self.second_conv = nn.Sequential(nn.Conv1d(512, 512, 1), nn.BatchNorm1d(512), nn.ReLU(inplace=True),
                                         nn.Conv1d(512, encoder_channel, 1))

    def forward(self, groups):                           # G x M x 3
        feature = self.first_conv(groups.transpose(2, 1))
        pooled = feature.max(dim=2, keepdim=True)[0]
        feature = self.second_conv(torch.cat([pooled.expand(-1, -1, groups.shape[1]), feature], dim=1))
        return feature.max(dim=2)[0]                     # G x C


class MLP(nn.Module):
    def __init__(self, dim, hidden):
        super().__init__()
        self.fc1, self.act, self.fc2 = nn.Linear(dim, hidden), nn.GELU(), nn.Linear(hidden, dim)

    def forward(self, x):
        return self.fc2(self.act(self.fc1(x)))


class Attention(nn.Module):
    def __init__(self, dim, num_heads):
        super().__init__()
        self.num_heads, self.scale = num_heads, (dim // num_heads) ** -0.5
        self.qkv = nn.Linear(dim, dim * 3, bias=False)
        self.proj = nn.Linear(dim, dim)

    def forward(self, x):
        b, n, c = x.shape
        q, k, v = self.qkv(x).reshape(b, n, 3, self.num_heads, c // self.num_heads).permute(2, 0, 3, 1, 4)
        attn = ((q * self.scale) @ k.transpose(-2, -1)).softmax(dim=-1)
        return self.proj((attn @ v).transpose(1, 2).reshape(b, n, c))


class Block(nn.Module):
    def __init__(self, dim, num_heads):
        super().__init__()
        self.norm1, self.attn = nn.LayerNorm(dim), Attention(dim, num_heads)
        self.norm2, self.mlp = nn.LayerNorm(dim), MLP(dim, dim * 4)

    def forward(self, x):
        x = x + self.attn(self.norm1(x))
        return x + self.mlp(self.norm2(x))


class TransformerEncoder(nn.Module):
    def __init__(self, dim, depth, num_heads):
        super().__init__()
        self.blocks = nn.ModuleList([Block(dim, num_heads) for _ in range(depth)])

    def forward(self, x, pos):
        outputs = []
        for block in self.blocks:
            x = block(x + pos)
            outputs.append(x)
        return outputs


class PointMAE(nn.Module):
    DIM = 384
    TAPS = (3, 7, 11)               # blocks whose outputs are concatenated -> 3 * 384 = 1152 features

    def __init__(self, num_group=1024, group_size=128):
        super().__init__()
        self.num_group, self.group_size = num_group, group_size
        self.encoder = Encoder(self.DIM)
        self.pos_embed = nn.Sequential(nn.Linear(3, 128), nn.GELU(), nn.Linear(128, self.DIM))
        self.blocks = TransformerEncoder(self.DIM, depth=12, num_heads=6)
        self.norm = nn.LayerNorm(self.DIM)

    def forward(self, xyz):
        """xyz: N x 3 valid points -> (features 1152 x G, centres G x 3)."""
        if xyz.shape[0] < self.num_group:
            raise ValueError(f"need at least {self.num_group} valid points, got {xyz.shape[0]}")
        centres = xyz[farthest_point_sample(xyz, self.num_group)]
        nearest = torch.cdist(centres, xyz).topk(self.group_size, dim=1, largest=False).indices     # G x M
        groups = xyz[nearest] - centres[:, None]
        tokens = self.encoder(groups)[None]                                                         # 1 x G x C
        outputs = self.blocks(tokens, self.pos_embed(centres)[None])
        features = torch.cat([self.norm(outputs[i]) for i in self.TAPS], dim=-1)                    # 1 x G x 1152
        return features[0].T.contiguous(), centres
