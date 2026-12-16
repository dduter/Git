"""AMR 지도(Nav2 map_server 형식 .yaml + .pgm)를 점유 격자로 읽고, 장면에만 있는 장애물을 더하고, 차체 외곽 충돌을 검사합니다.

격자 규약: occ[iy, ix] (bool), 행 0 = y 가 가장 작은 줄 (PGM 은 위가 y 최대라 뒤집어 읽음). 셀 (ix, iy) 의 가운데는
origin + (ix + 0.5, iy + 0.5) x resolution. 모르는 셀(trinary 의 회색)은 막힌 것으로 봅니다.

차체 외곽(Footprint)은 기준점 P (고정 축 가운데, forklift_b/path_tracking 과 같음) 기준 사각형입니다.
  앞 (포크 끝) front_m, 뒤 (차체 뒤 범퍼) rear_m, 좌우 half_width_m, 여기에 여유 margin_m 를 사방에 더함.
탐색 중에는 사각형을 덮는 원 n_discs 개로 빠르게 보고 (거리장 한 번 읽기), 만든 경로는 사각형 둘레 점으로 다시 잽니다.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import math
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np


@dataclass
class OccupancyGrid:
    occ: np.ndarray                  # bool [ny, nx]
    resolution: float
    origin: Tuple[float, float]
    source: str = ""
    _dist: Optional[np.ndarray] = field(default=None, repr=False)

    @property
    def ny(self) -> int:
        return int(self.occ.shape[0])

    @property
    def nx(self) -> int:
        return int(self.occ.shape[1])

    @property
    def bounds(self) -> Tuple[float, float, float, float]:
        ox, oy = self.origin
        return ox, oy, ox + self.nx * self.resolution, oy + self.ny * self.resolution

    def copy(self) -> "OccupancyGrid":
        return OccupancyGrid(self.occ.copy(), self.resolution, self.origin, self.source)

    def cell_of(self, x, y):
        ix = np.floor((np.asarray(x) - self.origin[0]) / self.resolution).astype(int)
        iy = np.floor((np.asarray(y) - self.origin[1]) / self.resolution).astype(int)
        return ix, iy

    def fill_rect(self, x0: float, y0: float, x1: float, y1: float, value: bool = True) -> int:
        """축 정렬 사각형을 채움 (걸친 셀 모두). 바뀐 셀 수를 돌려줌."""
        r = self.resolution
        ix0 = max(0, int(math.floor((min(x0, x1) - self.origin[0]) / r)))
        ix1 = min(self.nx - 1, int(math.ceil((max(x0, x1) - self.origin[0]) / r)) - 1)
        iy0 = max(0, int(math.floor((min(y0, y1) - self.origin[1]) / r)))
        iy1 = min(self.ny - 1, int(math.ceil((max(y0, y1) - self.origin[1]) / r)) - 1)
        if ix1 < ix0 or iy1 < iy0:
            return 0
        sub = self.occ[iy0:iy1 + 1, ix0:ix1 + 1]
        changed = int(np.count_nonzero(sub != value))
        sub[...] = value
        self._dist = None
        return changed

    def merge(self, other_occ: np.ndarray) -> int:
        add = other_occ & ~self.occ
        self.occ |= other_occ
        self._dist = None
        return int(np.count_nonzero(add))

    def distance_field(self) -> np.ndarray:
        """셀 가운데에서 가장 가까운 막힌 셀 가장자리까지 거리 (m). 지도 밖은 막힌 것으로 봄."""
        if self._dist is None:
            from scipy.ndimage import distance_transform_edt

            padded = np.pad(self.occ, 1, constant_values=True)
            d = distance_transform_edt(~padded) * self.resolution
            self._dist = np.maximum(0.0, d[1:-1, 1:-1] - 0.5 * self.resolution)
        return self._dist

    def clearance(self, x, y) -> np.ndarray:
        d = self.distance_field()
        ix, iy = self.cell_of(x, y)
        inside = (ix >= 0) & (ix < self.nx) & (iy >= 0) & (iy < self.ny)
        out = np.zeros(np.shape(ix), dtype=float)
        out[inside] = d[iy[inside], ix[inside]]
        return out


def _read_pgm(path: Path) -> np.ndarray:
    data = path.read_bytes()
    tokens: List[bytes] = []
    i = 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b"#":
            while data[i:i + 1] not in (b"\n", b""):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j])
        i = j
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if magic == b"P5":
        i += 1
        dtype = np.uint8 if maxval < 256 else ">u2"
        img = np.frombuffer(data[i:], dtype=dtype, count=w * h).reshape(h, w)
    elif magic == b"P2":
        img = np.array(data[i:].split()[: w * h], dtype=int).reshape(h, w)
    else:
        raise ValueError(f"PGM 이 아닙니다: {path} ({magic!r})")
    return img.astype(float) / float(maxval)


def load_map_yaml(path: Path) -> OccupancyGrid:
    """Nav2 map_server 의 지도 (.yaml) 를 읽음. 모르는 셀은 막힌 것으로."""
    import yaml

    path = Path(path)
    meta = yaml.safe_load(path.read_text(encoding="utf-8"))
    img = _read_pgm(path.parent / meta["image"])
    negate = int(meta.get("negate", 0))
    p_occ = img if negate else 1.0 - img
    free = p_occ < float(meta.get("free_thresh", 0.25))
    origin = meta.get("origin", [0.0, 0.0, 0.0])
    if abs(float(origin[2])) > 1e-9:
        raise ValueError("origin yaw 가 0 이 아닌 지도는 아직 지원하지 않습니다")
    occ = np.flipud(~free).copy()
    return OccupancyGrid(occ, float(meta["resolution"]), (float(origin[0]), float(origin[1])), source=str(path))


@dataclass(frozen=True)
class Footprint:
    front_m: float = 1.332        # P -> 포크 끝 (forklift_b.usd lift x -2.146, P x -0.814)
    rear_m: float = 1.699         # P -> 차체 뒤 (body x +0.885)
    half_width_m: float = 0.565   # body y ±0.565
    margin_m: float = 0.15
    n_discs: int = 4

    @property
    def length_m(self) -> float:
        return self.front_m + self.rear_m + 2.0 * self.margin_m

    @property
    def half_width_eff(self) -> float:
        return self.half_width_m + self.margin_m

    def disc_offsets(self) -> Tuple[np.ndarray, float]:
        """P 기준 진행 축 위 원 가운데 (m) 와 반지름. 원들이 (여유를 더한) 사각형을 덮음."""
        seg = self.length_m / self.n_discs
        start = -self.rear_m - self.margin_m
        offs = start + seg * (np.arange(self.n_discs) + 0.5)
        return offs, math.hypot(self.half_width_eff, 0.5 * seg)

    def corners(self, x: float, y: float, th: float, margin: Optional[float] = None) -> np.ndarray:
        m = self.margin_m if margin is None else margin
        f, r, w = self.front_m + m, -(self.rear_m + m), self.half_width_m + m
        local = np.array([[f, w], [f, -w], [r, -w], [r, w], [f, w]])
        c, s = math.cos(th), math.sin(th)
        return np.stack([x + c * local[:, 0] - s * local[:, 1], y + s * local[:, 0] + c * local[:, 1]], axis=1)

    def perimeter_local(self, step: float = 0.1, margin: float = 0.0) -> np.ndarray:
        f, r, w = self.front_m + margin, -(self.rear_m + margin), self.half_width_m + margin
        nl = max(2, int(math.ceil((f - r) / step)) + 1)
        nw = max(2, int(math.ceil(2 * w / step)) + 1)
        xs = np.linspace(r, f, nl)
        ys = np.linspace(-w, w, nw)
        pts = [np.stack([xs, np.full(nl, w)], 1), np.stack([xs, np.full(nl, -w)], 1),
               np.stack([np.full(nw, f), ys], 1), np.stack([np.full(nw, r), ys], 1)]
        return np.concatenate(pts, axis=0)


def footprint_free(grid: OccupancyGrid, fp: Footprint, xs, ys, ths, extra: float = 0.0) -> np.ndarray:
    """자세마다 (원 덮개로) 충돌이 없으면 True."""
    xs, ys, ths = np.atleast_1d(xs), np.atleast_1d(ys), np.atleast_1d(ths)
    offs, rad = fp.disc_offsets()
    cx = xs[:, None] + np.cos(ths)[:, None] * offs[None, :]
    cy = ys[:, None] + np.sin(ths)[:, None] * offs[None, :]
    clr = grid.clearance(cx.ravel(), cy.ravel()).reshape(cx.shape)
    return np.all(clr >= rad + extra, axis=1)


def footprint_clearance(grid: OccupancyGrid, fp: Footprint, xs, ys, ths, step: float = 0.1) -> np.ndarray:
    """자세마다 (여유 없이) 차체 사각형 둘레에서 가장 가까운 장애물까지 거리 (m). 음수면 안 됨 = 0 은 닿음."""
    loc = fp.perimeter_local(step=step, margin=0.0)
    xs, ys, ths = np.atleast_1d(xs), np.atleast_1d(ys), np.atleast_1d(ths)
    c, s = np.cos(ths)[:, None], np.sin(ths)[:, None]
    px = xs[:, None] + c * loc[None, :, 0] - s * loc[None, :, 1]
    py = ys[:, None] + s * loc[None, :, 0] + c * loc[None, :, 1]
    clr = grid.clearance(px.ravel(), py.ravel()).reshape(px.shape)
    return clr.min(axis=1)


def rasterize_boxes(grid: OccupancyGrid, boxes: Iterable[Tuple[float, float, float, float]]) -> np.ndarray:
    """축 정렬 상자 (x0, y0, x1, y1) 들을 grid 와 같은 크기의 bool 배열로."""
    tmp = OccupancyGrid(np.zeros_like(grid.occ), grid.resolution, grid.origin)
    for b in boxes:
        tmp.fill_rect(*b)
    return tmp.occ
