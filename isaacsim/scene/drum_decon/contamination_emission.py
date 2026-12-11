"""Surface contamination as a gamma source.

Every block of contamination texels radiates in proportion to its contamination
times its area, so the field follows the maps: washing lowers it, and a clean
surface emits nothing. Washed-off contamination is not tracked anywhere.

    dose rate at p = usv_h_per_m2 * sum_i  C_i A_i / |p - x_i|^2   over blocks facing p

Blocks facing away from p are dropped: the filled drum absorbs what its far side
emits. The scale is deliberately above reality (EmissionParams.exaggeration) so
that contamination reads as a problem on a dose-rate meter. NumPy only.
"""
from __future__ import annotations

from dataclasses import dataclass, fields
import math

import numpy as np


@dataclass(frozen=True)
class EmissionParams:
    surface_activity_bq_cm2: float = 4000.     # at C = 1
    gamma_constant_usv_m2_h_mbq: float = 0.09  # dose rate at 1 m per MBq; Cs-137, approximate
    exaggeration: float = 3.                   # 1 = the physical value
    block: int = 8                             # texels per source block edge
    min_distance: float = 0.02                 # m, keeps a touching probe finite

    def __post_init__(self):
        values = [getattr(self, f.name) for f in fields(self)]
        if not all(isinstance(v, (int, float)) and math.isfinite(v) and v > 0 for v in values):
            raise ValueError('Emission settings must be finite and positive')
        if int(self.block) != self.block:
            raise ValueError('block must be a whole number of texels')

    @classmethod
    def from_config(cls, mapping=None):
        mapping = dict(mapping or {})
        unknown = set(mapping) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError(f'Unknown emission settings: {sorted(unknown)}')
        return cls(**mapping)

    @property
    def usv_h_per_m2(self):
        """uSv/h at 1 m from 1 m^2 of fully contaminated surface (as a point)."""
        megabecquerel_per_m2 = self.surface_activity_bq_cm2 * 1e4 / 1e6
        return self.exaggeration * self.gamma_constant_usv_m2_h_mbq * megabecquerel_per_m2


class SurfaceEmitter:
    """Radiation from the contamination maps of one ContaminationManager object."""

    def __init__(self, tracked_object, params=None):
        self.object = tracked_object
        self.params = params or EmissionParams()
        block = int(self.params.block)
        positions, normals, self._groups, start = [], [], {}, 0
        for subset in tracked_object.subsets:
            a, b = tracked_object.offsets[subset]
            atlas = tracked_object.atlases[subset]
            width = atlas.shape[1]
            key = (atlas.pixel // width // block) * (width // block + 1) + atlas.pixel % width // block
            _, group = np.unique(key, return_inverse=True)
            count = int(group.max()) + 1
            area = np.asarray(tracked_object.areas[a:b], dtype=float)
            total = np.bincount(group, area, count)
            positions.append(np.column_stack([np.bincount(group, area * tracked_object.positions[a:b, k], count)
                                              for k in range(3)]) / total[:, None])
            mean = np.column_stack([np.bincount(group, area * tracked_object.normals[a:b, k], count)
                                    for k in range(3)])
            normals.append(mean / np.maximum(np.linalg.norm(mean, axis=1, keepdims=True), 1e-12))
            self._groups[subset] = (group, area, slice(start, start + count))
            start += count
        self.position = np.concatenate(positions)    # object-local block centres
        self.normal = np.concatenate(normals)
        self.weight = np.zeros(start)                # m^2 of C = 1 per block
        self._versions = {}
        self.refresh()

    def refresh(self):
        """Re-read the maps that changed since the last call; True if any did."""
        changed = False
        for subset, (group, area, blocks) in self._groups.items():
            surface = self.object.maps[subset]
            if self._versions.get(subset) != surface.version:
                self.weight[blocks] = np.bincount(group, surface.c * area, blocks.stop - blocks.start)
                self._versions[subset] = surface.version
                changed = True
        return changed

    @property
    def amount(self):
        """Emitting contamination, m^2 at C = 1 (as of the last refresh)."""
        return float(self.weight.sum())

    def dose_rate(self, points):
        """uSv/h at world points from the contamination as of the last refresh."""
        points = np.asarray(points, dtype=float).reshape(-1, 3)
        if not np.isfinite(points).all():
            raise ValueError('Points must be finite')
        world = np.asarray(self.object.world_from_local(), dtype=float)
        emitting = self.weight > 0
        centre = self.position[emitting] @ world[:3, :3].T + world[:3, 3]
        normal = self.normal[emitting] @ world[:3, :3].T
        weight = self.weight[emitting]
        result = np.zeros(len(points))
        for i, point in enumerate(points):
            offset = point - centre
            facing = np.einsum('ij,ij->i', offset, normal) > 0
            squared = np.maximum(np.einsum('ij,ij->i', offset, offset), self.params.min_distance ** 2)
            result[i] = (weight[facing] / squared[facing]).sum()
        return result * self.params.usv_h_per_m2
