"""Renderer-independent, relative-intensity radiation demonstration model."""
from __future__ import annotations

import numpy as np


def evaluate(points, centers, strengths, *, background=0.0, min_radius=0.3):
    """Sum softened point sources. Strength is the contribution at 1 metre."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    centers = np.asarray(centers, dtype=float).reshape(-1, 3)
    strengths = np.asarray(strengths, dtype=float)
    if strengths.shape != (len(centers),):
        raise ValueError('One strength is required per source')
    if not all(np.isfinite(a).all() for a in (points, centers, strengths)):
        raise ValueError('Coordinates and strengths must be finite')
    if not np.isfinite([background, min_radius]).all() or min_radius <= 0:
        raise ValueError('A finite background and positive min_radius are required')
    if background < 0 or (strengths < 0).any():
        raise ValueError('Intensities must be nonnegative')
    result = np.full(len(points), background, dtype=float)
    for center, strength in zip(centers, strengths):
        distance_squared = np.sum((points - center) ** 2, axis=1)
        result += strength / np.maximum(distance_squared, min_radius ** 2)
    return result


def color_bins(values, low=0.04, high=12.0, count=16):
    """Fixed logarithmic scale: cyan -> yellow -> red."""
    if not 0 < low < high or count < 2:
        raise ValueError('Require 0 < low < high and at least two colors')
    t = np.clip(np.log(np.maximum(values, low) / low) / np.log(high / low), 0, 1)
    indices = np.minimum((t * count).astype(int), count - 1)
    u = np.linspace(0, 1, count)
    palette = np.column_stack((np.minimum(2 * u, 1),
                               np.minimum(2 * (1 - u), 1),
                               np.maximum(1 - 2 * u, 0)))
    return indices, palette


def sample_grid(radius=3.0, spacing=0.2):
    """Spherical lattice relative to a source; no samples within the drum."""
    if not np.isfinite([radius, spacing]).all() or radius <= 0 or spacing <= 0:
        raise ValueError('Grid radius and spacing must be finite and positive')
    if 2 * radius / spacing > 100:
        raise ValueError('Grid is too dense; increase spacing')
    axis = np.arange(-radius, radius + spacing * 0.1, spacing)
    xyz = np.stack(np.meshgrid(axis, axis, axis, indexing='ij'), axis=-1).reshape(-1, 3)
    distance = np.linalg.norm(xyz, axis=1)
    return xyz[(distance <= radius) & (distance >= 0.55)]
