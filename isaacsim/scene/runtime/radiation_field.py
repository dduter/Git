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


class FieldNoise:
    """Gaussian fluctuation layered on the deterministic field.

    source_sigma: relative emission fluctuation per source. It is time-correlated
        (Ornstein-Uhlenbeck with correlation_time), so every point around a source
        rises and falls together and a detector cannot average it away at once.
    sample_sigma: independent relative scatter per evaluated sample and per call
        (unmodelled scattering and uneven activity inside the drum).
    Both default to zero, which reproduces evaluate() exactly.
    """

    def __init__(self, source_sigma=0.0, sample_sigma=0.0, correlation_time=2.0, seed=None):
        values = [source_sigma, sample_sigma, correlation_time]
        if not np.isfinite(values).all() or min(source_sigma, sample_sigma) < 0 or correlation_time <= 0:
            raise ValueError('Noise sigmas must be nonnegative and correlation_time positive')
        self.source_sigma, self.sample_sigma = float(source_sigma), float(sample_sigma)
        self.correlation_time = float(correlation_time)
        self._rng = np.random.default_rng(seed)
        self._deviation = np.zeros(0)

    def _deviations(self, count):
        """One stationary deviation per source; new sources start in equilibrium."""
        missing = count - len(self._deviation)
        if missing > 0:
            fresh = self.source_sigma * self._rng.standard_normal(missing)
            self._deviation = np.concatenate((self._deviation, fresh))
        return self._deviation[:count]

    def step(self, dt):
        """Advance the source fluctuation by dt seconds (exact OU update)."""
        if not np.isfinite(dt) or dt <= 0:
            raise ValueError('dt must be finite and positive')
        keep = np.exp(-dt / self.correlation_time)
        kick = self.source_sigma * np.sqrt(1 - keep ** 2)
        self._deviation = self._deviation * keep + kick * self._rng.standard_normal(len(self._deviation))

    def source_multipliers(self, count):
        return np.maximum(1 + self._deviations(count), 0)

    def evaluate(self, points, centers, strengths, *, background=0.0, min_radius=0.3):
        """Noisy counterpart of evaluate(); the background itself is not perturbed."""
        strengths = np.asarray(strengths, dtype=float)
        scaled = strengths * self.source_multipliers(len(strengths))
        values = evaluate(points, centers, scaled, background=0.0, min_radius=min_radius)
        if self.sample_sigma:
            values *= np.maximum(1 + self.sample_sigma * self._rng.standard_normal(len(values)), 0)
        if not np.isfinite(background) or background < 0:
            raise ValueError('A finite nonnegative background is required')
        return values + background
