"""Surface contamination state, decontamination law, classes and metrics.

NumPy only; renderer- and Isaac-independent. Contamination C is a relative
simulation quantity in [0, 1] (0 clean, 1 fully contaminated), not a
radiological unit. Classes are simulation bins, not regulatory limits.

Decontamination per texel over an exposure dt:
    C_next = max(0, C - k * I * dt),   I = F_distance * F_angle * F_spray
k = 1 / reference_clean_time: at I = 1 a fully contaminated texel is clean
after reference_clean_time seconds. Each texel is evaluated once per update
(texel-gather coverage), so overlapping rays cannot multiply the removal.
"""
from __future__ import annotations

from dataclasses import dataclass, fields
import math

import numpy as np

DEFAULT_CLASSES = (('Clean', .05), ('Low', .25), ('Moderate', .50), ('High', .75), ('Severe', 1.))


class Classifier:
    """Upper-inclusive bins: Clean [0, 0.05], Low (0.05, 0.25], ... Severe (0.75, 1]."""

    def __init__(self, classes=DEFAULT_CLASSES):
        names = [str(name) for name, _ in classes]
        bounds = np.asarray([float(upper) for _, upper in classes])
        if len(names) < 2 or len(set(names)) != len(names):
            raise ValueError('At least two uniquely named classes are required')
        if not np.all(np.isfinite(bounds)) or np.any(np.diff(bounds) <= 0) or bounds[0] <= 0 or bounds[-1] != 1.:
            raise ValueError('Class upper bounds must increase strictly from > 0 to exactly 1.0')
        self.names, self.bounds = names, bounds

    @classmethod
    def from_config(cls, items):
        if not items:
            return cls()
        return cls([(item['name'], item['max']) for item in items])

    @property
    def clean_threshold(self):
        return float(self.bounds[0])

    def classify(self, values):
        return np.searchsorted(self.bounds[:-1], np.asarray(values, dtype=float), side='left')

    def name(self, value):
        return self.names[int(self.classify([value])[0])]


@dataclass
class DeconParams:
    reference_clean_time: float = 1.0   # s, C 1 -> 0 at I = 1
    d_ref: float = .35                  # m, F_distance = 1 up to here
    d_max: float = 1.5                  # m, no effect beyond
    distance_exponent: float = 2.       # F_distance = (d_ref / d) ** p beyond d_ref
    angle_exponent: float = 1.          # F_angle = cos(incidence) ** m
    max_incidence_deg: float = 80.      # grazing cut-off
    v_ref: float = 10.                  # m/s, F_spray velocity term = (v / v_ref) ** q
    velocity_exponent: float = 1.
    angle_ref_deg: float = 15.          # full cone angle with cone factor 1
    cone_normalization: bool = True     # wider cone spreads the same flow over more area
    max_cone_factor: float = 4.
    edge_softness: float = .15          # outer fraction of the footprint radius fading to 0
    gravity_compensation: bool = True   # first-order ballistic drop of the water
    visibility_tolerance: float = .0025 # m, hits closer than this to the texel do not occlude

    @classmethod
    def from_config(cls, cfg):
        known = {f.name for f in fields(cls)}
        unknown = set(cfg or {}) - known
        if unknown:
            raise ValueError(f'Unknown decontamination parameters: {sorted(unknown)}')
        params = cls(**(cfg or {}))
        params.validate()
        return params

    def validate(self):
        positive = ('reference_clean_time', 'd_ref', 'd_max', 'v_ref', 'angle_ref_deg', 'max_cone_factor')
        for name in positive:
            value = getattr(self, name)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f'{name} must be finite and positive')
        for name in ('distance_exponent', 'angle_exponent', 'velocity_exponent', 'visibility_tolerance'):
            value = getattr(self, name)
            if not math.isfinite(value) or value < 0:
                raise ValueError(f'{name} must be finite and nonnegative')
        if self.d_max < self.d_ref:
            raise ValueError('d_max must be at least d_ref')
        if not 0 < self.max_incidence_deg < 90:
            raise ValueError('max_incidence_deg must be in (0, 90)')
        if not 0 <= self.edge_softness < 1:
            raise ValueError('edge_softness must be in [0, 1)')
        if not 0 < self.angle_ref_deg < 180:
            raise ValueError('angle_ref_deg must be a full cone angle in (0, 180)')

    @property
    def k(self):
        return 1. / self.reference_clean_time

    @property
    def cos_max_incidence(self):
        return math.cos(math.radians(self.max_incidence_deg))


def smoothstep(edge0, edge1, x):
    if edge1 <= edge0:
        return (np.asarray(x) >= edge1).astype(float)
    t = np.clip((np.asarray(x, dtype=float) - edge0) / (edge1 - edge0), 0., 1.)
    return t * t * (3. - 2. * t)


def f_distance(distance, params):
    d = np.asarray(distance, dtype=float)
    value = np.minimum(1., (params.d_ref / np.maximum(d, 1e-9)) ** params.distance_exponent)
    return np.where(d <= params.d_max, value, 0.)


def f_angle(cos_incidence, params):
    c = np.clip(np.asarray(cos_incidence, dtype=float), 0., 1.)
    return np.where(c >= params.cos_max_incidence, c ** params.angle_exponent, 0.)


def cone_factor(full_angle_deg, nozzle_radius, params):
    """Relative areal flux of the cone versus the reference cone at d_ref."""
    if not params.cone_normalization:
        return 1.
    half = math.radians(full_angle_deg) / 2
    reference = math.radians(params.angle_ref_deg) / 2
    radius = nozzle_radius + params.d_ref * math.tan(half)
    radius_ref = nozzle_radius + params.d_ref * math.tan(reference)
    if radius <= 0:
        return params.max_cone_factor
    return min(params.max_cone_factor, (radius_ref / radius) ** 2)


def f_spray(radial_fraction, velocity, full_angle_deg, enabled, nozzle_radius, params):
    rf = np.asarray(radial_fraction, dtype=float)
    if not enabled or velocity <= 0:
        return np.zeros_like(rf)
    profile = 1. - smoothstep(1. - params.edge_softness, 1., rf)
    profile = np.where(rf < 1., profile, 0.)
    return (profile * (velocity / params.v_ref) ** params.velocity_exponent *
            cone_factor(full_angle_deg, nozzle_radius, params))


def intensity(distance, cos_incidence, radial_fraction, spray, params):
    """I = F_distance * F_angle * F_spray for texels inside the visible cone."""
    return (f_distance(distance, params) * f_angle(cos_incidence, params) *
            f_spray(radial_fraction, spray.velocity, spray.full_angle_deg, spray.enabled,
                    spray.nozzle_radius, params))


def decontaminate(values, intensity_values, dt, k):
    return np.maximum(0., np.asarray(values, dtype=float) - k * np.asarray(intensity_values, dtype=float) * dt)


def decontamination_rate(initial_amount, remaining_amount, eps=1e-12):
    """R = (1 - C_remaining / C_initial) * 100, or None if nothing was contaminated."""
    if initial_amount <= eps:
        return None
    return 100. * (1. - remaining_amount / initial_amount)


class SurfaceMap:
    """Contamination of one atlas (one object subset), stored per valid texel."""

    def __init__(self, atlas):
        self.atlas = atlas
        n = atlas.count
        self.area = np.asarray(atlas.area, dtype=float)
        self.c0 = np.zeros(n)
        self.c = np.zeros(n)
        self.dose = np.zeros(n)      # integral of I dt
        self.version = 0
        self._initial_amount = 0.    # area-weighted sums, kept current by apply()
        self._amount = 0.

    def set_initial(self, values):
        values = np.asarray(values, dtype=float)
        if values.shape != self.c.shape or not np.isfinite(values).all():
            raise ValueError('Initial contamination needs one finite value per texel')
        self.c0 = np.clip(values, 0., 1.)
        self.reset()

    def reset(self):
        self.c = self.c0.copy()
        self.dose[:] = 0.
        self.version += 1
        self._initial_amount = float((self.c0 * self.area).sum())
        self._amount = self._initial_amount

    def apply(self, index, intensity_values, dt, k):
        """Decontaminate the texels in index; returns the removed area-weighted amount."""
        if dt < 0 or not math.isfinite(dt):
            raise ValueError('dt must be finite and nonnegative')
        if dt == 0 or not len(index):
            return 0.
        before = self.c[index]
        after = decontaminate(before, intensity_values, dt, k)
        self.c[index] = after
        self.dose[index] += np.asarray(intensity_values, dtype=float) * dt
        removed = float(((before - after) * self.area[index]).sum())
        if removed > 0:
            self.version += 1
            self._amount = max(0., self._amount - removed)
        return removed

    def amount(self, initial=False):
        """Area-weighted contamination (m^2 at C = 1), O(1)."""
        return self._initial_amount if initial else self._amount

    def class_area(self, classifier, initial=False):
        values = self.c0 if initial else self.c
        return np.bincount(classifier.classify(values), weights=self.area, minlength=len(classifier.names))

    def image(self, initial=False, outside=np.nan, gutter=False):
        return self.atlas.to_image(self.c0 if initial else self.c, outside=outside, gutter=gutter)


# ---------------------------------------------------------------- initial maps

def _hash01(ix, iy, iz, seed):
    """Deterministic lattice hash in [0, 1) (integer arithmetic, no RNG state)."""
    h = (ix.astype(np.int64) * 73856093) ^ (iy.astype(np.int64) * 19349663) ^ (iz.astype(np.int64) * 83492791)
    h = (h ^ (seed * 2654435761)) & 0xFFFFFFFF
    h = (h * 1103515245 + 12345) & 0x7FFFFFFF
    h = (h ^ (h >> 13)) * 1274126177 & 0x7FFFFFFF
    return (h & 0xFFFFFF) / float(1 << 24)


def value_noise(points, scale, seed=0, octaves=4, persistence=.5):
    """Smooth 3D fBm value noise in [0, 1]. Defined in object space, so it is
    continuous across UV seams and subset borders."""
    p = np.asarray(points, dtype=float) / float(scale)
    total = np.zeros(len(p))
    norm = 0.
    amplitude = 1.
    for octave in range(octaves):
        q = p * (2 ** octave) + 17.31 * octave
        base = np.floor(q)
        f = q - base
        w = f * f * (3 - 2 * f)
        i = base.astype(np.int64)
        value = np.zeros(len(p))
        for dx in (0, 1):
            for dy in (0, 1):
                for dz in (0, 1):
                    corner = _hash01(i[:, 0] + dx, i[:, 1] + dy, i[:, 2] + dz, seed + 101 * octave)
                    weight = ((w[:, 0] if dx else 1 - w[:, 0]) * (w[:, 1] if dy else 1 - w[:, 1]) *
                              (w[:, 2] if dz else 1 - w[:, 2]))
                    value += weight * corner
        total += amplitude * value
        norm += amplitude
        amplitude *= persistence
    return total / norm


def _weighted_quantile(values, weights, q):
    order = np.argsort(values)
    cumulative = np.cumsum(weights[order])
    cumulative /= cumulative[-1]
    return float(values[order][min(np.searchsorted(cumulative, q), len(values) - 1)])


def generate_initial(positions, areas, spec, clean_threshold=.05):
    """Initial contamination for all texels of one object (subsets concatenated).

    spec['mode']:
      uniform  level
      random   seed, coverage (area fraction above the clean threshold),
               scale (m), level [min, max], edge (soft border), detail_scale (m)
      patches  patches: [{center: [x, y, z] object-local m, radius, level, softness}]
    """
    positions = np.asarray(positions, dtype=float)
    areas = np.asarray(areas, dtype=float)
    mode = spec.get('mode', 'random')
    if mode == 'uniform':
        return np.full(len(positions), float(np.clip(spec.get('level', 1.), 0, 1)))
    if mode == 'patches':
        values = np.zeros(len(positions))
        for patch in spec.get('patches', []):
            radius = float(patch['radius'])
            softness = float(patch.get('softness', .3))
            distance = np.linalg.norm(positions - np.asarray(patch['center'], dtype=float), axis=1)
            values = np.maximum(values, float(patch.get('level', 1.)) *
                                (1. - smoothstep(radius * (1 - softness), radius, distance)))
        return np.clip(values, 0., 1.)
    if mode != 'random':
        raise ValueError(f'Unknown initial contamination mode: {mode}')
    seed = int(spec.get('seed', 0))
    coverage = float(spec.get('coverage', .5))
    if not 0. <= coverage <= 1.:
        raise ValueError('coverage must be in [0, 1]')
    low, high = map(float, spec.get('level', (.6, 1.)))
    shape = value_noise(positions, float(spec.get('scale', .22)), seed, octaves=4)
    level = low + (high - low) * value_noise(positions, float(spec.get('detail_scale', .05)), seed + 1, octaves=3)
    edge = float(spec.get('edge', .06))
    if coverage <= 0.:
        return np.zeros(len(positions))
    if coverage >= 1.:
        return np.clip(level, 0., 1.)

    def build(threshold):
        return np.clip(level * smoothstep(threshold, threshold + edge, shape), 0., 1.)

    def covered(threshold):
        return float(areas[build(threshold) > clean_threshold].sum() / areas.sum())

    # Bisection on the noise threshold hits the requested contaminated area.
    lo, hi = float(shape.min()) - edge, float(shape.max())
    start = _weighted_quantile(shape, areas, 1. - coverage)
    lo, hi = min(lo, start - edge), max(hi, start)
    for _ in range(40):
        mid = .5 * (lo + hi)
        if covered(mid) > coverage:
            lo = mid
        else:
            hi = mid
    return build(.5 * (lo + hi))
