"""Simulated radiation survey meter (Geiger-Mueller counter) for the demo field.

Signal chain of a real pulse-counting instrument:
  field value -> ambient dose rate (demo calibration) -> interaction rate in the tube
  -> dead-time loss -> Poisson pulse counting -> RC ratemeter -> displayed cps / uSv/h.
Renderer-independent; NumPy only. The default tube constants are representative of
an SBM-20 class tube. The field-to-dose calibration is a demo choice, not physics.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass, fields
import math

import numpy as np


@dataclass(frozen=True)
class DetectorConfig:
    usv_h_per_unit: float = 10.0            # dose rate of one relative field unit (demo calibration)
    background_usv_h: float = 0.15          # natural background added to the field
    sensitivity_cps_per_usv_h: float = 2.9  # about 175 cpm per uSv/h
    intrinsic_cps: float = 0.2              # counts from the tube itself
    dead_time_s: float = 190e-6             # non-paralyzable
    dead_time_correction: bool = True       # the display compensates the loss, as modern meters do
    time_constant_s: float = 3.0            # ratemeter response
    report_period_s: float = 1.0            # one reading per gate
    gain_sigma: float = 0.05                # calibration error, Gaussian, fixed per instrument
    drift_sigma: float = 0.01               # slow Gaussian gain drift (HV, temperature)
    drift_time_s: float = 60.0
    resolution_usv_h: float = 0.01          # display step
    max_usv_h: float = 1000.0               # overrange limit
    alarm_usv_h: float = 10.0               # 0 disables the alarm

    def __post_init__(self):
        numbers = {f.name: getattr(self, f.name) for f in fields(self) if f.name != 'dead_time_correction'}
        if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in numbers.values()):
            raise ValueError('Detector settings must be finite numbers')
        positive = ('usv_h_per_unit', 'sensitivity_cps_per_usv_h', 'time_constant_s', 'report_period_s',
                    'drift_time_s', 'resolution_usv_h', 'max_usv_h')
        for name, value in numbers.items():
            if value < 0 or (name in positive and value == 0):
                raise ValueError(f'{name} must be {"positive" if name in positive else "nonnegative"}')

    @classmethod
    def from_mapping(cls, mapping):
        unknown = set(mapping) - {f.name for f in fields(cls)}
        if unknown:
            raise ValueError(f'Unknown detector settings: {sorted(unknown)}')
        return cls(**mapping)


@dataclass(frozen=True)
class Reading:
    time_s: float                # instrument time at the end of the gate
    counts: int                  # pulses registered in this gate
    gate_s: float
    cps: float                   # ratemeter value, dead-time corrected if enabled
    cpm: float
    dose_rate_usv_h: float       # displayed value: quantized and clamped to the range
    dose_usv: float              # accumulated dose since reset
    relative_uncertainty: float  # 1 sigma of the ratemeter, 1/sqrt(2 * rate * time constant)
    alarm: bool
    overrange: bool
    true_dose_rate_usv_h: float  # ground truth at the gate end; a real instrument cannot know this

    def as_dict(self):
        return asdict(self)


class GeigerCounter:
    """Feed it the field value at the probe each step; it returns a Reading per gate."""

    def __init__(self, config=None, seed=None):
        self.config = config or DetectorConfig()
        self._rng = np.random.default_rng(seed)
        self._gain = max(1 + self.config.gain_sigma * self._rng.standard_normal(), 0.)
        self.reset()

    def reset(self):
        self.time_s = 0.
        self.dose_usv = 0.
        self.reading = None
        self._drift = 0.
        self._rate = 0.          # observed (dead-time affected) ratemeter value, cps
        self._gate_counts = 0
        self._gate_time = 0.

    def true_dose_rate(self, field_value):
        return field_value * self.config.usv_h_per_unit + self.config.background_usv_h

    def observed_rate(self, dose_rate_usv_h, gain=1.0):
        """Mean pulse rate (cps) after dead-time loss for a given dose rate."""
        c = self.config
        interactions = dose_rate_usv_h * c.sensitivity_cps_per_usv_h * gain + c.intrinsic_cps
        return interactions / (1 + interactions * c.dead_time_s)

    def _displayed(self, observed):
        """Invert the instrument's own calibration: observed cps -> (cps, uSv/h)."""
        c = self.config
        rate = observed
        if c.dead_time_correction:
            rate = observed / max(1 - observed * c.dead_time_s, 1e-3)
        return rate, max(rate - c.intrinsic_cps, 0.) / c.sensitivity_cps_per_usv_h

    def step(self, dt, field_value):
        """Count for dt seconds in a field of field_value relative units."""
        if not math.isfinite(dt) or dt <= 0:
            raise ValueError('dt must be finite and positive')
        if not math.isfinite(field_value) or field_value < 0:
            raise ValueError('field_value must be finite and nonnegative')
        c = self.config
        keep = math.exp(-dt / c.drift_time_s)
        self._drift = self._drift * keep + c.drift_sigma * math.sqrt(1 - keep ** 2) * self._rng.standard_normal()
        truth = self.true_dose_rate(field_value)
        mean_rate = self.observed_rate(truth, max(self._gain * (1 + self._drift), 0.))
        # Poisson at the dead-time reduced rate; the slight sub-Poisson spread of a real tube is ignored.
        counts = int(self._rng.poisson(mean_rate * dt))
        self._rate += (1 - math.exp(-dt / c.time_constant_s)) * (counts / dt - self._rate)
        cps, dose_rate = self._displayed(self._rate)
        self.time_s += dt
        self.dose_usv += dose_rate * dt / 3600
        self._gate_counts += counts
        self._gate_time += dt
        if self._gate_time < c.report_period_s - 1e-9:
            return None
        overrange = dose_rate >= c.max_usv_h
        shown = min(round(dose_rate / c.resolution_usv_h) * c.resolution_usv_h, c.max_usv_h)
        uncertainty = 1 / math.sqrt(2 * self._rate * c.time_constant_s) if self._rate > 0 else math.inf
        self.reading = Reading(self.time_s, self._gate_counts, self._gate_time, cps, cps * 60, shown,
                               self.dose_usv, uncertainty, bool(c.alarm_usv_h) and shown >= c.alarm_usv_h,
                               overrange, truth)
        self._gate_counts, self._gate_time = 0, 0.
        return self.reading
