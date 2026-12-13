"""Detector and field-noise statistics; no Isaac Sim application required."""
import math
import unittest
import numpy as np
from runtime.radiation_field import FieldNoise, evaluate
from runtime.radiation_sensor import DetectorConfig, GeigerCounter

IDEAL = dict(gain_sigma=0., drift_sigma=0.)


def run(detector, seconds, field_value, dt=0.1):
    readings = [detector.step(dt, field_value) for _ in range(round(seconds / dt))]
    return [r for r in readings if r is not None]


class FieldNoiseTests(unittest.TestCase):
    POINTS, CENTERS = [[1, 0, 0], [2, 0, 0]], [[0, 0, 0]]

    def test_zero_noise_matches_deterministic_field(self):
        noise = FieldNoise(seed=1)
        noise.step(0.1)
        np.testing.assert_array_equal(noise.evaluate(self.POINTS, self.CENTERS, [4], background=0.5),
                                      evaluate(self.POINTS, self.CENTERS, [4], background=0.5))

    def test_source_fluctuation_is_gaussian_and_time_correlated(self):
        noise = FieldNoise(source_sigma=0.1, correlation_time=2.0, seed=2)
        series = []
        for _ in range(40000):
            noise.step(0.1)
            series.append(noise.source_multipliers(1)[0])
        deviation = np.array(series) - 1
        self.assertAlmostEqual(deviation.mean(), 0, delta=0.01)
        self.assertAlmostEqual(deviation.std(), 0.1, delta=0.01)
        lag = 20  # one correlation time
        correlation = np.corrcoef(deviation[:-lag], deviation[lag:])[0, 1]
        self.assertAlmostEqual(correlation, math.exp(-1), delta=0.06)

    def test_source_fluctuation_moves_all_points_together(self):
        noise = FieldNoise(source_sigma=0.2, seed=3)
        values = noise.evaluate(self.POINTS, self.CENTERS, [4])
        self.assertAlmostEqual(values[0] / values[1], 4)

    def test_sample_scatter_is_independent_and_nonnegative(self):
        noise = FieldNoise(sample_sigma=0.05, seed=4)
        points = np.tile([[1., 0, 0]], (20000, 1))
        values = noise.evaluate(points, self.CENTERS, [1], background=0.5) - 0.5
        self.assertAlmostEqual(values.mean(), 1, delta=0.005)
        self.assertAlmostEqual(values.std(), 0.05, delta=0.005)
        self.assertTrue((FieldNoise(sample_sigma=3, seed=5).evaluate(points, self.CENTERS, [1]) >= 0).all())

    def test_same_seed_repeats(self):
        a, b = (FieldNoise(0.1, 0.1, seed=6) for _ in range(2))
        for noise in (a, b):
            noise.evaluate(self.POINTS, self.CENTERS, [1])
            noise.step(0.1)
        np.testing.assert_array_equal(a.evaluate(self.POINTS, self.CENTERS, [1]),
                                      b.evaluate(self.POINTS, self.CENTERS, [1]))

    def test_invalid_settings(self):
        for kwargs in ({'source_sigma': -1}, {'sample_sigma': float('nan')}, {'correlation_time': 0}):
            with self.assertRaises(ValueError):
                FieldNoise(**kwargs)
        with self.assertRaises(ValueError):
            FieldNoise().step(0)


class GeigerCounterTests(unittest.TestCase):
    def test_counts_are_poisson_around_the_calibrated_rate(self):
        detector = GeigerCounter(DetectorConfig(**IDEAL), seed=1)
        readings = run(detector, 2000, 1.0)
        counts = np.array([r.counts for r in readings])
        expected = detector.observed_rate(detector.true_dose_rate(1.0))  # about 29.5 cps
        self.assertEqual(len(readings), 2000)
        self.assertAlmostEqual(counts.mean(), expected, delta=4 * math.sqrt(expected / len(counts)))
        self.assertAlmostEqual(counts.var() / counts.mean(), 1, delta=0.15)

    def test_display_recovers_dose_rate(self):
        detector = GeigerCounter(DetectorConfig(**IDEAL), seed=2)
        shown = np.array([r.dose_rate_usv_h for r in run(detector, 600, 1.0)[30:]])
        self.assertAlmostEqual(shown.mean(), 10.15, delta=0.2)
        # RC ratemeter spread: rate / sqrt(2 * rate * time constant), in dose units.
        self.assertAlmostEqual(shown.std(), math.sqrt(29.6 / 6) / 2.9, delta=0.2)

    def test_background_only(self):
        detector = GeigerCounter(DetectorConfig(**IDEAL), seed=3)
        readings = run(detector, 3000, 0.0)
        self.assertAlmostEqual(np.mean([r.counts for r in readings]), 0.15 * 2.9 + 0.2, delta=0.06)
        self.assertAlmostEqual(np.mean([r.dose_rate_usv_h for r in readings[30:]]), 0.15, delta=0.03)

    def test_dead_time_loses_counts_and_correction_restores_them(self):
        field = 100.0  # 1000 uSv/h: 2900 interactions per second
        lossy = GeigerCounter(DetectorConfig(max_usv_h=1e4, dead_time_correction=False, **IDEAL), seed=4)
        fixed = GeigerCounter(DetectorConfig(max_usv_h=1e4, **IDEAL), seed=4)
        raw = np.mean([r.cps for r in run(lossy, 120, field)[30:]])
        corrected = np.mean([r.dose_rate_usv_h for r in run(fixed, 120, field)[30:]])
        interactions = 1000.15 * 2.9 + 0.2
        self.assertAlmostEqual(raw, interactions / (1 + interactions * 190e-6), delta=15)
        self.assertLess(raw, 0.7 * interactions)
        self.assertAlmostEqual(corrected, 1000.15, delta=10)

    def test_ratemeter_time_constant(self):
        # No dead time: its correction is nonlinear and would distort the exponential rise.
        detector = GeigerCounter(DetectorConfig(dead_time_s=0, alarm_usv_h=0, time_constant_s=3, **IDEAL), seed=5)
        readings = run(detector, 30, 50.0)
        final = np.mean([r.dose_rate_usv_h for r in readings[20:]])
        at_time_constant = readings[2].dose_rate_usv_h  # t = 3 s
        self.assertAlmostEqual(at_time_constant / final, 1 - math.exp(-1), delta=0.03)

    def test_alarm_overrange_and_accumulated_dose(self):
        detector = GeigerCounter(DetectorConfig(max_usv_h=100, alarm_usv_h=25, **IDEAL), seed=6)
        self.assertFalse(run(detector, 30, 1.0)[-1].alarm)
        self.assertTrue(run(detector, 30, 5.0)[-1].alarm)
        last = run(detector, 60, 100.0)[-1]
        self.assertTrue(last.overrange)
        self.assertEqual(last.dose_rate_usv_h, 100)
        steady = GeigerCounter(DetectorConfig(**IDEAL), seed=7)
        self.assertAlmostEqual(run(steady, 3600, 1.0)[-1].dose_usv, 10.15, delta=0.15)

    def test_gate_period_and_display_resolution(self):
        detector = GeigerCounter(DetectorConfig(report_period_s=2.0, resolution_usv_h=0.05), seed=8)
        self.assertIsNone(detector.step(0.5, 1.0))
        readings = run(detector, 20, 1.0, dt=0.5)
        self.assertEqual(len(readings), 10)
        self.assertAlmostEqual(readings[0].gate_s, 2.0)
        for reading in readings:
            self.assertAlmostEqual(reading.dose_rate_usv_h / 0.05, round(reading.dose_rate_usv_h / 0.05), places=6)

    def test_calibration_error_is_fixed_per_instrument(self):
        gains = [GeigerCounter(DetectorConfig(gain_sigma=0.05), seed=s)._gain for s in range(400)]
        self.assertAlmostEqual(np.std(gains), 0.05, delta=0.01)
        a, b = (GeigerCounter(seed=9) for _ in range(2))
        self.assertEqual([r.counts for r in run(a, 20, 1.0)], [r.counts for r in run(b, 20, 1.0)])

    def test_invalid_input(self):
        with self.assertRaises(ValueError):
            DetectorConfig(time_constant_s=0)
        with self.assertRaises(ValueError):
            DetectorConfig.from_mapping({'sensitivity': 1})
        detector = GeigerCounter()
        for dt, value in ((0, 1), (0.1, -1), (0.1, float('nan'))):
            with self.assertRaises(ValueError):
                detector.step(dt, value)


if __name__ == '__main__':
    unittest.main()
