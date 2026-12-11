"""Numerical field checks; no Isaac Sim application required."""
import unittest
import numpy as np
from runtime.radiation_field import evaluate, color_bins, sample_grid


class RadiationFieldTests(unittest.TestCase):
    def test_inverse_square_and_background(self):
        values = evaluate([[1, 0, 0], [2, 0, 0]], [[0, 0, 0]], [4], background=0.5)
        np.testing.assert_allclose(values, [4.5, 1.5])

    def test_translation_and_superposition(self):
        points = np.array([[1, 2, 3], [4, 5, 6]])
        centers = np.array([[0, 0, 0], [2, 3, 4]])
        values = evaluate(points, centers, [1, 2])
        np.testing.assert_allclose(values, evaluate(points + 10, centers + 10, [1, 2]))
        np.testing.assert_allclose(values, evaluate(points, centers[:1], [1]) +
                                   evaluate(points, centers[1:], [2]))

    def test_center_finite_and_empty_input(self):
        self.assertAlmostEqual(evaluate([[0, 0, 0]], [[0, 0, 0]], [1])[0], 1 / .09)
        self.assertEqual(evaluate([], [[0, 0, 0]], [1]).size, 0)

    def test_fixed_palette_and_grid_limits(self):
        bins, palette = color_bins(np.array([0, .04, 1, 12, 100]))
        self.assertEqual(bins[0], 0)
        self.assertEqual(bins[-1], len(palette) - 1)
        self.assertTrue(np.all(np.diff(bins) >= 0))
        distance = np.linalg.norm(sample_grid(), axis=1)
        self.assertTrue(np.all((distance >= .55) & (distance <= 3)))


if __name__ == '__main__':
    unittest.main()
