import unittest
import numpy as np

from dynamic_risk_planner.tube_shape_optimizer import project_log_shape


class TestShapeProjection(unittest.TestCase):
    def test_empty(self):
        out = project_log_shape(np.array([]), 0.5)
        self.assertEqual(len(out), 0)

    def test_single_degenerates_to_zero(self):
        out = project_log_shape(np.array([-2.3]), 0.5)
        self.assertEqual(out.shape, (1,))
        self.assertAlmostEqual(float(out[0]), 0.0, places=12)

    def test_zero_sum_and_bounds(self):
        rng = np.random.default_rng(42)
        for m in (2, 5, 12, 36):
            z = rng.normal(0.0, 1.5, size=m)
            v = project_log_shape(z, 0.5)
            self.assertAlmostEqual(float(np.sum(v)), 0.0, places=10)
            self.assertTrue(np.all(v <= 0.5 + 1e-12))
            self.assertTrue(np.all(v >= -0.5 - 1e-12))

    def test_positive_scaling_preserved(self):
        z = np.array([-3.0, 0.1, 0.2, 0.4])
        v = project_log_shape(z, 0.5)
        self.assertAlmostEqual(float(np.sum(v)), 0.0, places=10)
        self.assertAlmostEqual(float(v[0]), -0.5, places=10)


if __name__ == "__main__":
    unittest.main()
