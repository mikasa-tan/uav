import unittest
import numpy as np

from dynamic_risk_planner.joint_calibrator import conformal_order_statistic


class TestQuantileEdgeCases(unittest.TestCase):
    def test_proposal_example_999(self):
        scores = list(range(1, 1000))
        k, q, status = conformal_order_statistic(scores, 0.05)
        self.assertEqual(k, 950)
        self.assertEqual(q, 950.0)
        self.assertEqual(status, "FINITE")

    def test_no_finite_tube_never_truncated(self):
        scores = [0.1, 0.2, 0.5, 1.0, 2.0]
        # delta_H = 0.05 => ceil(6 * 0.95) = 6 > 5 => NO_FINITE_TUBE
        k, q, status = conformal_order_statistic(scores, 0.05)
        self.assertEqual(k, 6)
        self.assertIsNone(q)
        self.assertEqual(status, "NO_FINITE_TUBE")

    def test_exact_rational_boundary(self):
        # N = 19, delta_H = 0.05 => (20) * (19/20) = 19 => exact finite max
        scores = [float(i) for i in range(1, 20)]
        k, q, status = conformal_order_statistic(scores, 0.05)
        self.assertEqual(k, 19)
        self.assertEqual(q, 19.0)
        self.assertEqual(status, "FINITE")


if __name__ == "__main__":
    unittest.main()
