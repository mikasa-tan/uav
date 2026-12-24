import unittest
import numpy as np

from dynamic_risk_planner.tube_generator import span_swept_separation_margin, sync_relative_distance_min
from dynamic_risk_planner.spline_utils import uniform_clamped_knots


class TestContinuousEnvelope(unittest.TestCase):
    def test_proposal_section_10_2_analytic_counterexample(self):
        """Proposal §10.2 exact counterexample:
        t in [0, 1], p(t)=(t,0,0), o(t)=(t+0.4,0,0), r_sum=0.2, rho=0.
        Synchronous distance is identically 0.4 > 0.2 (SAFE),
        but swept intervals [0,1] and [0.4,1.4] overlap => swept margin < 0 (false rejection)!
        """
        knots = uniform_clamped_knots(horizon=1.0, num_spans=1, degree=3)
        # Linear cubic B-spline p(t) = (t, 0, 0) on [0, 1] has control points (-1/3, 0, 1/3, 2/3)? Wait:
        # Greville abscissae for uniform knots [-1, 0, 1, 2] -> wait: [-3,-2,-1,0,1,2,3,4]
        # Greville abscissa xi_i = (u_{i+1} + u_{i+2} + u_{i+3}) / 3
        greville = np.array([
            (knots[i + 1] + knots[i + 2] + knots[i + 3]) / 3.0
            for i in range(len(knots) - 4)
        ])
        ctrl = np.zeros((len(greville), 3), dtype=float)
        ctrl[:, 0] = greville
        p0 = np.array([0.4, 0.0, 0.0])
        v0 = np.array([1.0, 0.0, 0.0])

        sync_min = sync_relative_distance_min(ctrl, knots, 3, p0, v0, 0.0, 1.0, samples=51)
        self.assertAlmostEqual(sync_min, 0.4, places=6)

        # Swept-support margin MUST be negative for both +x and -x separating normals
        js = (0, 1, 2, 3)
        for nx in (1.0, -1.0):
            n = np.array([nx, 0.0, 0.0])
            margin = span_swept_separation_margin(ctrl, js, p0, v0, 0.0, 1.0, n, total_margin=0.2)
            self.assertLess(margin, 0.0)


if __name__ == "__main__":
    unittest.main()
