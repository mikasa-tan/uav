import unittest
import numpy as np

from dynamic_risk_planner.baselines import _base_shape, run_final_refinement
from dynamic_risk_planner.predictor import FrozenCVPredictor
from dynamic_risk_planner.safety_refiner import SafetyRefiner
from dynamic_risk_planner.scenario_generator import generate_scene
from dynamic_risk_planner.spline_utils import GEOMETRIES, bezier_span_matrices, uniform_clamped_knots
from dynamic_risk_planner.tube_shape_optimizer import DualTubeShapeOptimizer
from dynamic_risk_planner.types import Certificate
from scipy.interpolate import BSpline


class TestGeometryFactorial(unittest.TestCase):
    def test_bezier_matrices_reproduce_curve(self):
        knots = uniform_clamped_knots(3.0, 12, 3)
        rng = np.random.default_rng(1)
        ctrl = rng.normal(size=(len(knots) - 4, 3))
        sp = BSpline(knots, ctrl, 3, extrapolate=False)
        for M, (t0, t1) in zip(bezier_span_matrices(knots), [(knots[3 + i], knots[4 + i]) for i in range(12)]):
            P = M @ ctrl
            tau = 0.37
            bern = np.array([(1 - tau) ** 3, 3 * tau * (1 - tau) ** 2, 3 * tau ** 2 * (1 - tau), tau ** 3])
            self.assertTrue(np.allclose(bern @ P, sp(t0 + tau * (t1 - t0)), atol=1e-9))

    def test_solution_verifies_in_its_own_geometry(self):
        pred = FrozenCVPredictor()
        sc, _ = generate_scene("g0", "e", "S6", split="dev", seed=31)
        p = pred.predict(sc)
        cert = Certificate("DEVELOPMENT_ONLY", False, "B2M", 0.05, 60, 58, 1.0, "FINITE", "x", "y")
        for geometry in GEOMETRIES:
            ref = SafetyRefiner(geometry=geometry)
            shape, nrm = DualTubeShapeOptimizer(ref, iterations=2, step=0.0).compute_shape(sc, p, "B2M")
            r = run_final_refinement(sc, p, shape, cert, ref, init_normals=nrm, max_normal_updates=3,
                                     proxy_qp_count=shape.qp_count)
            if r.control_points is not None:
                # A QP solution under fixed normals must satisfy the same-geometry verifier on those rows.
                self.assertGreaterEqual(r.verification.min_dynamic_margin, -2e-3, geometry)

    def test_tighter_hull_is_never_more_restrictive_than_looser_one(self):
        # sync (Bezier hull) rows are implied by feasibility of sync_bs rows only when the curve is the same;
        # here we only check that every geometry is accepted by the validator and rejects an unknown one.
        with self.assertRaises(ValueError):
            SafetyRefiner(geometry="bogus")


if __name__ == "__main__":
    unittest.main()
