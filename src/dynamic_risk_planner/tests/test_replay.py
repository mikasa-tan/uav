import unittest
from unittest.mock import patch

import numpy as np
import osqp

from dynamic_risk_planner.baselines import run_final_refinement
from dynamic_risk_planner.joint_calibrator import span_compensated_upper_error
from dynamic_risk_planner.predictor import FrozenCVPredictor
from dynamic_risk_planner.safety_refiner import SafetyRefiner
from dynamic_risk_planner.scenario_generator import generate_scene
from dynamic_risk_planner.tube_shape_optimizer import DualTubeShapeOptimizer
from dynamic_risk_planner.types import Certificate, FutureTruth, PredictionResult


class ReplayTest(unittest.TestCase):
    def test_unsampled_edge(self):
        pred = PredictionResult(0., {1: (np.zeros(3), np.zeros(3))}, {}, (), ())
        truth = FutureTruth('x', (.04, .05), {1: ((0.,)*3,)*2}, {1: (2., .01)})
        self.assertAlmostEqual(span_compensated_upper_error(pred, truth, 1, 0., .06), .09)
        with self.assertRaises(ValueError):
            span_compensated_upper_error(pred, truth, 1, .01, .02)

    def test_public_bounds(self):
        for kind, bound in [('S1', .63), ('S3', .67)]:
            for seed in (1, 2, 3):
                sc, _ = generate_scene('x', 'x', kind, seed=seed, split='dev')
                self.assertEqual({o.accel_bound for o in sc.obstacles}, {bound})

    def test_recovery_work_and_hard_only(self):
        sc, _ = generate_scene('x', 'x', 'S1', seed=12345, split='dev')
        p = FrozenCVPredictor().predict(sc)
        ref = SafetyRefiner()
        opt = DualTubeShapeOptimizer(ref, iterations=1, q_tilde=10., grad_mode='hard_only')
        solve = osqp.OSQP.solve
        with patch.object(osqp.OSQP, 'solve', autospec=True, side_effect=solve) as calls:
            shape, normals = opt.compute_shape(sc, p)
            self.assertTrue(shape.recovery_triggered)
            self.assertEqual(shape.qp_count, calls.call_count)
            self.assertEqual(shape.b, shape.c)
            cert = Certificate('DEVELOPMENT_ONLY', False, 'Ours', .05, 200, 191, 10., 'FINITE', 'x', 'y')
            result = run_final_refinement(sc, p, shape, cert, ref, init_normals=normals,
                                          proxy_qp_count=shape.qp_count)
            self.assertEqual(result.qp_count, calls.call_count)
            self.assertFalse(result.accepted)

    def test_anchor(self):
        sc, _ = generate_scene('x', 'x', 'S1', seed=12345, split='dev')
        p = FrozenCVPredictor().predict(sc)
        ref = SafetyRefiner()
        with self.assertRaises(ValueError):
            DualTubeShapeOptimizer(ref, anchor_weight=.5)
        def initial(scene, prediction):
            return np.linspace(-.2, .2, len(prediction.all_keys))
        opt = DualTubeShapeOptimizer(ref, iterations=1, init_shape_fn=initial, anchor_weight=1.)
        shape, _ = opt.compute_shape(sc, p)
        self.assertFalse(shape.fallback_to_base)
        np.testing.assert_allclose(list(shape.v.values()), initial(sc, p), atol=1e-9)
