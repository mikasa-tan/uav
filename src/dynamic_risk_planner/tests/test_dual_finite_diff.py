import unittest
import numpy as np

from dynamic_risk_planner.predictor import FrozenCVPredictor
from dynamic_risk_planner.safety_refiner import SafetyRefiner
from dynamic_risk_planner.scenario_generator import generate_scene
from dynamic_risk_planner.spline_utils import all_span_supports
from dynamic_risk_planner.tube_generator import compute_separating_normals


class TestDualFiniteDifference(unittest.TestCase):
    def test_dual_multiplier_matches_finite_difference(self):
        scene, _ = generate_scene("fd_0", "ep_fd_0", "S1", seed=12345, split="dev")
        pred = FrozenCVPredictor().predict(scene)
        refiner = SafetyRefiner(eps_abs=1e-8, eps_rel=1e-8, max_iter=5000)

        knots = np.asarray(scene.knots, dtype=float)
        supports = all_span_supports(knots, scene.degree)
        obs_map = {o.obstacle_id: o for o in scene.obstacles}
        ctrl_ref = np.asarray(scene.q0, dtype=float)
        normals = compute_separating_normals(ctrl_ref, supports, pred, obs_map)
        radii = dict(pred.base_scales)

        base = refiner.solve_qp(scene, pred, radii, normals, ctrl_ref=ctrl_ref, allow_recovery=False)
        if not base.success:
            base = refiner.solve_qp(scene, pred, radii, normals, ctrl_ref=ctrl_ref, allow_recovery=True)
            allow_rec = True
        else:
            allow_rec = False
        self.assertTrue(base.success)

        # Pick the most sensitive (active) constraint pair
        active_key = max(base.lambda_sums, key=lambda k: base.lambda_sums[k])
        lam_est = base.lambda_sums[active_key]
        self.assertGreaterEqual(lam_est, 0.0)

        eps = 1e-4
        r_plus = dict(radii)
        r_minus = dict(radii)
        r_plus[active_key] += eps
        r_minus[active_key] -= eps

        out_p = refiner.solve_qp(scene, pred, r_plus, normals, ctrl_ref=ctrl_ref, allow_recovery=allow_rec)
        out_m = refiner.solve_qp(scene, pred, r_minus, normals, ctrl_ref=ctrl_ref, allow_recovery=allow_rec)
        self.assertTrue(out_p.success and out_m.success)

        fd = (out_p.objective - out_m.objective) / (2.0 * eps)
        # Verify sign and accuracy between OSQP lower-bound dual lambda and dJ*/d(rho)
        self.assertGreaterEqual(fd, -1e-4)
        self.assertAlmostEqual(lam_est, fd, delta=max(1e-3, 0.05 * abs(fd)))


if __name__ == "__main__":
    unittest.main()
