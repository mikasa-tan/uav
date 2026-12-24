import unittest

from dynamic_risk_planner.guard_bridge import (
    build_synthetic_manifest,
    build_synthetic_rule_package,
    issue_and_verify_preview,
)
from dynamic_risk_planner.joint_calibrator import calibrate_method
from dynamic_risk_planner.predictor import FrozenCVPredictor
from dynamic_risk_planner.safety_refiner import SafetyRefiner
from dynamic_risk_planner.scenario_generator import generate_scene
from dynamic_risk_planner.tube_shape_optimizer import DualTubeShapeOptimizer


class TestGuardAndReplayIntegration(unittest.TestCase):
    def test_replay_consistency_and_guard_verify_preview(self):
        dev_scenes, cert_scenes, val_scenes = [], [], []
        truths = {}
        for i in range(4):
            s, y = generate_scene("d_{}".format(i), "ep_d_{}".format(i), "S1", 100 + i, "dev")
            dev_scenes.append(s)
            truths[s.scene_id] = y
        for i in range(20):
            s, y = generate_scene("c_{}".format(i), "ep_c_{}".format(i), "S1", 200 + i, "q_dev")
            cert_scenes.append(s)
            truths[s.scene_id] = y
        for i in range(4):
            s, y = generate_scene("v_{}".format(i), "ep_v_{}".format(i), "S1", 300 + i, "val")
            val_scenes.append(s)
            truths[s.scene_id] = y

        predictor = FrozenCVPredictor()
        refiner = SafetyRefiner()
        opt = DualTubeShapeOptimizer(refiner, iterations=2, step=0.25, log_scale_max=0.5)

        all_keys_map = {}
        for s in dev_scenes + cert_scenes + val_scenes:
            all_keys_map[s.scene_id] = predictor.predict(s).all_keys

        manifest, pinned = build_synthetic_manifest(dev_scenes, cert_scenes, val_scenes, all_keys_map)
        rule, files, frozen_sha = build_synthetic_rule_package(
            method="Ours",
            delta_H=0.05,
            time_grid=[0.0, 0.25, 0.5, 1.0, 2.0, 3.0],
            effective_config_bytes=b"horizon=3.0\ndual_iterations=2\n",
            implementation_bytes=b"DualTubeShapeOptimizer_v1",
        )

        # Replay twice -> must be byte-identical / exact equal
        cert1, s1, rep1 = calibrate_method(
            "Ours", cert_scenes, truths, predictor.predict,
            lambda sc, pr: opt.compute_shape(sc, pr, "Ours")[0],
            delta_H=0.05, rule_sha256=frozen_sha, manifest_sha256=pinned,
        )
        cert2, s2, _ = calibrate_method(
            "Ours", cert_scenes, truths, predictor.predict,
            lambda sc, pr: opt.compute_shape(sc, pr, "Ours")[0],
            delta_H=0.05, rule_sha256=frozen_sha, manifest_sha256=pinned,
        )
        self.assertEqual(s1, s2)
        self.assertEqual(cert1.q_joint, cert2.q_joint)
        self.assertEqual(cert1.status, "FINITE")

        # Must pass research_guard.preview() & verify_preview()
        guard_cert = issue_and_verify_preview(rule, files, manifest, pinned, rep1)
        self.assertEqual(guard_cert["status"], "FINITE")
        self.assertAlmostEqual(guard_cert["q_joint"], cert1.q_joint, places=10)


if __name__ == "__main__":
    unittest.main()
