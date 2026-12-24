"""Step 10.11 unit & safety tests: reference cache, early budget exit, and scaled 20ms brake solver."""
import threading
import time
import unittest
from types import SimpleNamespace
import numpy as np

from dynamic_obstacle_sim.collision_monitor import Spline
from dynamic_obstacle_sim.candidate_refiner import Refiner, basis
from dynamic_obstacle_sim.tracking_reference import (
    governed_reference, from_jerks, clear_reference_caches, _cached_source_path,
)
from dynamic_obstacle_sim.tracking_brake import TrackingBrakeGenerator


def _make_settings():
    return SimpleNamespace(
        horizon=3.0, max_speed=1.0, max_acc=1.0,
        nominal_speed=0.17, nominal_acc=0.17, nominal_jerk=0.17,
        tracking_mode='governed',
    )


class Step1011RealtimeTests(unittest.TestCase):
    def test_source_path_cache_invalidation_and_readonly(self):
        clear_reference_caches()
        st = np.array([[0.0, 0.0, 1.2], [0.1, 0.0, 0.0], [0.0, 0.0, 0.0]])
        src1 = from_jerks(st, np.zeros((30, 3)), 10.0, traj_id=7)
        (p1, c1, *_), hit1 = _cached_source_path(src1)
        (p2, c2, *_), hit2 = _cached_source_path(src1)
        self.assertFalse(hit1)
        self.assertTrue(hit2)
        self.assertFalse(p1.flags.writeable)
        self.assertFalse(c1.flags.writeable)

        # Same traj_id, modified control points MUST miss
        pts = src1.points.copy()
        pts[5, 0] += 0.1
        src2 = Spline(src1.p, src1.u.copy(), pts, src1.start, src1.traj_id)
        (p3, *_), hit3 = _cached_source_path(src2)
        self.assertFalse(hit3)
        self.assertGreater(float(np.max(np.abs(p3 - p1))), 1e-4)

        # Different start time MUST miss
        src3 = Spline(src1.p, src1.u.copy(), src1.points.copy(), src1.start + 0.5, src1.traj_id)
        (_, *_), hit4 = _cached_source_path(src3)
        self.assertFalse(hit4)

        # Concurrent reads must be thread-safe
        errs = []
        def worker():
            try:
                for _ in range(30):
                    _cached_source_path(src1)
                    _cached_source_path(src2)
            except Exception as exc:
                errs.append(str(exc))
        ts = [threading.Thread(target=worker) for _ in range(4)]
        for t in ts: t.start()
        for t in ts: t.join()
        self.assertEqual(errs, [])

    def test_governed_reference_early_budget_exit(self):
        st = np.array([[0.0, 0.0, 1.2], [0.1, 0.0, 0.0], [0.0, 0.0, 0.0]])
        src = from_jerks(st, np.zeros((30, 3)), 10.0, traj_id=1)
        with self.assertRaisesRegex(ValueError, 'compute_budget_exceeded'):
            governed_reference(src, 10.1, st, 3.0, [2.0, 0.0, 1.2], 0.17, 0.17, 0.17,
                               deadline=time.perf_counter() - 1e-4)

    def test_refiner_early_exit_skips_baseline_verify(self):
        refiner = Refiner(robot_radius=0.4, margin=0.1, max_speed=1.0, max_acc=1.0,
                          horizon=3.0, lead=0.1, require_static=False, static_margin=0.1)
        refiner.tracking_mode = 'governed'
        refiner.nominal_speed = refiner.nominal_acc = refiner.nominal_jerk = 0.17
        refiner.tracking_scale = 1.0
        refiner.tracking_measured = None
        st = np.array([[0.0, 0.0, 1.2], [0.1, 0.0, 0.0], [0.0, 0.0, 0.0]])
        src = from_jerks(st, np.zeros((30, 3)), 10.0, traj_id=1)
        pred = dict(stamp=10.0, frame='map', valid=True, status='empty',
                    scene_session='s', scene_sequence=1, separation_version=6,
                    prediction_version=3, offsets=[i * 0.1 for i in range(41)], obstacles=[])
        res = refiner.refine(src, pred, 10.0, True, None, state=st, goal=[2.0, 0.0, 1.2],
                             start_time=10.1, timeout=1e-6)
        self.assertEqual(res['reason'], 'compute_budget_exceeded')
        self.assertEqual(res['timing_ms']['static_verify'], 0.0)
        self.assertEqual(res['timing_ms']['dynamic_verify'], 0.0)

    def test_scaled_brake_solver_accuracy_and_strict_20ms_budget(self):
        gen = TrackingBrakeGenerator()
        sett = _make_settings()
        st = np.array([[1.2, -0.01, 1.19], [0.15, 0.02, -0.01], [-0.02, 0.01, 0.005]])
        t0 = time.perf_counter()
        curve = gen.generate(st, 20.0, sett, t0 + 0.02, max_budget=0.02)
        elapsed_ms = (time.perf_counter() - t0) * 1000.
        self.assertLess(elapsed_ms, 20.0)
        b = basis(curve)
        init_pva = np.array([b(curve.u[3], k) @ curve.points for k in (0, 1, 2)])
        term_va = np.array([b(3.0, k) @ curve.points for k in (1, 2)])
        self.assertLessEqual(float(np.max(np.abs(init_pva - st))), 1e-5)
        self.assertLessEqual(float(np.max(np.abs(term_va))), 1e-5)

        # Strict budget rejection when deadline already expired
        with self.assertRaisesRegex(ValueError, 'brake_solver_budget'):
            gen.generate(st, 20.0, sett, time.perf_counter() - 1e-4, max_budget=0.02)


if __name__ == '__main__':
    unittest.main()
