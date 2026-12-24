"""Offline regression tests for r2 early routing, uncertainty envelope, and zero-reversal fixes."""
import math
import unittest
from types import SimpleNamespace as NS

import numpy as np
from scipy.interpolate import BSpline

import dynamic_obstacle_sim.candidate_refiner as C
from dynamic_obstacle_sim.collision_monitor import Spline
from dynamic_obstacle_sim.prediction_geometry import (
    estimate_obstacle_accel,
    planning_uncertainty,
    directional_uncertainty,
)
from dynamic_obstacle_sim.static_free_space import FreeGrid
from dynamic_obstacle_sim.tracking_reference import governed_reference, nominal_bounds


def _empty_grid(stamp=10.0):
    cells = np.zeros((60, 40, 30), np.int8)
    return FreeGrid(
        NS(
            valid=True,
            reason='synthetic',
            header=NS(stamp=NS(to_sec=lambda: stamp), frame_id='map'),
            map_id='empty',
            revision=1,
            resolution=0.2,
            origin=(-3.0, -4.0, -2.0),
            shape=cells.shape,
            cells=cells.ravel(),
        ),
        0.4,
        0.1,
    )


def _pred(stamp, obstacles, session='s1', version=5):
    offsets = np.arange(41) * 0.1
    obs_list = []
    for o in obstacles:
        p = np.asarray(o['position'], float)
        v = np.asarray(o['velocity'], float)
        sz = np.asarray(o.get('size', [0.85, 0.85, 1.6]), float)
        msz = np.asarray(o.get('measured_size', [sz[0] - 0.16, sz[1] - 0.16, sz[2]]), float)
        rate = np.asarray(o.get('size_rate', [0.08, 0.08, 0.0]), float)
        cap = np.asarray(o.get('size_cap', [1.2, 1.2, sz[2]]), float)
        item = dict(
            id=o['id'],
            observation=stamp,
            state=stamp,
            position=p,
            velocity=v,
            size=sz,
            size_rate=rate,
            size_cap=cap,
            measured_size=msz,
            tracking_state=o.get('tracking_state', 'observed'),
            positions=p + offsets[:, None] * v,
            sizes=np.minimum(sz + offsets[:, None] * rate, cap),
        )
        obs_list.append(item)
    return dict(
        stamp=stamp,
        frame='map',
        valid=True,
        status='ready',
        scene_session=session,
        prediction_version=version,
        separation_version=6,
        offsets=offsets,
        obstacles=obs_list,
    )


class DualOfflineR2Tests(unittest.TestCase):
    def test_deceleration_uncertainty_and_session_isolation(self):
        times = np.linspace(10.0, 12.5, 26)
        hist = {5: [(9.6, np.array([0.0, -0.42])), (9.8, np.array([0.0, -0.36]))]}
        cur = _pred(10.0, [dict(id=5, position=[3.5, -1.2, 0.8], velocity=[0.0, -0.30, 0.0])])
        acc = estimate_obstacle_accel(hist, 5, 10.0, [0.0, -0.30, 0.0])
        self.assertGreater(acc[1], 0.20)
        u_decel = planning_uncertainty(hist, None, cur, cur['obstacles'][0], times, 10.0)
        u_empty = planning_uncertainty({}, None, cur, cur['obstacles'][0], times, 10.0)
        # Observed deceleration produces a larger turning/reversal envelope than no history.
        self.assertGreater(float(u_decel[0][-1]), float(u_empty[0][-1]))
        # At tau=0 uncertainty is zero (never breaks initial C2 feasibility).
        self.assertAlmostEqual(float(u_decel[0][0]), 0.0, places=9)
        # Stationary obstacle gets zero uncertainty inflation.
        stat = _pred(10.0, [dict(id=6, position=[3.5, 0.0, 0.8], velocity=[0.0, 0.0, 0.0])])
        u_stat = planning_uncertainty({}, None, stat, stat['obstacles'][0], times, 10.0)
        self.assertAlmostEqual(float(u_stat[0].max()), 0.0, places=9)

    def test_coasting_to_unresolved_is_isotropic_on_perpendicular_normal(self):
        times = np.linspace(10.0, 12.5, 26)
        # Obstacle moving along +x while UAV passes on +y (perpendicular normal).
        cur = _pred(
            10.0,
            [dict(
                id=5, position=[3.8, -1.45, 0.8], velocity=[0.20, -0.02, 0.0],
                tracking_state='coasting', measured_size=[0.85, 0.85, 1.6],
            )],
        )
        u = planning_uncertainty({}, None, cur, cur['obstacles'][0], times, 10.0)
        normals_perp = np.tile(np.array([0.0, 1.0, 0.0]), (len(times), 1))
        sig_perp = directional_uncertainty(normals_perp, times, 10.0, *u)
        # Must anticipate isotropic coasting->unresolved box expansion along +y (>= 0.40 m at 2.5 s).
        self.assertGreaterEqual(float(sig_perp[-1]), 0.40)

    def test_governed_reference_zero_undershoot_and_goal_cap(self):
        goal = np.array([4.5, 0.0, 1.2])
        source = Spline(3, np.arange(-3, 64) * 0.2, np.linspace([0.0, 0.0, 1.2], goal, 63), 10.0, 1)
        # Case 1: Braking to scale=0 with lagging measured state (mx < 0).
        state = np.array([[0.25, 0.0, 1.2], [0.18, 0.0, 0.0], [0.10, 0.0, 0.0]])
        measured = np.array([[0.22, 0.0, 1.2], [0.14, 0.0, 0.0], [0.08, 0.0, 0.0]])
        ref, _ = governed_reference(source, 10.1, state, 3.0, goal, 0.75, 0.45, 0.45, scale=0.0, measured=measured)
        x = BSpline(ref.u, ref.points[:, 0], 3)
        vx = x(np.linspace(ref.u[3], ref.u[-4], 301), nu=1)
        self.assertGreaterEqual(float(vx.min()), -1e-9)
        bounds = nominal_bounds(ref)
        self.assertLessEqual(bounds[0], 0.75 + 1e-6)
        self.assertLessEqual(bounds[1], 0.45 + 1e-6)
        self.assertLessEqual(bounds[2], 0.45 + 1e-6)

        # Case 2: Goal approach with leading measured state (mx > 0) must not overshoot and reverse.
        state_g = np.array([[4.44, 0.0, 1.2], [0.05, 0.0, 0.0], [-0.02, 0.0, 0.0]])
        meas_g = np.array([[4.46, 0.0, 1.2], [0.06, 0.0, 0.0], [-0.01, 0.0, 0.0]])
        ref_g, _ = governed_reference(source, 10.1, state_g, 3.0, goal, 0.75, 0.45, 0.45, scale=0.85, measured=meas_g)
        xg = BSpline(ref_g.u, ref_g.points[:, 0], 3)
        vxg = xg(np.linspace(ref_g.u[3], ref_g.u[-4], 301), nu=1)
        self.assertGreaterEqual(float(vxg.min()), -1e-9)

    def test_launch_hover_backward_drift_clamped_only_when_no_active_curve(self):
        from test_static_free_space import StaticNodeTests

        node, module, ros = StaticNodeTests().setup_node()
        node.manage_source = True
        node.execution_enabled = True
        node.refiner.tracking_mode = 'governed'
        node.refiner.nominal_speed = 0.75
        node.refiner.nominal_acc = node.refiner.nominal_jerk = 0.45
        node.goal = np.array([4.5, 0.0, 1.2])
        # Simulate 6b #750 hover drift: vx = -0.0185 m/s, ax = -0.0035 m/s^2.
        node.estimator.stamp = 75.072
        node.estimator.position = np.array([0.0089, -0.0110, 1.2])
        node.estimator.velocity = np.array([-0.0185, 0.0102, 0.0])
        node.estimator.acceleration = np.array([-0.0035, -0.0020, 0.0])
        node.estimator.acceleration_valid = True

        # Verify raw estimator would step backward in x.
        raw = node.estimator.at(75.100, 75.200, None)
        self.assertLess(float(raw[1, 0]), -0.01)
        self.assertLess(float(raw[0, 0]), float(node.estimator.position[0]))

        # Exercise the node's launch-slot state clamp directly via refine_timer setup:
        # install valid grid, spline, prediction, and mock refine to inspect passed state.
        grid = _empty_grid(75.100)
        node.grid = grid
        node.grid_error = None
        source = Spline(3, np.arange(-3, 64) * 0.2, np.linspace([0.0, 0.0, 1.2], [4.5, 0.0, 1.2], 63), 75.0, 1)
        node.cache.spline = source
        node.cache.prediction = _pred(75.100, [])
        ros.Time.now.return_value.to_sec.return_value = 75.100
        seen = {}
        orig_refine = node.refiner.refine

        def spy_refine(*a, **kw):
            seen['state'] = kw['state'].copy()
            return orig_refine(*a, **kw)

        node.refiner.refine = spy_refine
        node.request_source = lambda now: None
        node.publish_diagnostics = lambda *a, **k: None
        node.backups = None
        node.tick(NS(current_expected=NS(to_sec=lambda: 75.100)))
        self.assertIn('state', seen)
        # Backward longitudinal drift along goal direction is clamped to >= 0; position not stepped back.
        fwd = node.goal - node.estimator.position
        fwd = fwd / float(np.linalg.norm(fwd))
        self.assertGreaterEqual(float(seen['state'][1] @ fwd), -1e-9)
        self.assertGreaterEqual(float(seen['state'][2] @ fwd), -1e-9)
        self.assertGreaterEqual(float((seen['state'][0] - node.estimator.position) @ fwd), -1e-9)

    def test_no_conflict_stays_unchanged_with_zero_qp(self):
        r = C.Refiner(budget=0.075, require_static=True)
        r.tracking_mode = 'governed'
        r.nominal_speed = 0.75
        r.nominal_acc = r.nominal_jerk = 0.45
        r.tracking_scale = 0.85
        r.forward_multi = r.active_set_qp = r.cautious_crossing = r.known_braking = True
        goal = np.array([4.5, 0.0, 1.2])
        source = Spline(3, np.arange(-3, 64) * 0.2, np.linspace([0.0, 0.0, 1.2], goal, 63), 10.0, 1)
        state = np.array([[0.5, 0.0, 1.2], [0.4, 0.0, 0.0], [0.0, 0.0, 0.0]])
        r.tracking_measured = state.copy()
        pred = _pred(10.0, [dict(id=1, position=[2.0, 2.2, 0.8], velocity=[0.0, 0.1, 0.0])])
        out = r.refine(source, pred, 10.0, True, _empty_grid(10.0), state=state, goal=goal, start_time=10.1, timeout=0.065)
        self.assertEqual(out['status'], 'UNCHANGED_CANDIDATE', out.get('reason'))
        self.assertEqual(out['qp_count'], 0)
        self.assertLess(float(np.abs(out['candidate'].points[:, 1]).max()), 1e-6)

    def test_refiner_history_resets_across_sessions(self):
        r1 = C.Refiner(budget=0.075, require_static=True)
        r2 = C.Refiner(budget=0.075, require_static=True)
        for r in (r1, r2):
            r.tracking_mode = 'governed'
            r.nominal_speed = 0.75
            r.nominal_acc = r.nominal_jerk = 0.45
            r.tracking_scale = 0.85
            r.forward_multi = r.active_set_qp = r.cautious_crossing = r.known_braking = True
        goal = np.array([4.5, 0.0, 1.2])
        source = Spline(3, np.arange(-3, 64) * 0.2, np.linspace([0.0, 0.0, 1.2], goal, 63), 10.0, 1)
        state = np.array([[2.0, -0.5, 1.2], [0.3, 0.0, 0.0], [0.0, 0.0, 0.0]])
        r1.tracking_measured = state.copy()
        r2.tracking_measured = state.copy()
        p1 = _pred(10.0, [dict(id=5, position=[3.5, -1.0, 0.8], velocity=[0.0, -0.50, 0.0])], session='s1')
        p2 = _pred(10.2, [dict(id=5, position=[3.5, -1.1, 0.8], velocity=[0.0, -0.10, 0.0])], session='s2')
        r1.refine(source, p1, 10.0, True, _empty_grid(10.0), state=state, goal=goal, start_time=10.1, timeout=0.065)
        out_switch = r1.refine(source, p2, 10.2, True, _empty_grid(10.2), state=state, goal=goal, start_time=10.3, timeout=0.065)
        out_fresh = r2.refine(source, p2, 10.2, True, _empty_grid(10.2), state=state, goal=goal, start_time=10.3, timeout=0.065)
        # First refine() call in new session s2 must NOT inherit s1 velocity history.
        self.assertAlmostEqual(out_switch['prediction_shift_m'], out_fresh['prediction_shift_m'], places=9)
        self.assertEqual(len(r1._track_history[5]), 1)


if __name__ == '__main__':
    unittest.main()
