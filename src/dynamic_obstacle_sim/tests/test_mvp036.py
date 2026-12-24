import unittest

import numpy as np
from scipy import sparse
from dynamic_obstacle_sim.candidate_refiner import solve_active_set


class ActiveSetTests(unittest.TestCase):
    def test_known_optimum_and_one_sided_halfspace(self):
        # Construct KKT optimum with one active separating plane and coupled axes.
        h = np.array([[4., 1.], [1., 2.]])
        x = np.array([.25, .75])
        a = sparse.csc_matrix([[1., 0.], [0., 1.], [1., 1.]])
        lo = np.array([-.5, -.8, 1.])
        hi = np.array([.5, .8, np.inf])
        result = solve_active_set(sparse.triu(h, format='csc'), np.ones(2)-h@x,
                                  a, lo, hi, .012)
        self.assertEqual(result.info.status_val, 1)
        np.testing.assert_allclose(result.x, x, atol=1e-10, rtol=0.)
        self.assertLess(result.info.prim_res, 1e-9)

    def test_infeasible_intersection_fails_closed(self):
        result = solve_active_set(sparse.eye(2), np.zeros(2),
                                  sparse.csc_matrix([[1., 0.], [1., 0.], [0., 1.]]),
                                  np.array([1., -1., -1.]), np.array([2., 0., 1.]), .012)
        self.assertNotEqual(result.info.status_val, 1)

    def test_uncertain_nearby_track_delays_reacceleration(self):
        from dynamic_obstacle_sim.candidate_refiner import crossing_scale
        state = np.zeros((3, 3))
        track = dict(position=[1., 1., 0.], bounded_risk=True)
        self.assertEqual(crossing_scale(.85, state, [track]), .04)
        self.assertEqual(crossing_scale(0., state, [track]), 0.)
        self.assertEqual(crossing_scale(.85, state, []), .85)
        track['bounded_risk'] = False
        self.assertEqual(crossing_scale(.85, state, [track]), .85)

    def test_camera_bearing_uses_visual_track_only(self):
        from dynamic_obstacle_sim.candidate_refiner import crossing_yaw
        p = np.array([1., 1., 1.])
        self.assertEqual(crossing_yaw(p, []), [])
        self.assertEqual(crossing_yaw(p, [dict(position=p)]), [])
        boxes = [dict(position=[-4., 1., 0.]), dict(position=[2., 2., 0.])]
        self.assertAlmostEqual(crossing_yaw(p, boxes)[0], np.pi/4)

    def test_launch_scale_releases_and_never_overrides_recovery(self):
        from dynamic_obstacle_sim.candidate_refiner import crossing_scale
        origin = np.array([2., -1., 1.2])
        state = np.zeros((3, 3))
        state[0] = origin
        self.assertEqual(crossing_scale(.85, state, [], origin), .44)
        self.assertEqual(crossing_scale(.2, state, [], origin), .2)
        state[0, 0] += .46
        self.assertEqual(crossing_scale(.85, state, [], origin), .85)

    def test_motion_certificate_preserves_interior_stop(self):
        from dynamic_obstacle_sim.candidate_refiner import Spline, moves_without_internal_stop
        knots = np.arange(-3., 5.)
        points = np.zeros((4, 3))
        points[:, 0] = [0., 1., 1., 0.]
        self.assertFalse(moves_without_internal_stop(Spline(3, knots, points.copy(), 1., 1)))
        points[:, 1] = np.arange(4.) * 1e-4
        self.assertTrue(moves_without_internal_stop(Spline(3, knots, points, 1., 1)))

    def test_sideways_tracking_scale(self):
        from dynamic_obstacle_sim.candidate_refiner import crossing_scale
        state = np.zeros((3, 3))
        goal = np.array([4., 0., 0.])
        side = [dict(position=[0., 3., 0.])]
        self.assertEqual(crossing_scale(.85, state, side, goal=goal), .55)
        self.assertEqual(crossing_scale(.25, state, side, goal=goal), .25)
        self.assertEqual(crossing_scale(.85, state, [], goal=goal), .85)
        self.assertEqual(crossing_scale(.85, state, [dict(position=goal)], goal=goal), .85)

    def test_rear_track_preserves_forward_reference(self):
        from dynamic_obstacle_sim.candidate_refiner import crossing_scale, crossing_ahead
        goal = np.array([0., 4., 1.])
        state = np.zeros((3, 3))
        track = dict(position=[1., -1., 0.], bounded_risk=True)
        self.assertFalse(crossing_ahead(state[0], goal, track))
        self.assertEqual(crossing_scale(.85, state, [track], goal=goal), .55)
        track['position'][1] = 1.
        self.assertTrue(crossing_ahead(state[0], goal, track))
        self.assertEqual(crossing_scale(.85, state, [track], goal=goal), .04)

    def test_positive_subnanosecond_lease_checks_both_endpoints(self):
        from test_stage_G_conflict import crossing
        from dynamic_obstacle_sim.collision_monitor import Spline, assess
        pred = crossing(2.)
        center = np.asarray(pred['obstacles'][0]['positions'][0])
        for shift, expected in [(0., 'NOMINAL_CONFLICT'), (4., 'NOMINAL_CLEAR')]:
            points = np.tile(center + [shift, 0., 0.], (4, 1))
            curve = Spline(3, np.arange(-3., 5.), points, 10., 1)
            result = assess(curve, pred, 10., .4, True, margin=.1, check_start=10.,
                            horizon=np.nextafter(10., 11.) - 10., step=.01)
            self.assertEqual(result['status'], expected)

    def test_expiry_refresh_requeries_tracker_without_early_retirement(self):
        from pathlib import Path
        import runpy
        from unittest.mock import Mock, patch
        import threading
        node_type = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                                       'scripts/visual_depth_tracker.py'))['VisualDepthNode']
        node = node_type.__new__(node_type)
        node.lock = threading.RLock()
        node.expiry_refresh = True
        node.last_prediction_time = None
        node.core = Mock(stamp=85.314)
        node.core.predict.side_effect = [
            dict(obstacles=[dict(observation_time=82.418)]),
            dict(obstacles=[dict(observation_time=85.38)])]
        node.publish_prediction = Mock()
        with patch('rospy.Time.now') as clock:
            clock.return_value.to_sec.return_value = 85.4
            node.tick(None)
            clock.return_value.to_sec.return_value = 85.417
            node.refresh_due(None)
            self.assertEqual(node.publish_prediction.call_count, 1)
            clock.return_value.to_sec.return_value = 85.418
            node.refresh_due(None)
            node.tick(None)
            self.assertEqual(node.publish_prediction.call_count, 2)
            self.assertAlmostEqual(node.next_expiry, 88.38)

    def test_continuation_clearance_reserve_triggers_single_replan_or_fails_closed(self):
        from pathlib import Path
        import runpy
        import time
        from unittest.mock import Mock
        node_type = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                                       'scripts/dynamic_candidate_refiner.py'))['Node']
        for mode in ('succeed', 'succeed_risk_state', 'fail_no_candidate', 'low_budget', 'wrong_status'):
            node = node_type.__new__(node_type)
            node.require_static = True
            node.aligned = True
            node.refiner = Mock()
            good_cand = dict(status='DYNAMIC_CANDIDATE', reason='replanned_ok',
                             candidate=object(), dynamic_verified=True, static_verified=True)
            node.refiner.refine = Mock(
                return_value=good_cand if mode.startswith('succeed') else dict(
                    status='REJECTED', reason='no_verified_candidate', candidate=None,
                    dynamic_verified=False, static_verified=False))
            change_status = ('submission_risk_state_changed' if mode == 'succeed_risk_state'
                             else 'submission_clearance_reserve')
            result = dict(
                status='DYNAMIC_CANDIDATE' if mode == 'wrong_status' else 'CONTINUATION',
                reason='recertified_active_segment',
                publication_check=dict(submission_change_status=change_status),
            )
            deadline = time.perf_counter() + (0.005 if mode == 'low_budget' else 0.050)
            got = node._replan_continuation_on_reserve(
                result, object(), dict(stamp=10.0), 10.0, object(),
                object(), [4.5, 0.0, 1.2], None, 10.1, deadline)
            if mode.startswith('succeed'):
                self.assertIsNotNone(got)
                self.assertEqual(got['status'], 'DYNAMIC_CANDIDATE')
                self.assertTrue(result['continuation_replan_attempted'])
                self.assertEqual(node.refiner.refine.call_count, 1)
            elif mode == 'fail_no_candidate':
                self.assertIsNone(got)
                self.assertTrue(result['continuation_replan_attempted'])
                self.assertEqual(node.refiner.refine.call_count, 1)
            else:
                self.assertIsNone(got)
                self.assertFalse(result.get('continuation_replan_attempted', False))
                self.assertEqual(node.refiner.refine.call_count, 0)

    def test_wall_ceiling_phantom_not_promoted_dynamic_in_forward_multi(self):
        from dynamic_obstacle_sim.visual_tracking import VisualTracker
        vt = VisualTracker()
        vt.forward_multi = True
        for k in range(12):
            t = 10.0 + k * 0.05
            vt.update([
                dict(position=np.array([4.43 - 0.05 * k, -5.18, 2.83]), size=np.array([0.6, 0.6, 0.5])),
                dict(position=np.array([3.60, -1.50 + 0.025 * k, 0.90]), size=np.array([0.6, 0.6, 1.6])),
            ], t)
        dyn_positions = [vt.tracks[oid]['x'][:3] for oid in vt.dynamic_ids]
        self.assertEqual(len(dyn_positions), 1)
        self.assertAlmostEqual(dyn_positions[0][0], 3.60, delta=0.2)

    def test_v5_compact_observed_vs_full_lost_expansion_and_validation(self):
        from dynamic_obstacle_sim.visual_tracking import VisualTracker
        from dynamic_obstacle_sim.collision_monitor import validate_prediction
        vt = VisualTracker()
        vt.forward_multi = True
        vt.compact_observed_v5 = True
        for k in range(12):
            t = 10.0 + k * 0.05
            vt.update([dict(position=np.array([2.5, -0.5 + 0.025 * k, 0.9]), size=np.array([0.6, 0.6, 1.6]))], t)
        pred_obs = vt.predict(10.55)
        self.assertEqual(pred_obs['prediction_version'], 5)
        o_obs = pred_obs['obstacles'][0]
        self.assertEqual(o_obs['tracking_state'], 'observed')
        # Observed 3s box is compact (< 1.25 m vs ~1.80 m in v4) yet >= measured + 0.16 m
        self.assertGreaterEqual(o_obs['size'][0], o_obs['measured_size'][0] + 0.16 - 1e-6)
        self.assertLess(o_obs['sizes'][-1][0], 1.25)
        pred_obs_val = dict(pred_obs, stamp=10.55, frame='map', obstacles=[
            dict(o_obs, observation=o_obs['observation_time'], state=o_obs['state_time'])])
        validate_prediction(pred_obs_val, 10.55, 0.2, 'map')
        # Short coasting (0.12 s, 1 missed frame) must stay compact without a 2x jump
        vt.stamp = 10.67
        pred_coast = vt.predict(10.67)
        o_coast = pred_coast['obstacles'][0]
        self.assertEqual(o_coast['tracking_state'], 'coasting')
        self.assertLess(o_coast['sizes'][-1][0], 1.25)
        pred_coast_val = dict(pred_coast, stamp=10.67, frame='map', obstacles=[
            dict(o_coast, observation=o_coast['observation_time'], state=o_coast['state_time'])])
        validate_prediction(pred_coast_val, 10.67, 0.2, 'map')
        # When unobserved (age > 0.2 s), v5 falls back to full 3x progressive expansion
        vt.stamp = 11.2
        pred_lost = vt.predict(11.2)
        o_lost = pred_lost['obstacles'][0]
        self.assertNotEqual(o_lost['tracking_state'], 'observed')
        self.assertAlmostEqual(o_lost['size_cap'][0], o_lost['measured_size'][0] + 2 * min(o_lost['measured_size'][:2]), places=5)
        pred_lost_val = dict(pred_lost, stamp=11.2, frame='map', obstacles=[
            dict(o_lost, observation=o_lost['observation_time'], state=o_lost['state_time'])])
        validate_prediction(pred_lost_val, 11.2, 0.2, 'map')
