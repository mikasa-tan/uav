"""Step 10.5. Synthetic development inputs only, no simulator or sensor truth."""
import time
import unittest
from unittest.mock import patch
import numpy as np

from test_perception_v7 import normalized
import test_static_free_space as static
from test_stage_A_reference import free_grid
from test_visual_tracking import detection
from dynamic_obstacle_sim.candidate_fallback import BackupManager
from dynamic_obstacle_sim.candidate_refiner import Refiner, span_matrices
from dynamic_obstacle_sim.collision_monitor import Spline, assess
from dynamic_obstacle_sim.tracking_brake import TrackingBrakeGenerator
from dynamic_obstacle_sim.tracking_reference import standard_profile, nominal_bounds
from dynamic_obstacle_sim.visual_tracking import VisualTracker

STATE = np.array([[0., 0., 1.2], [0., 0., 0.], [0., 0., 0.]])
GOAL = np.array([2., 0., 1.2])


def planner():
    r = Refiner(require_static=True, budget=.075)
    r.tracking_mode = 'governed'
    r.nominal_speed = r.nominal_acc = r.nominal_jerk = .17
    r.tracking_measured = STATE.copy()
    return r


def crossing(x, convert=normalized):
    tracker = VisualTracker()
    for k in range(21):
        tracker.update([detection([x, -2.+k*.025, .8])], 9.+.05*k)
    return convert(tracker.predict(10.))


def grid_for(p):
    grid = free_grid(10.)
    grid.evidence_reason = 'depth_static_separated'
    grid.scene_session = p['scene_session']
    grid.scene_sequence = p['scene_sequence']
    grid.separation_version = 6
    grid.active_risk_ids = [o['id'] for o in p['obstacles']]
    return grid


def check(curve, pred, step=.01):
    return assess(curve, pred, 10., .4, True, margin=.1, check_start=curve.start,
                  horizon=curve.end-curve.start, step=step)


class ConflictTests(unittest.TestCase):
    def test_far_and_crossing(self):
        source = standard_profile(STATE, GOAL, 10., .17, .17, .17)
        for x in (4.1, 1.65):
            p = crossing(x)
            self.assertEqual(len(p['obstacles']), 1)
            g = grid_for(p)
            out = planner().refine(source, p, 10., True, g, STATE, GOAL, None, 10.1)
            c = out['candidate']
            self.assertIsNotNone(c, out['attempts'])
            if x == 4.1:
                self.assertEqual(out['qp_count'], 0)
                self.assertIs(c, out['reference'])
                continue
            self.assertEqual(out['baseline_status'], 'NOMINAL_CONFLICT')
            self.assertGreater(out['solver_calls'][-1]['dynamic_rows'], 0)
            self.assertGreater(np.max(abs(c.points-out['reference'].points)), .01)
            a = check(c, out['solve_prediction'])
            self.assertTrue(a['full_window'] and a['clearance_lower_bound'] > 0.)
            self.assertEqual(a['status'], 'NOMINAL_CLEAR')
            self.assertTrue(g.verify(span_matrices(c), c.points)[0])
            self.assertLessEqual(max(nominal_bounds(c)), .17001)
            self.assertFalse(out['execution_authorized'])

    def test_between_samples(self):
        # Nearest face passes within 0.499 m at t=10.15, outside at both ends.
        c = Spline(3, np.arange(-3, 5)*.1, np.tile([0.,0.,1.5], (4,1)), 10.1, 0)
        p = static.prediction([.799, -1.2, 1.5], [0., 8., 0.])
        coarse = check(c, p, .1)
        self.assertGreater(coarse['clearance_sampled_min'], 0.)
        self.assertEqual(coarse['reason'], 'between_samples_unresolved')
        self.assertEqual(check(c, p)['status'], 'NOMINAL_CONFLICT')

    def test_prediction_gate(self):
        source = standard_profile(STATE, GOAL, 10., .17, .17, .17)
        p = crossing(4.1)
        short = dict(p, offsets=p['offsets'][:26])
        short['obstacles'] = [dict(o, positions=o['positions'][:26], sizes=o['sizes'][:26])
                              for o in p['obstacles']]
        for bad in (None, short, dict(p, offsets=[]), dict(p, stamp=9.79),
                    dict(p, stamp=np.nan), dict(p, stamp=10.01), dict(p, frame='world'),
                    dict(p, status='empty', obstacles=[])):
            out = planner().refine(source, bad, 10., True, grid_for(p), STATE, GOAL, None, 10.1)
            self.assertIsNone(out['candidate'], out['reason'])
            self.assertFalse(out['execution_authorized'])

    def test_retry_cannot_borrow_clearance(self):
        n, module, _ = static.StaticNodeTests().setup_node()
        c = Spline(3, np.arange(-3,34)*.1, np.tile([0.,0.,1.5], (33,1)), 10.1, 1)
        old, mid, hit = [static.prediction([x,0.,1.5], [0.,0.,0.], t)
                         for x,t in ((.84,9.96), (2.,9.98), (.77,10.))]
        self.assertEqual(check(c, hit)['status'], 'NOMINAL_CONFLICT')
        n.cache.prediction = mid
        result = dict(solve_prediction=old, candidate=c, submission_deadline=time.perf_counter()+.1,
                      clearance_lower_bound=check(c, old)['clearance_lower_bound'])
        def race(*args, **kwargs):
            report = assess(*args, **kwargs)
            if n.cache.prediction is mid:
                n.cache.prediction = hit
                n.prediction_token += 1
            return report
        with patch.object(module, 'assess', side_effect=race):
            with n.submission_transaction(result, n.grid, n.grid_token, old,
                                          n.prediction_token, n.revision) as checked:
                self.assertEqual(result['submission_recheck_attempts'], 2)
                self.assertEqual(checked[-1], 'latest_prediction_recheck_failed:box_overlap_witness')

    def test_stale_at_commit(self):
        n, module, ros = static.StaticNodeTests().setup_node()
        n.execution_enabled = True
        n.cache.prediction = static.prediction([0.,5.,1.5], [0.,0.,0.], 9.801)
        now = [10.]
        ros.Time.now.return_value.to_sec.side_effect = lambda: now[0]
        original = n.recheck_updated_inputs
        def elapse(*args):
            checked = original(*args)
            self.assertIsNone(checked[-1])
            now[0] = 10.002
            return checked
        n.recheck_updated_inputs = elapse
        with patch.object(module,'live_markers'), patch.object(module,'verified_markers'):
            n.tick(None)
        self.assertFalse(n.permit_pub.publish.called)
        self.assertIn('prediction_stale', n.report_pub.publish.call_args.args[0].reason)

    def test_governed_brake(self):
        r = planner()
        state = STATE.copy()
        state[1,0] = .1
        m = BackupManager(generator=TrackingBrakeGenerator())
        self.addCleanup(m.shutdown)
        g = free_grid(10.)
        far = static.prediction([2.,-1.5,.8], [0.,.5,0.])
        epoch = (1,0,0)
        args = dict(start=10.1, period=.1, state=state, pred=far, grid=g,
                    now=10., settings=r, epoch=epoch)
        def take(**kwargs):
            return m.take(**{**args, 'measured_state': state, **kwargs})
        self.assertIsNone(take()[0])
        m.prepare_now(**args)
        brake, why = take()
        self.assertEqual(why, 'backup_ready')
        self.assertTrue(brake['dynamic_report']['full_window'] and brake['static_verified'])
        near = static.prediction([.1,-1.5,.8], [0.,.5,0.])
        self.assertEqual(check(brake['candidate'], near)['status'], 'NOMINAL_CONFLICT')
        self.assertIn('fallback_dynamic', take(pred=near)[1])
        for change in (dict(epoch=(1,0,1)), dict(start=10.2), dict(period=.2),
                       dict(pred=static.prediction([2.,-1.5,.8], [0.,.5,0.], 9.99)),
                       dict(pred=dict(far, scene_session='other')),
                       dict(measured_state=np.full((3,3),np.nan)), dict(state=np.full((3,3),np.nan))):
            with self.subTest(change=change):
                self.assertIsNone(take(**change)[0])
        m.invalidate()
        self.assertIsNone(take()[0])

    def test_jerk_change_of_variables(self):
        from dynamic_obstacle_sim.candidate_refiner import jerk_coordinates, fixed_qp_matrices
        knots = tuple(np.arange(-3,34)*.1)
        d, t, p = jerk_coordinates(knots)
        np.testing.assert_allclose((d@t).toarray(), np.eye(90), atol=1e-10)
        x = np.linspace(-.17,.17,90)
        h = fixed_qp_matrices(knots)[3][9:,9:]
        q = np.linspace(-.9,1.,90)
        sym = p.toarray()
        sym += np.triu(sym,1).T
        self.assertAlmostEqual(.5*x@sym@x+(t.T@q)@x, (t@x)@h@(t@x)+q@(t@x), places=10)

    def test_box_and_crossing(self):
        from dynamic_obstacle_sim.static_free_space import FreeGrid
        source = standard_profile(STATE, GOAL, 10., .17, .17, .17)
        p = crossing(1.65)
        cells = np.zeros((50,40,30), np.int8)
        cells[30:32,18:22,5:15] = 100
        grid = FreeGrid(static.message(cells), .4, .1)
        result = planner().refine(source, p, 10., True, grid, STATE, GOAL, None, 10.1)
        c = result['candidate']
        self.assertIsNotNone(c, result['attempts'])
        self.assertGreater(result['solver_calls'][-1]['dynamic_rows'], 0)
        self.assertTrue(grid.verify(span_matrices(c), c.points)[0])
        self.assertTrue(result['dynamic_verified'])
        cells[25:27,18:22,5:15] = 100
        blocked = FreeGrid(static.message(cells), .4, .1)
        self.assertFalse(blocked.verify(span_matrices(c), c.points)[0])
        rejected = planner().refine(source, p, 10., True, blocked, STATE, GOAL, None, 10.1)
        self.assertIsNone(rejected['candidate'])
        self.assertFalse(rejected['static_verified'])

    def managed_node(self, pred):
        from types import SimpleNamespace as NS
        n, module, ros = static.StaticNodeTests().setup_node()
        n.refiner = planner()
        n.execution_enabled = n.manage_source = n.async_workers = True
        n.source = module.SourceSession()
        n.goal = GOAL.copy()
        n.cache.spline = standard_profile(STATE, GOAL, 10., .17, .17, .17)
        n.cache.prediction = pred
        n.grid = grid_for(pred)
        n.odom = NS(header=NS(frame_id='map',stamp=NS(to_sec=lambda:10.)),
                    pose=NS(pose=NS(position=NS(x=0., y=0., z=1.2))),
                    twist=NS(twist=NS(linear=NS(x=0., y=0., z=0.))))
        n.estimator.update(10., *STATE[:2])
        n.backups = BackupManager(generator=TrackingBrakeGenerator())
        self.addCleanup(n.backups.shutdown)
        n.publish_diagnostics = lambda item: None
        return n, module, ros

    def test_permit_then_approach_revokes(self):
        p = crossing(1.65)
        n, _, ros = self.managed_node(p)
        n.tick(None)
        report = n.report_pub.publish.call_args.args[0]
        self.assertEqual(report.status, 'DYNAMIC_CANDIDATE', report.reason)
        self.assertTrue(n.permit_pub.publish.called)
        self.assertEqual(len(n.issued), 1)
        ros.Time.now.return_value.to_sec.return_value = 10.01
        hit = crossing(.1)
        hit['scene_session'] = p['scene_session']
        o = hit['obstacles'][0]
        o['position'][1] += 1.5
        o['positions'][:,1] += 1.5
        hit['scene_sequence'] += 1
        n.cache.set_prediction(hit, 10.01)
        n.prediction_token += 1
        n.safety_tick(None)
        self.assertFalse(n.issued)
        self.assertTrue(n.cancel_pub.publish.called)

    def test_no_safe_candidate_no_lease(self):
        p = crossing(.1)
        n, _, _ = self.managed_node(p)
        bad = n.refiner.refine(n.cache.spline, p, 10., True, n.grid, STATE, GOAL, None, 10.1)
        self.assertEqual(bad['baseline_status'], 'NOMINAL_CONFLICT')
        self.assertIsNone(bad['candidate'])
        n.tick(None)
        self.assertIn('backup_unavailable_before_motion:fallback_dynamic',
                      n.report_pub.publish.call_args.args[0].reason)
        self.assertFalse(n.issued)
        self.assertFalse(n.permit_pub.publish.called)

    def test_forced_planning_failure_uses_certified_backup_only(self):
        n, _, _ = self.managed_node(crossing(1.65))
        with patch.object(n.refiner, 'refine', return_value=dict(
                status='REJECTED', reason='forced_solve_failure', candidate=None)):
            n.tick(None)
        report = n.report_pub.publish.call_args.args[0]
        self.assertEqual(report.status, 'FALLBACK_BRAKE', report.reason)
        self.assertTrue(report.static_verified and report.dynamic_verified)
        self.assertTrue(n.permit_pub.publish.called)

    def test_pending_prediction_preempts_commit(self):
        p = crossing(4.1)
        n, _, ros = self.managed_node(p)
        original = n.recheck_updated_inputs
        def arrive(*args):
            checked = original(*args)
            if n.prediction_token == 0:
                self.assertIsNone(checked[-1])
                n.pending_prediction = (dict(p, valid=False, stamp=10.001), time.monotonic())
                ros.Time.now.return_value.to_sec.return_value = 10.002
            return checked
        n.recheck_updated_inputs = arrive
        n.tick(None)
        self.assertFalse(n.permit_pub.publish.called)
        self.assertFalse(n.issued)

    def test_expiry_in_unlocked_recheck(self):
        for kind in ('map','state','observation'):
            with self.subTest(kind=kind):
                p = crossing(4.1)
                n, _, ros = self.managed_node(p)
                if kind == 'map':
                    n.grid.stamp = 9.001
                elif kind == 'state':
                    n.estimator.stamp = 9.801
                else:
                    p['obstacles'][0]['observation'] = 7.001
                original = n.recheck_updated_inputs
                def elapse(*args):
                    checked = original(*args)
                    self.assertIsNone(checked[-1])
                    ros.Time.now.return_value.to_sec.return_value = 10.002
                    return checked
                n.recheck_updated_inputs = elapse
                n.tick(None)
                self.assertFalse(n.permit_pub.publish.called)
                self.assertIn(n.report_pub.publish.call_args.args[0].reason,
                              ('map_stale','moving_state_stale','invalid_or_stale_obstacle'))

    def test_trajectory_send_is_not_authorization(self):
        for mode in ('expiry','prediction','start','token','clock'):
            with self.subTest(mode=mode):
                p = crossing(4.1)
                n, _, ros = self.managed_node(p)
                if mode == 'expiry':
                    p['obstacles'][0]['observation'] = 7.001
                if mode == 'prediction':
                    p['stamp'] -= .199
                    o = p['obstacles'][0]
                    o['state'] -= .199
                    o['observation'] -= .199
                def delay(_):
                    if mode == 'token':
                        n.prediction_token += 1
                    else:
                        ros.Time.now.return_value.to_sec.return_value = {
                            'expiry': 10.002, 'prediction': 10.002, 'start': 10.101, 'clock': 9.999}[mode]
                n.trajectory_pub.publish.side_effect = delay
                n.tick(None)
                self.assertTrue(n.trajectory_pub.publish.called)
                self.assertFalse(n.permit_pub.publish.called)
                self.assertFalse(n.issued)
                self.assertIsNone(n.last_candidate)
                self.assertIsNone(n.slots.last_committed)
                count = 3 if mode == 'token' else 1
                self.assertEqual(n.next_id, count)
                self.assertEqual([call.args[0].data for call in n.cancel_candidate_pub.publish.call_args_list], list(range(count)))
                if mode != 'clock': n.cancel_pub.publish.assert_not_called()
                self.assertFalse(n.report_pub.publish.call_args.args[0].execution_authorized)
