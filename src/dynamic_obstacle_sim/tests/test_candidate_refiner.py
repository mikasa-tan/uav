"""Real QP solves, independent curve checks, and causal CV-to-candidate integration."""
import copy
import importlib.util
import json
from pathlib import Path
import sys
import threading
import types
import unittest
from unittest.mock import Mock, patch

import numpy as np
import osqp
from scipy.interpolate import BSpline

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src'))
from dynamic_obstacle_sim.collision_monitor import Spline, assess, Monitor
from dynamic_obstacle_sim.cv_predictor import CVPredictor
from dynamic_obstacle_sim.candidate_refiner import Refiner, crop, span_matrices, derivative_matrix


def straight(start=10.2):
    return Spline(3, np.arange(-3, 24)*.2,
                  [[-2.4+(i-1)*.24, 0., 1.5] for i in range(23)], start, 7)


def prediction(center=(0., -.4, 1.5), velocity=(0., .2, 0.), stamp=10.):
    offsets = np.arange(51)*.1
    p, v = np.asarray(center), np.asarray(velocity)
    return dict(stamp=stamp, frame='map', valid=True, status='ready', offsets=offsets,
                obstacles=[dict(id=0, observation=stamp, position=p, velocity=v,
                    size=[.6, .6, 1.6], radius=.91, positions=p+offsets[:, None]*v)])


def refine(p=None, **settings):
    return Refiner(horizon=4., budget=2., max_speed=3., max_acc=5., **settings).refine(straight(), p or prediction(), 10., True)


class RefinerTests(unittest.TestCase):
    def test_exact_crop_nonuniform_preserves_clock_and_curve(self):
        rng = np.random.default_rng(23)
        s = Spline(3, np.cumsum(rng.uniform(.1, .3, 29)), rng.normal(size=(25, 3)), 10., 8)
        c = crop(s, 10.2, 14., .15, 3.)
        self.assertGreaterEqual(c.start, 10.35-1e-9)
        for t in np.linspace(c.start, c.end, 47):
            np.testing.assert_allclose(c.evaluate(t), s.evaluate(t), atol=1e-12)

    def test_coarse_real_knot_window_and_c2_are_preserved(self):
        rng = np.random.default_rng(5)
        s = Spline(3, np.arange(-3, 10)*1.01146, rng.normal(size=(9,3)), 100., 14)
        c = crop(s, 100.2, 105., .15, 4.)
        self.assertAlmostEqual(c.start, 100.35)
        self.assertAlmostEqual(c.end, 104.35)
        for order in (0,1,2):
            times = np.linspace(c.start,c.end,81)
            np.testing.assert_allclose(BSpline(c.u,c.points,3)(times-c.start+c.u[3],order),
                BSpline(s.u,s.points,3)(times-s.start+s.u[3],order),atol=1e-11)

    def test_subdivision_adds_degrees_of_freedom_without_extrapolation(self):
        s = Spline(3,np.arange(-3,6)*2.,np.array([[i,0.,1.] for i in range(5)]),10.,1)
        c = crop(s,10.,10.95,.15,4.)
        self.assertGreaterEqual(len(c.points),7)
        self.assertLessEqual(c.end,10.95+1e-9)
        for t in np.linspace(c.start,c.end,31):
            np.testing.assert_allclose(c.evaluate(t),s.evaluate(t),atol=1e-12)

    def test_fixed_fast_endpoint_fails_before_qp(self):
        result = Refiner().refine(straight(),prediction(),10.,True)
        self.assertEqual(result['reason'],'fixed_endpoint_speed_exceeds_limit')
        self.assertEqual(result['qp_count'],0)

    def test_bezier_conversion_matches_independent_deboor(self):
        rng = np.random.default_rng(44)
        s = Spline(3, np.cumsum(rng.uniform(.1, .5, 16)), rng.normal(size=(12, 3)), 10., 2)
        for matrix, times in span_matrices(s):
            for u in np.linspace(0, 1, 13):
                weights = np.array([(1-u)**3, 3*u*(1-u)**2, 3*u*u*(1-u), u**3])
                np.testing.assert_allclose(weights@matrix@s.points,
                                          s.evaluate(times[0]+u*(times[-1]-times[0])), atol=2e-12)

    def test_moving_box_conflict_becomes_full_window_clear(self):
        p = prediction(); result = refine(p)
        self.assertEqual(result['baseline_status'], 'NOMINAL_CONFLICT')
        self.assertEqual(result['status'], 'DYNAMIC_CANDIDATE', result)
        self.assertGreater(result['clearance_lower_bound'], 0.)
        self.assertTrue(result['dynamic_verified'])
        self.assertFalse(result['static_verified']); self.assertFalse(result['execution_authorized'])
        c, ref = result['candidate'], result['reference']
        self.assertLessEqual(result['qp_count'], 5)
        for nu in (0, 1, 2):
            ca, ra = BSpline(c.u, c.points, 3), BSpline(ref.u, ref.points, 3)
            np.testing.assert_allclose(ca(c.u[3], nu),ra(ref.u[3], nu), atol=1e-5)
        o = p['obstacles'][0]
        times = np.linspace(c.start, c.end, 4001)
        points = BSpline(c.u, c.points, 3)(times-c.start+c.u[3])
        relative=points-(o['position']+(times-o['observation'])[:, None]*o['velocity'])
        # Independent dense distance to the closest point on a world AABB.
        gaps=np.linalg.norm(relative-np.clip(relative,-np.array(o['size'])/2,np.array(o['size'])/2),axis=1)-.5
        self.assertGreater(gaps.min(), 0.)
        self.assertLessEqual(result['clearance_lower_bound'], gaps.min()+1e-8)
        for nu, maximum in [(1, 3.), (2, 5.)]:
            self.assertLessEqual(np.abs(derivative_matrix(c, nu)@c.points).max(), maximum+1e-5)

    def test_clear_baseline_unchanged_without_solver(self):
        result = refine(prediction(center=(0, 5, 1.5), velocity=(0, 0, 0)))
        self.assertEqual(result['status'], 'UNCHANGED_CANDIDATE')
        self.assertEqual(result['qp_count'], 0)
        np.testing.assert_array_equal(result['candidate'].points, result['reference'].points)

    def test_blocked_reference_terminal_can_move_without_internal_stop(self):
        from test_shadow_source import hovering_start
        from test_static_free_space import message
        from dynamic_obstacle_sim.static_free_space import FreeGrid
        from dynamic_obstacle_sim.shadow_source import prepare_source
        raw=hovering_start();points=raw.points.copy();points[:,0]*=2/3;points[:,2]=1.26
        raw=Spline(3,raw.u,points,9.95,1)
        grid=FreeGrid(message(np.zeros((50,50,21),np.int8),(-1,-2.5,.2),.1),.4,.1)
        source,_=prepare_source(raw,grid,10.,[0,0,1.26],[0,0,0],.4,.6)
        for y in (-2.,-1.5):
            p=prediction(center=(1.35,y,.8),velocity=(0,.5,0))
            r=Refiner(require_static=True,budget=2.,max_speed=.5,max_acc=.8,horizon=4.).refine(source,p,10.05,True,grid)
            self.assertEqual(r['status'],'DYNAMIC_CANDIDATE',r)
            self.assertLess(r['endpoint_clearance'][1],0.)
            self.assertIsNotNone(r['candidate'])
            self.assertTrue(r['moving_without_internal_stop'])
            self.assertEqual(r['endpoint_policy'],'rolling_goal_start_c2')

    def test_stationary_span_and_interior_stop_are_not_continuous_motion(self):
        from dynamic_obstacle_sim.candidate_refiner import moves_without_internal_stop
        stopped=Spline(3,np.arange(-3,6,dtype=float),np.tile([0.,0.,1.],(5,1)),10.,1)
        self.assertFalse(moves_without_internal_stop(stopped))
        self.assertTrue(moves_without_internal_stop(straight()))
        # Cubic Bezier x=(t-.5)^3 has an isolated zero velocity, not a pause interval.
        points=np.array([[-.125,0,1],[.125,0,1],[-.125,0,1],[.125,0,1]])
        template=Spline(3,np.arange(-3,5,dtype=float),np.zeros((4,3)),10.,1)
        controls=np.linalg.solve(span_matrices(template)[0][0],points)
        self.assertFalse(moves_without_internal_stop(Spline(3,template.u,controls,10.,1)))

    def test_stage_timing_covers_qp_success_and_deadline_rejection(self):
        from dynamic_obstacle_sim.stage_timing import STAGES
        r=refine()
        self.assertEqual(set(r['timing_ms']),set(STAGES))
        self.assertGreater(r['timing_ms']['qp_build'],0.)
        self.assertGreater(r['timing_ms']['osqp_solve'],0.)
        self.assertGreater(r['timing_ms']['dynamic_verify'],0.)
        self.assertAlmostEqual(sum(r['timing_ms'].values()),r['processing_ms'],places=6)
        r=Refiner(budget=1e-9).refine(straight(),prediction(),10.,True)
        self.assertEqual(r['reason'],'compute_budget_exceeded')
        self.assertGreater(sum(r['timing_ms'].values()),0.)

    def test_explicit_low_speed_and_acceleration_limits(self):
        s = Spline(3, np.arange(-3, 54)*.2,
                   [[-2+(i-1)*.08, 0., 1.5] for i in range(53)], 10.2, 9)
        p = prediction(center=(-.5, -1.6, 1.5), velocity=(0, 1., 0))
        result = Refiner(budget=2., max_speed=.5, max_acc=.8,horizon=4.).refine(s, p, 10., True)
        self.assertEqual(result['baseline_status'], 'NOMINAL_CONFLICT')
        self.assertEqual(result['status'], 'DYNAMIC_CANDIDATE', result)
        self.assertLessEqual(result['speed_bound'], .5+1e-5)
        self.assertLessEqual(result['acceleration_bound'], .8+1e-5)

    def test_blocked_fixed_start_rejects_not_false_safe(self):
        result = refine(prediction(center=(-2.4, 0, 1.5), velocity=(0, 0, 0)))
        self.assertEqual(result['status'], 'REJECTED')
        self.assertIsNone(result['candidate']); self.assertFalse(result['dynamic_verified'])

    def test_bounded_deformation_can_reject_feasible_global_detour(self):
        self.assertEqual(refine(max_displacement=.05)['status'], 'REJECTED')

    def test_multiple_objects_are_all_checked(self):
        p = prediction()
        other = prediction(center=(.3, -2., 1.5), velocity=(0, 0, 0))['obstacles'][0]
        other['id'] = 2; p['obstacles'].append(other)
        result = refine(p)
        self.assertEqual(result['status'], 'DYNAMIC_CANDIDATE', result)
        if result['candidate'] is not None:
            c = result['candidate']
            r = assess(c, p, 10., .4, True, margin=.1, horizon=c.end-c.start, check_start=c.start, step=.005)
            self.assertEqual(r['status'], 'NOMINAL_CLEAR')
        else:
            self.assertFalse(result['dynamic_verified'])

    def test_future_check_uses_current_input_age(self):
        s = straight(start=10.5); p = prediction(center=(0, 5, 1.5), velocity=(0, 0, 0))
        self.assertEqual(assess(s, p, 10., .4, True)['reason'], 'trajectory_not_started')
        r = assess(s, p, 10., .4, True, horizon=4., check_start=10.5)
        self.assertEqual(r['status'], 'NOMINAL_CLEAR')
        self.assertEqual(assess(s, p, 10.3, .4, True, check_start=10.5)['reason'], 'prediction_stale')
        self.assertEqual(assess(s, p, 10., .4, True, check_start=9.)['reason'], 'invalid_check_start')

    def test_stale_wrong_frame_invalid_and_non_cv_rejected(self):
        for field, value in [('stamp', 9.), ('frame', 'world'), ('valid', False)]:
            p = prediction(); p[field] = value
            self.assertEqual(refine(p)['status'], 'REJECTED')
        p = prediction(); p['obstacles'][0]['positions'][8, 0] += .1
        self.assertEqual(refine(p)['reason'], 'prediction_is_not_consistent_cv')

    def test_prediction_coverage_not_silently_extended(self):
        p = prediction(); p['offsets'] = p['offsets'][:7]
        p['obstacles'][0]['positions'] = p['obstacles'][0]['positions'][:7]
        self.assertEqual(refine(p)['reason'], 'candidate_window_too_short')

    def test_frame_gate_and_deadline(self):
        self.assertEqual(Refiner().refine(straight(), prediction(), 10.)['reason'], 'frame_alignment_unconfirmed')
        r = Refiner(horizon=4., budget=1e-9).refine(straight(), prediction(), 10., True)
        self.assertEqual(r['reason'], 'compute_budget_exceeded'); self.assertIsNone(r['candidate'])

    def test_bad_configuration_and_non_cubic(self):
        for kwargs in [dict(robot_radius=0), dict(margin=-1), dict(budget=float('nan'))]:
            with self.assertRaises(ValueError):
                Refiner(**kwargs)
        s = Spline(2, np.arange(10), np.zeros((7, 3)), 10.2, 1)
        self.assertEqual(Refiner().refine(s, prediction(), 10., True)['reason'], 'require_cubic_ego_spline')

    def test_solver_error_rejects_without_candidate(self):
        with patch('dynamic_obstacle_sim.candidate_refiner.osqp.OSQP', side_effect=osqp.OSQPException(4)):
            result = refine()
        self.assertEqual(result['status'], 'REJECTED')
        self.assertTrue(result['reason'].startswith('solver_error:'))
        self.assertIsNone(result['candidate'])

    def test_causal_noisy_observations_through_existing_cv(self):
        rng = np.random.default_rng(9)
        cv = CVPredictor(horizon=5.)
        for i in range(11):
            t = 9.5+i*.05
            cv.update(t, 'map', 0, 42, i, [dict(id=0, model_name='box', radius=.91, size=[.6, .6, 1.6],
                position=np.array([0., -.4+.2*(t-10), 1.5])+rng.normal(0, [.05, .05, .02]),
                velocity=np.array([0., .2, 0.])+rng.normal(0, [.08, .08, .03]))], t)
        out = cv.predict(10., np.arange(51)*.1)
        self.assertTrue(out['valid'])
        p = dict(stamp=out['query_time'], frame='map', valid=out['valid'], status=out['status'],
                 offsets=out['offsets'], obstacles=[dict(o, observation=o['observation_time']) for o in out['obstacles']])
        r = refine(p)
        self.assertEqual(r['status'], 'DYNAMIC_CANDIDATE', r)
        self.assertEqual(cv.predict(10.3, [0, 5])['status'], 'stale')


class NodeTests(unittest.TestCase):
    def load_node(self):
        ros = Mock(); ros.Time.from_sec.side_effect = lambda value: value
        ros.Time.now.return_value.to_sec.return_value=10.
        ros.Publisher.side_effect = lambda *args,**kwargs: Mock()
        class Report:
            def __init__(self): self.header = types.SimpleNamespace()
        defs = {'rospy': ros}
        for name, fields in {'ego_planner.msg': dict(Bspline=Mock, CandidateExecutionPermit=Mock),
                             'std_msgs.msg': dict(String=str, Int64=types.SimpleNamespace),
                             'plan_env.msg': dict(VoxelMap=Mock),
                             'geometry_msgs.msg': dict(Point=Mock),
                             'visualization_msgs.msg': dict(Marker=Mock, MarkerArray=Mock),
                             'dynamic_obstacle_sim.msg': dict(ObstaclePredictionArray=Mock, CandidateReport=Report)}.items():
            mod = types.ModuleType(name); mod.__dict__.update(fields); defs[name] = mod
        spec = importlib.util.spec_from_file_location('candidate_node_test', ROOT/'scripts/dynamic_candidate_refiner.py')
        module = importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules, defs): spec.loader.exec_module(module)
        module.WallTimer=Mock()
        module.Node.details_pub = Mock()
        return module, ros

    def test_report_never_authorizes_execution_or_static_clearance(self):
        node, _ = self.load_node()
        out = refine()
        msg = node.report_message(out, 10., 7, 0, 10.)
        self.assertTrue(msg.candidate_generated); self.assertTrue(msg.dynamic_verified)
        self.assertFalse(msg.static_verified); self.assertFalse(msg.execution_authorized)
        self.assertEqual(msg.source_traj_id, 7); self.assertEqual(msg.candidate_traj_id, 0)
        rejected = node.report_message(dict(status='REJECTED', reason='stale'), 10., 7, -1, 9.)
        self.assertFalse(rejected.candidate_generated); self.assertFalse(rejected.dynamic_verified)
        self.assertEqual(rejected.candidate_start, 0.)

    def test_node_publishes_only_private_outputs(self):
        node, ros = self.load_node()
        ros.get_param.side_effect = lambda key, default: default
        node.Node()
        self.assertEqual([c.args[0] for c in ros.Publisher.call_args_list],
                         ['~execution_permit', '~submission_events', '~trajectory', '~cancel_before_id', '~cancel_candidate_id', '~report', '~solve_details', '~markers', '~last_verified_markers'])
        self.assertTrue(ros.Publisher.call_args_list[-1].kwargs['latch'])

    def test_visualization_uses_real_curves_and_labels_persistent_pair_as_historical(self):
        module, ros = self.load_node(); ns = types.SimpleNamespace
        class Marker:
            DELETEALL=3; LINE_STRIP=4; ADD=0; TEXT_VIEW_FACING=9
            def __init__(self):
                self.header=ns();self.pose=ns(orientation=ns());self.scale=ns();self.color=ns()
        def point(*p): return ns(**dict(zip('xyz',p)))
        ros.Duration.side_effect=lambda t:t
        source=straight();candidate=crop(source,source.start,source.end,.2,3.)
        result=dict(candidate=candidate,status='UNCHANGED_CANDIDATE')
        with patch.object(module,'Marker',Marker), patch.object(module,'MarkerArray',side_effect=lambda markers:ns(markers=markers)), \
                patch.object(module,'Point',side_effect=point):
            items=module.verified_markers(result,source,10.05,'sim_world').markers
        for marker,spline in zip(items[1:3],(source,candidate)):
            xyz=np.array([[p.x,p.y,p.z] for p in marker.points])
            np.testing.assert_allclose(xyz,[spline.evaluate(t) for t in np.linspace(spline.start,spline.end,100)])
            self.assertEqual(marker.header.frame_id,'sim_world');self.assertEqual(marker.lifetime,0.)
        self.assertGreater(items[1].scale.x,items[2].scale.x)
        self.assertIn('Historical shadow pair',items[-1].text)
        self.assertIn('UNCHANGED_CANDIDATE',items[-1].text)

    def test_publication_rejects_expiry_reset_and_source_replacement(self):
        template = refine()
        for mode, finished, expected in [('good', 10.05, True), ('missed', 10.3, False),
                                          ('stale', 10.15, False), ('replace', 10.05, False),
                                          ('reset', 2., False), ('invalid', 10.05, False)]:
            with self.subTest(mode=mode):
                module, ros = self.load_node()
                node = module.Node.__new__(module.Node)
                node.lock = threading.RLock(); node.cache = Monitor()
                node.revision = node.next_id = 0
                node.session = node.last_index = None
                node.require_static = False; node.grid = None; node.grid_token = 0; node.grid_error = None
                node.cache.set_spline(straight(), 10.)
                p = prediction()
                if mode == 'stale':
                    p = prediction(stamp=9.9)
                node.cache.set_prediction(p, 10.)
                node.refiner = Mock(); node.refiner.lead=.1; node.refiner.max_age = .2; node.refiner.budget = 2.; node.aligned = True
                def solve(*args,**kwargs):
                    if mode == 'replace': node.revision += 1
                    if mode == 'invalid': node.cache.prediction_error = 'invalid'
                    return dict(template)
                node.refiner.refine.side_effect = solve
                node.trajectory_pub = Mock(); node.report_pub = Mock(); node.marker_pub = Mock();node.verified_marker_pub=Mock()
                ros.Time.now.side_effect = [types.SimpleNamespace(to_sec=lambda: 10.),
                                           types.SimpleNamespace(to_sec=lambda: finished),types.SimpleNamespace(to_sec=lambda: finished)]
                with patch.object(module, 'live_markers', return_value=object()), patch.object(module,'verified_markers',return_value=object()), patch.object(module,'solve_details',return_value='{}'):
                    node.tick(None)
                self.assertEqual(node.trajectory_pub.publish.called, expected)
                report = node.report_pub.publish.call_args.args[0]
                self.assertEqual(report.candidate_generated, expected)

    def test_solve_details_preserve_replay_inputs_and_finite_json(self):
        module,_=self.load_node();refiner=Refiner(budget=2.,max_speed=3.,max_acc=5.,horizon=4.)
        s,p=straight(),prediction();r=refiner.refine(s,p,10.,True)
        d=json.loads(module.solve_details(r,s,p,None,10.,10.05,refiner))
        np.testing.assert_array_equal(d['source']['points'],s.points)
        np.testing.assert_array_equal(d['source']['knots'],s.u)
        np.testing.assert_array_equal(d['prediction']['obstacles'][0]['positions'],p['obstacles'][0]['positions'])
        self.assertEqual(d['evaluation_time'],10.);self.assertEqual(d['settings']['max_speed'],3.)
        self.assertEqual(d['status'],'DYNAMIC_CANDIDATE');self.assertFalse(d['execution_authorized'])

    def test_live_view_shows_overlap_rejection_and_updates_even_for_same_curve(self):
        module,ros=self.load_node();ns=types.SimpleNamespace
        class Marker:
            DELETEALL=3; LINE_STRIP=4; ADD=0; TEXT_VIEW_FACING=9; SPHERE_LIST=7; SPHERE=2
            def __init__(self):
                self.header=ns();self.pose=ns(orientation=ns());self.scale=ns();self.color=ns()
        def point(*p): return ns(**dict(zip('xyz',p)))
        ros.Duration.side_effect=lambda t:t
        source=straight();candidate=crop(source,source.start,source.end,.2,3.)
        clear=dict(candidate=candidate,status='UNCHANGED_CANDIDATE',reason='baseline_passes_static_and_dynamic_checks')
        rejected=dict(candidate=None,status='REJECTED',reason='no_verified_candidate_in_fixed_search')
        next_source=Spline(source.p,source.u,source.points,source.start+8.,8)
        with patch.object(module,'Marker',Marker),patch.object(module,'MarkerArray',side_effect=lambda markers:ns(markers=markers)), \
                patch.object(module,'Point',side_effect=point):
            frames=[module.live_markers(r,s,t,'sim_world',e,[2,0,1.5],c) for r,s,t,e,c in (
                (clear,source,10.05,(0,42),3),(rejected,next_source,18.05,(1,42),-1),
                (rejected,None,19.,(1,42),-1))]
        by_ns=[{m.ns:m for m in f.markers if m.action==Marker.ADD} for f in frames]
        self.assertIn('Candidate overlaps source window',by_ns[0]['live_status'].text)
        self.assertIn('candidate_samples',by_ns[0]);self.assertIn('length~',by_ns[0]['live_status'].text)
        for actual,s in zip(by_ns[:2],(source,next_source)):
            points=actual['reference'].points
            np.testing.assert_allclose([points[-1].x,points[-1].y,points[-1].z],s.evaluate(s.end))
            self.assertEqual(actual['live_status'].lifetime,1.2)
        self.assertIn('source=8',by_ns[1]['live_status'].text)
        self.assertIn('episode=1',by_ns[1]['live_status'].text)
        self.assertIn('no_verified_candidate',by_ns[1]['live_status'].text)
        for actual in by_ns[1:]:
            self.assertNotIn('candidate',actual);self.assertNotIn('candidate_samples',actual)
            self.assertIn('candidate=NONE',actual['live_status'].text)
        self.assertNotIn('reference',by_ns[2]);self.assertIn('requested_goal',by_ns[2])

    def test_new_episode_requires_new_reference(self):
        module, ros = self.load_node()
        node = module.Node.__new__(module.Node)
        node.lock = threading.RLock(); node.cache = Monitor()
        node.revision = 0; node.session = (0, 42); node.last_index = 5
        node.refiner = Refiner(max_age=.2)
        node.cache.set_spline(straight(), 10.)
        ros.Time.now.return_value.to_sec.return_value = 10.
        msg = types.SimpleNamespace(episode=1, seed=42, sample_index=0)
        with patch.object(module, 'prediction_data', return_value=prediction()):
            node.prediction(msg)
        self.assertIsNone(node.cache.spline)
        self.assertEqual(node.cache.trajectory_error, 'prediction_session_reset_requires_new_trajectory')


if __name__ == '__main__':
    unittest.main()
