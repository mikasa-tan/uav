"""Analytic geometry/time checks, including a collision between sampled endpoints."""
import copy
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock,patch
import numpy as np

ROOT=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('collision_core_test',ROOT/'src/dynamic_obstacle_sim/collision_monitor.py')
core=importlib.util.module_from_spec(spec);spec.loader.exec_module(core)


def line(start=10.,offset=(0,0,0),velocity=(1,0,0)):
    points=np.array(offset)+np.arange(-1,4)[:,None]*np.array(velocity)
    return core.Spline(3,np.arange(-3,6,dtype=float),points,start,4)


def prediction(center=(0,3,0),velocity=(0,0,0),stamp=10.,age=0.,radius=.1):
    offsets=np.arange(21)*.1;position=np.array(center,dtype=float);v=np.array(velocity,dtype=float)
    return dict(stamp=stamp,frame='map',valid=True,status='ready',offsets=offsets,
        obstacles=[dict(id=7,observation=stamp-age,position=position,velocity=v,size=[.1,.1,.1],radius=radius,
                        positions=position+(offsets+age)[:,None]*v)])


def assess(s=None,p=None,now=10.,**kwargs):
    settings=dict(robot_radius=.1,alignment_confirmed=True);settings.update(kwargs)
    return core.assess(s or line(),p or prediction(),now,**settings)


class CollisionTests(unittest.TestCase):
    def test_ego_time_origin_and_linear_exact(self):
        s=line(offset=(2,3,4),velocity=(1,-2,.5))
        for t in np.linspace(0,2,11):np.testing.assert_allclose(s.evaluate(10+t),[2+t,3-2*t,4+.5*t],atol=1e-12)
        shifted=core.Spline(3,s.u+13,s.points,10,4)
        np.testing.assert_allclose(s.evaluate(10.7),shifted.evaluate(10.7),atol=1e-12)
        self.assertAlmostEqual(s.speed_bound,np.linalg.norm([1,-2,.5]))

    def test_uniform_cubic_independent_basis(self):
        points=np.array([[0,1,0],[1,2,1],[2,-1,2],[4,0,1.]])
        s=core.Spline(3,np.arange(-3,5,dtype=float),points,10,1)
        for t in np.linspace(0,1,17):
            weights=np.array([(1-t)**3,3*t**3-6*t*t+4,-3*t**3+3*t*t+3*t+1,t**3])/6
            np.testing.assert_allclose(s.evaluate(10+t),weights@points,atol=1e-12)

    def test_nonuniform_curves_bound_dense_reference(self):
        rng=np.random.default_rng(24)
        for _ in range(5):
            s=core.Spline(3,np.cumsum(rng.uniform(.2,.5,12)),rng.normal(size=(8,3)),10,1)
            p=prediction(center=rng.normal(size=3),velocity=rng.normal(size=3)*.2)
            result=assess(s=s,p=p)
            times=np.unique(np.r_[np.linspace(result['checked_start'],result['checked_end'],501),
                                  np.linspace(result['checked_start'],result['checked_end'],result['sample_count'])])
            o=p['obstacles'][0]
            def gap(t):
                relative=s.evaluate(t)-(o['position']+(t-o['observation'])*o['velocity'])
                q=abs(relative)-np.array(o['size'])/2
                return np.linalg.norm(np.maximum(q,0))+min(max(q),0)-.1
            gaps=[gap(t) for t in times]
            self.assertLessEqual(result['clearance_lower_bound'],min(gaps)+1e-10)
            self.assertGreaterEqual(result['clearance_sampled_min']+1e-10,min(gaps))

    def test_no_endpoint_extrapolation(self):
        for t in [9.9,12.1]:
            with self.assertRaises(ValueError):line().evaluate(t)

    def test_nominal_clear_with_continuous_lower_bound(self):
        r=assess();self.assertEqual(r['status'],'NOMINAL_CLEAR')
        self.assertLessEqual(r['clearance_lower_bound'],2.85)
        self.assertGreaterEqual(r['clearance_sampled_min'],2.85-1e-12)

    def test_conflict_witness_and_geometry(self):
        r=assess(p=prediction(center=(.5,0,0)))
        self.assertEqual(r['status'],'NOMINAL_CONFLICT');self.assertTrue(r['has_conflict_witness'])
        self.assertLessEqual(r['witness_time'],10.36)
        self.assertAlmostEqual(r['clearance_sampled_min'],-.15,places=10)

    def test_between_samples_collision_is_unknown_not_clear(self):
        r=assess(s=line(velocity=(100,0,0)),p=prediction(center=(1,0,0)),horizon=.02,step=.02)
        self.assertGreater(r['clearance_sampled_min'],0)
        self.assertEqual(r['status'],'UNKNOWN');self.assertEqual(r['reason'],'between_samples_unresolved')
        self.assertTrue(r['has_candidate_interval'])
        refined=assess(s=line(velocity=(100,0,0)),p=prediction(center=(1,0,0)),horizon=.02,step=.01)
        self.assertEqual(refined['status'],'NOMINAL_CONFLICT')

    def test_tangent_not_reported_clear(self):
        r=assess(p=prediction(center=(.5,.15,0)))
        self.assertNotEqual(r['status'],'NOMINAL_CLEAR')

    def test_absolute_time_includes_observation_age(self):
        p=prediction(center=(.04,0,0),velocity=(1,0,0),stamp=10.,age=.04)
        r=assess(p=p,now=10.05)
        self.assertEqual(r['status'],'NOMINAL_CONFLICT')
        self.assertAlmostEqual(r['center_distance_at_closest_sample'],.08,places=10)

    def test_stale_observation_even_if_array_is_fresh(self):
        self.assertEqual(assess(p=prediction(age=.3))['reason'],'invalid_or_stale_obstacle')

    def test_invalid_or_wrong_frame_prediction(self):
        for field,value,reason in [('valid',False,'prediction_invalid:ready'),('frame','world','prediction_wrong_frame'),
                                  ('stamp',9.,'prediction_stale'),('stamp',11.,'prediction_from_future')]:
            p=prediction();p[field]=value
            self.assertEqual(assess(p=p)['reason'],reason)

    def test_partial_future_expired_and_missing_inputs(self):
        self.assertEqual(assess(now=11.5,p=prediction(stamp=11.5))['reason'],'partial_time_coverage')
        self.assertEqual(assess(s=line(start=11))['reason'],'trajectory_not_started')
        self.assertEqual(assess(now=12.)['reason'],'trajectory_expired')
        self.assertEqual(core.assess(None,None,10,.1,True)['reason'],'no_trajectory')
        self.assertEqual(core.assess(line(),None,10,.1,True)['reason'],'no_prediction')

    def test_explicit_empty_and_inconsistent_empty(self):
        p=prediction();p['obstacles']=[]
        self.assertEqual(assess(p=p)['status'],'UNKNOWN')
        p['status']='empty';self.assertEqual(assess(p=p)['status'],'NOMINAL_CLEAR')

    def test_unknown_radius_and_new_session_alignment(self):
        self.assertEqual(assess(robot_radius=-1)['reason'],'robot_radius_unconfirmed')
        self.assertEqual(assess(alignment_confirmed=False)['reason'],'frame_alignment_unconfirmed')

    def test_bad_geometry_and_non_cv_output(self):
        for change in ('size','positions','duplicate'):
            p=prediction()
            if change=='size':p['obstacles'][0]['size'][0]=0.
            if change=='positions':p['obstacles'][0]['positions'][4,0]+=1.
            if change=='duplicate':p['obstacles'].append(copy.deepcopy(p['obstacles'][0]))
            self.assertEqual(assess(p=p)['status'],'UNKNOWN')

    def test_multiple_obstacles_and_margin(self):
        p=prediction();o=prediction(center=(.5,.25,0))['obstacles'][0];o['id']=8;p['obstacles'].append(o)
        self.assertEqual(assess(p=p)['status'],'NOMINAL_CLEAR')
        r=assess(p=p,margin=.1);self.assertEqual(r['status'],'NOMINAL_CONFLICT');self.assertEqual(r['witness_obstacle_id'],8)

    def test_bad_knots_points_and_bounded_work(self):
        for knots in [[0]*9,list(range(8))]:
            with self.assertRaises(ValueError):core.Spline(3,knots,np.zeros((5,3)),10,0)
        self.assertEqual(assess(step=.00001)['reason'],'sample_limit_exceeded')

    def test_clock_reset_invalidates_both_caches(self):
        m=core.Monitor(robot_radius=.1,alignment_confirmed=True)
        m.set_spline(line(),10);m.set_prediction(prediction(),10)
        self.assertEqual(m.evaluate(10)['status'],'NOMINAL_CLEAR')
        self.assertEqual(m.evaluate(2)['reason'],'clock_reset')
        self.assertIsNone(m.prediction);self.assertIsNone(m.spline)

    def test_trajectory_replacement_does_not_keep_old_plan(self):
        m=core.Monitor(robot_radius=.1,alignment_confirmed=True)
        m.set_spline(line(),10);m.set_prediction(prediction(),10)
        m.set_spline(line(start=11),10)
        self.assertEqual(m.evaluate(10)['reason'],'trajectory_not_started')
        m.reject_spline('invalid');self.assertEqual(m.evaluate(10)['reason'],'invalid')

    def test_old_prediction_and_old_trajectory_invalidated(self):
        m=core.Monitor(robot_radius=.1,alignment_confirmed=True)
        m.set_spline(line(),10);m.set_prediction(prediction(),10)
        m.set_prediction(prediction(stamp=9.9),10)
        self.assertEqual(m.evaluate(10)['status'],'NOMINAL_CLEAR')
        m.set_spline(line(start=9),10)
        self.assertEqual(m.evaluate(10)['reason'],'out_of_order_trajectory')


class NodeTests(unittest.TestCase):
    def test_report_time_and_unknown_flags(self):
        ros=Mock();ros.Time.from_sec.side_effect=lambda v:v
        class Report:
            def __init__(self):self.header=types.SimpleNamespace()
        defs={'rospy':ros,'dynamic_obstacle_sim.collision_monitor':core}
        for name,values in {'ego_planner.msg':dict(Bspline=object),'dynamic_obstacle_sim.msg':dict(ObstaclePredictionArray=object,CollisionMonitorReport=Report)}.items():
            mod=types.ModuleType(name);mod.__dict__.update(values);defs[name]=mod
            defs.setdefault(name.split('.')[0],types.ModuleType(name.split('.')[0]))
        spec=importlib.util.spec_from_file_location('monitor_node_test',ROOT/'scripts/dynamic_collision_monitor.py')
        node=importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules,defs):spec.loader.exec_module(node)
        msg=node.report_message(core.unknown('no_trajectory'),10,2.,.1,0.)
        self.assertEqual(msg.header.stamp,10);self.assertEqual(msg.checked_start,0.)
        self.assertFalse(msg.has_distance);self.assertEqual(msg.processing_ms,2.)


if __name__=='__main__':unittest.main()
