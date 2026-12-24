"""Causal prediction, lifecycle and ROS serialization checks without a ROS master."""
import copy
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock, patch

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('cv_core_test', ROOT/'src/dynamic_obstacle_sim/cv_predictor.py')
core = importlib.util.module_from_spec(spec)
spec.loader.exec_module(core)


def obstacle(t=0, velocity=(1., -.5, .2), oid=0):
    return dict(id=oid, model_name='box'+str(oid), position=np.array([2., 0., .8])+t*np.array(velocity),
                velocity=list(velocity), size=[.6, .6, 1.6], radius=.91)


def warm(p=None, episode=0, start=10.):
    p = p or core.CVPredictor()
    for i in range(11):
        p.update(start+i*.05, 'map', episode, 42, i, [obstacle(i*.05)], start+i*.05)
    return p


class CVTests(unittest.TestCase):
    def test_exact_3d_cv_accounts_for_input_age_and_future_offset(self):
        p = warm()
        result = p.predict(10.6, [0, .5, 2])
        self.assertTrue(result['valid'])
        expected = np.array([obstacle(t)['position'] for t in (.6, 1.1, 2.6)])
        np.testing.assert_allclose(result['obstacles'][0]['positions'], expected, atol=1e-12)

    def test_stationary_noiseless(self):
        p = core.CVPredictor()
        for i in range(12):
            p.update(10+i*.05, 'map', 0, 42, i, [obstacle(velocity=(0,0,0))], 10+i*.05)
        np.testing.assert_allclose(p.predict(10.55, [0, 2])['obstacles'][0]['positions'], [[2,0,.8]]*2)

    def test_noise_reduction_without_future_samples(self):
        rng = np.random.default_rng(4)
        p = core.CVPredictor(); filtered=[]; raw=[]
        for i in range(500):
            o=obstacle(velocity=(0,0,0)); o['position']+=rng.normal(0,.05,3);o['velocity']=rng.normal(0,.08,3)
            p.update(10+i*.05,'map',0,42,i,[o],10+i*.05)
            result=p.predict(10+i*.05,[2])
            if result['valid']:
                filtered.append(result['obstacles'][0]['positions'][0]-[2,0,.8])
                raw.append(o['position']+2*o['velocity']-[2,0,.8])
        self.assertLess(np.mean(np.square(filtered)), .3*np.mean(np.square(raw)))

    def test_warmup_span_and_history_bound(self):
        p=core.CVPredictor(max_samples=5)
        p.update(10,'map',0,42,0,[obstacle()],10)
        self.assertEqual(p.predict(10,[0])['status'],'warming_up')
        warm(p,start=10.05)
        self.assertEqual(len(p.tracks[0][1]),5)
        self.assertTrue(p.predict(10.55,[0])['valid'])

    def test_stale_cache_not_reused_after_gap(self):
        p=warm()
        result=p.predict(10.701,[0])
        self.assertFalse(result['valid']);self.assertEqual(result['status'],'stale')
        self.assertFalse(p.tracks)
        p.update(11,'map',0,42,11,[obstacle(1)],11)
        self.assertEqual(p.predict(11,[0])['status'],'warming_up')

    def test_episode_seed_and_restart_index_reset(self):
        for episode,seed,index in [(1,42,11),(0,43,11),(0,42,0)]:
            p=warm();p.update(10.55,'map',episode,seed,index,[obstacle(.55)],10.55)
            self.assertEqual(p.predict(10.55,[0])['status'],'warming_up')

    def test_clock_reset_requires_fresh_history(self):
        p=warm();self.assertEqual(p.predict(2,[0])['status'],'clock_reset')
        p.update(2.05,'map',0,42,0,[obstacle()],2.05)
        self.assertEqual(p.predict(2.05,[0])['status'],'warming_up')

    def test_disappearance_is_not_stale_or_warming(self):
        p=warm();p.update(10.55,'map',0,42,11,[],10.55)
        result=p.predict(10.55,[0]);self.assertTrue(result['valid']);self.assertEqual(result['status'],'empty')
        p.update(10.6,'map',0,42,12,[obstacle(.6)],10.6)
        self.assertEqual(p.predict(10.6,[0])['status'],'warming_up')

    def test_new_or_replaced_id_requires_history(self):
        p=warm();p.update(10.55,'map',0,42,11,[obstacle(.55),obstacle(.55,oid=2)],10.55)
        self.assertFalse(p.predict(10.55,[0])['valid'])
        p=warm();o=obstacle(.55);o['model_name']='replacement'
        p.update(10.55,'map',0,42,11,[o],10.55)
        self.assertEqual(len(p.tracks[0][1]),1)

    def test_reject_stale_future_order_and_frame(self):
        for stamp,frame in [(10.1,'map'),(10.57,'map'),(10.5,'map'),(10.55,'world')]:
            p=warm()
            with self.assertRaises(ValueError):p.update(stamp,frame,0,42,11,[obstacle()],10.55)
            self.assertFalse(p.predict(10.55,[0])['valid'])

    def test_invalid_snapshot_is_atomic(self):
        for change in ('nan','size','duplicate'):
            p=warm();a=obstacle(.55);b=obstacle(.55,oid=2)
            if change=='nan':b['position'][0]=float('nan')
            if change=='size':b['size'][0]=0.
            if change=='duplicate':b['id']=a['id']
            with self.assertRaises(ValueError):p.update(10.55,'map',0,42,11,[a,b],10.55)
            self.assertFalse(p.tracks)

    def test_input_mutation_cannot_change_history(self):
        p=warm();a=obstacle(.55);p.update(10.55,'map',0,42,11,[a],10.55)
        before=p.predict(10.55,[0,2])['obstacles'][0]['positions'].copy()
        a['position'][:]=100;a['velocity'][:]=[99,99,99]
        np.testing.assert_array_equal(p.predict(10.55,[0,2])['obstacles'][0]['positions'],before)

    def test_config_and_query_validation(self):
        for kwargs in [dict(max_age=0),dict(horizon=float('nan')),dict(min_samples=1),dict(min_span=1)]:
            with self.assertRaises(ValueError):core.CVPredictor(**kwargs)
        p=warm()
        self.assertTrue(p.predict(10.5,[0,3])['valid'])
        for times in [[],[-.1],[0,3.1],[1,0],[0,0],[float('nan')]]:
            with self.assertRaises(ValueError):p.predict(10.5,times)

    def test_small_future_input_waits_until_query_catches_up(self):
        p=warm();p.update(10.505,'map',0,42,11,[obstacle(.505)],10.5)
        self.assertEqual(p.predict(10.5,[0])['status'],'future_input')
        self.assertTrue(p.predict(10.51,[0])['valid'])

    def test_time_window_eviction_and_gap_without_timer(self):
        p=warm()
        for i in range(11,41):p.update(10+i*.05,'map',0,42,i,[obstacle(i*.05)],10+i*.05)
        self.assertEqual(len(p.tracks[0][1]),11)
        self.assertAlmostEqual(p.tracks[0][1][0][0],11.5)
        p.update(13,'map',0,42,41,[obstacle(3)],13)
        self.assertEqual(p.predict(13,[0])['status'],'warming_up')


class Point:
    def __init__(self,x=0,y=0,z=0):self.x,self.y,self.z=x,y,z


class Message:
    def __init__(self,**kw):
        self.header=types.SimpleNamespace(frame_id='',stamp=None)
        self.obstacles=[];self.points=[];self.pose=types.SimpleNamespace(orientation=types.SimpleNamespace(w=0))
        self.scale=Point();self.color=types.SimpleNamespace(r=0,g=0,b=0,a=0)
        self.__dict__.update(kw)


class NodeTests(unittest.TestCase):
    def test_output_timestamps_and_invalid_marker_clear(self):
        ros=Mock();ros.Time.from_sec.side_effect=lambda x:x;ros.Duration.from_sec.side_effect=lambda x:x
        marker=type('Marker',(Message,),dict(DELETEALL=3,LINE_STRIP=4,CUBE=1,CUBE_LIST=6,SPHERE_LIST=7,ADD=0))
        defs={'rospy':ros,'dynamic_obstacle_sim.cv_predictor':core}
        for name,symbols in {'geometry_msgs.msg':dict(Point=Point,Vector3=Point),
            'visualization_msgs.msg':dict(Marker=marker,MarkerArray=Message),
            'dynamic_obstacle_sim.msg':dict(DynamicObstacleArray=Message,PredictedObstacle=Message,ObstaclePredictionArray=Message)}.items():
            mod=types.ModuleType(name);mod.__dict__.update(symbols);defs[name]=mod
            defs.setdefault(name.split('.')[0],types.ModuleType(name.split('.')[0]))
        spec=importlib.util.spec_from_file_location('cv_node_test',ROOT/'scripts/obstacle_cv_predictor.py')
        node=importlib.util.module_from_spec(spec)
        shared_spec=importlib.util.spec_from_file_location(
            'dynamic_obstacle_sim.prediction_ros', ROOT/'src/dynamic_obstacle_sim/prediction_ros.py')
        shared=importlib.util.module_from_spec(shared_spec)
        defs['dynamic_obstacle_sim.prediction_ros']=shared
        with patch.dict(sys.modules,defs):
            shared_spec.loader.exec_module(shared)
            spec.loader.exec_module(node)
        ros.get_param.side_effect=lambda key,default:default
        live=node.PredictorNode()
        self.assertEqual(live.core.horizon,3.)
        self.assertEqual(len(live.offsets),31)
        np.testing.assert_allclose(live.offsets,np.linspace(0.,3.,31),atol=1e-12)
        p=warm();msg=node.prediction_message(p.predict(10.6,[0,2]),'map')
        self.assertEqual(msg.header.stamp,10.6);self.assertEqual(msg.obstacles[0].observation_stamp,10.5)
        self.assertEqual(msg.time_offsets,[0,2]);self.assertEqual(msg.obstacles[0].history_count,11)
        self.assertGreaterEqual(len(node.prediction_markers(msg).markers),3)
        stale=node.prediction_message(p.predict(11,[0,2]),'map')
        self.assertFalse(stale.valid);markers=node.prediction_markers(stale).markers
        self.assertEqual(len(markers),1);self.assertEqual(markers[0].action,marker.DELETEALL)


if __name__=='__main__':unittest.main()
