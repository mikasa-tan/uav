import copy
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch
import numpy as np
from test_visual_tracking import moving_tracker
import test_static_free_space as static
from test_static_free_space import prediction
from dynamic_obstacle_sim.collision_monitor import Monitor,validate_prediction
from dynamic_obstacle_sim.prediction_geometry import boxes,cover_execution,model_breakpoints
from dynamic_obstacle_sim.risk_lifecycle import outside_local_influence
from dynamic_obstacle_sim.static_free_space import require_scene_coverage
from dynamic_obstacle_sim.wall_timer import WallTimer


def normalized(raw):
    return dict(raw,stamp=raw['query_time'],frame='map',obstacles=[
        dict(o,observation=o['observation_time'],state=o['state_time']) for o in raw['obstacles']])


class V7Tests(unittest.TestCase):
    def test_fixed_anchor_equal_margin_cap_and_latency_extension(self):
        core=moving_tracker();core.update([],11.37)
        raw=core.predict(11.37);o=raw['obstacles'][0]
        first=o['positions'][0].copy();velocity=o['velocity'].copy()
        base=o['measured_size'];pad=o['sizes']-base
        np.testing.assert_allclose(pad[:,0],pad[:,1]);np.testing.assert_allclose(pad[:,2],0.)
        self.assertTrue(np.all(o['sizes']<=3*base+1e-9))
        p=normalized(raw);validate_prediction(p,11.37)
        extended=cover_execution(p,14.57)
        validate_prediction(extended,11.37)
        c,s=boxes(extended,extended['obstacles'][0],[14.57])
        self.assertTrue(np.all(s<=3*base+1e-9))
        self.assertTrue(len(model_breakpoints(p))>0)
        core.update([],11.47);other=core.predict(11.47)['obstacles'][0]
        np.testing.assert_allclose(other['positions'][0],first+.1*velocity)
        self.assertEqual(other['observation_time'],11.)

    def test_expiry_is_time_based_and_stale_sensor_is_not_empty(self):
        core=moving_tracker();core.update([],13.99)
        self.assertEqual(len(core.predict(13.99)['obstacles']),1)
        core.update([],14.)
        p=normalized(core.predict(14.));validate_prediction(p,14.)
        self.assertEqual(p['status'],'empty');self.assertEqual(p['retirements'][1]['reason'],'expired_3s')
        self.assertEqual(core.retired_dynamic_tracks,1)
        self.assertFalse(core.predict(14.3)['valid'])
        grid=types.SimpleNamespace(evidence_reason='depth_static_separated',scene_session=core.session,
            scene_sequence=core.sequence-1,separation_version=6,active_risk_ids=[1])
        require_scene_coverage(grid,p)
        with self.assertRaisesRegex(ValueError,'active_risk_missing_prediction'):
            require_scene_coverage(grid,dict(p,retirements={}))

    def test_range_retirement_considers_edge_and_return_motion(self):
        region=(np.array([-3.,-3.,0.]),np.array([3.,3.,3.]))
        self.assertFalse(outside_local_influence(np.array([4.,0.,1.]),np.array([-1.,0.,0.]),np.ones(3),region))
        self.assertFalse(outside_local_influence(np.array([3.5,0.,1.]),np.zeros(3),np.ones(3),region))
        self.assertTrue(outside_local_influence(np.array([6.,0.,1.]),np.ones(3),np.ones(3),region))

    def test_history_waits_for_map_acknowledgement(self):
        core=moving_tracker();core.update([],14.);core.predict(14.)
        core.update([],24.1)
        self.assertIn(1,core.retirements)
        core.map_ack=(core.sequence,24.1,set())
        core.update([],24.2)
        self.assertNotIn(1,core.retirements);self.assertNotIn(1,core.confirmed_ids)

    def test_current_frame_observation_is_not_retired_for_processing_delay(self):
        core=moving_tracker();core.local_region=(11.15,np.ones(3)*100,np.ones(3)*110)
        self.assertEqual(len(core.predict(11.15)['obstacles']),1)

    def test_wall_worker_skips_missed_releases(self):
        import dynamic_obstacle_sim.wall_timer as timers
        worker=WallTimer.__new__(WallTimer);clock=[0.];events=[]
        class Stop:
            def wait(self,delay):
                clock[0]+=delay
                return len(events)>=3
        worker.stop=Stop()
        def callback(event):
            events.append(event)
            clock[0]+=.25 if len(events)==1 else .01
        with patch.object(timers.time,'perf_counter',side_effect=lambda:clock[0]):
            worker.run(.1,callback)
        self.assertEqual([e.release_sequence for e in events],[1,3,4])
        self.assertEqual([e.missed_releases for e in events],[0,1,0])

    def test_v7_report_accepts_shadow_frame_and_exports_numpy_boxes(self):
        tools=Path(__file__).resolve().parents[1]/'tools'
        with patch.object(sys,'path',[str(tools)]+sys.path):
            spec=importlib.util.spec_from_file_location('v7_audit',tools/'analyze_v7_pipeline.py')
            audit=importlib.util.module_from_spec(spec);spec.loader.exec_module(audit)
        p=normalized(moving_tracker().predict(11.));p['frame']='sim_world'
        m=types.SimpleNamespace(map_id='map',revision=1,header=types.SimpleNamespace(stamp=types.SimpleNamespace(to_sec=lambda:11.)),
            valid=True,reason='ok',separation_version=6,active_risk_ids=np.array([1],dtype=np.uint32))
        messages=[('/ego_shadow/voxel_snapshot',11.01,m),('/ego_shadow/predictions',11.01,None)]
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory);(root/'scene_0.bag').touch()
            with patch.object(audit,'messages',return_value=iter(messages)),patch.object(audit,'prediction_data',return_value=p),\
                    patch.object(sys,'argv',['audit','--directory',directory]),patch('builtins.print'):
                audit.main()
            result=json.loads((root/'v7_report.json').read_text())
            self.assertEqual(result['status'],'RECORDED_PROTOCOL_PASS')
            self.assertEqual(result['protocol_errors'],[])

    def test_deferred_old_prediction_keeps_new_version(self):
        n,module,ros=static.StaticNodeTests().setup_node()
        ros.Time.now.return_value.to_sec.return_value=10.
        future=prediction(stamp=10.001)
        with patch.object(module,'prediction_data',return_value=future):
            n.prediction(types.SimpleNamespace(episode=0,seed=42,sample_index=1))
        newer=prediction(stamp=10.01)
        ros.Time.now.return_value.to_sec.return_value=10.02
        with patch.object(module,'prediction_data',return_value=newer):
            n.prediction(types.SimpleNamespace(episode=0,seed=42,sample_index=2))
        self.assertIsNone(n.pending_prediction)
        n.cache.set_prediction(future,10.02)
        self.assertIs(n.cache.prediction,newer);self.assertIsNone(n.cache.prediction_error)

    def test_published_curve_requires_executor_acknowledgement(self):
        n,_,_=static.StaticNodeTests().setup_node();n.execution_enabled=True
        curve=n.cache.spline;now=curve.start+.01;until=curve.start+.1
        n.last_candidate=curve;n.issued=[(7,curve,until)]
        self.assertIsNone(n.active_curve(now))
        n.executor_status(types.SimpleNamespace(data=(
            'event=activated;active_id=7;pending_id=-1;stamp=%.9f;'
            'active_until=%.9f;server_session=server;active_slot_start=%.9f')
            % (now,until,curve.start)))
        self.assertIs(n.active_curve(now),curve)
        self.assertIsNone(n.active_curve(until+.11))

    def test_same_identity_cannot_change_size_contract(self):
        p=normalized(moving_tracker().predict(11.))
        for key in ('size_cap','measured_size'):
            monitor=Monitor();monitor.set_prediction(p,11.)
            changed=copy.deepcopy(p);changed['obstacles'][0][key][0]+=.1
            monitor.set_prediction(changed,11.)
            self.assertIsNone(monitor.prediction)
            self.assertEqual(monitor.prediction_error,'contradictory_prediction_version')

    def test_large_remote_change_uses_full_recheck(self):
        from test_static_free_space import constrained
        n,module,ros=static.StaticNodeTests().setup_node()
        old=prediction(center=(0.,5.,1.5),velocity=(0.,0.,0.))
        result=constrained(n.grid,old)
        self.assertIsNotNone(result['candidate'])
        latest=prediction(center=(0.,5.3,1.5),velocity=(0.,0.,0.),stamp=10.01)
        n.cache.prediction=latest
        ros.Time.now.return_value.to_sec.return_value=10.05
        _,_,_,_,error=n.recheck_updated_inputs(result,n.grid,n.grid_token,old,0,n.revision)
        self.assertIsNone(error)
        self.assertEqual(result['publication_check']['full_dynamic_recheck'],'NOMINAL_CLEAR')


if __name__=='__main__':unittest.main()
