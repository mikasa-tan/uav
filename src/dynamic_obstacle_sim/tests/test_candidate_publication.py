"""Immutable solve snapshots, bounded change certificates, and latest-map commit checks."""
import copy
import json
import types
import unittest
from unittest.mock import Mock, patch
import numpy as np
import test_static_free_space as static
from dynamic_obstacle_sim.static_free_space import FreeGrid
from dynamic_obstacle_sim.candidate_refiner import basis


class PublicationTests(unittest.TestCase):
    def test_confirmed_handover_reserves_acceleration_tracking_tube(self):
        n,module,ros=static.StaticNodeTests().setup_node()
        baseline=static.constrained(n.grid)
        result=copy.deepcopy(baseline)
        candidate=result['candidate']
        self.assertIsNotNone(candidate)
        n.manage_source=True;n.execution_enabled=True;n.cycle_period=.1
        n.active_curve=Mock(return_value=candidate)
        expected=np.array([basis(candidate)(candidate.u[3],i)@candidate.points for i in (0,1,2)])
        # A filtered odometry derivative can lag the already commanded curve.
        measured=expected.copy();measured[1,0]+=.106;measured[2,0]+=.63
        n.estimator=types.SimpleNamespace(at=Mock(return_value=measured))
        ros.Time.now.side_effect=lambda:types.SimpleNamespace(to_sec=lambda:10.05)
        _,_,_,_,reason=n.recheck_updated_inputs(
            copy.deepcopy(baseline),n.grid,n.grid_token,n.cache.prediction,n.prediction_token,n.revision)
        self.assertEqual(reason,'latest_moving_state_inconsistent')
        n.tracking_tube_handover=True
        grid,_,_,_,reason=n.recheck_updated_inputs(
            result,n.grid,n.grid_token,n.cache.prediction,n.prediction_token,n.revision)
        self.assertIsNone(reason)
        self.assertIs(grid,n.grid)
        self.assertAlmostEqual(result['publication_check']['tracking_tube_m'],.01375)
        measured[0,0]+=.06
        result=copy.deepcopy(baseline)
        _,_,_,_,reason=n.recheck_updated_inputs(
            result,n.grid,n.grid_token,n.cache.prediction,n.prediction_token,n.revision)
        self.assertEqual(reason,'latest_moving_state_inconsistent')
        measured=expected.copy();measured[1,0]+=1.1
        n.estimator=types.SimpleNamespace(at=Mock(return_value=measured))
        result=copy.deepcopy(baseline)
        _,_,_,_,reason=n.recheck_updated_inputs(
            result,n.grid,n.grid_token,n.cache.prediction,n.prediction_token,n.revision)
        self.assertEqual(reason,'latest_tracking_tube_exceeds_margin',result['publication_check'])

    def test_prediction_changes_use_time_geometry_not_version_count(self):
        cases={'same':True,'small':True,'many':True,'source':True,'jump':False,'empty':False,
               'partial':False,'wrong_frame':False,'invalid':False,'session':False,
               'stale':False,'age_delta':True,'goal':False,'budget':False,'missed':False}
        for mode,accepted in cases.items():
            with self.subTest(mode=mode):
                n,module,ros=static.StaticNodeTests().setup_node()
                old=static.prediction(center=(0.,5.,1.5),velocity=(0.,0.,0.))
                n.cache.prediction=old;n.session=(0,42);n.last_index=0
                result=static.constrained(n.grid,old)
                self.assertIsNotNone(result['candidate'])
                now=[10.];wall=[0.]
                ros.Time.now.side_effect=lambda:types.SimpleNamespace(to_sec=lambda:now[0])
                captured=[]
                def solve(source,pred,*args,**kwargs):
                    captured.append(copy.deepcopy(pred))
                    count=5 if mode=='many' else 1
                    for i in range(count):
                        stamp=10.01+i*.005
                        latest=static.prediction(center=(0.,5.001 if mode=='small' else 5.,1.5),velocity=(0.,0.,0.),stamp=stamp)
                        if mode=='jump':latest=static.prediction(center=(0,0,1.5),velocity=(0,0,0),stamp=stamp)
                        if mode=='empty':latest.update(obstacles=[],status='empty')
                        if mode=='partial':
                            latest['offsets']=latest['offsets'][:2];latest['obstacles'][0]['positions']=latest['obstacles'][0]['positions'][:2]
                        if mode=='wrong_frame':latest['frame']='sim_world'
                        if mode=='invalid':latest['valid']=False
                        if mode=='session':latest['scene_session']='different'
                        now[0]=stamp
                        with patch.object(module,'prediction_data',return_value=latest):
                            n.prediction(types.SimpleNamespace(episode=0,seed=42,sample_index=i+1))
                    # The solver input survives several cache replacements unchanged.
                    np.testing.assert_array_equal(pred['obstacles'][0]['positions'],captured[0]['obstacles'][0]['positions'])
                    self.assertEqual(pred['stamp'],10.)
                    if mode=='source':n.cache.set_spline(static.straight(10.01),10.01)
                    if mode=='goal':n.revoke_candidates('new_goal')
                    now[0]=10.25 if mode=='stale' else 10.05
                    if mode=='age_delta':
                        n.cache.prediction=static.prediction(center=(0,5,1.5),velocity=(0,0,0),stamp=10.11);now[0]=10.12
                    if mode=='missed':now[0]=10.21
                    if mode=='budget':wall[0]=.091
                    return copy.deepcopy(result)
                n.refiner.refine=Mock(side_effect=solve)
                with patch.object(module.time,'perf_counter',side_effect=lambda:wall[0]),                      patch.object(module,'live_markers',return_value=object()),                      patch.object(module,'verified_markers',return_value=object()):n.tick(None)
                report=n.report_pub.publish.call_args.args[0]
                detail=json.loads(n.details_pub.publish.call_args.args[0])
                self.assertEqual(n.trajectory_pub.publish.called,accepted,report.reason)
                if mode=='age_delta':
                    self.assertEqual(detail['publication_check'].get('recheck_mode'),'full_latest_prediction')
                self.assertFalse(report.execution_authorized)
                self.assertEqual(detail['prediction']['stamp'],10.)
                if accepted:
                    self.assertTrue(detail['publication_check']['prediction_rechecked'])
                    if mode!='age_delta':
                        self.assertLessEqual(detail['publication_check']['environment_change_bound'],.001001)
                else:self.assertFalse(report.dynamic_verified)

    def test_map_recheck_preserves_unknown_policy_but_rejects_new_occupancy(self):
        for mode in ('clear','unknown','blocked','session','alignment','stale','budget','goal','invalid_prediction'):
            with self.subTest(mode=mode):
                n,module,ros=static.StaticNodeTests().setup_node()
                result=static.constrained(n.grid);self.assertIsNotNone(result['candidate'])
                incoming=static.message(stamp=10.01);incoming.revision=2
                if mode=='blocked':incoming.cells=np.full_like(incoming.cells,100)
                if mode=='unknown':incoming.cells=np.full_like(incoming.cells,-1)
                if mode=='session':incoming.map_id='new-map'
                if mode=='stale':incoming.header.stamp.to_sec=lambda:8.
                latest=FreeGrid(incoming,.4,.1)
                if mode=='alignment':latest.alignment_map_id='different'
                now=[10.];wall=[0.]
                ros.Time.now.side_effect=lambda:types.SimpleNamespace(to_sec=lambda:now[0])
                actual_verify=latest.verify
                def verify(*args):
                    wall[0]+=.1 if mode=='budget' else .002
                    return actual_verify(*args)
                latest.verify=Mock(side_effect=verify)
                def solve(*args,**kwargs):
                    n.grid=latest;n.grid_token+=1;now[0]=10.05
                    if mode=='goal':n.revoke_candidates('goal_changed')
                    if mode=='invalid_prediction':n.cache.prediction_error='invalid'
                    return copy.deepcopy(result)
                n.refiner.refine=Mock(side_effect=solve)
                with patch.object(module.time,'perf_counter',side_effect=lambda:wall[0]),                      patch.object(module,'live_markers',return_value=object()),                      patch.object(module,'verified_markers',return_value=object()):n.tick(None)
                report=n.report_pub.publish.call_args.args[0]
                self.assertEqual(n.trajectory_pub.publish.called,mode in ('clear','unknown'),report.reason)
                self.assertLessEqual(latest.verify.call_count,1)
                if mode in ('clear','unknown'):
                    self.assertEqual(report.map_revision,2);self.assertTrue(report.static_verified)
                else:self.assertFalse(report.dynamic_verified)


if __name__=='__main__':unittest.main()
