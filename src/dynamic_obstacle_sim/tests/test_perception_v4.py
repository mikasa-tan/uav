import types
import unittest
import numpy as np
from test_visual_tracking import VisualTracker,detection,R,K,render,moving_tracker
from dynamic_obstacle_sim.static_free_space import require_scene_coverage
from dynamic_obstacle_sim.collision_monitor import observation_age_limit


class SceneV4Tests(unittest.TestCase):
    def test_history_is_not_current_risk_and_resolution_is_explicit(self):
        grid=types.SimpleNamespace(evidence_reason='depth_static_separated',scene_session='s',
            scene_sequence=20,separation_version=4,removed_object_ids=(1,2,3),active_risk_ids=(3,))
        pred=dict(valid=True,status='ready',scene_session='s',scene_sequence=20,separation_version=4,
                  obstacles=[dict(id=3)],resolved_risk_ids=[1,2])
        require_scene_coverage(grid,pred)
        with self.assertRaisesRegex(ValueError,'active_risk_missing_prediction'):
            require_scene_coverage(grid,dict(pred,obstacles=[]))
        require_scene_coverage(grid,dict(pred,scene_sequence=21,obstacles=[],resolved_risk_ids=[1,2,3]))
        with self.assertRaisesRegex(ValueError,'prediction_invalid:lost'):
            require_scene_coverage(grid,dict(pred,valid=False,status='lost'))
        with self.assertRaisesRegex(ValueError,'prediction_scene_older_than_map'):
            require_scene_coverage(grid,dict(pred,scene_sequence=19))

    def test_unseen_volume_never_retires_and_fully_observed_empty_box_does(self):
        core=VisualTracker()
        for i in range(21):core.update([detection([2.,-.4+.025*i,.8])],10+i*.05)
        self.assertEqual(core.dynamic_ids,[1])
        core.update([],11.16)
        # Missing depth must not resolve a lost object.
        core.resolve_visible_absence(np.full((120,160),np.nan),R,[0,0,1.2],K)
        self.assertEqual(core.dynamic_ids,[1])
        # With all of its reachable volume observed free, old identity no longer blocks.
        core.resolve_visible_absence(np.full((120,160),4.),R,[0,0,1.2],K)
        self.assertEqual(core.dynamic_ids,[])
        self.assertEqual(core.confirmed_ids,{1});self.assertEqual(core.resolved_ids,{1})
        self.assertTrue(core.predict(11.16)['valid'])
        self.assertEqual(core.predict(11.16)['status'],'empty')

    def test_occlusion_and_camera_backside_cannot_prove_absence(self):
        core=VisualTracker()
        for i in range(21):core.update([detection([2.,-.4+.025*i,.8])],10+i*.05)
        core.update([],11.2)
        core.resolve_visible_absence(np.full((120,160),1.),R,[0,0,1.2],K)
        self.assertEqual(core.dynamic_ids,[1])
        core.resolve_visible_absence(np.full((120,160),5.),R,[3,0,1.2],K)
        self.assertEqual(core.dynamic_ids,[1])

    def test_unresolved_box_retains_timestamp_and_must_cover_reachable_set(self):
        core=moving_tracker();core.update([],12.)
        raw=core.predict(12.);o=raw['obstacles'][0]
        self.assertEqual(o['observation_time'],11.)
        self.assertEqual(o['state_time'],12.)
        p=dict(stamp=12.,offsets=raw['offsets'],scene_session=core.session,separation_version=6)
        q=dict(o,observation=o['observation_time'])
        self.assertEqual(observation_age_limit(p,q,.2),3.)
        q['size']=np.ones(3);q['sizes']=np.ones((len(p['offsets']),3))
        self.assertEqual(observation_age_limit(p,q,.2),3.) # Geometry rejected by validate_prediction separately.
        core.update([],12.1)
        self.assertGreater(core.predict(12.1)['obstacles'][0]['size'][0],o['size'][0])

    def test_no_image_timer_does_not_keep_risk_fresh(self):
        core=moving_tracker()
        self.assertFalse(core.predict(11.3)['valid'])

    def test_lost_risk_is_a_collision_constraint_not_a_fresh_empty_scene(self):
        from dynamic_obstacle_sim.collision_monitor import assess,Spline
        core=moving_tracker();core.update([],12.)
        raw=core.predict(12.)
        obstacles=[dict(o,observation=o['observation_time'],state=o['state_time']) for o in raw['obstacles']]
        pred=dict(raw,stamp=12.,frame='map',obstacles=obstacles)
        curve=Spline(3,np.arange(-3,6,dtype=float),np.tile(raw['obstacles'][0]['positions'][0],(5,1)),12.,1)
        result=assess(curve,pred,12.,.4,True,horizon=.1)
        self.assertEqual(result['status'],'NOMINAL_CONFLICT',result)
        pred['obstacles'][0]['size']=np.ones(3)*.01
        pred['obstacles'][0]['sizes']=np.ones((len(pred['offsets']),3))*.01
        result=assess(curve,pred,12.,.4,True,horizon=.1)
        self.assertEqual(result['reason'],'bounded_horizontal_size_contract')

    def test_submission_rechecks_v4_current_risk_not_history(self):
        from test_static_free_space import StaticNodeTests,message,constrained,prediction
        node,_,ros=StaticNodeTests().setup_node()
        msg=message();msg.reason='depth_static_separated';msg.scene_session='visual'
        msg.scene_sequence=1;msg.removed_object_ids=[7,8];msg.revision=2
        msg.separation_version=4;msg.active_risk_ids=[7]
        msg.static_cells=msg.cells;msg.pending_cells=[0]*len(msg.cells)
        node.map(msg)
        self.assertIsNotNone(node.grid,node.grid_error)
        pred=prediction(center=(0,5,1.5));pred.update(scene_session='visual',scene_sequence=1,separation_version=4)
        pred['obstacles'][0]['id']=7;node.cache.prediction=pred
        result=constrained(node.grid,pred);self.assertIsNotNone(result['candidate'],result)
        token=node.prediction_token;grid_token=node.grid_token
        latest=dict(pred,stamp=10.01,obstacles=[],status='empty',scene_sequence=2)
        node.cache.prediction=latest;node.prediction_token+=1
        ros.Time.now.return_value.to_sec.return_value=10.02
        *_,error=node.recheck_updated_inputs(result,node.grid,grid_token,pred,token,node.revision)
        self.assertEqual(error,'active_risk_missing_prediction')

if __name__=='__main__':unittest.main()
