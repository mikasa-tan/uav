"""Synthetic camera rays, not generator observations; exercises the new pipeline."""
import sys
import json
from pathlib import Path
import types
import unittest
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'src'))
from dynamic_obstacle_sim.visual_tracking import depth_objects, VisualTracker, observed_object_points
from dynamic_obstacle_sim.collision_monitor import assess, Spline
from dynamic_obstacle_sim.static_free_space import require_scene_coverage
from dynamic_obstacle_sim.box_geometry import signed_distance, support

R=np.array([[0,0,1],[-1,0,0],[0,-1,0.]])
K=(100.,100.,80.,60.)

def render(center=None,camera=(0,0,1.2),size=(.6,.6,1.6)):
    v,u=np.indices((120,160)); origin=np.array(camera)
    rays=np.stack(((u-80)/100.,(v-60)/100.,np.ones_like(u)),axis=-1)@R.T
    depth=np.full(u.shape,4.-origin[0])
    floor=np.divide(-origin[2],rays[:,:,2],out=np.full(u.shape,np.inf),where=rays[:,:,2]<0)
    depth=np.minimum(depth,floor)
    if center is not None:
        lo=np.array(center)-np.array(size)/2; hi=np.array(center)+np.array(size)/2
        with np.errstate(divide='ignore',invalid='ignore'):
            a=(lo-origin)/rays; b=(hi-origin)/rays
        near=np.max(np.minimum(a,b),axis=-1); far=np.min(np.maximum(a,b),axis=-1)
        depth=np.where((near>0)&(near<=far),np.minimum(depth,near),depth)
    return depth

def detection(position,size=(.6,.6,1.6)):
    return dict(position=np.array(position,dtype=float),size=np.array(size),count=50)

def moving_tracker():
    core=VisualTracker()
    for i in range(21): core.update([detection([0,-.9+.025*i,1.2])],10+i*.05)
    return core


class VisualTests(unittest.TestCase):
    def test_recorded_crossing_keeps_identity_through_visible_shape_changes(self):
        fixture=Path(__file__).parent/'data/visual_crossing_detections.json'
        frames=json.loads(fixture.read_text())['frames']
        core=VisualTracker('sim_world')
        acquired=False
        for frame in frames:
            detections=[dict(d,position=np.array(d['position']),size=np.array(d['size']))
                        for d in frame['detections']]
            core.update(detections,frame['stamp'])
            result=core.predict(frame['stamp'])
            self.assertTrue(result['valid'],(frame['stamp'],result['status']))
            if core.dynamic_ids:
                acquired=True
            if acquired:
                self.assertEqual(core.dynamic_ids,[1])
                self.assertEqual(result['status'],'ready')
            self.assertLessEqual(len(core.tracks),2)
        self.assertTrue(acquired)
        self.assertEqual(core.next_id,3)

    def test_observed_cloud_contains_only_measured_labelled_endpoints(self):
        depth=np.array([[1.,2.,np.nan],[3.,4.,6.]])
        labels=np.array([[0,1,1],[2,0,1]])
        points=observed_object_points(depth,labels,R,[1.,2.,3.],(2.,2.,0.,0.))
        expected=np.array([[1.,0.,2.],[0.,1.5,3.]])@R.T+[1.,2.,3.]
        np.testing.assert_allclose(points,expected)
        self.assertEqual(points.dtype,np.float32)
        empty=observed_object_points(depth,np.zeros_like(labels),R,[1.,2.,3.],(2.,2.,0.,0.))
        self.assertEqual(empty.shape,(0,3))

    def test_changing_visible_extent_keeps_identity_and_conservative_box(self):
        core=moving_tracker()
        original=core.dynamic_ids
        for i,width in enumerate(np.linspace(.6,.2,20),1):
            assignments=core.update([detection([0,-.4+.025*i,1.2],size=(.6,width,1.6))],11+i*.05)
            self.assertEqual(assignments,{0:original[0]})
            self.assertEqual(core.dynamic_ids,original)
            self.assertEqual(len(core.tracks),1)
            self.assertTrue(core.predict(11+i*.05)['valid'])
        self.assertGreater(core.tracks[original[0]]['size'][1],.5)

    def test_reacquisition_after_coast_does_not_spike_velocity(self):
        for dt_gap in (0.30, 0.05):
            core = moving_tracker()
            t = core.tracks[1]
            t['size'] = np.array([0.88, 0.79, 1.6])
            t['x'][:3] = np.array([2.60, 0.95, 1.2])
            t['x'][3:] = np.array([0.26, -0.19, 0.0])
            t['cov'] = np.diag([0.03, 0.03, 0.03, 0.30, 0.10, 0.05])
            t['cov'][0, 3] = t['cov'][3, 0] = 0.08
            seen = t['seen']
            core.update([detection([2.28, 0.81, 1.2], size=(.6, .6, 1.6))], seen + dt_gap)
            self.assertAlmostEqual(float(t['seen']), seen + dt_gap, places=6)
            self.assertAlmostEqual(float(t['x'][3]), 0.26, places=6)

    def test_single_frame_size_jump_or_shrink_does_not_double_padding(self):
        def pad(widths):
            core=VisualTracker()
            for i,w in enumerate(widths):
                core.update([detection([0,-.9+.025*i,1.2],size=(.6,w,1.6))],10+i*.05)
            o=core.predict(10+(len(widths)-1)*.05)['obstacles'][0]
            return float(o['size'][1]-o['measured_size'][1])/2
        base=pad([.6]*24)
        self.assertLessEqual(pad([.6]*23+[.43]),base+1e-9)   # shrink: no extra padding
        self.assertLessEqual(pad([.6]*23+[.8]),base+1e-9)    # one-frame growth rejected by median
        self.assertLess(pad([.6]*20+[.8]*4),.17)             # sustained growth still capped

    def test_ambiguous_detection_does_not_spawn_duplicate_tracks(self):
        core=VisualTracker()
        core.update([detection([0,-.1,1.2]),detection([0,.1,1.2])],10.)
        for i in range(1,11):
            assignments=core.update([detection([0,0,1.2])],10+i*.05)
            self.assertEqual(assignments,{})
            self.assertEqual(len(core.tracks),2)
            self.assertEqual(core.next_id,3)

    def test_camera_rays_detect_object_but_keep_wall_unlabelled(self):
        objects,labels=depth_objects(render([2,0,.8]),R,[0,0,1.2],K)
        self.assertEqual(len(objects),1)
        self.assertGreater(np.count_nonzero(labels),100)
        self.assertEqual(labels[10,10],0)
        self.assertLess(objects[0]['size'][0],.8)
        self.assertGreater(objects[0]['size'][2],1.2)

    def test_camera_motion_does_not_make_stationary_object_dynamic(self):
        core=VisualTracker()
        for i in range(21):
            camera=[i*.005,0,1.2]
            objects,_=depth_objects(render([2,0,.8],camera),R,camera,K)
            core.update(objects,9.5+i*.05)
        self.assertEqual(core.dynamic_ids,[])

    def test_real_depth_motion_is_latched_through_pause(self):
        core=VisualTracker()
        for i in range(31):
            objects,_=depth_objects(render([2,-.4+i*.025,.8]),R,[0,0,1.2],K)
            core.update(objects,9.5+i*.05)
        self.assertEqual(len(core.dynamic_ids),1)
        old=core.dynamic_ids.copy()
        for i in range(31,61):
            objects,_=depth_objects(render([2,.35,.8]),R,[0,0,1.2],K)
            core.update(objects,9.5+i*.05)
        self.assertEqual(core.dynamic_ids,old)
        p=core.predict(12.5)
        self.assertTrue(p['valid'],p['status'])
        self.assertEqual(len(p['offsets']),31)
        self.assertLess(np.linalg.norm(p['obstacles'][0]['velocity']),.1)

    def test_lost_dynamic_track_becomes_explicit_bounded_risk_without_restoring_occupancy(self):
        core=moving_tracker();original=core.dynamic_ids
        core.update([],11.3);self.assertTrue(core.predict(11.3)['valid'])
        core.update([],11.6);p=core.predict(11.6)
        self.assertTrue(p['valid']);self.assertEqual(p['status'],'ready')
        self.assertEqual(p['obstacles'][0]['tracking_state'],'unresolved')
        self.assertTrue(p['obstacles'][0]['bounded_risk'])
        box=p['obstacles'][0]
        self.assertTrue(np.all(box['sizes']<=3*box['measured_size']+1e-9))
        np.testing.assert_allclose(box['sizes'][:,2],box['measured_size'][2])
        self.assertEqual(core.dynamic_ids,original)
        self.assertEqual(core.retired_dynamic_ids,[])
        grid=types.SimpleNamespace(evidence_reason='depth_static_separated',scene_session=core.session,
                                  scene_sequence=core.sequence,removed_object_ids=original)
        require_scene_coverage(grid,p)

    def test_repeated_exits_and_returns_reassociate_one_dynamic_identity(self):
        core=moving_tracker();original=core.dynamic_ids
        for cycle in range(45):
            start=11.+cycle*2.
            core.update([],start+.7)
            risk=core.predict(start+.7)
            self.assertTrue(risk['valid'])
            self.assertTrue(risk['obstacles'][0]['bounded_risk'])
            for i in range(15):
                core.update([detection([0,-.4+.025*i,1.2])],start+1.+i*.05)
            self.assertTrue(core.predict(start+1.7)['valid'])
            self.assertEqual(core.dynamic_ids,original)
            self.assertEqual(len(core.tracks),1)
        self.assertEqual(core.retired_dynamic_tracks,0)

    def test_fused_foreground_has_no_nearest_neighbor_label_holes(self):
        depth=render([2,0,.8]);objects,labels=depth_objects(depth,R,[0,0,1.2],K)
        v,u=np.indices(depth.shape)
        world=np.stack(((u-80)*depth/100.,(v-60)*depth/100.,depth),axis=-1)@R.T+[0,0,1.2]
        foreground=(np.abs(world[:,:,0]-1.7)<1e-6)&(world[:,:,2]>.06)&(world[:,:,2]<1.55)&(abs(world[:,:,1])<.27)
        fused=(u%2==1)&(v%2==1)&(u<159)&(v<119)
        self.assertGreater(np.count_nonzero(foreground&fused),100)
        self.assertTrue(np.all(labels[foreground&fused]>0))
        self.assertTrue(np.all(labels[(np.abs(world[:,:,0]-4)<1e-6)&fused]==0))

    def test_merged_wall_does_not_receive_object_clear_permission(self):
        objects,labels=depth_objects(render([3.9,0,.8]),R,[0,0,1.2],K)
        self.assertTrue(np.all(labels[10,:]==0))
        # Any retained object labels must refer to a measured foreground endpoint.
        depth=render([3.9,0,.8])
        self.assertTrue(np.all(depth[labels>0]<4.))

    def test_duplicate_or_reversed_clock_requires_restart(self):
        core=moving_tracker()
        with self.assertRaises(ValueError): core.update([],10.)
        self.assertFalse(core.predict(11.)['valid'])
        with self.assertRaises(ValueError): core.update([],12.)

    def test_map_prediction_transaction_coverage(self):
        grid=types.SimpleNamespace(evidence_reason='depth_static_separated',scene_session='s',
                                   scene_sequence=3,removed_object_ids=(1,2))
        p=dict(valid=True,scene_session='s',scene_sequence=4,obstacles=[dict(id=1),dict(id=2)])
        require_scene_coverage(grid,p)
        for change in (dict(scene_session='old'),dict(scene_sequence=2),dict(obstacles=[dict(id=1)]),dict(valid=False)):
            with self.assertRaises(ValueError): require_scene_coverage(grid,dict(p,**change))

    def test_node_gate_accepts_short_coast_but_rejects_stale_state(self):
        from test_static_free_space import StaticNodeTests, prediction
        node,_,_=StaticNodeTests().setup_node()
        pred=prediction(center=(0,5,1.5))
        pred.update(scene_session='visual',scene_sequence=1)
        obstacle=pred['obstacles'][0]
        obstacle.update(observation=9.7,state=10.)
        node.cache.prediction=pred
        self.assertTrue(node.prediction_is_ready(10.))
        obstacle['observation']=9.4
        self.assertFalse(node.prediction_is_ready(10.))
        obstacle['observation']=9.7;obstacle['state']=9.7
        self.assertFalse(node.prediction_is_ready(10.))

    def test_publication_rejects_map_removed_id_missing_from_new_prediction(self):
        from test_static_free_space import StaticNodeTests, message, constrained, prediction
        node,module,ros=StaticNodeTests().setup_node()
        msg=message();msg.reason='depth_static_separated';msg.scene_session='visual'
        msg.scene_sequence=1;msg.removed_object_ids=[7];msg.revision=2
        node.map(msg)
        pred=prediction(center=(0,5,1.5));pred.update(scene_session='visual',scene_sequence=1)
        pred['obstacles'][0]['id']=7;node.cache.prediction=pred
        result=constrained(node.grid,pred)
        self.assertIsNotNone(result['candidate'],result)
        token=node.prediction_token;grid_token=node.grid_token
        latest=dict(pred,stamp=10.01,obstacles=[],status='empty',scene_sequence=2)
        node.cache.prediction=latest;node.prediction_token+=1
        ros.Time.now.return_value.to_sec.return_value=10.02
        *_,error=node.recheck_updated_inputs(result,node.grid,grid_token,pred,token,node.revision)
        self.assertEqual(error,'removed_object_missing_prediction')

    def test_aabb_keeps_height_without_point_nine_one_sphere(self):
        size=[.6,.6,1.6]
        self.assertAlmostEqual(float(signed_distance([0,1,0],size)),.7)
        self.assertAlmostEqual(float(signed_distance([0,0,1],size)),.2)
        self.assertAlmostEqual(support(np.array([0,1,0]),size),.3)
        self.assertAlmostEqual(support(np.array([0,0,1]),size),.8)
        spline=Spline(3,np.arange(-3,6,dtype=float),np.tile([0.,1.,0.],(5,1)),10.,1)
        pred=dict(stamp=10.,frame='map',valid=True,status='ready',offsets=[0,1,2],obstacles=[dict(
            id=1,observation=10.,position=[0,0,0],velocity=[0,0,0],size=size,radius=.91,positions=[[0,0,0]]*3)])
        result=assess(spline,pred,10.,.4,True,margin=.1)
        self.assertEqual(result['status'],'NOMINAL_CLEAR')
        self.assertAlmostEqual(result['clearance_sampled_min'],.2)

    def test_depth_track_prediction_feeds_box_qp(self):
        from dynamic_obstacle_sim.candidate_refiner import Refiner
        core=VisualTracker()
        for i in range(41):
            objects,_=depth_objects(render([2,-1.+i*.025,.8]),R,[0,0,1.2],K)
            core.update(objects,9.+i*.05)
        raw=core.predict(11.)
        self.assertTrue(raw['valid']);self.assertEqual(len(raw['obstacles']),1)
        p=dict(stamp=11.,frame='map',valid=True,status=raw['status'],offsets=raw['offsets'],
               scene_session=core.session,scene_sequence=core.sequence,obstacles=[dict(
                   id=o['id'],position=o['position'],velocity=o['velocity'],size=o['size'],sizes=o['sizes'],size_rate=o['size_rate'],
                   state=o['state_time'],observation=o['observation_time'],positions=o['positions'])
                   for o in raw['obstacles']])
        source=Spline(3,np.arange(-3,24)*.2,[[.7*(i-1)*.2,0.5,1.2] for i in range(23)],11.2,1)
        from test_static_free_space import message
        from dynamic_obstacle_sim.static_free_space import FreeGrid
        cells=np.zeros((70,60,30),np.int8);cells[50:,:,:]=100
        msg=message(cells,(-1,-3,0),.1,stamp=11.)
        msg.reason='depth_static_separated';msg.scene_session=core.session
        msg.scene_sequence=core.sequence;msg.removed_object_ids=core.dynamic_ids
        grid=FreeGrid(msg,.4,.1)
        result=Refiner(budget=2.,require_static=True).refine(source,p,11.,True,grid)
        self.assertEqual(result['baseline_status'],'NOMINAL_CONFLICT',result)
        self.assertEqual(result['status'],'DYNAMIC_CANDIDATE',result)
        self.assertGreater(result['clearance_lower_bound'],0)
        self.assertLessEqual(result['speed_bound'],1.+1e-5)
        self.assertLessEqual(result['acceleration_bound'],1.+1e-5)
        self.assertTrue(result['static_verified'])
        from scipy.interpolate import BSpline
        c,ref=result['candidate'],result['reference']
        for order in (0,1,2):
            np.testing.assert_allclose(BSpline(c.u,c.points,3)(c.u[3],order),BSpline(ref.u,ref.points,3)(ref.u[3],order),atol=1e-5)
        self.assertTrue(result['moving_without_internal_stop'])


if __name__=='__main__': unittest.main()
