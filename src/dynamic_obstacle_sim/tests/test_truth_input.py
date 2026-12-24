import copy
import importlib.util
import json
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from dynamic_obstacle_sim.truth_input import TruthBuffer, TruthGuard
from dynamic_obstacle_sim.geometry_check import OPTICAL_TO_GAZEBO
from dynamic_obstacle_sim.static_free_space import FreeGrid
from dynamic_obstacle_sim.candidate_refiner import Refiner
from test_static_free_space import message
from test_candidate_refiner import straight, prediction
import test_candidate_refiner as candidate_tests

ROOT = Path(__file__).resolve().parents[1]


class TruthTests(unittest.TestCase):
    def buffer(self):
        return TruthBuffer([.12,.0325,.02], Rotation.from_matrix(OPTICAL_TO_GAZEBO).as_quat())

    def sample(self, buf, t, yaw=0., session='a'):
        r = Rotation.from_euler('z',yaw)
        body = np.array([t-10.,0.,1.2])
        camera = body+r.apply([.12,.0325,.02])
        buf.add(t,session,body,r.as_quat(),camera,r.as_quat())
        return camera

    def test_moving_image_time_pose_optical_axes_and_no_extrapolation(self):
        b = self.buffer(); a = self.sample(b,10.,0.); c = self.sample(b,10.02,.04)
        p,q,gap = b.camera(10.01)
        np.testing.assert_allclose(p,(a+c)/2,atol=1e-12)
        expected = Rotation.from_euler('z',.02).as_matrix()@OPTICAL_TO_GAZEBO
        np.testing.assert_allclose(Rotation.from_quat(q).as_matrix(),expected,atol=1e-12)
        self.assertAlmostEqual(gap,.02)
        self.assertIsNone(b.camera(10.03))
        with self.assertRaisesRegex(ValueError,'older'): b.camera(9.99)

    def test_gap_reset_and_bad_rigid_geometry_are_rejected(self):
        b=self.buffer(); self.sample(b,10.); self.sample(b,10.1)
        with self.assertRaisesRegex(ValueError,'gap'): b.camera(10.05)
        with self.assertRaisesRegex(ValueError,'session_changed'): self.sample(b,10.2,session='b')
        with self.assertRaisesRegex(ValueError,'session_changed'): self.sample(b,10.3,session='a')
        b=self.buffer();self.sample(b,10.)
        with self.assertRaisesRegex(ValueError,'session_changed'): self.sample(b,9.)
        b=self.buffer()
        with self.assertRaisesRegex(ValueError,'extrinsics'):
            b.add(10.,'a',[0,0,1],[0,0,0,1],[1,0,1],[0,0,0,1])
        b=self.buffer()
        with self.assertRaisesRegex(ValueError,'quaternion'):
            b.add(10.,'a',[0,0,1],[0,0,0,0],[.12,.0325,1.02],[0,0,0,1])

    def data(self,**change):
        return json.dumps(dict(dict(ready=True,frame='sim_world',session='a',image_stamp=10.,input_start=9.),**change))

    def test_gate_pause_invalid_new_session_and_preexisting_map(self):
        g=TruthGuard();self.assertIsNotNone(g.error(10.,100.))
        g.update(self.data(),100.)
        self.assertIsNone(g.error(10.1,100.1,9.5))
        self.assertEqual(g.error(10.1,100.1,8.),'map_predates_truth_input')
        self.assertEqual(g.error(10.1,101.),'truth_input_stale')
        self.assertEqual(g.error(10.5,100.1),'truth_input_stale')
        g.update(self.data(ready=False,reason='bad_camera'),100.1)
        self.assertIn('bad_camera',g.error(10.1,100.1))
        g.update(self.data(session='b'),100.2)
        self.assertIn('session_changed',g.error(10.2,100.2))
        for text in ('[]','{}','bad',self.data(frame='map'),self.data(image_stamp=float('nan'))):
            other=TruthGuard();other.update(text,100.)
            self.assertIsNotNone(other.error(10.,100.))

    def test_truth_frame_qp_and_static_checks_keep_wrong_frames_rejected(self):
        m=message();m.header.frame_id='sim_world'
        with self.assertRaisesRegex(ValueError,'metadata'): FreeGrid(m,.4,.1)
        grid=FreeGrid(m,.4,.1,'sim_world')
        p=prediction();p['frame']='sim_world'
        solver=Refiner(max_speed=3.,max_acc=5.,budget=2.,horizon=4.,require_static=True,planning_frame='sim_world')
        # Wide grid contains a real conflict and a lateral, continuously verified escape.
        m=message(np.zeros((100,100,40),np.int8),(-5,-5,0),.1);m.header.frame_id='sim_world'
        grid=FreeGrid(m,.4,.1,'sim_world')
        result=solver.refine(straight(),p,10.,True,grid)
        self.assertEqual(result['status'],'DYNAMIC_CANDIDATE',result)
        self.assertTrue(result['static_verified']); self.assertTrue(result['dynamic_verified'])
        self.assertFalse(result['execution_authorized'])
        p['frame']='map'
        self.assertEqual(solver.refine(straight(),p,10.,True,grid)['reason'],'prediction_wrong_frame')

    def test_candidate_truth_gate_rejects_stale_or_changed_input_at_publication(self):
        module,ros=candidate_tests.NodeTests().load_node()
        n=module.Node.__new__(module.Node); n.grid=types.SimpleNamespace(stamp=10.)
        n.truth_guard=TruthGuard();n.truth_guard.update(self.data(),100.)
        with patch.object(module.time,'monotonic',return_value=100.1):
            self.assertTrue(n.geometry_ready(10.1))
            self.assertFalse(n.geometry_ready(10.5))
            n.truth_guard.update(self.data(session='reset'),100.1)
            self.assertFalse(n.geometry_ready(10.1))
        msg=module.report_message(dict(status='REJECTED',reason='stale'),10.,1,-1,10.,'sim_world')
        self.assertEqual(msg.header.frame_id,'sim_world'); self.assertFalse(msg.execution_authorized)

    def test_requested_operating_limits_reach_launch_node_and_truth_source(self):
        planner=ROOT.parent/'ego_px4_static_bridge/config/planner.yaml'
        settings={k.strip():v.strip() for line in planner.read_text().splitlines()
                  for k,sep,v in [line.partition(':')] if sep}
        for key in ('manager/max_vel','manager/max_acc','optimization/max_vel','optimization/max_acc',
                    'bspline/limit_vel','bspline/limit_acc'):
            self.assertEqual(float(settings[key]),1.)
        for name in ('ego_static_candidate_shadow.launch','candidate_refinement.launch'):
            launch=ET.parse(ROOT/'launch'/name).getroot()
            args={e.attrib['name']:e.attrib.get('default') for e in launch.findall('arg')}
            self.assertEqual(float(args['horizon']),3.)
            self.assertEqual(float(args['prediction_horizon']),3.)
            if name=='candidate_refinement.launch':
                self.assertEqual(float(args['max_speed']),1.);self.assertEqual(float(args['max_acc']),1.)
            else:
                # The shadow EGO uses the shared planner file, with no hidden lower overrides.
                for e in launch.iter('param'): self.assertNotIn(e.attrib['name'],settings.keys() & {
                    'manager/max_vel','manager/max_acc','optimization/max_vel','optimization/max_acc',
                    'bspline/limit_vel','bspline/limit_acc'})
        cv={k.strip():v.strip() for line in (ROOT/'config/cv_prediction.yaml').read_text().splitlines()
            for k,sep,v in [line.partition(':')] if sep and not line.startswith('#')}
        self.assertEqual(float(cv['horizon']),3.);self.assertEqual(float(cv['step']),.1)
        module,ros=candidate_tests.NodeTests().load_node()
        ros.get_param.side_effect=lambda key,default:default
        node=module.Node()
        self.assertEqual((node.refiner.max_speed,node.refiner.max_acc,node.refiner.horizon),(1.,1.,3.))
        from test_shadow_source import hovering_start
        from dynamic_obstacle_sim.shadow_source import SourceSession
        node.manage_source=True;node.truth_guard=object();node.source=SourceSession()
        node.source.request(10.,1);node.grid=FreeGrid(message(),.4,.1)
        node.source_pub=Mock();node.source_report=Mock()
        raw=hovering_start();stamp=types.SimpleNamespace(to_sec=lambda:10.)
        node.goal=raw.evaluate(raw.end)
        msg=types.SimpleNamespace(order=3,knots=raw.u,start_time=stamp,traj_id=1,
            pos_pts=[types.SimpleNamespace(x=p[0],y=p[1],z=p[2]) for p in raw.points])
        ros.Time.now.return_value=stamp
        with patch.object(node,'source_inputs',return_value=([0.,0.,1.5],[0.,0.,0.])), \
                patch.object(module,'prepare_source',wraps=module.prepare_source) as prepare:
            node.trajectory(msg)
        self.assertEqual(prepare.call_args.args[-3:-1],(1.,1.))
        self.assertIsNotNone(node.cache.spline,node.cache.trajectory_error)

    def test_three_second_prediction_bounds_new_limit_candidate_without_extrapolation(self):
        from test_shadow_source import hovering_start
        from dynamic_obstacle_sim.shadow_source import prepare_source
        from dynamic_obstacle_sim.collision_monitor import Spline
        raw=hovering_start();points=raw.points.copy();points[:,0]*=4/3;points[:,2]=1.3
        raw=Spline(3,raw.u,points,9.95,1)
        grid=FreeGrid(message(),.4,.1)
        source,_=prepare_source(raw,grid,10.,[0,0,1.3],[0,0,0],1.,1.)
        pred=prediction(center=(1.4,5.,.8),velocity=(0,1.,0))
        pred['offsets']=np.arange(31)*.1
        obj=pred['obstacles'][0]
        obj['positions']=np.array(obj['position'])+pred['offsets'][:,None]*np.array(obj['velocity'])
        result=Refiner(require_static=True,budget=2.).refine(source,pred,10.05,True,grid)
        self.assertEqual(result['status'],'UNCHANGED_CANDIDATE',result)
        self.assertTrue(result['static_verified']);self.assertTrue(result['dynamic_verified'])
        self.assertLessEqual(result['speed_bound'],1.+1e-5)
        self.assertLessEqual(result['acceleration_bound'],1.+1e-5)
        candidate=result['candidate']
        self.assertAlmostEqual(candidate.start,10.3)
        self.assertAlmostEqual(candidate.end,13.)
        self.assertAlmostEqual(candidate.end-candidate.start,2.7)
        self.assertTrue(result['dynamic_report']['full_window'])

    def test_low_speed_coarse_source_avoids_unneeded_sphere_detour(self):
        from test_shadow_source import hovering_start
        from dynamic_obstacle_sim.shadow_source import prepare_source
        from dynamic_obstacle_sim.collision_monitor import Spline
        raw=hovering_start();points=raw.points.copy();points[:,0]*=4/3;points[:,2]=1.3
        raw=Spline(3,raw.u,points,9.95,1)
        cells=np.zeros((50,50,21),np.int8);origin=np.array([-1,-2.5,.2]);center=np.array([1.4,-1.5,.8])
        centers=origin+(np.indices(cells.shape).transpose(1,2,3,0)+.5)*.1
        cells[np.all(abs(centers-center)<=np.array([.35,.35,.85]),axis=3)]=100
        msg=message(cells,origin,.1,stamp=10.);msg.header.frame_id='sim_world'
        grid=FreeGrid(msg,.4,.1,'sim_world')
        source,stats=prepare_source(raw,grid,10.,[0,0,1.3],[0,0,0],.4,.6)
        self.assertLessEqual(stats['speed_bound'],.4)
        p=prediction(center=center,velocity=[0,1.,0]);p['frame']='sim_world'
        r=Refiner(planning_frame='sim_world',require_static=True,budget=2.,max_speed=.5,max_acc=.8,horizon=4.).refine(source,p,10.05,True,grid)
        self.assertEqual(r['status'],'UNCHANGED_CANDIDATE',r)
        self.assertGreater(r['baseline_clearance'],0.);self.assertGreater(r['clearance_lower_bound'],0.)
        self.assertTrue(r['static_verified']);self.assertTrue(r['dynamic_verified'])
        self.assertLessEqual(r['speed_bound'],.5+1e-5);self.assertLessEqual(r['acceleration_bound'],.8+1e-5)

    def test_launch_interfaces_and_plugin_install_are_complete(self):
        for name in ('step6_truth.launch','step6_truth_session.launch','candidate_refinement.launch',
                     'ego_static_candidate_shadow.launch','obstacle_frame_bridge.launch'):
            root=ET.parse(ROOT/'launch'/name).getroot()
            declared={e.attrib['name'] for e in root.findall('arg')}
            import re
            for used in re.findall(r'\$\(arg ([^)]*)\)',ET.tostring(root,encoding='unicode')):
                self.assertIn(used,declared,(name,used))
            for include in root.iter('include'):
                value=include.attrib['file']
                if '$(find dynamic_obstacle_sim)' not in value: continue
                target=ROOT/value.split('$(find dynamic_obstacle_sim)/')[1]
                accepts={e.attrib['name'] for e in ET.parse(target).getroot().findall('arg')}
                self.assertTrue({e.attrib['name'] for e in include.findall('arg')} <= accepts)
        sdf=ET.parse(ROOT/'models/iris_fusion_truth.sdf').getroot()
        self.assertEqual(sdf.find('.//plugin').attrib['filename'],'libego_truth_state.so')
        cmake=(ROOT/'CMakeLists.txt').read_text()
        for value in ('GazeboTruthState.msg','src/gazebo_truth_state_plugin.cpp','scripts/gazebo_truth_bridge.py','tools/check_step6_truth.py'):
            self.assertIn(value,cmake)
        self.assertNotIn('alignment_file',(ROOT/'launch/step6_truth_session.launch').read_text())
        for filename in (ROOT/'launch').glob('*.launch'):
            text=filename.read_text()
            self.assertNotIn('use_static_prior',text,filename)
            self.assertNotIn('static_prior_map.py',text,filename)
            self.assertNotIn('prior_voxel_snapshot',text,filename)

    def test_depth_checker_validates_raw_snapshot_and_input_lifetime(self):
        module,_=self.load_ros_script('tools/check_step6_truth.py')
        msg=message();msg.header.frame_id='sim_world'
        grid,sample=module.depth_snapshot(msg,10.05)
        self.assertEqual(sample['reason'],'raw_depth_evidence')
        self.assertIsNone(module.map_input_error({'map':(grid,100.,None)},10.05,100.1))
        self.assertEqual(module.map_input_error({},10.05,100.),'waiting_for_raw_depth_map')
        self.assertEqual(module.map_input_error({'map':(grid,100.,None)},10.05,102.),'depth_map_receipt_stale')
        self.assertEqual(module.map_input_error({'map':(grid,100.,None)},12.,100.),'map_stale')
        for change in ('prior','frame','cells','stale','future','invalid'):
            bad=copy.deepcopy(msg)
            if change=='prior': bad.reason='bounded_gazebo_static_prior'
            if change=='frame': bad.header.frame_id='map'
            if change=='cells': bad.cells=bad.cells[:-1]
            if change=='invalid': bad.valid=False
            now=12. if change=='stale' else 9. if change=='future' else 10.05
            with self.assertRaises(ValueError): module.depth_snapshot(bad,now)
        unknown=message(np.full((20,20,20),-1,np.int8));unknown.header.frame_id='sim_world'
        grid,_=module.depth_snapshot(unknown,10.05)
        self.assertTrue(grid.free_box(*grid.indices(np.array([[-3.,-2.,1.]]))))
        self.assertGreater(grid.body_counts([-3.,-2.,1.])['unknown'],0)

    def test_checker_joins_final_versions_and_keeps_timing_populations_separate(self):
        module,_=self.load_ros_script('tools/check_step6_truth.py')
        row=dict(candidate_id=3,source_id=7,prediction_stamp=10.01,map_id='raw:1',map_revision=2)
        detail=dict(candidate_id=3,source=dict(id=7),baseline_status='NOMINAL_CONFLICT',
                    publication_check=dict(final_prediction_stamp=10.01,final_map_id='raw:1',final_map_revision=2),
                    dynamic_report=dict(status='NOMINAL_CLEAR',full_window=True,reason='positive_continuous_nominal_bound'))
        module.attach_checks([row],[detail])
        self.assertTrue(row['full_window']);self.assertEqual(row['baseline_status'],'NOMINAL_CONFLICT')
        wrong=dict(candidate_id=3,source_id=7,prediction_stamp=10.02,map_id='raw:1',map_revision=2)
        module.attach_checks([wrong],[detail]);self.assertNotIn('full_window',wrong)
        stats=module.timing_summary([dict(status='DYNAMIC_CANDIDATE',solver_processing_ms=20.,processing_ms=25.),
                                     dict(status='UNCHANGED_CANDIDATE',solver_processing_ms=2.,processing_ms=3.),
                                     dict(status='REJECTED',processing_ms=150.)])
        self.assertEqual(stats['DYNAMIC_CANDIDATE']['processing_ms']['p95'],25.)
        self.assertEqual(stats['UNCHANGED_CANDIDATE']['count'],1)

    def test_free_space_tool_uses_requested_truth_frame_and_rejects_priors(self):
        import io
        with patch.object(sys,'path',[str(ROOT/'tools')]+sys.path):
            module,ros=self.load_ros_script('tools/check_step6_free_space.py')
        ns=types.SimpleNamespace
        for frame,topic,prior in (('sim_world','/ego_truth/odom',False),
                                  ('map','/ego_bridge/odom',False),('sim_world','/ego_truth/odom',True)):
            msg=message(np.full((50,40,30),-1,np.int8));msg.header.frame_id=frame
            if prior: msg.reason='bounded_gazebo_static_prior'
            odom=ns(header=ns(frame_id=frame,stamp=ns(to_sec=lambda:10.)),
                    pose=ns(pose=ns(position=ns(x=0.,y=0.,z=1.2),orientation=ns(x=0.,y=0.,z=0.,w=1.))))
            ros.myargv.return_value=['check','--planning-frame',frame,'--odom-topic',topic]
            ros.wait_for_message.reset_mock();ros.wait_for_message.side_effect=[msg,odom]
            ros.get_param.side_effect=lambda key:.4 if key.endswith('/robot_radius') else .1
            ros.Time.now.return_value.to_sec.return_value=10.05
            output=io.StringIO()
            with patch('sys.stdout',output):
                if prior:
                    with self.assertRaisesRegex(ValueError,'raw_depth_evidence_required'): module.main()
                else:
                    module.main()
                    result=json.loads(output.getvalue())
                    self.assertEqual(result['planning_frame'],frame)
                    self.assertEqual(ros.wait_for_message.call_args_list[1].args[0],topic)
                    self.assertEqual(result['reason'],'OCCUPIED_CLEAR_CHANNEL_READY')
                    self.assertEqual(result['static_policy'],'occupied_only_unknown_allowed')
                    self.assertFalse(result['start_body_known_free'])
                    self.assertTrue(result['start_body_collision_free'])
                    self.assertGreater(result['start_body_cells']['unknown'],0)

    def load_ros_script(self, filename):
        ns=types.SimpleNamespace
        def pose(): return ns(position=ns(x=0.,y=0.,z=0.),orientation=ns(x=0.,y=0.,z=0.,w=1.))
        modules={'rospy':Mock()}
        for name,fields in {
            'geometry_msgs.msg':dict(PoseStamped=lambda:ns(header=ns(),pose=pose())),
            'nav_msgs.msg':dict(Odometry=Mock,Path=Mock),
            'sensor_msgs.msg':dict(CameraInfo=Mock,Image=Mock),
            'visualization_msgs.msg':dict(MarkerArray=Mock),
            'std_msgs.msg':dict(String=Mock), 'std_srvs.srv':dict(Trigger=Mock),
            'ego_planner.msg':dict(Bspline=Mock, CandidateExecutionPermit=Mock),
            'plan_env.msg':dict(VoxelMap=Mock),
            'dynamic_obstacle_sim.msg':dict(GazeboTruthState=Mock,CandidateReport=Mock,DynamicObstacleArray=Mock)}.items():
            mod=types.ModuleType(name);mod.__dict__.update(fields);modules[name]=mod
        spec=importlib.util.spec_from_file_location('truth_script_test',ROOT/filename)
        module=importlib.util.module_from_spec(spec)
        with patch.dict(sys.modules,modules): spec.loader.exec_module(module)
        return module,modules['rospy']

    def test_bridge_forwards_unchanged_image_with_matching_interpolated_pose(self):
        from collections import deque
        import threading
        module,ros=self.load_ros_script('scripts/gazebo_truth_bridge.py')
        b=module.Bridge.__new__(module.Bridge); b.lock=threading.RLock();b.core=self.buffer()
        self.sample(b.core,10.);self.sample(b.core,10.02)
        stamp=types.SimpleNamespace(to_sec=lambda:10.01)
        image=types.SimpleNamespace(header=types.SimpleNamespace(stamp=stamp))
        b.images=deque([image]); b.info_ok=True;b.info_wall=b.state_wall=100.
        b.last_image=b.input_start=b.image_wall=b.max_gap=0.;b.count=9;b.reason='waiting'
        b.camera_pub=Mock();b.depth_pub=Mock();b.status_pub=Mock()
        ros.Time.now.return_value.to_sec.return_value=10.03
        with patch.object(module.time,'monotonic',return_value=100.01): b.tick()
        p=b.camera_pub.publish.call_args.args[0]
        self.assertIs(p.header.stamp,stamp);self.assertEqual(p.header.frame_id,'sim_world')
        self.assertIs(b.depth_pub.publish.call_args.args[0],image)
        self.assertTrue(json.loads(b.status_pub.publish.call_args.args[0])['ready'])
        with patch.object(module.time,'monotonic',return_value=101.): b.tick()
        self.assertFalse(json.loads(b.status_pub.publish.call_args.args[0])['ready'])
        self.assertEqual(b.depth_pub.publish.call_count,1)

    def test_summary_distinguishes_no_conflict_from_actual_avoidance(self):
        module,_=self.load_ros_script('tools/check_step6_truth.py')
        r=dict(frame='sim_world',generated=True,static=True,dynamic=True,execution_authorized=False,
               map_id='raw:1',map_revision=1,map_stamp=10.,stamp=10.05,source_id=4,candidate_id=1,
               clearance=.1,baseline=.2,status='UNCHANGED_CANDIDATE',full_window=True,
               dynamic_status='NOMINAL_CLEAR',baseline_status='NOMINAL_CLEAR')
        maps=[dict(map_id='raw:1',revision=1,stamp=10.,valid=True,reason='raw_depth_evidence',frame='sim_world')]
        self.assertFalse(module.classify([r],maps)['passed'])
        r.update(baseline=-.1,status='DYNAMIC_CANDIDATE',baseline_status='NOMINAL_CONFLICT')
        self.assertTrue(module.classify([r],maps)['passed'])
        for change in (dict(static=False),dict(execution_authorized=True),dict(frame='map'),dict(clearance=None)):
            self.assertFalse(module.classify([dict(r,**change)],maps)['passed'])
        for change in (dict(map_id='raw:1|gazebo_static_prior:hash'),dict(map_revision=2),
                       dict(baseline_status='UNKNOWN'),dict(full_window=False),dict(stamp=12.)):
            self.assertFalse(module.classify([dict(r,**change)],maps)['passed'])
        self.assertFalse(module.classify([r])['passed'])

    def test_recorded_curves_match_report_time_frame_and_rejected_candidate_state(self):
        module,_=self.load_ros_script('tools/check_step6_truth.py');ns=types.SimpleNamespace
        def marker(name,points,stamp=10000000000,frame='sim_world'):
            return ns(ns=name,action=0,header=ns(frame_id=frame,stamp=ns(to_nsec=lambda:stamp)),
                      points=[ns(x=p[0],y=p[1],z=p[2]) for p in points])
        source=marker('reference',[[0,0,1],[1,0,1]])
        candidate=marker('candidate',[[0,0,1],[.5,.2,1],[1,0,1]])
        view=module.sampled_view(ns(markers=[source,candidate]))
        self.assertEqual(view['source_sampled_length_m'],1.)
        self.assertGreater(view['candidate_sampled_length_m'],1.)
        r=dict(stamp_ns=10000000000,frame='sim_world',generated=True,source_id=8,candidate_id=4,
               status='DYNAMIC_CANDIDATE',reason='passed')
        matched=module.match_views([r],{view['stamp_ns']:view})
        self.assertEqual(matched[0]['source_id'],8);self.assertEqual(matched[0]['candidate_xyz_m'],view['candidate_xyz_m'])
        for change in (dict(stamp_ns=10000000001),dict(frame='map'),dict(generated=False)):
            self.assertEqual(module.match_views([dict(r,**change)],{view['stamp_ns']:view}),[])
        only_source=module.sampled_view(ns(markers=[source]))
        no_candidate=dict(r,generated=False,status='REJECTED',candidate_id=-1)
        self.assertEqual(module.match_views([no_candidate],{only_source['stamp_ns']:only_source})[0]['candidate_xyz_m'],[])
        for bad in (marker('candidate',[[0,0,1],[float('nan'),0,1]]),
                    marker('candidate',[[0,0,1],[1,0,1]],stamp=10000000001),
                    marker('candidate',[[0,0,1],[1,0,1]],frame='map')):
            self.assertIsNone(module.sampled_view(ns(markers=[source,bad])))


if __name__ == '__main__': unittest.main()
