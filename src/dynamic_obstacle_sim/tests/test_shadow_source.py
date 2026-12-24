import unittest
import json
import sys
import types
import threading
from unittest.mock import Mock, patch
import numpy as np
from scipy.interpolate import BSpline

from test_static_free_space import message
from dynamic_obstacle_sim.static_free_space import FreeGrid
from dynamic_obstacle_sim.collision_monitor import Spline
from dynamic_obstacle_sim.candidate_refiner import derivative_matrix
from dynamic_obstacle_sim.shadow_source import SourceSession, observed_goal, prepare_source, channel_details
from dynamic_obstacle_sim.geometry_check import box_rays, evaluate_geometry
from dynamic_obstacle_sim.collision_monitor import Monitor
import test_candidate_refiner as helpers
from test_candidate_refiner import prediction


def hovering_start():
    # Repeated first/last controls give zero initial velocity/acceleration, without repeated knots.
    return Spline(3, np.arange(-3, 10)*.4,
        [[0,0,1.5]]*3+[[.4,0,1.5],[.8,0,1.5],[1.2,0,1.5]]+[[1.5,0,1.5]]*3, 10., 1)


class SourceTests(unittest.TestCase):
    def test_obstructed_line_does_not_replace_user_goal(self):
        cells=np.zeros((60,60,30),np.int8);cells[19:31,27:33,:]=100
        grid=FreeGrid(message(cells,(-1,-3,0),.1),.4,.1)
        start=np.array([0.,0.,1.5]);goal=np.array([3.,0.,1.5])
        np.testing.assert_array_equal(observed_goal(grid,start,goal),goal)
        self.assertFalse(grid.verify([(np.eye(4),None)],start+np.linspace(0,1,4)[:,None]*(goal-start))[0])

    def test_source_may_stop_only_at_requested_goal(self):
        s=hovering_start();grid=FreeGrid(message(),.4,.1)
        with self.assertRaisesRegex(ValueError,'source_stops_before_requested_goal'):
            prepare_source(s,grid,10.05,[0,0,1.5],[0,0,0],1.,1.,[3,0,1.5])
        out,_=prepare_source(s,grid,10.05,[0,0,1.5],[0,0,0],1.,1.,[1.5,0,1.5])
        np.testing.assert_allclose(out.evaluate(out.end),[1.5,0,1.5])

    def test_unknown_start_is_allowed_but_occupied_start_and_wall_still_block(self):
        cells = np.zeros((50,40,30), dtype=np.int8); cells[28,:,:] = -1
        grid = FreeGrid(message(cells), .4, .1)
        np.testing.assert_allclose(observed_goal(grid, [.5,0,1.5], [3,0,1.5]), [3,0,1.5])
        self.assertGreater(grid.body_counts([.5,0,1.5])['unknown'], 0)
        cells[28,:,:] = 100
        grid = FreeGrid(message(cells), .4, .1)
        with self.assertRaisesRegex(ValueError, 'start_body_intersects_occupied_or_boundary'):
            observed_goal(grid, [.5,0,1.5], [3,0,1.5])
        goal = observed_goal(grid, [-2,0,1.5], [2,0,1.5])
        self.assertEqual(goal[0], 2.)
        with self.assertRaisesRegex(ValueError, 'start_body_intersects_occupied_or_boundary'):
            observed_goal(grid, [-4.9,0,1.5], [0,0,1.5])

    def test_too_short_unobserved_channel_and_goal_reached(self):
        grid = FreeGrid(message(), .4, .1)
        with self.assertRaisesRegex(ValueError, 'goal_reached'):
            observed_goal(grid, [0,0,1.5], [.005,0,1.5])
        np.testing.assert_allclose(observed_goal(grid,[0,0,1.5],[.1,0,1.5]),[.1,0,1.5])
        np.testing.assert_allclose(observed_goal(grid,[0,0,1.5],[2,0,1.5]),[2,0,1.5])
        with self.assertRaisesRegex(ValueError, 'invalid_goal'):
            observed_goal(grid, [0,0,1.5], [float('nan'),0,1.5])

    def test_retime_preserves_curve_and_bounds_entire_velocity_acceleration(self):
        s = hovering_start(); grid = FreeGrid(message(), .4, .1)
        out, result = prepare_source(s, grid, 10.05, [0,0,1.5], [0,0,0], .5, .8)
        self.assertGreater(result['time_scale'], 1.)
        self.assertLessEqual(result['speed_bound'], .5)
        self.assertLessEqual(result['acceleration_bound'], .8)
        for ratio in np.linspace(0,1,301):
            np.testing.assert_allclose(out.evaluate(out.start+ratio*(out.end-out.start)),
                                       s.evaluate(s.start+ratio*(s.end-s.start)), atol=1e-12)
        for nu, cap in [(1,.5),(2,.8)]:
            dense = BSpline(out.u,out.points,3)(np.linspace(out.u[3],out.u[len(out.points)],1001),nu)
            self.assertLessEqual(np.linalg.norm(dense,axis=1).max(),cap)
        self.assertFalse(result['execution_authorized'])

    def test_source_accepts_unknown_hull_but_rejects_occupied_stale_or_wrong_start(self):
        s = hovering_start(); grid = FreeGrid(message(), .4, .1)
        for pos,vel,now,error in [([1,0,1.5],[0,0,0],10.05,'measured_position'),
                                ([0,0,1.5],[0,0,0],11.1,'map_stale')]:
            with self.assertRaisesRegex(ValueError,error): prepare_source(s,grid,now,pos,vel,.5,.8)
        cells = np.zeros((50,40,30),dtype=np.int8); cells[29,:,:] = -1
        _, details = prepare_source(s,FreeGrid(message(cells),.4,.1),10.05,[0,0,1.5],[0,0,0],1.,1.)
        self.assertTrue(details['static_verified'])
        cells[29,:,:] = 100
        with self.assertRaisesRegex(ValueError,'intersects_occupied_or_boundary'):
            prepare_source(s,FreeGrid(message(cells),.4,.1),10.05,[0,0,1.5],[0,0,0],.5,.8)

    def test_each_episode_reset_requires_new_request_including_same_seed(self):
        state = SourceSession()
        for i in range(4):
            t = 10.+8*i
            self.assertTrue(state.observe((i,42),i*160,'map:1',t))
            self.assertFalse(state.accepts(t-1))
            state.request(t+.1)
            self.assertFalse(state.accepts(t))
            self.assertTrue(state.accepts(t+.2))
            self.assertFalse(state.observe((i,42),i*160+1,'map:1',t+.2))
        self.assertTrue(state.observe((3,42),0,'map:1',35))
        self.assertIsNone(state.request_stamp)
        state.request(35)
        self.assertTrue(state.observe((3,42),1,'map:2',35.1))
        self.assertFalse(state.accepts(35.2))
        state.request(35.2)
        self.assertTrue(state.observe((3,42),2,'map:2',2))

    def test_delayed_response_cannot_satisfy_a_new_request(self):
        state = SourceSession(); state.request(10., 10000000000)
        state.invalidate(); state.request(10.2, 10200000000)
        self.assertFalse(state.accepts(10.3, 10000000000))
        self.assertTrue(state.accepts(10.3, 10200000000))


class GeometryTests(unittest.TestCase):
    def test_axial_depth_not_range_and_three_faces(self):
        center=np.array([2.,.7,-.55]); origin=np.zeros(3); half=np.array([.3]*3)
        hits = np.array([[1.7,.7,-.55],[2.,.4,-.55],[2.,.7,-.25]])
        # Here optical forward is world X, so normalize rays by world X for axial depth.
        rays = hits/hits[:,0,None]
        depth,faces,valid=box_rays(origin,rays,center,np.eye(3),half)
        np.testing.assert_allclose(depth,hits[:,0]); np.testing.assert_array_equal(faces,[0,1,2])
        self.assertTrue(valid.all())
        self.assertFalse(np.allclose(depth,np.linalg.norm(hits,axis=1)))

    def test_missing_face_invalid_depth_and_bad_alignment_cannot_confirm(self):
        good=[[.01]*120]*3
        self.assertTrue(evaluate_geometry(good,[.02]*20,[.8]*20,20)['passed'])
        for errors, pos, angles in [(good[:2]+[[]],[.02]*20,[.8]*20),
                                    (good[:2]+[[float('nan')]*120],[.02]*20,[.8]*20),
                                    (good,[.06]*20,[.8]*20),(good,[.02]*20,[3.]*20)]:
            self.assertFalse(evaluate_geometry(errors,pos,angles,20)['passed'])


class SourceNodeTests(unittest.TestCase):
    def test_episode_callback_requests_then_accepts_only_matching_measured_source(self):
        module, ros = helpers.NodeTests().load_node()
        def stamp(t): return types.SimpleNamespace(to_sec=lambda:t, to_nsec=lambda:round(t*1e9))
        def point(*v): return types.SimpleNamespace(**dict(zip('xyz',v)))
        class Path:
            def __init__(self): self.header=types.SimpleNamespace(); self.poses=[]
        class PoseStamped:
            def __init__(self): self.pose=types.SimpleNamespace(orientation=types.SimpleNamespace())
        nav=types.ModuleType('nav_msgs.msg'); nav.Path=Path
        geo=types.ModuleType('geometry_msgs.msg'); geo.PoseStamped=PoseStamped
        n=module.Node.__new__(module.Node); n.manage_source=True; n.source=SourceSession()
        n.lock=threading.RLock(); n.cache=Monitor(); n.session=(0,42); n.last_index=20
        n.revision=0; n.last_refine=0.
        n.grid=FreeGrid(message(np.full((50,40,30),-1,np.int8)),.4,.1); n.grid_error=None
        n.map_key=('test:1',1); n.grid_token=0; n.aligned=True
        n.goal=np.array([1.5,0.,1.5]); n.refiner=types.SimpleNamespace(max_age=.2,max_map_age=1.,max_speed=.5,max_acc=.8)
        n.odom=types.SimpleNamespace(header=types.SimpleNamespace(frame_id='map',stamp=stamp(10.)),
            pose=types.SimpleNamespace(pose=types.SimpleNamespace(position=point(0,0,1.5))),
            twist=types.SimpleNamespace(twist=types.SimpleNamespace(linear=point(0,0,0))))
        n.request_pub=Mock(); n.source_report=Mock(); n.source_pub=Mock()
        ros.Time.now.return_value=stamp(10.); ros.Time.from_sec.side_effect=stamp
        ros.get_param.side_effect=lambda key,default: {'~alignment_confirmed':True,'~alignment_map_id':'test:1'}.get(key,default)
        msg=types.SimpleNamespace(episode=1,seed=42,sample_index=21)
        with patch.object(module,'prediction_data',side_effect=lambda _: prediction(stamp=ros.Time.now().to_sec())), \
                patch.dict(sys.modules,{'nav_msgs.msg':nav,'geometry_msgs.msg':geo}), patch.object(module,'Point',side_effect=point):
            n.prediction(msg)
            self.assertIsNone(n.cache.spline)
            n.request_source(10.)
            self.assertEqual(n.request_pub.publish.call_count,1)
            report=json.loads(n.source_report.publish.call_args.args[0])
            self.assertEqual(report['static_policy'],'occupied_only_unknown_allowed')
            self.assertEqual(report['planning_subgoal'],[1.5,0.,1.5])
            # A static reference is allowed before dynamic certification. The
            # candidate's scene coverage check must still reject missing risk.
            n.grid.evidence_reason='depth_static_separated'
            n.grid.scene_session='visual';n.grid.scene_sequence=1;n.grid.removed_object_ids=(7,)
            before=n.cache.prediction
            n.cache.prediction=dict(before,scene_session='visual',scene_sequence=2,obstacles=[],status='empty')
            n.source_inputs(10.)
            from dynamic_obstacle_sim.static_free_space import require_scene_coverage
            with self.assertRaisesRegex(ValueError,'removed_object_missing_prediction'):
                require_scene_coverage(n.grid,n.cache.prediction)
            n.grid.removed_object_ids=()
            n.source_inputs(10.)
            n.cache.prediction=before;n.grid.evidence_reason='raw_depth_evidence'
            s=hovering_start()
            raw=types.SimpleNamespace(order=3,knots=s.u,pos_pts=[point(*p) for p in s.points],
                                      start_time=stamp(10.),traj_id=999)
            ros.Time.now.return_value=stamp(10.05)
            n.trajectory(raw)
            self.assertIsNone(n.cache.spline)
            raw.traj_id=10000000000
            n.trajectory(raw)
            self.assertIsNotNone(n.cache.spline, n.cache.trajectory_error)
            self.assertEqual(n.source_pub.publish.call_count,1)
            self.assertLessEqual(n.cache.spline.speed_bound,.5)
            accepted, revision = n.cache.spline, n.revision
            raw.traj_id = 999  # Delayed reply cannot erase the accepted source.
            n.trajectory(raw)
            self.assertIs(n.cache.spline, accepted)
            self.assertEqual(n.revision, revision)
            msg.episode=2; msg.sample_index=22
            n.prediction(msg)
            self.assertIsNone(n.cache.spline); self.assertIsNone(n.source.request_stamp)
            n.request_source(10.05)
            self.assertEqual(n.request_pub.publish.call_count,2)

            # A blocked new request must explain why the old measured-start source cannot be replaced.
            cells=np.full((60,60,30),100,np.int8)
            n.grid=FreeGrid(message(cells,(-1,-3,0),.1),.4,.1)
            n.cache.set_spline(s,10.5); n.cache.set_prediction(prediction(stamp=10.5),10.5)
            n.odom.header.stamp=stamp(10.5); n.source.next_request=0.
            ros.Time.now.return_value=stamp(10.5)
            n.request_source(10.5)
            self.assertIs(n.cache.spline,s)
            self.assertIsNone(n.cache.trajectory_error)
            details=json.loads(n.source_report.publish.call_args.args[0])
            self.assertGreater(details['channel_samples'][2]['occupied'],0)
            self.assertEqual(n.request_pub.publish.call_count,2)

    def test_no_goal_reports_waiting_instead_of_old_session_reset(self):
        module,ros=helpers.NodeTests().load_node()
        ros.get_param.side_effect=lambda key,default:default
        ros.Time.now.return_value.to_sec.return_value=10.
        n=module.Node();n.manage_source=True;n.source=SourceSession();n.goal=None
        n.source_report=Mock()
        n.session=(0,0,'visual');n.last_index=3
        with patch.dict(sys.modules,{'nav_msgs.msg':types.SimpleNamespace(Path=Mock),
                                   'geometry_msgs.msg':types.SimpleNamespace(PoseStamped=Mock)}):
            n.request_source(10.)
        self.assertEqual(n.cache.trajectory_error,'waiting_for_private_goal')

    def test_prediction_updates_do_not_reschedule_static_reference_requests(self):
        module, ros = helpers.NodeTests().load_node()
        ros.get_param.side_effect=lambda key,default:default
        n=module.Node(); n.manage_source=True; n.source=SourceSession()
        now=[10.]
        ros.Time.now.side_effect=lambda:types.SimpleNamespace(to_sec=lambda:now[0])
        msg=types.SimpleNamespace(episode=0,seed=42,sample_index=1)
        n.source.defer('waiting_for_fresh_valid_prediction', 10.)
        with patch.object(module,'prediction_data',side_effect=lambda _:prediction(stamp=now[0])):
            now[0]=10.05; n.prediction(msg)
            self.assertEqual(n.source.next_request,11.0)
            # Successful scheduling is not repeated for every subsequent prediction frame.
            n.source.request(10.05, 1)
            now[0]=10.10; msg.sample_index+=1; n.prediction(msg)
            self.assertEqual(n.source.next_request,12.05)
            n.source.defer('odometry_wrong_frame_or_stale',10.10)
            now[0]=10.15; msg.sample_index+=1; n.prediction(msg)
            self.assertEqual(n.source.next_request,11.10)
        n.source.defer('waiting_for_fresh_valid_prediction',10.15)
        p=prediction(stamp=10.16); p['valid']=False
        with patch.object(module,'prediction_data',return_value=p):
            now[0]=10.16; msg.sample_index+=1; n.prediction(msg)
        self.assertEqual(n.source.next_request,11.15)

    def test_revoke_watermark_is_exclusive_and_latched_publisher_is_private(self):
        module,ros=helpers.NodeTests().load_node()
        ros.get_param.side_effect=lambda key,default:default
        n=module.Node();n.next_id=7
        n.revoke_candidates();n.revoke_candidates()
        self.assertEqual(n.cancel_pub.publish.call_count,1)
        self.assertEqual(n.cancel_pub.publish.call_args.args[0].data,7)
        n.next_id=8;n.revoke_candidates()
        self.assertEqual(n.cancel_pub.publish.call_args.args[0].data,8)


if __name__ == '__main__': unittest.main()
