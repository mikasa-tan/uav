import unittest
import numpy as np
from test_visual_tracking import detection,R,K
from dynamic_obstacle_sim.visual_tracking import VisualTracker
from dynamic_obstacle_sim.shadow_source import source_clock_state

class V5Tests(unittest.TestCase):
    def test_node_waits_for_clock_and_consumes_original_message_once(self):
        from test_static_free_space import StaticNodeTests
        from types import SimpleNamespace as NS
        from unittest.mock import Mock
        node,_,ros=StaticNodeTests().setup_node()
        node.manage_source=True;node.odom=None;node.source_status=Mock();node.consume_trajectory=Mock()
        msg=NS(start_time=NS(to_sec=lambda:10.008),traj_id=8)
        ros.Time.now.return_value.to_sec.return_value=10.
        node.trajectory(msg);node.consume_trajectory.assert_not_called()
        ros.Time.now.return_value.to_sec.return_value=10.009
        node.retry_source_clock(None);node.retry_source_clock(None)
        node.consume_trajectory.assert_called_once_with(msg)
        self.assertEqual(msg.start_time.to_sec(),10.008)

    def test_source_collision_reports_actual_pending_voxel_and_time(self):
        from test_static_free_space import message
        from dynamic_obstacle_sim.static_free_space import FreeGrid
        cells=np.zeros((40,40,30),np.int8);cells[20,20,12]=100
        msg=message(cells,(-2,-2,0),.1);msg.pending_cells=cells.ravel();msg.static_cells=np.zeros(cells.size)
        grid=FreeGrid(msg,.1,0.)
        control=np.array([[-.6,0,1.25],[-.2,0,1.25],[.2,0,1.25],[.6,0,1.25]])
        good,_=grid.verify([(np.eye(4),[10,11,12,13])],control)
        self.assertFalse(good);self.assertEqual(grid.last_verify_detail['layer'],'pending')
        self.assertEqual(grid.last_verify_detail['voxel'],[20,20,12])
        self.assertGreaterEqual(grid.last_verify_detail['time_interval'][0],10)

    def test_partial_face_does_not_create_another_identity(self):
        t=VisualTracker()
        for i in range(100):
            size=(.6,.3 if i%8<4 else .7,1.6)
            t.update([detection([2.,-.8+.025*i,.8],size)],10.+i*.05)
        self.assertEqual(t.dynamic_ids,[1]);self.assertEqual(t.next_id,2)
        self.assertTrue(any(r['partial'] for r in t.association))

    def test_recent_track_wins_over_lost_duplicate_candidate(self):
        t=VisualTracker()
        for i in range(21):t.update([detection([2.,-.4+.025*i,.8])],10.+i*.05)
        import copy
        t.tracks[2]=copy.deepcopy(t.tracks[1]);t.tracks[2]['seen']=10.
        t.confirmed_ids.add(2)
        a=t.update([detection([2.,.125,.8])],11.05)
        self.assertEqual(a,{0:1})
        # No evidence of identity equivalence: the old risk must NOT be deleted.
        self.assertEqual(t.dynamic_ids,[1,2])

    def test_reentering_thin_face_recovers_existing_dynamic_id(self):
        t=VisualTracker()
        for i in range(21):t.update([detection([2.,-.4+.025*i,.8],(.6,.7,1.6))],10.+i*.05)
        t.update([],11.7)
        assignments=t.update([detection([2.,.3,.8],(.6,.3,1.6))],11.75)
        self.assertEqual(assignments,{0:1});self.assertEqual(t.next_id,2)
        self.assertEqual(t.predict(11.75)['obstacles'][0]['tracking_state'],'unresolved')

    def test_far_observation_resolves_visible_absence_not_invalid_depth(self):
        t=VisualTracker(sensor_depth_max=10.)
        for i in range(21):t.update([detection([2.,-.4+.025*i,.8])],10.+i*.05)
        t.update([],11.16)
        t.resolve_visible_absence(np.full((120,160),65.535),R,[0,0,1.2],K)
        self.assertEqual(t.dynamic_ids,[1])
        t.resolve_visible_absence(np.full((120,160),8.8),R,[0,0,1.2],K)
        self.assertEqual(t.dynamic_ids,[]);self.assertEqual(t.confirmed_ids,{1})

    def test_two_separate_moving_objects_keep_two_ids(self):
        t=VisualTracker()
        for i in range(40):
            t.update([detection([2.,-1+.025*i,.8]),detection([3.5,1-.025*i,.8])],10.+i*.05)
        self.assertEqual(t.dynamic_ids,[1,2]);self.assertEqual(t.next_id,3)

    def test_clock_wait_does_not_allow_large_future_or_expired_source(self):
        self.assertEqual(source_clock_state(10.008,10.),'wait')
        self.assertEqual(source_clock_state(10.008,10.009),'ready')
        self.assertEqual(source_clock_state(10.1,10.),'source_from_future')
        self.assertEqual(source_clock_state(8.,10.),'raw_ego_source_not_fresh')

if __name__=='__main__':unittest.main()
