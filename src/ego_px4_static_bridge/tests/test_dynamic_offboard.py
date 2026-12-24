"""Actual bridge callbacks with ROS message stubs; no flight commands are sent."""
import importlib.util
from pathlib import Path
import threading
import types
import unittest
from unittest.mock import Mock, patch
from test_mission_panel import modules, vector, pose, NS


class Stamp:
    def __init__(self,t=0.):self.t=t
    def to_sec(self):return self.t
    def __sub__(self,other):return Stamp(self.t-other.t)
    def __lt__(self,other):return self.t<other.t
    def __ge__(self,other):return self.t>=other.t


class Target:
    FRAME_LOCAL_NED=1
    IGNORE_YAW_RATE=2048
    IGNORE_VX,IGNORE_VY,IGNORE_VZ=8,16,32
    IGNORE_AFX,IGNORE_AFY,IGNORE_AFZ=64,128,256
    def __init__(self):self.header=NS();self.velocity=vector();self.acceleration_or_force=vector()


class DynamicBridgeTests(unittest.TestCase):
    def setUp(self):
        stubs=dict(modules);self.ros=Mock();self.ros.Time.now.return_value=Stamp(10.02)
        symbols={'rospy':self.ros,'tf.transformations':NS(euler_from_quaternion=lambda q:(0,0,0)),
            'ego_planner.msg':NS(Bspline=NS,CandidateExecutionPermit=NS),'std_msgs.msg':NS(Int64=NS,String=NS),
            'quadrotor_msgs.msg':NS(PositionCommand=NS(TRAJECTORY_STATUS_READY=1)),
            'mavros_msgs.msg':NS(State=NS,PositionTarget=Target),
            'std_srvs.srv':NS(Trigger=NS,TriggerResponse=lambda s,m:NS(success=s,message=m),SetBool=NS,SetBoolResponse=NS)}
        stubs.update(symbols)
        spec=importlib.util.spec_from_file_location('bridge_v6',Path(__file__).resolve().parents[1]/'scripts/offboard_bridge.py')
        mod=importlib.util.module_from_spec(spec)
        with patch.dict(__import__('sys').modules,stubs):spec.loader.exec_module(mod)
        self.module=mod;b=mod.Offboard.__new__(mod.Offboard);self.bridge=b
        b.lock=threading.RLock();b.frame='map';b.require_permit=True;b.goal_epoch=1
        b.cancelled=set();b.events=[];b.event_seq=0
        b.permits={1:(10.,13.,10.1)};b.curves={1:(10.,13.)};b.cancel_watermark=0
        b.last_active_permit=None;b.gap_started=None;b.no_permit_commands=0
        b.permit_handover_waits=0;b.permit_handover_grace=.05;b.dynamic_faults=[]
        b.follow=True;b.tracking=False;b.dynamic_fault=False;b.follow_since=Stamp(9.)
        b.cmd=None;b.valid_traj_id=None;b.max_speed=b.max_acceleration=1.;b.max_error=.05
        b.feedforward=True;b.depth_stamp=b.state_received=Stamp(10.);b.last_now=Stamp(10.)
        b.odom_timeout=b.depth_timeout=b.cmd_timeout=.3
        b.state=NS(connected=True,armed=True,mode='OFFBOARD')
        b.odom=NS(header=NS(stamp=Stamp(10.)),pose=NS(pose=pose()))
        b.hold=vector();b.hold_yaw=0;b.pub=Mock();b.z=1.2

    def command(self,velocity=(.9,.9,.9),acceleration=(.9,.9,.9),tid=1):
        return NS(header=NS(stamp=Stamp(10.02),frame_id='map'),trajectory_id=tid,trajectory_flag=1,
            position=vector(),velocity=vector(*velocity),acceleration=vector(*acceleration),yaw=0.)

    def test_diagonal_pva_reaches_position_target(self):
        b=self.bridge;b.cmd_cb(self.command());self.assertTrue(b.tracking)
        b.tick(None);out=b.pub.publish.call_args.args[0]
        self.assertEqual(out.velocity.x,.9);self.assertEqual(out.acceleration_or_force.z,.9)
        self.assertEqual(out.type_mask,Target.IGNORE_YAW_RATE)

    def test_pending_trajectory_does_not_invalidate_active_commands(self):
        b=self.bridge;b.spline_cb(NS(order=3,traj_id=2,start_time=Stamp(10.1),knots=[-.6,-.4,-.2,0,.2,.4,.6,.8],pos_pts=[0]*4))
        b.cmd_cb(self.command());self.assertEqual(b.valid_traj_id,1)
        b.cmd_cb(self.command(tid=2));self.assertEqual(b.valid_traj_id,1)

    def test_acceleration_violation_stops_authorized_output(self):
        b=self.bridge;b.cmd_cb(self.command(acceleration=(1.01,0,0)))
        self.assertTrue(b.dynamic_fault);b.tick(None);b.pub.publish.assert_not_called()

    def test_lease_expiry_is_not_automatic_endpoint_hold(self):
        b=self.bridge;b.cmd_cb(self.command());self.ros.Time.now.return_value=Stamp(10.11)
        b.tick(None);self.assertTrue(b.dynamic_fault);b.pub.publish.assert_not_called()

    def test_new_permit_waits_for_first_command_without_old_output(self):
        b=self.bridge;b.cmd_cb(self.command())
        b.permits[2]=(10.1,13.1,10.2);b.curves[2]=(10.1,13.1)
        self.ros.Time.now.return_value=Stamp(10.105);b.tick(None)
        self.assertFalse(b.dynamic_fault);b.pub.publish.assert_not_called()
        cmd=self.command(tid=2);cmd.header.stamp=Stamp(10.11)
        self.ros.Time.now.return_value=Stamp(10.11);b.cmd_cb(cmd);b.tick(None)
        self.assertEqual(b.valid_traj_id,2);self.assertFalse(b.dynamic_fault)
        b.pub.publish.assert_called_once()

    def test_missing_first_command_cannot_extend_new_lease_wait(self):
        b=self.bridge;b.cmd_cb(self.command());b.permits[2]=(10.1,13.1,10.2);b.curves[2]=(10.1,13.1)
        self.ros.Time.now.return_value=Stamp(10.14);b.tick(None)
        self.assertFalse(b.dynamic_fault);b.pub.publish.assert_not_called()
        self.ros.Time.now.return_value=Stamp(10.16);b.tick(None)
        self.assertTrue(b.dynamic_fault);b.pub.publish.assert_not_called()

    def test_manual_takeoff_can_restart_setpoint_stream(self):
        b=self.bridge;b.dynamic_fault=True
        self.assertTrue(b.takeoff(None).success);self.assertFalse(b.dynamic_fault)
        b.tick(None);self.assertTrue(b.pub.publish.called)
        self.assertEqual(b.pub.publish.call_args.args[0].type_mask & Target.IGNORE_AFX,Target.IGNORE_AFX)

    def test_old_epoch_or_extended_duplicate_permit_cannot_revive(self):
        b=self.bridge
        permit=NS(header=NS(frame_id='map'),revoked=False,candidate_id=1,goal_epoch=1,
                  start_time=Stamp(10.),end_time=Stamp(13.),valid_until=Stamp(10.09))
        b.permit_cb(permit);self.assertEqual(b.permits[1][2],10.1)
        b.cancel_cb(NS(data=2));self.assertFalse(b.permitted(1,10.02))
        b.permit_cb(permit);self.assertFalse(b.permitted(1,10.02))


if __name__=='__main__':unittest.main()

class LifecycleTests(unittest.TestCase):
    def setUp(self):
        self.fixture=DynamicBridgeTests()
        self.fixture.setUp()
        self.b=self.fixture.bridge
        self.ros=self.fixture.ros

    def stage(self,tid):
        self.b.spline_cb(NS(order=3,traj_id=tid,start_time=Stamp(10.1),
            knots=[-.6,-.4,-.2,0,.2,.4,.6,.8],pos_pts=[0]*4))

    def permit(self,tid,epoch=1):
        self.b.permit_cb(NS(header=NS(frame_id='map'),revoked=False,candidate_id=tid,goal_epoch=epoch,
            start_time=Stamp(10.1),end_time=Stamp(10.3),valid_until=Stamp(10.2)))

    def test_cancel_reorder_same_slot_both_permit_orders(self):
        import itertools
        for first,early,permit_first in itertools.product((True,False),repeat=3):
            with self.subTest(first=first,early=early,permit_first=permit_first):
                self.setUp()
                b=self.b
                if first:b.permits.clear();b.curves.clear()
                else:b.cmd_cb(self.fixture.command())
                if not early:self.stage(2)
                b.cancel_candidate_cb(NS(data=2))
                b.cancel_candidate_cb(NS(data=2))
                self.permit(2);self.stage(2)
                self.assertFalse(b.permitted(2,10.11))
                if not first:
                    b.tick(None)
                    self.assertTrue(b.permitted(1,10.02))
                    self.assertFalse(b.permitted(1,10.1))
                    b.pub.publish.assert_called_once()
                self.assertEqual(b.cancel_watermark,0)
                if permit_first:self.permit(3)
                self.stage(3);self.permit(3);self.stage(3)
                self.ros.Time.now.return_value=Stamp(10.11)
                cmd=self.fixture.command(tid=3)
                b.cmd_cb(cmd)
                self.assertNotEqual(b.valid_traj_id,3)
                cmd.header.stamp=Stamp(10.11)
                b.cmd_cb(cmd);b.tick(None)
                self.assertEqual(b.valid_traj_id,3)
                self.assertEqual(b.events[-1]['event'],'pva_publish')
                self.assertEqual(b.events[-1]['candidate_id'],3)
                self.assertEqual(b.events[-2]['event'],'pva_check')
                b.cancel_cb(NS(data=4));b.cancel_cb(NS(data=1))
                self.assertNotIn(2,b.cancelled)
                self.assertEqual(b.cancel_watermark,4)
                self.stage(2);self.permit(2);self.permit(4,0)
                self.assertNotIn(4,b.permits)
                self.assertFalse(b.permitted(2,10.11))
                b.pub.reset_mock();b.tick(None);b.tick(None)
                self.assertTrue(b.dynamic_fault);b.pub.publish.assert_not_called()
                self.assertEqual([v['seq'] for v in b.events],list(range(1,len(b.events)+1)))
                self.assertEqual(b.events[-1]['event'],'dynamic_fault')

    def test_grace_requires_live_matching_successor(self):
        for case in ('missing','exact','global'):
            self.setUp()
            b=self.b;b.cmd_cb(self.fixture.command());self.permit(2)
            if case!='missing':self.stage(2)
            if case=='exact':b.cancel_candidate_cb(NS(data=2))
            if case=='global':b.cancel_cb(NS(data=3))
            self.ros.Time.now.return_value=Stamp(10.105)
            b.tick(None)
            self.assertTrue(b.dynamic_fault);b.pub.publish.assert_not_called()

    def test_clock_reset_latches_fault(self):
        b=self.b;b.cmd_cb(self.fixture.command())
        self.ros.Time.now.return_value=Stamp(9.99);b.tick(None)
        self.ros.Time.now.return_value=Stamp(10.02);b.tick(None)
        self.assertTrue(b.dynamic_fault);b.pub.publish.assert_not_called()
