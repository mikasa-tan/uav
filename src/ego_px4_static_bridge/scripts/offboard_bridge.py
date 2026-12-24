#!/usr/bin/env python3
"""SITL reference bridge. Sole owner of MAVROS setpoints; no auto arming.
Explicit services select takeoff/hold/follow. Position/velocity/acceleration references.
"""
import copy
import json
import math
import threading
import time
from collections import deque
import rospy
from tf.transformations import euler_from_quaternion
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image
from mavros_msgs.msg import State, PositionTarget
from quadrotor_msgs.msg import PositionCommand
from ego_planner.msg import Bspline, CandidateExecutionPermit
from std_msgs.msg import Int64, String
from std_srvs.srv import Trigger, TriggerResponse, SetBool, SetBoolResponse


def xyz(v):
    return (v.x, v.y, v.z)


def distance(a, b):
    return math.sqrt(sum((x-y)**2 for x,y in zip(xyz(a), xyz(b))))


def _aligned_odom_pos(odom, cmd_stamp):
    pos = xyz(odom.pose.pose.position)
    dt = (cmd_stamp - odom.header.stamp).to_sec()
    if not (math.isfinite(dt) and dt > 0.0):
        return pos
    dt = min(dt, 0.05)
    vel = xyz(odom.twist.twist.linear)
    return tuple(p + v * dt for p, v in zip(pos, vel))


class Offboard:
    def __init__(self):
        self.lock = threading.RLock()
        self.frame = rospy.get_param('~planning_frame', 'map')
        self.z = float(rospy.get_param('~takeoff_z', 1.2))
        self.feedforward = rospy.get_param('~use_velocity', True)
        self.odom_timeout = float(rospy.get_param('~odom_timeout', 0.3))
        self.depth_timeout = float(rospy.get_param('~depth_timeout', 0.5))
        self.cmd_timeout = float(rospy.get_param('~cmd_timeout', 0.3))
        self.max_error = float(rospy.get_param('~max_tracking_error', 0.5))
        self.max_speed = float(rospy.get_param('~max_command_speed', 1.0))
        self.max_z_acceleration = float(rospy.get_param("~max_z_acceleration", float("inf")))
        self.max_acceleration = float(rospy.get_param('~max_command_acceleration', 1.0))
        self.require_permit=bool(rospy.get_param('~require_execution_permit',False))
        self.permit_handover_grace=float(rospy.get_param('~permit_handover_grace',0.05))
        self.permits={};self.curves={};self.cancel_watermark=0;self.goal_epoch=0
        self.cancelled=set()
        self.events=deque(maxlen=128)
        self.event_seq=0
        self.dynamic_fault=False
        self.last_active_permit=None
        self.gap_started=None
        self.no_permit_commands=0
        self.permit_handover_waits=0
        self.dynamic_faults=[]
        self.odom = None
        self.state = State()
        self.state_received = rospy.Time(0)
        self.depth_stamp = rospy.Time(0)
        self.hold = None
        self.hold_yaw = 0.0
        self.follow = False
        self.tracking = False
        self.follow_since = rospy.Time(0)
        self.valid_traj_id = None
        self.cmd = None
        self.last_now = rospy.Time(0)
        self.pub = rospy.Publisher('/mavros/setpoint_raw/local', PositionTarget, queue_size=1)
        self.status_pub=rospy.Publisher('~status',String,queue_size=5,latch=True)
        rospy.Subscriber('/ego_bridge/odom', Odometry, self.odom_cb, queue_size=1)
        rospy.Subscriber('/ego_bridge/depth', Image, self.depth_cb, queue_size=1, buff_size=8*1024*1024)
        rospy.Subscriber('/mavros/state', State, self.state_cb, queue_size=1)
        rospy.Subscriber('/planning/bspline', Bspline, self.spline_cb, queue_size=5)
        rospy.Subscriber('/planning/pos_cmd', PositionCommand, self.cmd_cb, queue_size=1)
        if self.require_permit:
            self.events_pub=rospy.Publisher('~execution_events',String,queue_size=32)
            rospy.Subscriber('~cancel_candidate_id',Int64,self.cancel_candidate_cb,queue_size=32)
            rospy.Subscriber('~execution_permit',CandidateExecutionPermit,self.permit_cb,queue_size=10)
            rospy.Subscriber('~cancel_before_id',Int64,self.cancel_cb,queue_size=10)
        rospy.Service('~takeoff', Trigger, self.takeoff)
        rospy.Service('~hold', Trigger, self.hold_service)
        rospy.Service('~follow', SetBool, self.follow_service)
        rospy.Service('~following_status', Trigger, self.following_status)
        self.timer = rospy.Timer(rospy.Duration(0.02), self.tick, reset=True)

    def _tracking_error(self):
        # Evaluate tracking error at cmd_stamp by propagating held 30 Hz odom forward
        # up to 50 ms so sample-and-hold skew does not trip the unchanged max_error bound.
        p_cmd = xyz(self.cmd.position)
        p_odom = _aligned_odom_pos(self.odom, self.cmd.header.stamp)
        return math.sqrt(sum((a - b) ** 2 for a, b in zip(p_cmd, p_odom)))

    @staticmethod
    def fresh(stamp, now, timeout):
        return stamp.to_sec() > 0 and -0.05 <= (now-stamp).to_sec() <= timeout

    def odom_cb(self, msg):
        vals = xyz(msg.pose.pose.position) + xyz(msg.twist.twist.linear)
        q = msg.pose.pose.orientation
        vals += (q.x,q.y,q.z,q.w)
        if msg.header.frame_id != self.frame or not all(math.isfinite(v) for v in vals) or sum(v*v for v in (q.x,q.y,q.z,q.w)) < 1e-6:
            return
        with self.lock:
            self.odom = msg
            if self.hold is None:
                self.capture_hold()

    def depth_cb(self, msg):
        with self.lock:
            self.depth_stamp = msg.header.stamp

    def state_cb(self, msg):
        with self.lock:
            self.state = msg
            self.state_received = rospy.Time.now()

    def capture_hold(self):
        if self.odom is not None:
            self.hold = copy.deepcopy(self.odom.pose.pose.position)
            q = self.odom.pose.pose.orientation
            self.hold_yaw = euler_from_quaternion([q.x,q.y,q.z,q.w])[2]

    def record(self, event, tid, kind='none', **fields):
        # Called under self.lock. Sequence is local to this bridge process.
        self.event_seq+=1
        row=dict(seq=self.event_seq,ros=rospy.Time.now().to_sec(),mono=time.monotonic(),
                 event=event,candidate_id=tid,goal_epoch=self.goal_epoch,
                 revocation=kind,watermark=self.cancel_watermark,**fields)
        self.events.append(row)
        if hasattr(self,'events_pub'):
            self.events_pub.publish(json.dumps(row))

    def stop_following(self, reason):
        if getattr(self,'require_permit',False):
            self.record('dynamic_fault',self.valid_traj_id,reason=reason)
        self.capture_hold()  # Capture once, not a continuously moving hover point.
        self.follow = self.tracking = False
        self.cmd = None
        self.valid_traj_id = None
        if getattr(self,'require_permit',False):
            self.dynamic_fault=True
            self.dynamic_faults.append((rospy.Time.now().to_sec(),reason))
            if len(self.dynamic_faults)>32:self.dynamic_faults=self.dynamic_faults[-32:]
        rospy.logwarn('HOLD: %s. Follow must be explicitly enabled again.', reason)
        self.publish_status(reason)

    def publish_status(self, reason=None):
        if not hasattr(self,'status_pub'):return
        self.status_pub.publish(json.dumps(dict(stamp=rospy.Time.now().to_sec(),
            following=self.follow,tracking=self.tracking,fault=self.dynamic_fault,
            reason=reason or (self.dynamic_faults[-1][1] if self.dynamic_fault and self.dynamic_faults else None),
            command_id=self.cmd.trajectory_id if self.cmd is not None else None,
            command_stamp=self.cmd.header.stamp.to_sec() if self.cmd is not None else None,
            odometry_stamp=self.odom.header.stamp.to_sec() if self.odom is not None else None)))

    def takeoff(self, request):
        with self.lock:
            now = rospy.Time.now()
            if self.odom is None or not self.fresh(self.odom.header.stamp, now, self.odom_timeout):
                return TriggerResponse(False, 'No fresh odometry')
            self.stop_following('takeoff target selected')
            self.dynamic_fault=False
            self.hold.z = self.z
            self.hold_yaw = 0.0  # Initial test: camera faces local +X.
            return TriggerResponse(True, 'Takeoff setpoint selected; stream is active. Arm and select OFFBOARD separately.')

    def hold_service(self, request):
        with self.lock:
            self.stop_following('operator hold')
            self.dynamic_fault=False
            return TriggerResponse(True, 'Tracking disabled; holding the captured current position')

    def follow_service(self, request):
        with self.lock:
            if not request.data:
                self.stop_following('operator disabled follow')
                self.dynamic_fault=False
                return SetBoolResponse(True, 'Holding')
            now = rospy.Time.now()
            if self.odom is None or not self.fresh(self.odom.header.stamp, now, self.odom_timeout) or not self.fresh(self.depth_stamp, now, self.depth_timeout):
                return SetBoolResponse(False, 'Need fresh odometry and paired depth')
            if not self.state.connected or not self.state.armed or self.state.mode != 'OFFBOARD' or not self.fresh(self.state_received, now, 3.0):
                return SetBoolResponse(False, 'Need connected, armed, OFFBOARD state')
            if abs(self.odom.pose.pose.position.z-self.z) > 0.20 or math.sqrt(sum(v*v for v in xyz(self.odom.twist.twist.linear))) > 0.20:
                return SetBoolResponse(False, 'First stabilize at takeoff_z with speed <0.20 m/s')
            self.capture_hold()
            self.follow, self.tracking = True, False
            self.dynamic_fault=False
            self.follow_since = now
            self.valid_traj_id = None
            self.cmd = None
            return SetBoolResponse(True, 'Waiting for a NEW EGO trajectory; send a fresh goal now')

    def following_status(self, request):
        with self.lock:
            return TriggerResponse(self.follow, 'Following enabled' if self.follow else
                                   'Following disabled; inspect HOLD reason before retrying')

    def spline_cb(self, msg):
        with self.lock:
            if self.follow and msg.start_time >= self.follow_since:
                if self.require_permit:
                    if self.revoked(msg.traj_id) or msg.traj_id in self.curves:return
                    if msg.order!=3 or len(msg.pos_pts)<4 or len(msg.knots)!=len(msg.pos_pts)+4:return
                    self.curves[msg.traj_id]=(msg.start_time.to_sec(),msg.start_time.to_sec()+msg.knots[len(msg.pos_pts)]-msg.knots[3])
                    while len(self.curves)>32:del self.curves[min(self.curves)]
                else:self.valid_traj_id = msg.traj_id

    def permit_cb(self,msg):
        with self.lock:
            if msg.revoked:
                self.cancel_global(msg.candidate_id+1);return
            if msg.header.frame_id!=self.frame or self.revoked(msg.candidate_id) or msg.goal_epoch<self.goal_epoch:return
            start,end,until=msg.start_time.to_sec(),msg.end_time.to_sec(),msg.valid_until.to_sec()
            if not all(math.isfinite(x) for x in (start,end,until)) or not start<until<=min(end,start+.100001):return
            if msg.goal_epoch>self.goal_epoch:
                if (msg.candidate_id in self.permits or
                        (self.valid_traj_id is not None and msg.candidate_id<=self.valid_traj_id)):return
                self.permits.clear()
                self.goal_epoch=msg.goal_epoch
                self.cancel_global(msg.candidate_id,'goal')
            old=self.permits.get(msg.candidate_id)
            if old and old!=(start,end,until):return
            self.permits[msg.candidate_id]=(start,end,until)
            while len(self.permits)>32:del self.permits[min(self.permits)]

    def revoked(self,tid):
        return tid<self.cancel_watermark or tid in self.cancelled

    def cancel_candidate_cb(self,msg):
        with self.lock:
            tid=msg.data
            self.record('received',tid,'exact')
            if tid>=self.cancel_watermark:self.cancelled.add(tid)
            self.permits.pop(tid,None)
            self.curves.pop(tid,None)
            self.record('updated',tid,'exact')

    def cancel_global(self,cutoff,kind='global'):
        self.record('received',cutoff,kind)
        self.cancel_watermark=max(self.cancel_watermark,cutoff)
        self.cancelled={tid for tid in self.cancelled if tid>=self.cancel_watermark}
        for cache in (self.permits,self.curves):
            for tid in list(cache):
                if tid<self.cancel_watermark:del cache[tid]
        self.record('updated',cutoff,kind)

    def cancel_cb(self,msg):
        with self.lock:self.cancel_global(msg.data)

    def permitted(self,tid,now):
        p=self.permits.get(tid);c=self.curves.get(tid)
        return bool(p and c and not self.revoked(tid) and abs(p[0]-c[0])<1e-6
                    and abs(p[1]-c[1])<1e-6 and p[0]<=now<p[2])

    @staticmethod
    def continuous_slot(old, new, tol=1e-3):
        """A new slot continues the old one only if it starts at its lease end."""
        if old is None or new is None:
            return False
        return abs(new[0]-old[2])<=tol and new[2]>new[0]

    def cmd_cb(self, msg):
        with self.lock:
            if not self.follow:
                return
            now = rospy.Time.now()
            if self.require_permit:
                tid=msg.trajectory_id
                if (not self.permitted(tid,now.to_sec()) or not self.permitted(tid,msg.header.stamp.to_sec())
                        or (self.valid_traj_id is not None and tid!=self.valid_traj_id
                            and (tid<self.valid_traj_id or self.revoked(self.valid_traj_id)
                                 or not self.continuous_slot(
                                 self.last_active_permit,self.permits[tid],1e-6)))):
                    self.no_permit_commands+=1
                    return
                p=self.permits.get(msg.trajectory_id)
                if p is not None:self.last_active_permit=p
                self.gap_started=None
                self.valid_traj_id=msg.trajectory_id
            elif self.valid_traj_id is None or msg.trajectory_id!=self.valid_traj_id:return
            vals = xyz(msg.position) + xyz(msg.velocity) + xyz(msg.acceleration) + (msg.yaw,)
            if msg.header.frame_id != self.frame or msg.trajectory_flag != PositionCommand.TRAJECTORY_STATUS_READY or not all(math.isfinite(v) for v in vals):
                self.stop_following('invalid EGO command/frame/status')
                return
            if not self.fresh(msg.header.stamp, now, self.cmd_timeout):
                self.stop_following('stale EGO command')
                return
            if max(abs(v) for v in xyz(msg.velocity)) > self.max_speed+1e-5:
                self.stop_following('command speed exceeds configured bound')
                return
            if (max(abs(a) for a in xyz(msg.acceleration))>self.max_acceleration+1e-5
                    or abs(msg.acceleration.z)>getattr(self,'max_z_acceleration',self.max_acceleration)+1e-5):
                self.stop_following('command axis acceleration exceeds bound');return
            self.cmd = msg
            self.tracking = True

    def tick(self, event):
        with self.lock:
            self.publish_status()
            now = rospy.Time.now()
            if self.require_permit and self.dynamic_fault:return
            if now < self.last_now:
                self.stop_following('simulation clock moved backwards; restart stack')
            self.last_now = now
            if self.odom is None or not self.fresh(self.odom.header.stamp, now, self.odom_timeout):
                if self.follow:
                    self.stop_following('odometry timeout')
                # No valid pose: stop setpoints and let configured PX4 offboard-loss behavior act.
                return
            if self.follow:
                if self.require_permit and self.tracking and (self.cmd is None or not self.permitted(self.cmd.trajectory_id,now.to_sec())):
                    # The 100 Hz executor and 50 Hz bridge are independent callbacks.
                    # A matching continuous lease may be active before its first
                    # command arrives. Wait only for a slot that starts exactly at
                    # the previous lease end; never keep sending the expired one.
                    now_s=now.to_sec()
                    wait=False
                    for tid,permit in self.permits.items():
                        if (self.valid_traj_id is not None and not self.revoked(self.valid_traj_id)
                                and tid>self.valid_traj_id and self.permitted(tid,now_s)
                                and self.continuous_slot(self.last_active_permit,permit,1e-6)):
                            if self.gap_started is None:
                                self.gap_started=min(now_s,self.last_active_permit[2])
                            wait=now_s-self.gap_started<=self.permit_handover_grace
                            break
                    if wait:
                        self.permit_handover_waits+=1
                        return
                    if self.gap_started is None:self.gap_started=now_s
                    self.stop_following('dynamic execution permit expired');return
                if not self.fresh(self.depth_stamp, now, self.depth_timeout):
                    self.stop_following('depth timeout')
                elif not self.state.connected or not self.state.armed or self.state.mode != 'OFFBOARD' or not self.fresh(self.state_received, now, 3.0):
                    self.stop_following('PX4 mode/connection changed')
                elif self.tracking and (self.cmd is None or not self.fresh(self.cmd.header.stamp, now, self.cmd_timeout)):
                    self.stop_following('trajectory command timeout')
                elif self.tracking and self._tracking_error() > self.max_error:
                    self.stop_following('tracking error exceeded bound')
            if self.require_permit and self.dynamic_fault:return
            if self.hold is None:
                return
            out = PositionTarget()
            out.header.stamp = now
            out.header.frame_id = self.frame
            # MAVROS ROS 1 converts the supplied local ENU numbers to NED.
            out.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
            out.type_mask = PositionTarget.IGNORE_YAW_RATE
            if self.tracking:
                out.position = copy.deepcopy(self.cmd.position)
                out.yaw = self.cmd.yaw
                if self.feedforward:
                    out.velocity = copy.deepcopy(self.cmd.velocity)
                    out.acceleration_or_force = copy.deepcopy(self.cmd.acceleration)
            else:
                out.position = copy.deepcopy(self.hold)
                out.yaw = self.hold_yaw
            if not self.tracking or not self.feedforward:
                out.type_mask |= (PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY | PositionTarget.IGNORE_VZ |
                                  PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ)
            if self.require_permit and self.tracking:
                tid=self.cmd.trajectory_id
                checked=rospy.Time.now().to_sec()
                ok=checked>=now.to_sec() and self.permitted(tid,checked)
                self.record('pva_check',tid,allowed=ok,checked_ros=checked)
                if not ok:return
                # Diagnostics transport itself can consume the rest of a lease.
                sent=rospy.Time.now().to_sec()
                if sent<checked or not self.permitted(tid,sent):return
                self.pub.publish(out)
                self.record('pva_publish',tid,call_ros=sent)
            else:
                self.pub.publish(out)


if __name__ == '__main__':
    rospy.init_node('ego_offboard_bridge')
    Offboard()
    rospy.spin()
