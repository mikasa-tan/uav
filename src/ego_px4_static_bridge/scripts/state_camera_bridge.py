#!/usr/bin/env python3
"""MAVROS ENU state + image-time optical pose for EGO pose_type=1.
No Gazebo scene geometry is read. Coordinates stay in the MAVROS local frame.
"""
import copy
import threading
from collections import deque
import numpy as np
import rospy
import message_filters
import tf2_ros
from tf.transformations import quaternion_matrix, quaternion_multiply, quaternion_slerp
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Image


def qarray(q):
    a = np.array([q.x, q.y, q.z, q.w], dtype=float)
    n = np.linalg.norm(a)
    if not np.isfinite(a).all() or n < 1e-6:
        raise ValueError('Invalid pose quaternion')
    return a / n


class Bridge:
    def __init__(self):
        self.frame = rospy.get_param('~planning_frame', 'map')
        self.body = rospy.get_param('~body_frame', 'base_link')
        self.optical = rospy.get_param('~camera_optical_frame', '')
        self.use_tf = rospy.get_param('~use_tf_extrinsics', True)
        self.max_gap = float(rospy.get_param('~max_pose_gap', 0.10))
        self.goal_z = float(rospy.get_param('~goal_z', 1.2))
        self.lock = threading.RLock()
        self.poses = deque(maxlen=500)
        self.images = deque(maxlen=10)
        self.last_image = -1.0
        if self.use_tf:
            self.buf = tf2_ros.Buffer(rospy.Duration(10))
            self.listener = tf2_ros.TransformListener(self.buf)
        else:
            if not rospy.get_param('~extrinsic_confirmed', False):
                raise ValueError('Confirm SDF/URDF camera extrinsics in config/user.yaml first')
            self.tbc = np.array(rospy.get_param('~camera_translation'), dtype=float)
            self.qbc = np.array(rospy.get_param('~camera_quaternion'), dtype=float)
            if self.tbc.shape != (3,) or self.qbc.shape != (4,) or not np.isfinite(self.tbc).all() or not np.isfinite(self.qbc).all() or np.linalg.norm(self.qbc) < 1e-6:
                raise ValueError('Invalid camera extrinsics')
            self.qbc /= np.linalg.norm(self.qbc)
        self.odom_pub = rospy.Publisher('/ego_bridge/odom', Odometry, queue_size=10)
        self.depth_pub = rospy.Publisher('/ego_bridge/depth', Image, queue_size=2)
        self.camera_pub = rospy.Publisher('/ego_bridge/camera_pose', PoseStamped, queue_size=2)
        self.goal_pub = rospy.Publisher('/waypoint_generator/waypoints', Path, queue_size=1)
        pt = rospy.get_param('~pose_topic')
        vt = rospy.get_param('~velocity_topic')
        self.pose_sub = rospy.Subscriber(pt, PoseStamped, self.pose_cb, queue_size=100)
        self.pfilter = message_filters.Subscriber(pt, PoseStamped)
        self.vfilter = message_filters.Subscriber(vt, TwistStamped)
        self.sync = message_filters.ApproximateTimeSynchronizer([self.pfilter, self.vfilter], 50, 0.03)
        self.sync.registerCallback(self.state_cb)
        self.depth_sub = rospy.Subscriber(rospy.get_param('~depth_topic'), Image, self.depth_cb, queue_size=2, buff_size=8*1024*1024)
        self.goal_sub = rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.goal_cb, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(0.01), self.drain, reset=True)

    def pose_cb(self, msg):
        if msg.header.frame_id != self.frame:
            rospy.logerr_throttle(2, 'Pose frame differs from planning_frame; fix configuration, do not relabel coordinates.')
            return
        try:
            q = qarray(msg.pose.orientation)
            p = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
            t = msg.header.stamp.to_sec()
            if t <= 0 or not np.isfinite(p).all():
                return
        except ValueError:
            return
        with self.lock:
            if self.poses and t < self.poses[-1][0]:
                self.poses.clear()
                self.images.clear()
                self.last_image = -1.0
                rospy.logwarn('Pose time moved backwards; restart the whole stack after a Gazebo reset.')
            if not self.poses or t > self.poses[-1][0]:
                self.poses.append((t, p, q))

    def state_cb(self, pose, velocity):
        if pose.header.frame_id != self.frame:
            return
        v = velocity.twist.linear
        p = pose.pose.position
        try:
            qarray(pose.pose.orientation)
        except ValueError:
            return
        if not np.isfinite([v.x,v.y,v.z,p.x,p.y,p.z]).all():
            return
        out = Odometry()
        out.header = copy.deepcopy(pose.header)
        # EGO-specific adapter: linear velocity is in the planning frame.
        # This is not a general-purpose REP-147 body-twist odometry stream.
        out.child_frame_id = self.frame
        out.pose.pose = copy.deepcopy(pose.pose)
        out.twist.twist = copy.deepcopy(velocity.twist)
        self.odom_pub.publish(out)

    def depth_cb(self, msg):
        if msg.encoding not in ('16UC1', '32FC1') or (msg.width, msg.height) != (640, 480):
            rospy.logerr_throttle(2, 'Require 640x480 depth in 16UC1 millimetres or 32FC1 metres; upstream EGO has a fixed projection buffer.')
            return
        if not msg.header.frame_id or msg.header.stamp.to_sec() <= 0:
            rospy.logerr_throttle(2, 'Depth requires an optical frame and a nonzero simulation timestamp.')
            return
        if self.optical and msg.header.frame_id != self.optical:
            rospy.logerr_throttle(2, 'Depth frame differs from configured camera_optical_frame.')
            return
        with self.lock:
            self.images.append(msg)

    def extrinsics(self, frame, stamp):
        if not self.use_tf:
            return self.tbc, self.qbc
        t = self.buf.lookup_transform(self.body, frame, stamp, rospy.Duration(0))
        v = t.transform.translation
        return np.array([v.x, v.y, v.z]), qarray(t.transform.rotation)

    def drain(self, event):
        with self.lock:
            if len(self.poses) < 2:
                return
            while self.images:
                msg = self.images[0]
                t = msg.header.stamp.to_sec()
                if t > self.poses[-1][0]:
                    return  # Wait for the next pose; no future extrapolation.
                self.images.popleft()
                if t <= self.last_image or t < self.poses[0][0]:
                    continue
                before, after = None, None
                for a, b in zip(self.poses, list(self.poses)[1:]):
                    if a[0] <= t <= b[0]:
                        before, after = a, b
                        break
                if before is None or after[0] - before[0] > self.max_gap:
                    rospy.logwarn_throttle(2, 'Depth dropped: no sufficiently close bracketing poses.')
                    continue
                try:
                    tbc, qbc = self.extrinsics(msg.header.frame_id, msg.header.stamp)
                except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException, ValueError) as exc:
                    rospy.logwarn_throttle(2, 'Camera extrinsics unavailable: %s', str(exc))
                    continue
                r = (t - before[0]) / (after[0] - before[0])
                p = (1-r)*before[1] + r*after[1]
                q = quaternion_slerp(before[2], after[2], r)
                pc = p + quaternion_matrix(q)[:3,:3].dot(tbc)
                qc = quaternion_multiply(q, qbc)
                cp = PoseStamped()
                cp.header.stamp = msg.header.stamp
                cp.header.frame_id = self.frame
                cp.pose.position.x, cp.pose.position.y, cp.pose.position.z = map(float, pc)
                cp.pose.orientation.x, cp.pose.orientation.y, cp.pose.orientation.z, cp.pose.orientation.w = map(float, qc)
                self.camera_pub.publish(cp)
                self.depth_pub.publish(msg)
                self.last_image = t

    def goal_cb(self, msg):
        if msg.header.frame_id != self.frame or not np.isfinite([msg.pose.position.x, msg.pose.position.y]).all():
            rospy.logerr('Goal rejected: use RViz Fixed Frame = %s', self.frame)
            return
        out = Path()
        out.header.stamp = rospy.Time.now()
        out.header.frame_id = self.frame
        goal = copy.deepcopy(msg)
        goal.header = copy.deepcopy(out.header)
        goal.pose.position.z = self.goal_z  # Explicit altitude for RViz 2D goals.
        goal.pose.orientation.x = goal.pose.orientation.y = goal.pose.orientation.z = 0.0
        goal.pose.orientation.w = 1.0
        out.poses = [goal]
        self.goal_pub.publish(out)


if __name__ == '__main__':
    rospy.init_node('state_camera_bridge')
    Bridge()
    rospy.spin()
