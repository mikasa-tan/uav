#!/usr/bin/env python3
"""Image-time Gazebo optical poses for private EGO planning; no MAVROS output."""
import copy
import json
import threading
import time
from collections import deque

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from dynamic_obstacle_sim.msg import GazeboTruthState
from dynamic_obstacle_sim.truth_input import TruthBuffer


def xyz(v): return [v.x, v.y, v.z]
def quat(q): return [q.x, q.y, q.z, q.w]


class Bridge:
    def __init__(self):
        if not rospy.get_param('/use_sim_time', False): raise ValueError('require_simulation_time')
        self.lock = threading.RLock()
        self.core = TruthBuffer(rospy.get_param('~camera_translation'), rospy.get_param('~camera_quaternion'))
        self.optical = rospy.get_param('~camera_optical_frame')
        self.intrinsics = [float(rospy.get_param('~grid_map/'+k)) for k in ('fx','fy','cx','cy')]
        if not np.isfinite(self.intrinsics).all() or min(self.intrinsics[:2]) <= 0:
            raise ValueError('invalid_intrinsics')
        self.images = deque(maxlen=8)
        self.info_ok, self.info_wall, self.state_wall = False, 0., 0.
        self.last_image = self.input_start = self.image_wall = 0.
        self.count = 0; self.max_gap = 0.; self.reason = 'waiting_for_truth_and_camera'
        self.depth_pub = rospy.Publisher('/ego_truth/depth', Image, queue_size=2)
        self.camera_pub = rospy.Publisher('/ego_truth/camera_pose', PoseStamped, queue_size=2)
        self.odom_pub = rospy.Publisher('/ego_truth/odom', Odometry, queue_size=10)
        self.status_pub = rospy.Publisher('/ego_truth/status', String, queue_size=1, latch=True)
        self.subs = [rospy.Subscriber('/ego_truth/state', GazeboTruthState, self.state, queue_size=200),
                     rospy.Subscriber(rospy.get_param('~depth_topic'), Image, self.image, queue_size=3, buff_size=8000000),
                     rospy.Subscriber(rospy.get_param('~camera_info_topic'), CameraInfo, self.info, queue_size=2)]

    def info(self, msg):
        with self.lock:
            k = [msg.K[0],msg.K[4],msg.K[2],msg.K[5]]
            self.info_ok = ((msg.width,msg.height) == (640,480) and msg.header.frame_id == self.optical and
                            np.isfinite(k).all() and np.allclose(k,self.intrinsics,atol=.01,rtol=0) and
                            np.isfinite(msg.D).all() and np.allclose(msg.D,0.,atol=1e-9,rtol=0))
            self.info_wall = time.monotonic()

    def state(self, msg):
        with self.lock:
            try:
                stamp = msg.header.stamp.to_sec()
                if (msg.header.frame_id != 'sim_world' or
                        msg.body_link != 'iris::iris::base_link' or
                        msg.camera_link != 'iris::D435i::camera_depth_frame' or
                        not -.03 <= rospy.Time.now().to_sec()-stamp <= .2 or
                        not np.isfinite(xyz(msg.body_twist.linear)+xyz(msg.body_twist.angular)).all()):
                    raise ValueError('truth_state_frame_link_or_time_invalid')
                self.core.add(stamp, msg.session_id, xyz(msg.body_pose.position), quat(msg.body_pose.orientation),
                              xyz(msg.camera_pose.position), quat(msg.camera_pose.orientation))
                self.state_wall = time.monotonic()
                out = Odometry(); out.header = copy.deepcopy(msg.header)
                # EGO consumes world velocity, as in the existing state_camera_bridge adapter.
                out.child_frame_id = 'sim_world'; out.pose.pose = msg.body_pose; out.twist.twist = msg.body_twist
                self.odom_pub.publish(out)
            except (ValueError, TypeError) as error:
                self.state_wall = 0.; self.reason = str(error)
                rospy.logwarn_throttle(2, 'Truth input: %s', self.reason)

    def image(self, msg):
        with self.lock:
            width = 2 if msg.encoding == '16UC1' else 4
            if ((msg.width,msg.height) != (640,480) or msg.encoding not in ('16UC1','32FC1') or
                    msg.header.frame_id != self.optical or msg.header.stamp.to_sec() <= 0 or
                    msg.step < msg.width*width or len(msg.data) != msg.step*msg.height):
                self.reason = 'depth_frame_format_or_size_invalid'; self.image_wall = 0.
                return
            self.images.append(msg)

    def tick(self):
        with self.lock:
            wall, now = time.monotonic(), rospy.Time.now().to_sec()
            inputs_ok = self.info_ok and wall-self.info_wall < 1. and wall-self.state_wall < .2
            if inputs_ok and not self.core.failed:
                while self.images:
                    msg = self.images[0]; stamp = msg.header.stamp.to_sec()
                    try:
                        if stamp <= self.last_image or not -.02 <= now-stamp <= .2:
                            self.images.popleft(); continue
                        pair = self.core.camera(stamp)
                        if pair is None: break
                        p,q,gap = pair
                    except ValueError as error:
                        self.reason = str(error); self.images.popleft(); continue
                    self.images.popleft()
                    pose = PoseStamped(); pose.header.stamp = msg.header.stamp; pose.header.frame_id = 'sim_world'
                    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = map(float,p)
                    (pose.pose.orientation.x,pose.pose.orientation.y,
                     pose.pose.orientation.z,pose.pose.orientation.w) = map(float,q)
                    self.camera_pub.publish(pose); self.depth_pub.publish(msg)
                    self.last_image, self.image_wall = stamp, wall
                    self.input_start = self.input_start or stamp
                    self.max_gap = max(self.max_gap,gap); self.count += 1
            ready = bool(inputs_ok and not self.core.failed and self.count >= 10 and
                         wall-self.image_wall <= .2 and -.02 <= now-self.last_image <= .2)
            reason = ('truth_input_ready' if ready else self.core.failed or
                      ('camera_info_missing_or_intrinsics_mismatch' if not self.info_ok else self.reason))
            self.status_pub.publish(json.dumps(dict(ready=ready, reason=reason, frame='sim_world',
                session=self.core.session or '', image_stamp=self.last_image, input_start=self.input_start,
                matched_frames=self.count, max_bracket_s=self.max_gap,
                extrinsic_position_m=self.core.extrinsic_position,
                extrinsic_rotation_deg=float(np.degrees(self.core.extrinsic_angle)),
                evidence='stamped_gazebo_sensor_pose_and_checked_intrinsics', execution_authorized=False)))


if __name__ == '__main__':
    rospy.init_node('gazebo_truth_bridge')
    bridge = Bridge()
    while not rospy.is_shutdown():
        bridge.tick()
        time.sleep(.01)
