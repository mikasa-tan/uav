#!/usr/bin/env python3
"""Transform simulated observations between fixed frames using an existing TF.

No transform is inferred from a vehicle pose, and no flight commands are sent.
"""
import copy
import threading

import numpy as np
import rospy
import tf2_ros
from tf.transformations import quaternion_matrix, quaternion_multiply
from dynamic_obstacle_sim.msg import DynamicObstacleArray


def vector(v):
    result = np.array([v.x, v.y, v.z], dtype=float)
    if not np.isfinite(result).all():
        raise ValueError('Non-finite vector')
    return result


def quaternion(q):
    result = np.array([q.x, q.y, q.z, q.w], dtype=float)
    norm = np.linalg.norm(result)
    if not np.isfinite(result).all() or not np.isfinite(norm) or norm < 1e-6:
        raise ValueError('Invalid quaternion')
    return result / norm


def rotate_covariance(values, rotation):
    covariance = np.asarray(values, dtype=float).reshape(3, 3)
    if (not np.isfinite(covariance).all()
            or not np.allclose(covariance, covariance.T, atol=1e-9, rtol=0)
            or np.linalg.eigvalsh(covariance).min() < -1e-9):
        raise ValueError('Invalid covariance')
    return (rotation @ covariance @ rotation.T).reshape(-1).tolist()


def transform_obstacles(message, translation, rotation_q, target_frame):
    """Pose, fixed-frame derivatives and covariance all use the same transform."""
    rotation = quaternion_matrix(rotation_q)[:3, :3]
    output = copy.deepcopy(message)
    output.header.frame_id = target_frame
    ids = [obstacle.id for obstacle in output.obstacles]
    if len(ids) != len(set(ids)):
        raise ValueError('Duplicate obstacle IDs')
    for obstacle in output.obstacles:
        size = vector(obstacle.size)
        if (np.any(size <= 0) or not np.isfinite(obstacle.radius)
                or obstacle.radius < 0.5 * np.linalg.norm(size)):
            raise ValueError('Radius does not enclose the 3D box')
        p = rotation @ vector(obstacle.pose.position) + translation
        obstacle.pose.position.x, obstacle.pose.position.y, obstacle.pose.position.z = map(float, p)
        q = quaternion_multiply(rotation_q, quaternion(obstacle.pose.orientation))
        (obstacle.pose.orientation.x, obstacle.pose.orientation.y,
         obstacle.pose.orientation.z, obstacle.pose.orientation.w) = map(float, q)
        for value in (obstacle.twist.linear, obstacle.twist.angular,
                      obstacle.accel.linear, obstacle.accel.angular):
            value.x, value.y, value.z = map(float, rotation @ vector(value))
        obstacle.position_covariance = rotate_covariance(obstacle.position_covariance, rotation)
        obstacle.velocity_covariance = rotate_covariance(obstacle.velocity_covariance, rotation)
    return output


class ObstacleFrameBridge:
    def __init__(self):
        self.source = rospy.get_param('~source_frame', 'world')
        self.target = rospy.get_param('~target_frame', 'map')
        self.max_age = float(rospy.get_param('~max_observation_age', 0.2))
        if not self.source or not self.target or not np.isfinite(self.max_age) or self.max_age <= 0:
            raise ValueError('Require nonempty frames and a positive finite max_observation_age')
        self.lock = threading.RLock()
        self.fixed_transform = None
        self.invalid = False
        self.last_stamp = rospy.Time(0)
        self.last_now = rospy.Time.now()
        self.buffer = tf2_ros.Buffer(rospy.Duration(10))
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.publisher = rospy.Publisher('/dynamic_obstacles/map', DynamicObstacleArray, queue_size=1)
        self.subscriber = rospy.Subscriber('/dynamic_obstacles', DynamicObstacleArray,
                                           self.callback, queue_size=1)

    def callback(self, message):
        with self.lock:
            now = rospy.Time.now()
            if now < self.last_now:
                self.invalid = True
            self.last_now = now
            if self.invalid:
                rospy.logerr_throttle(2, 'Clock or frame changed; restart and revalidate the frame transform')
                return
            stamp = message.header.stamp
            age = (now - stamp).to_sec()
            if (message.header.frame_id != self.source or stamp.to_sec() <= 0
                    or not np.isfinite(age) or age < -0.01 or age > self.max_age
                    or stamp <= self.last_stamp):
                rospy.logwarn_throttle(2, 'Obstacle observation rejected: frame, age or timestamp order')
                return
            try:
                tf = self.buffer.lookup_transform(self.target, self.source, stamp, rospy.Duration(0))
                translation = vector(tf.transform.translation)
                rotation_q = quaternion(tf.transform.rotation)
                signature = quaternion_matrix(rotation_q)
                signature[:3, 3] = translation
                # Fixed frames allow derivative vectors to rotate without frame-motion terms.
                if self.fixed_transform is not None and not np.allclose(
                        signature, self.fixed_transform, atol=1e-6, rtol=0):
                    self.invalid = True
                    rospy.logerr('world/map transform changed; stop using this adapter and revalidate alignment')
                    return
                output = transform_obstacles(message, translation, rotation_q, self.target)
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException, ValueError) as error:
                rospy.logwarn_throttle(2, 'No transformed obstacles: %s', str(error))
                return
            self.fixed_transform = signature
            self.last_stamp = stamp
            self.publisher.publish(output)


if __name__ == '__main__':
    rospy.init_node('obstacle_frame_bridge')
    ObstacleFrameBridge()
    rospy.spin()
