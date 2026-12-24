#!/usr/bin/env python3
"""Draw reference and observed box outlines for alignment inspection only."""
import copy
import math

import rospy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray
from dynamic_obstacle_sim.msg import DynamicObstacleArray


def box_markers(message, namespace, rgb):
    markers, ids = [], set()
    for obstacle in message.obstacles:
        if not 0 <= obstacle.id <= 0x7fffffff or obstacle.id in ids:
            raise ValueError('Marker IDs must be unique nonnegative int32 values')
        ids.add(obstacle.id)
        size = [obstacle.size.x, obstacle.size.y, obstacle.size.z]
        p, q = obstacle.pose.position, obstacle.pose.orientation
        values = size + [p.x, p.y, p.z, q.x, q.y, q.z, q.w]
        if not all(math.isfinite(v) for v in values) or min(size) <= 0:
            raise ValueError('Invalid box geometry or pose')
        norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
        if not math.isfinite(norm) or norm < 1e-6:
            raise ValueError('Invalid orientation')
        marker = Marker()
        marker.header = copy.deepcopy(message.header)
        marker.ns, marker.id = namespace, obstacle.id
        marker.type, marker.action = Marker.LINE_LIST, Marker.ADD
        marker.pose = copy.deepcopy(obstacle.pose)
        mq = marker.pose.orientation
        mq.x, mq.y, mq.z, mq.w = (q.x/norm, q.y/norm, q.z/norm, q.w/norm)
        marker.scale.x = 0.015 if namespace == 'reference' else 0.008
        marker.color.r, marker.color.g, marker.color.b = rgb
        marker.color.a = 1.0
        marker.lifetime = rospy.Duration(0.3)
        corners = [Point(x=(1 if i & 1 else -1)*size[0]/2,
                         y=(1 if i & 2 else -1)*size[1]/2,
                         z=(1 if i & 4 else -1)*size[2]/2) for i in range(8)]
        for i in range(8):
            for bit in (1, 2, 4):
                if not i & bit:
                    marker.points.extend((corners[i], corners[i | bit]))
        markers.append(marker)
    return MarkerArray(markers=markers)


class AlignmentMarkers:
    def __init__(self):
        self.last_stamp = {}
        self.publisher = rospy.Publisher('/dynamic_obstacles/alignment_markers', MarkerArray, queue_size=10)
        self.reference = rospy.Subscriber('/dynamic_obstacles/ground_truth', DynamicObstacleArray,
                                         self.callback, callback_args=('reference', 'world', (1.0, 0.75, 0.05)), queue_size=1)
        self.observation = rospy.Subscriber('/dynamic_obstacles/map', DynamicObstacleArray,
                                           self.callback, callback_args=('observation', 'map', (0.0, 0.8, 1.0)), queue_size=1)

    def callback(self, message, settings):
        namespace, frame, rgb = settings
        stamp = message.header.stamp.to_sec()
        age = rospy.Time.now().to_sec() - stamp
        if (message.header.frame_id != frame or not math.isfinite(stamp) or stamp <= 0
                or not math.isfinite(age) or not -0.01 <= age <= 0.2
                or stamp <= self.last_stamp.get(namespace, 0)):
            rospy.logwarn_throttle(2, 'Alignment display rejected stale, out-of-order or wrong-frame input')
            return
        try:
            markers = box_markers(message, namespace, rgb)
        except ValueError as error:
            rospy.logwarn_throttle(2, 'Alignment display rejected input: %s', str(error))
            return
        self.publisher.publish(markers)
        self.last_stamp[namespace] = stamp


if __name__ == '__main__':
    rospy.init_node('obstacle_alignment_markers')
    AlignmentMarkers()
    rospy.spin()
