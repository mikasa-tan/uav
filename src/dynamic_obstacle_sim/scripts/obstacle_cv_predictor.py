#!/usr/bin/env python3
"""Nominal center predictions and RViz display; publishes no flight commands."""
import threading

import numpy as np
from scipy.spatial.transform import Rotation
import rospy
from visualization_msgs.msg import MarkerArray
from dynamic_obstacle_sim.msg import DynamicObstacleArray, ObstaclePredictionArray
from dynamic_obstacle_sim.cv_predictor import CVPredictor
from dynamic_obstacle_sim.prediction_ros import prediction_message, prediction_markers


def vector(v):
    return [v.x, v.y, v.z]


def observations(message):
    out=[]
    for o in message.obstacles:
        q=o.pose.orientation
        rotation=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
        out.append(dict(id=o.id,model_name=o.model_name,position=vector(o.pose.position),
                        velocity=vector(o.twist.linear),size=np.abs(rotation)@vector(o.size),radius=0.))
    return out


class PredictorNode:
    def __init__(self):
        params = {n: rospy.get_param('~'+n, default) for n, default in
                  [('frame', 'map'), ('history_seconds', .5), ('min_samples', 3), ('min_span', .1),
                   ('max_age', .2), ('max_samples', 50), ('horizon', 3.)]}
        self.core = CVPredictor(**params)
        step, rate = float(rospy.get_param('~step', .1)), float(rospy.get_param('~publish_rate', 20.))
        if not np.isfinite([step, rate]).all() or step <= 0 or rate <= 0 or step > self.core.horizon:
            raise ValueError('Invalid prediction step/rate')
        self.offsets = np.arange(0., self.core.horizon, step)
        self.offsets = np.append(self.offsets, self.core.horizon)
        self.lock = threading.RLock()
        self.publisher = rospy.Publisher('/dynamic_obstacles/predictions', ObstaclePredictionArray, queue_size=1)
        self.markers = rospy.Publisher('/dynamic_obstacles/prediction_markers', MarkerArray, queue_size=1)
        self.subscriber = rospy.Subscriber(rospy.get_param('~input_topic', '/dynamic_obstacles/map'),
                                           DynamicObstacleArray, self.callback, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1./rate), self.tick, reset=True)

    def callback(self, message):
        with self.lock:
            try:
                self.core.update(message.header.stamp.to_sec(), message.header.frame_id,
                                 message.episode, message.seed, message.sample_index,
                                 observations(message), rospy.Time.now().to_sec())
            except (ValueError, TypeError, KeyError, OverflowError) as error:
                self.core.invalidate()
                rospy.logwarn_throttle(2, 'CV input rejected: %s', str(error))

    def tick(self, _event):
        with self.lock:
            now = rospy.Time.now().to_sec()
            if now <= 0:
                return
            result = self.core.predict(now, self.offsets)
            message = prediction_message(result, self.core.frame)
            self.publisher.publish(message)
            self.markers.publish(prediction_markers(message))


if __name__ == '__main__':
    rospy.init_node('obstacle_cv_predictor')
    PredictorNode()
    rospy.spin()
