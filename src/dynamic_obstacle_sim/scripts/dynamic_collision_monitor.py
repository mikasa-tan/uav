#!/usr/bin/env python3
"""Subscribe to plans and predictions, publish diagnostics only."""
import threading
import time

import rospy
from ego_planner.msg import Bspline
from dynamic_obstacle_sim.msg import ObstaclePredictionArray, CollisionMonitorReport
from dynamic_obstacle_sim.collision_monitor import Monitor, Spline, prediction_data, xyz


def report_message(result, now, elapsed_ms, radius, margin):
    msg=CollisionMonitorReport()
    msg.header.frame_id='map';msg.header.stamp=rospy.Time.from_sec(now)
    time_fields={'checked_start','checked_end','closest_sample_time','candidate_start','candidate_end','witness_time'}
    for key,value in result.items():
        setattr(msg,key,rospy.Time.from_sec(value) if key in time_fields else value)
    msg.processing_ms=elapsed_ms;msg.robot_radius=radius;msg.extra_margin=margin
    return msg


class Node:
    def __init__(self):
        self.radius=float(rospy.get_param('~robot_radius',-1.))
        self.margin=float(rospy.get_param('~margin',0.))
        self.core=Monitor(robot_radius=self.radius,margin=self.margin,
            alignment_confirmed=rospy.get_param('~alignment_confirmed',False),
            horizon=float(rospy.get_param('~horizon',1.)),step=float(rospy.get_param('~step',.02)),
            max_age=float(rospy.get_param('~max_age',.2)))
        self.lock=threading.RLock()
        self.pub=rospy.Publisher('~report',CollisionMonitorReport,queue_size=1)
        self.trajectory_sub=rospy.Subscriber(rospy.get_param('~trajectory_topic','/planning/bspline'),Bspline,self.trajectory,queue_size=1)
        self.prediction_sub=rospy.Subscriber(rospy.get_param('~prediction_topic','/dynamic_obstacles/predictions'),ObstaclePredictionArray,self.prediction,queue_size=1)
        self.timer=rospy.Timer(rospy.Duration(.1),self.tick,reset=True)

    def trajectory(self,msg):
        with self.lock:
            now=rospy.Time.now().to_sec();self.core.clock(now)
            try:self.core.set_spline(Spline(msg.order,msg.knots,[xyz(p) for p in msg.pos_pts],msg.start_time.to_sec(),msg.traj_id),now)
            except (ValueError,TypeError,OverflowError) as e:self.core.reject_spline('invalid_trajectory:'+str(e))

    def prediction(self,msg):
        with self.lock:
            now=rospy.Time.now().to_sec();self.core.clock(now)
            try:self.core.set_prediction(prediction_data(msg),now)
            except (ValueError,TypeError,OverflowError,AttributeError) as e:
                self.core.prediction=None;self.core.prediction_error='invalid_prediction:'+str(e)

    def tick(self,_event):
        with self.lock:
            now=rospy.Time.now().to_sec()
            if now<=0:return
            start=time.perf_counter();result=self.core.evaluate(now)
            self.pub.publish(report_message(result,now,(time.perf_counter()-start)*1000,self.radius,self.margin))


if __name__=='__main__':
    rospy.init_node('dynamic_collision_monitor')
    Node();rospy.spin()
