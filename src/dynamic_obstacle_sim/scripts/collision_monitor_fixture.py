#!/usr/bin/env python3
"""Artificial geometry on private test topics only; never /planning/bspline."""
import rospy
from geometry_msgs.msg import Point, Vector3
from ego_planner.msg import Bspline
from dynamic_obstacle_sim.msg import ObstaclePredictionArray, PredictedObstacle


def main():
    case=rospy.get_param('~case','conflict')
    if case not in ('clear','conflict','future','stale'):raise ValueError('Unknown test case')
    trajectory=rospy.Publisher('~trajectory',Bspline,queue_size=1)
    predictions=rospy.Publisher('~predictions',ObstaclePredictionArray,queue_size=1)
    rate=rospy.Rate(10,reset=True);seq=0
    while not rospy.is_shutdown():
        now=rospy.Time.now().to_sec()
        if now<=2:rate.sleep();continue
        start=now+1. if case=='future' else now-.1
        curve=Bspline();curve.order=3;curve.traj_id=seq;curve.start_time=rospy.Time.from_sec(start)
        # Uniform cubic with exact path x(t)=-1+t, t in [0,2].
        curve.knots=[-3.,-2.,-1.,0.,1.,2.,3.,4.,5.]
        curve.pos_pts=[Point(float(x),0.,0.) for x in (-2,-1,0,1,2)]
        stamp=now-1. if case=='stale' else now
        pred=ObstaclePredictionArray();pred.header.frame_id='map';pred.header.stamp=rospy.Time.from_sec(stamp)
        pred.valid=True;pred.status='ready';pred.sample_index=seq
        pred.time_offsets=[rospy.Duration.from_sec(i*.1) for i in range(21)]
        o=PredictedObstacle();o.id=0;o.model_name='artificial_sphere';o.radius=.1;o.size=Vector3(.1,.1,.1)
        o.history_count=11;o.history_span=rospy.Duration(.5);o.observation_stamp=pred.header.stamp
        o.position_at_observation=Point(0.,3. if case=='clear' else 0.,0.);o.velocity=Vector3(0.,0.,0.)
        o.positions=[Point(o.position_at_observation.x,o.position_at_observation.y,0.) for _ in range(21)]
        pred.obstacles=[o]
        trajectory.publish(curve);predictions.publish(pred);seq+=1;rate.sleep()


if __name__=='__main__':
    rospy.init_node('collision_monitor_test');main()
