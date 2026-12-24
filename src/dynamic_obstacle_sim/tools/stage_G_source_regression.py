#!/usr/bin/env python3
"""Exact recorded-map source-planner fixture. Isolated ROS master required."""
import argparse,json,time
from pathlib import Path
import numpy as np
import rosbag,rospy,rosgraph
from nav_msgs.msg import Odometry,Path as Goal
from geometry_msgs.msg import PoseStamped
from plan_env.msg import CollisionMap
from ego_planner.msg import Bspline
from dynamic_obstacle_sim.static_free_space import FreeGrid
from dynamic_obstacle_sim.collision_monitor import Spline
from dynamic_obstacle_sim.candidate_refiner import span_matrices

def main():
 p=argparse.ArgumentParser();p.add_argument('bag');p.add_argument('output');args=p.parse_args()
 rospy.init_node('stage_G_fixed_input')
 nodes=sum(([n for n in names] for _,names in rosgraph.Master('/stage_G_fixed_input').getSystemState()[0]),[])
 if any('mavros' in n or 'offboard' in n or 'traj_server' in n for n in nodes):raise RuntimeError('isolated_master_required')
 gridmsg=odom=None
 with rosbag.Bag(args.bag) as b:
  for topic,m,t in b.read_messages(topics=['/ego_shadow/collision_snapshot','/ego_bridge/odom']):
   if topic.endswith('collision_snapshot') and gridmsg is None and m.valid and len(m.collision):gridmsg=m
   if topic.endswith('odom') and gridmsg is not None:odom=m;break
 assert gridmsg is not None and odom is not None
 grid=FreeGrid(gridmsg,.4,.1)
 mp=rospy.Publisher('/stage_G_fixed/map',CollisionMap,queue_size=1,latch=True)
 op=rospy.Publisher('/stage_G_fixed/odom',Odometry,queue_size=1)
 gp=rospy.Publisher('/stage_G_fixed/goal',Goal,queue_size=1)
 received=[];sub=rospy.Subscriber('/stage_G_fixed/source',Bspline,lambda m:received.append(m))
 rospy.sleep(2)
 # The immutable geometric input is historical. Only the offline driver clock
 # is current; nothing is injected into a flight execution chain.
 def publish_fixture():
  stamp=rospy.Time.now();gridmsg.header.stamp=stamp;odom.header.stamp=stamp
  mp.publish(gridmsg);op.publish(odom)
 for _ in range(50):publish_fixture();rospy.sleep(.02)
 goal=Goal();goal.header.frame_id='map';goal.header.stamp=rospy.Time.now()
 pose=PoseStamped();pose.pose.position.x=2.;pose.pose.position.z=1.2;pose.pose.orientation.w=1.;goal.poses=[pose]
 began=time.monotonic();gp.publish(goal)
 while time.monotonic()-began<3 and not received:publish_fixture();rospy.sleep(.02)
 out=dict(map_id=grid.map_id,revision=grid.revision,stamp=grid.stamp,source_received=bool(received),elapsed_s=time.monotonic()-began,
          fixture_clock='Historical map geometry unchanged; map/odom replay stamps mapped to isolated wall clock. Not live freshness evidence.')
 if received:
  m=received[0];s=Spline(m.order,m.knots,[[p.x,p.y,p.z] for p in m.pos_pts],m.start_time.to_sec(),m.traj_id)
  good,why=grid.verify(span_matrices(s),s.points)
  out.update(static_continuous_verified=good,static_reason=why,source=dict(order=m.order,knots=list(m.knots),points=s.points.tolist(),start=s.start,id=s.traj_id))
 Path(args.output).write_text(json.dumps(out,indent=2));print(json.dumps({k:v for k,v in out.items() if k!='source'}))
if __name__=='__main__':main()
