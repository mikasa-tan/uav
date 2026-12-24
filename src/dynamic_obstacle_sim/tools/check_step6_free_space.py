#!/usr/bin/env python3
"""Read-only occupied-clearance/subgoal check; unknown counts remain diagnostic evidence."""
import argparse
import json
from pathlib import Path
import rospy
from nav_msgs.msg import Odometry
from plan_env.msg import VoxelMap
from dynamic_obstacle_sim.collision_monitor import xyz
from dynamic_obstacle_sim.static_free_space import FreeGrid, require_raw_depth, STATIC_POLICY
from dynamic_obstacle_sim.shadow_source import observed_goal
from frame_alignment_probe import pose_values, rotation


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goal', nargs=3, type=float, default=[2.,0.,1.2])
    parser.add_argument('--output', help='Optional JSON report path')
    parser.add_argument('--map-topic', default='/ego_shadow/voxel_snapshot')
    parser.add_argument('--odom-topic', default='/ego_truth/odom')
    parser.add_argument('--planning-frame', default='sim_world')
    args = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node('step6_free_space_check', anonymous=True)
    msg = rospy.wait_for_message(args.map_topic, VoxelMap, timeout=8)
    require_raw_depth(msg)
    odom = rospy.wait_for_message(args.odom_topic, Odometry, timeout=8)
    ns = '/ego_shadow/dynamic_candidate_refiner'
    grid = FreeGrid(msg, float(rospy.get_param(ns+'/robot_radius')),
                    float(rospy.get_param(ns+'/static_margin')), args.planning_frame)
    now = rospy.Time.now().to_sec()
    error = grid.freshness(now, 1.)
    if error: raise ValueError(error)
    if odom.header.frame_id != args.planning_frame or not 0 <= now-odom.header.stamp.to_sec() <= .2:
        raise ValueError('odometry_wrong_frame_or_stale')
    p = xyz(odom.pose.pose.position)
    counts = grid.body_counts(p)
    result = dict(map_id=grid.map_id, map_topic=args.map_topic, evidence_reason=grid.evidence_reason,
                  static_policy=STATIC_POLICY,
                  planning_frame=args.planning_frame, odom_topic=args.odom_topic,
                  map_revision=grid.revision, body_center=p,
                  body_extent_m=grid.body_extent, start_body_cells=counts,
                  start_body_known_free=not counts['outside'] and counts['unknown'] == counts['occupied'] == 0,
                  start_body_collision_free=grid.free_box(*grid.indices([p])),
                  map_resolution_m=grid.resolution, map_stamp=grid.stamp,
                  odometry_stamp=odom.header.stamp.to_sec(),
                  footprint_diagnostics=grid.body_diagnostics(p, rotation(pose_values(odom.pose.pose)['q_xyzw'])))
    try:
        result.update(reason='OCCUPIED_CLEAR_CHANNEL_READY', planning_subgoal=observed_goal(grid,p,args.goal).tolist())
    except ValueError as error: result['reason'] = str(error)
    text = json.dumps(result, indent=2, allow_nan=False)
    if args.output:
        Path(args.output).expanduser().write_text(text+'\n', encoding='utf-8')
    print(text)


if __name__ == '__main__':
    try: main()
    except Exception as error: raise SystemExit('Free-space check stopped: '+str(error))
