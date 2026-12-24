#!/usr/bin/env python3
"""One shadow check: wait for hover/input, restart obstacles, request a private goal, summarize."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from std_msgs.msg import String
from std_srvs.srv import Trigger
from visualization_msgs.msg import MarkerArray
from ego_planner.msg import Bspline
from plan_env.msg import VoxelMap
from dynamic_obstacle_sim.msg import CandidateReport, DynamicObstacleArray
from dynamic_obstacle_sim.truth_input import TruthGuard
from dynamic_obstacle_sim.static_free_space import FreeGrid, require_raw_depth, STATIC_POLICY


MAP_TOPIC = '/ego_shadow/voxel_snapshot'


def depth_snapshot(msg, now, radius=.4, margin=.1):
    require_raw_depth(msg)
    grid = FreeGrid(msg, radius, margin, 'sim_world')
    error = grid.freshness(now, 1.)
    if error: raise ValueError(error)
    return grid, dict(map_id=grid.map_id, revision=grid.revision, stamp=grid.stamp,
                      frame=grid.frame, reason=grid.evidence_reason, valid=True, static_policy=STATIC_POLICY)


def map_input_error(live, now, wall):
    value = live.get('map')
    if not value: return 'waiting_for_raw_depth_map'
    grid, received, error = value
    if error: return error
    if wall-received > 1.: return 'depth_map_receipt_stale'
    return grid.freshness(now, 1.)


def attach_checks(reports, details):
    by_id = {d['candidate_id']: d for d in details if d.get('candidate_id', -1) >= 0}
    for r in reports:
        d = by_id.get(r['candidate_id'])
        if not d or not d.get('source') or d['source']['id'] != r['source_id']: continue
        check = d.get('publication_check') or {}
        stamp = check.get('final_prediction_stamp')
        if (not isinstance(stamp,(int,float)) or not math.isclose(stamp,r['prediction_stamp'],rel_tol=0,abs_tol=1e-6) or
                check.get('final_map_id') != r['map_id'] or
                check.get('final_map_revision') != r['map_revision']): continue
        dynamic = d.get('dynamic_report') or {}
        r.update(baseline_status=d.get('baseline_status'), dynamic_status=dynamic.get('status'),
                 full_window=dynamic.get('full_window',False), dynamic_reason=dynamic.get('reason'))


def timing_summary(details):
    out = {}
    for status in ('DYNAMIC_CANDIDATE', 'UNCHANGED_CANDIDATE', 'REJECTED'):
        rows = [d for d in details if d.get('status') == status]
        stats = dict(count=len(rows))
        for field in ('solver_processing_ms','processing_ms'):
            values = [r[field] for r in rows if isinstance(r.get(field),(int,float)) and math.isfinite(r[field])]
            if values:
                stats[field] = dict(zip(('p50','p95','p99','max'),
                    [float(x) for x in np.percentile(values,[50,95,99,100])]))
        out[status] = stats
    return out


def classify(reports, map_samples=()):
    evidence = {(m['map_id'], m['revision']): m['stamp'] for m in map_samples
                if m.get('valid') and m.get('reason') in ('raw_depth_evidence','depth_static_separated') and m.get('frame') == 'sim_world'}
    verified = [r for r in reports if (r['frame'] == 'sim_world' and r['generated'] and
        r['static'] and r['dynamic'] and not r['execution_authorized'] and
        '|gazebo_static_prior:' not in r['map_id'] and r['source_id'] >= 0 and r['candidate_id'] >= 0 and
        (r['map_id'],r.get('map_revision')) in evidence and
        math.isclose(r['map_stamp'],evidence[(r['map_id'],r['map_revision'])],rel_tol=0,abs_tol=1e-6) and
        0 <= r['stamp']-r['map_stamp'] <= 1. and r.get('full_window') and
        r.get('dynamic_status') == 'NOMINAL_CLEAR' and
        ((r['clearance'] is not None and r['clearance'] > 0) or r.get('dynamic_reason') == 'explicit_empty_snapshot'))]
    avoided = [r for r in verified if r['status'] == 'DYNAMIC_CANDIDATE' and
               r.get('baseline_status') == 'NOMINAL_CONFLICT' and r['baseline'] is not None and r['baseline'] < 0]
    return dict(status=('STEP6_SHADOW_PASSED' if avoided else
                        'DUAL_CHECK_PASSED_NO_AVOIDANCE_WITNESS' if verified else 'NO_VERIFIED_CANDIDATE'),
                passed=bool(avoided), dual_verified=len(verified), avoidance_witnesses=len(avoided),
                execution_authorized=False)


def sampled_view(msg):
    """Save the actual displayed curves, not an inferred path between endpoints."""
    out = dict(source_xyz_m=[], candidate_xyz_m=[])
    for m in msg.markers:
        if m.action != 0 or m.ns not in ('reference','candidate','live_status'): continue
        stamp = m.header.stamp.to_nsec()
        if stamp <= 0 or m.header.frame_id != 'sim_world': return None
        if 'stamp_ns' in out and out['stamp_ns'] != stamp: return None
        out.update(stamp_ns=stamp,frame=m.header.frame_id)
        if m.ns == 'live_status':
            out['display_text'] = m.text
        else:
            points = [[p.x,p.y,p.z] for p in m.points]
            if not 2 <= len(points) <= 512 or not np.isfinite(points).all(): return None
            name = 'source' if m.ns == 'reference' else 'candidate'
            out[name+'_xyz_m'] = points
            out[name+'_sampled_length_m'] = float(np.linalg.norm(np.diff(points,axis=0),axis=1).sum())
    return out if 'stamp_ns' in out else None


def match_views(reports, views):
    out = []
    for r in reports:
        v = views.get(r.get('stamp_ns'))
        if (v is None or r['frame'] != v['frame'] or
                bool(v['candidate_xyz_m']) != bool(r['generated'])): continue
        out.append(dict(v,source_id=r['source_id'],candidate_id=r['candidate_id'],
                        status=r['status'],reason=r['reason'],execution_authorized=False))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goal', nargs=2, type=float, default=[2.,0.], metavar=('X','Y'))
    parser.add_argument('--seconds', type=float, default=25., help='wall seconds after the goal')
    parser.add_argument('--wait', type=float, default=120., help='wall seconds to wait for stable hover')
    parser.add_argument('--output', default=str(Path.home()/'step6_truth_check.json'))
    args = parser.parse_args(rospy.myargv()[1:])
    if not np.isfinite(args.goal+[args.seconds,args.wait]).all() or min(args.seconds,args.wait) <= 0:
        raise ValueError('invalid_check_arguments')
    rospy.init_node('step6_truth_check', anonymous=True)
    lock = threading.RLock(); guard = TruthGuard()
    live = {}; reports = []; source_reports = []; reasons = Counter(); source_reasons = Counter(); episodes = set(); raw_ids = set()
    views = {}; details = []; map_samples = []
    started = [None]; stable_since = [None]

    def status(msg):
        with lock: guard.update(msg.data,time.monotonic())
    ns = '/ego_shadow/dynamic_candidate_refiner'
    radius = float(rospy.get_param(ns+'/robot_radius',.4))
    margin = float(rospy.get_param(ns+'/static_margin',.1))
    def depth(msg):
        try:
            grid, sample = depth_snapshot(msg, rospy.Time.now().to_sec(), radius, margin)
            error = None
        except (ValueError,TypeError,OverflowError,AttributeError) as exc:
            grid, error = None, str(exc)
            sample = dict(valid=False, reason=error)
        with lock:
            live['map'] = (grid,time.monotonic(),error)
            map_samples.append(sample)
            if len(map_samples)>3000: del map_samples[0]
    def solved(msg):
        try: value=json.loads(msg.data)
        except ValueError: return
        with lock:
            if started[0] is not None and value.get('evaluation_time',0)>=started[0]:
                details.append(value)
                if len(details)>300: del details[0]
    def odom(msg):
        with lock: live['odom'] = (msg,time.monotonic())
    def obstacles(msg):
        with lock:
            if started[0] is not None and msg.header.stamp.to_sec() >= started[0]:
                episodes.add(msg.episode)
    def source(msg):
        try: value = json.loads(msg.data)
        except ValueError: return
        with lock:
            if started[0] is not None and value.get('stamp',0) >= started[0]:
                source_reasons[value.get('reason','unknown')] += 1
                source_reports.append(value)
                if len(source_reports) > 300: del source_reports[0]
    def spline(msg):
        with lock:
            if started[0] is not None and msg.start_time.to_sec() >= started[0] and len(msg.pos_pts) >= 4:
                raw_ids.add(msg.traj_id)
    def view(msg):
        value = sampled_view(msg)
        if value is None: return
        with lock:
            if started[0] is not None and value['stamp_ns']*1e-9 >= started[0]:
                views[value['stamp_ns']] = value
                if len(views) > 300: del views[min(views)]
    def candidate(msg):
        with lock:
            if started[0] is None or msg.header.stamp.to_sec() < started[0]: return
            reasons[msg.reason] += 1
            finite = lambda v: float(v) if math.isfinite(v) else None
            reports.append(dict(stamp=msg.header.stamp.to_sec(),stamp_ns=msg.header.stamp.to_nsec(),frame=msg.header.frame_id,status=msg.status,
                reason=msg.reason,generated=msg.candidate_generated,static=msg.static_verified,dynamic=msg.dynamic_verified,
                execution_authorized=msg.execution_authorized,map_id=msg.map_id,source_id=msg.source_traj_id,
                candidate_id=msg.candidate_traj_id,baseline=finite(msg.baseline_clearance),
                qp_count=msg.qp_count,qp_status=list(msg.qp_status),
                prediction_stamp=msg.prediction_stamp.to_sec(),map_revision=msg.map_revision,
                map_stamp=msg.map_stamp.to_sec(),static_reason=msg.static_reason,corridor_count=msg.corridor_count,
                candidate_start=msg.candidate_start.to_sec(),candidate_end=msg.candidate_end.to_sec(),
                endpoint_error=finite(msg.endpoint_error),
                clearance=finite(msg.clearance_lower_bound),speed=finite(msg.speed_bound),
                acceleration=finite(msg.acceleration_bound),processing_ms=finite(msg.processing_ms)))

    subs = [rospy.Subscriber('/ego_truth/status',String,status),
            rospy.Subscriber('/ego_truth/odom',Odometry,odom),
            rospy.Subscriber(MAP_TOPIC,VoxelMap,depth,queue_size=1,buff_size=4000000),
            rospy.Subscriber('/dynamic_obstacles/sim_world',DynamicObstacleArray,obstacles),
            rospy.Subscriber('/ego_shadow/bspline',Bspline,spline),
            rospy.Subscriber('/ego_shadow/dynamic_candidate_refiner/source_report',String,source),
            rospy.Subscriber('/ego_shadow/dynamic_candidate_refiner/markers',MarkerArray,view),
            rospy.Subscriber('/ego_shadow/dynamic_candidate_refiner/report',CandidateReport,candidate)]
    subs.append(rospy.Subscriber('/ego_shadow/dynamic_candidate_refiner/solve_details',String,solved))
    pub = rospy.Publisher('/ego_shadow/waypoints',RosPath,queue_size=1)
    result = dict(passed=False,execution_authorized=False,status='WAITING_FOR_INPUT',reports=[])
    deadline = time.monotonic()+args.wait; last_reason = None
    try:
        if rospy.get_param(ns+'/map_topic','') != MAP_TOPIC or not rospy.get_param(ns+'/require_static',False):
            raise ValueError('candidate_requires_raw_depth_map_and_static_checks')
        print('Waiting for truth input, raw depth map and stable hover; shadow only.',flush=True)
        while not rospy.is_shutdown():
            with lock:
                now,wall = rospy.Time.now().to_sec(),time.monotonic()
                error = guard.error(now,wall)
                o = live.get('odom')
                error = error or map_input_error(live, now, wall)
                if not error and (not o or wall-o[1] > .3 or not -.02 <= now-o[0].header.stamp.to_sec() <= .2):
                    error = 'waiting_for_fresh_truth_odometry'
                if not error:
                    state = o[0]; v = state.twist.twist.linear
                    z = state.pose.pose.position.z
                    if (state.header.frame_id != 'sim_world' or not np.isfinite([v.x,v.y,v.z,z]).all() or
                            z < 1. or np.linalg.norm([v.x,v.y,v.z]) > .10):
                        error = 'use_existing_panel_to_hover_above_world_z_1m'
                if error:
                    stable_since[0] = None
                else:
                    stable_since[0] = stable_since[0] or wall
                    if wall-stable_since[0] < 1.: error = 'waiting_for_one_second_stable_hover'
                    elif pub.get_num_connections() == 0: error = 'waiting_for_shadow_goal_subscriber'
                if not error: break
                if error != last_reason: print(error,flush=True); last_reason = error
                if wall > deadline: raise ValueError('input_timeout:'+error)
            time.sleep(.1)
        if rospy.is_shutdown(): raise ValueError('ros_shutdown')
        with lock:
            grid = live['map'][0]
            position = state.pose.pose.position
            point = [position.x,position.y,position.z]
            counts = grid.body_counts(point)
            result.update(depth_input_ready=True, start_body_cells=counts, static_policy=STATIC_POLICY,
                          start_body_known_free=not counts['outside'] and counts['unknown'] == counts['occupied'] == 0,
                          start_body_collision_free=grid.free_box(*grid.indices(np.asarray([point]))))
        rospy.wait_for_service('/dynamic_obstacles/restart',timeout=8)
        answer = rospy.ServiceProxy('/dynamic_obstacles/restart',Trigger)()
        if not answer.success: raise ValueError('obstacle_restart_failed:'+answer.message)
        goal = RosPath(); goal.header.frame_id = 'sim_world'; goal.header.stamp = rospy.Time.now()
        pose = PoseStamped(); pose.header = goal.header
        pose.pose.position.x,pose.pose.position.y = args.goal
        pose.pose.position.z = z; pose.pose.orientation.w = 1.; goal.poses = [pose]
        with lock: started[0] = goal.header.stamp.to_sec()
        pub.publish(goal)
        print('Shadow goal:',args.goal+[z],'; collecting reports for',args.seconds,'wall seconds.',flush=True)
        deadline = time.monotonic()+args.seconds
        while time.monotonic() < deadline and not rospy.is_shutdown(): time.sleep(.1)
        with lock:
            trajectory_samples = match_views(reports,views)
            source_by_episode = Counter(str(s['episode'][0]) for s in source_reports
                                        if s.get('reason') == 'SOURCE_READY' and s.get('episode'))
            attach_checks(reports,details)
            result.update(classify([r for r in reports if r['source_id'] in raw_ids],map_samples),
                          goal=args.goal+[z],episodes=sorted(episodes),raw_ego_trajectory_count=len(raw_ids),
                          reasons=dict(reasons),source_reasons=dict(source_reasons),source_reports=source_reports,reports=reports,
                          source_ready_by_episode=dict(source_by_episode),trajectory_samples=trajectory_samples,
                          trajectory_frame_count=len(trajectory_samples),
                          solve_details=details,map_samples=map_samples,
                          timing=timing_summary(details),truth_input=guard.data)
            final_error = (guard.error(rospy.Time.now().to_sec(),time.monotonic()) or
                           map_input_error(live,rospy.Time.now().to_sec(),time.monotonic()))
            if final_error: result.update(passed=False,status='INPUT_INVALID_AT_END',input_error=final_error)
    except (ValueError,rospy.ROSException,rospy.ServiceException) as error:
        result.update(status='CHECK_STOPPED',reason=str(error),truth_input=guard.data)
    finally:
        result.update(scope='Gazebo truth pose + raw depth evidence + noisy observations; shadow only',
                      map_topic=MAP_TOPIC,map_samples=map_samples,
                      frame='sim_world',ros_stamp=rospy.Time.now().to_sec())
        output = Path(args.output).expanduser()
        output.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
        print(json.dumps({k:v for k,v in result.items() if k not in ('reports','source_reports','trajectory_samples','truth_input','solve_details','map_samples')},
                         ensure_ascii=False,indent=2,allow_nan=False),flush=True)
        print('Saved:',output,flush=True)
        for sub in subs: sub.unregister()
    return 0 if result['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
