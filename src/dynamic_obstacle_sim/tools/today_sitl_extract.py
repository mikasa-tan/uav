#!/usr/bin/env python3
"""Recompute the short SITL attempt matrix and per-cycle CSV from raw bags."""
import argparse
import csv
import json
import math
import bisect
from pathlib import Path


def status_fields(value):
    try:
        return dict(part.split('=', 1) for part in value.split(';'))
    except ValueError:
        return {}


def distance_to_goal(pose, goal):
    return math.sqrt(sum((p-g)**2 for p, g in zip(pose, goal)))


def summary(values):
    if not values:
        return None
    values = sorted(values)
    return dict(count=len(values), p50=values[(len(values)-1)//2],
                p95=values[math.ceil(.95*len(values))-1], maximum=values[-1])


def inspect(path):
    import rosbag
    bag = path / 'scene.bag'
    goal = None
    goals = []
    solves = []
    cycles = []
    permits = {}
    activations = []
    modes = []
    poses = []
    odom = []
    truth = []
    commands = []
    topics = [
        '/ego_shadow/waypoints',
        '/ego_shadow/dynamic_candidate_refiner/solve_details',
        '/ego_shadow/dynamic_candidate_refiner/submission_events',
        '/ego_shadow/dynamic_candidate_refiner/execution_permit',
        '/dynamic_traj_server/status',
        '/ego_dynamic/position_cmd',
        '/mavros/state', '/mavros/local_position/pose', '/ego_bridge/odom',
        '/gazebo/model_states',
    ]
    with rosbag.Bag(str(bag)) as raw:
        for topic, msg, stamp in raw.read_messages(topics=topics):
            t = stamp.to_sec()
            if topic == '/ego_shadow/waypoints' and msg.poses:
                p = msg.poses[0].pose.position
                goals.append((t, (p.x, p.y, p.z)))
            elif topic.endswith('/solve_details'):
                try:
                    solves.append((t, json.loads(msg.data)))
                except (TypeError, ValueError):
                    pass
            elif topic.endswith('/submission_events'):
                try:
                    event = json.loads(msg.data)
                    if event.get('event') == 'cycle':
                        cycles.append((t, event))
                except (TypeError, ValueError):
                    pass
            elif topic.endswith('/execution_permit') and not msg.revoked:
                permits[int(msg.candidate_id)] = (
                    t, msg.start_time.to_sec(), msg.valid_until.to_sec())
            elif topic == '/dynamic_traj_server/status':
                fields = status_fields(msg.data)
                if fields.get('event') == 'activated':
                    try:
                        activations.append((t, int(fields['active_id'])))
                    except (KeyError, ValueError):
                        pass
            elif topic == '/ego_dynamic/position_cmd':
                commands.append((msg.header.stamp.to_sec() or t, int(msg.trajectory_id),
                                 (msg.position.x, msg.position.y, msg.position.z),
                                 (msg.velocity.x, msg.velocity.y, msg.velocity.z),
                                 (msg.acceleration.x, msg.acceleration.y, msg.acceleration.z)))
            elif topic == '/mavros/state':
                modes.append((t, msg.mode, bool(msg.armed)))
            elif topic == '/mavros/local_position/pose':
                p = msg.pose.position
                poses.append((t, (p.x, p.y, p.z)))
            elif topic == '/ego_bridge/odom':
                p, v = msg.pose.pose.position, msg.twist.twist.linear
                odom.append((msg.header.stamp.to_sec() or t,
                             (p.x, p.y, p.z), (v.x, v.y, v.z)))
            elif topic == '/gazebo/model_states' and 'iris' in msg.name:
                v = msg.twist[msg.name.index('iris')].linear
                truth.append((t, (v.x, v.y, v.z)))
    if goals:
        goal, target = goals[0]
    else:
        goal, target = None, None
    landed = next((t for t, mode, _ in modes
                   if goal is not None and t >= goal and mode == 'AUTO.LAND'), None)
    window_start = goal - .2 if goal is not None else float('inf')
    window_end = landed if landed is not None else float('inf')
    relevant = [(t, data) for t, data in solves
                if window_start <= t <= window_end and data.get('reason') != 'waiting_for_private_goal']
    first_publish = next((t for t, data in solves
                          if t >= window_start and data.get('published')), None)
    first_break = next((dict(bag_stamp=t, release_sequence=data.get('release_sequence'),
                              reason=data.get('reason'),
                              primary_reason=data.get('primary_reason'),
                              publication_check=data.get('publication_check'))
                        for t, data in relevant
                        if first_publish is not None and t > first_publish
                        and not data.get('published')), None)
    accepted = [(t, data) for t, data in relevant if data.get('published')]
    active_ids = [cid for t, cid in activations
                  if t >= window_start and t <= window_end]
    intervals = sorted((permits[cid][1], permits[cid][2], cid)
                       for cid in active_ids if cid in permits)
    gaps = [dict(previous_id=prev[2], next_id=nxt[2], gap_s=nxt[0]-prev[1])
            for prev, nxt in zip(intervals, intervals[1:]) if nxt[0]-prev[1] > 1e-6]
    coverage = None
    uncovered_tail = None
    if intervals and landed is not None and landed > intervals[0][0]:
        covered = sum(max(0., min(end, landed) - max(start, intervals[0][0]))
                      for start, end, _ in intervals)
        coverage = min(1., covered / (landed - intervals[0][0]))
        uncovered_tail = max(0., landed - max(end for _, end, _ in intervals))
    command_window = [row for row in commands if window_start <= row[0] <= window_end]
    unpermitted = [dict(stamp=t, candidate_id=cid) for t, cid, _, _, _ in command_window
                   if cid not in permits or not (permits[cid][0] <= t+1e-6
                       and permits[cid][1]-1e-6 <= t < permits[cid][2]+1e-6)]
    odom.sort(key=lambda row: row[0])
    odom_stamps = [row[0] for row in odom]
    position_errors, velocity_errors, measured_speeds, commanded_accels = [], [], [], []
    for t, _, command_p, command_v, command_a in command_window:
        index = bisect.bisect_left(odom_stamps, t)
        nearby = [odom[i] for i in (index-1, index) if 0 <= i < len(odom)]
        if not nearby:
            continue
        sample = min(nearby, key=lambda row: abs(row[0]-t))
        if abs(sample[0]-t) > .03:
            continue
        position_errors.append(distance_to_goal(command_p, sample[1]))
        velocity_errors.append(distance_to_goal(command_v, sample[2]))
        measured_speeds.append(max(abs(v) for v in sample[2]))
        commanded_accels.append(max(abs(a) for a in command_a))
    distances = [distance_to_goal(p, target) for t, p in poses
                 if target is not None and goal <= t <= window_end]
    def authorized(t):
        return any(start <= t < end for start, end, _ in intervals)
    truth_speeds = [max(abs(v) for v in velocity) for t, velocity in truth
                    if goal is not None and goal <= t <= window_end and authorized(t)]
    truth_accels = []
    previous_truth = None
    for t, velocity in truth:
        if goal is None or not goal <= t <= window_end or not authorized(t):
            previous_truth = None
            continue
        if previous_truth is not None and .015 <= t-previous_truth[0] <= .1:
            truth_accels.append(max(abs(v-old)/(t-previous_truth[0])
                                    for v, old in zip(velocity, previous_truth[1])))
        if previous_truth is None or t-previous_truth[0] >= .02:
            previous_truth = (t, velocity)
    rows = []
    for t, data in relevant:
        check = data.get('publication_check') or {}
        timing = data.get('timing_ms') or {}
        solver_calls = data.get('solver_calls') or []
        matching_cycles = [(abs(stamp-t), event) for stamp, event in cycles
                           if abs(stamp-t) <= .06 and
                           (data.get('release_sequence') is None
                            or event.get('release_sequence') == data.get('release_sequence'))
                           and event.get('candidate_id') == data.get('candidate_id')]
        event = min(matching_cycles, key=lambda item: item[0])[1] if matching_cycles else {}
        rows.append(dict(run=path.name, bag_stamp_s=t,
                         release_sequence=data.get('release_sequence'),
                         scheduled_wall_time=event.get('scheduled_wall_time'),
                         actual_wall_start=event.get('wall_start'),
                         queue_delay_ms=event.get('queue_delay_ms'),
                         cycle_wall_ms=event.get('cycle_ms'),
                         release_deadline_miss=event.get('deadline_miss'),
                         release_to_commit_approx_ms=(event.get('queue_delay_ms', 0.)
                             + data.get('processing_ms', 0.)) if event else None,
                         candidate_id=data.get('candidate_id'),
                         status=data.get('status'), reason=data.get('reason'),
                         primary_reason=data.get('primary_reason'),
                         first_failure=data.get('first_failure'),
                         budget_exit_phase=data.get('budget_exit_phase'),
                         failure_phase=data.get('failure_phase'),
                         published=bool(data.get('published')),
                         processing_ms=data.get('processing_ms'),
                         solver_processing_ms=data.get('solver_processing_ms'),
                         trajectory_prepare_ms=timing.get('trajectory_prepare'),
                         corridor_build_ms=timing.get('corridor_build'),
                         qp_build_ms=timing.get('qp_build'),
                         osqp_solve_ms=timing.get('osqp_solve'),
                         static_verify_ms=timing.get('static_verify'),
                         dynamic_verify_ms=timing.get('dynamic_verify'),
                         other_solver_ms=timing.get('other_solver'),
                         solver_call_count=len(solver_calls),
                         osqp_setup_internal_ms=sum(call.get('setup_time', 0.) for call in solver_calls)*1000.,
                         osqp_update_internal_ms=sum(call.get('update_time', 0.) for call in solver_calls)*1000.,
                         osqp_solve_internal_ms=sum(call.get('solve_time', 0.) for call in solver_calls)*1000.,
                         submission_recheck_ms=timing.get('submission_recheck'),
                         source_maintenance_ms=data.get('source_maintenance_ms'),
                         backup_preparation_ms=data.get('backup_preparation_ms'),
                         tracking_tube_m=check.get('tracking_tube_m'),
                         state_position_error_m=(check.get('latest_state_error') or [None])[0],
                         state_velocity_error_mps=(check.get('latest_state_error') or [None,None])[1],
                         state_accel_error_mps2=(check.get('latest_state_error') or [None,None,None])[2],
                         final_map_id=check.get('final_map_id'),
                         final_map_revision=check.get('final_map_revision')))
    fingerprint = ('T1_fingerprint' if path.name == 'T1_run01' else
                   'T1_retry_fingerprint' if path.name == 'T1_run02' else
                   path.name + '_fingerprint')
    return dict(run=path.name, bag=str(bag), ulog=str(path / 'px4.ulg') if (path / 'px4.ulg').exists() else 'NOT_RECORDED',
                source_fingerprint=str(path.parent / fingerprint),
                algorithm=dict(reference='old_full_planning', feasible_reference=False,
                               execution_enabled=True, dynamic_generator=False),
                goal_stamp_s=goal, goal=target, auto_land_observed_s=landed,
                closest_goal_distance_m=min(distances) if distances else None,
                published_candidates=len(accepted),
                ordinary_candidates=sum(data.get('status') in ('DYNAMIC_CANDIDATE','UNCHANGED_CANDIDATE','GOAL_HOLD')
                                        and data.get('reason') != 'verified_next_slot_backup' for _, data in accepted),
                backup_candidates=sum(data.get('reason') == 'verified_next_slot_backup' for _, data in accepted),
                activated_candidate_ids=active_ids, permit_gaps_before_land=gaps,
                authorized_coverage_to_sampled_auto_land=coverage,
                uncovered_tail_to_sampled_auto_land_s=uncovered_tail,
                unpermitted_position_commands=unpermitted[:20],
                unpermitted_position_command_count=len(unpermitted),
                tracking_position_error_m=summary(position_errors),
                tracking_velocity_error_mps=summary(velocity_errors),
                measured_axis_speed_mps=summary(measured_speeds),
                commanded_axis_acceleration_mps2=summary(commanded_accels),
                gazebo_truth_axis_speed_mps=summary(truth_speeds),
                gazebo_truth_axis_accel_finite_difference_mps2=summary(truth_accels),
                first_break=first_break, cycles=rows)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    runs = [inspect(args.root / ('T1_run%02d' % i)) for i in range(1, 7)]
    matrix = {'source': 'raw SITL bags and corresponding PX4 ULogs',
              'acceptance': {
                  'A_basic_flight_to_goal': 'FAIL',
                  'B_static_avoidance_to_goal': 'NOT_RUN',
                  'C_real_dynamic_conflict_avoidance_to_goal': 'NOT_RUN',
                  'D_formal_100ms_realtime': 'NOT_RUN',
                  'E_full_safety_and_long_duration': 'NOT_RUN'},
              'T1': {'status': 'FAIL', 'attempts': [{k: v for k, v in run.items() if k != 'cycles'} for run in runs]},
              'T2': {'status': 'NOT_RUN', 'reason': 'T1 safety and goal-arrival gate failed'},
              'T3': {'status': 'NOT_RUN', 'reason': 'T1 safety and goal-arrival gate failed'},
              'T4': {'status': 'NOT_RUN', 'reason': 'T1 safety and goal-arrival gate failed'}}
    with (args.root / 'today_sitl_test_matrix.json').open('w') as stream:
        json.dump(matrix, stream, indent=2, allow_nan=False)
    rows = [row for run in runs for row in run['cycles']]
    with (args.root / 'today_sitl_performance.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]) if rows else [])
        if rows:
            writer.writeheader()
            writer.writerows(rows)
    print(json.dumps([dict(run=run['run'], published=run['published_candidates'],
                           activated=len(run['activated_candidate_ids']),
                           closest_goal_m=run['closest_goal_distance_m'],
                           first_break=(run['first_break'] or {}).get('reason')) for run in runs]))


if __name__ == '__main__':
    main()
