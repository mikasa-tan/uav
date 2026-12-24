#!/usr/bin/env python3
"""Bounded, online phase 02-04 telemetry summary; no rosbag or raw frames."""
import argparse
import json
import math
import time
from collections import Counter, defaultdict
from pathlib import Path

import rospy
from gazebo_msgs.msg import ModelState
from gazebo_msgs.srv import GetPhysicsProperties, SetModelState, SetPhysicsProperties
from geometry_msgs.msg import Vector3
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
from plan_env.msg import CollisionMap
from std_msgs.msg import String


def distribution(values):
    values = sorted(x for x in values if isinstance(x, (int, float)) and math.isfinite(x))
    if not values:
        return {'n': 0}
    def percentile(p):
        index = (len(values) - 1) * p / 100.0
        low = int(index)
        return round(values[low] + (values[min(low + 1, len(values) - 1)] - values[low]) * (index - low), 3)
    return {'n': len(values), 'p50': percentile(50), 'p95': percentile(95),
            'p99': percentile(99), 'max': round(values[-1], 3)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=int, default=45)
    parser.add_argument('--goal-x', type=float, default=2.0)
    parser.add_argument('--goal-y', type=float, default=0.0)
    parser.add_argument('--hover-z', type=float, default=1.2)
    args = parser.parse_args()
    if not 10 <= args.seconds <= 600:
        parser.error('--seconds must be between 10 and 600')
    if not 0.5 <= args.hover_z <= 3.0:
        parser.error('--hover-z must be between 0.5 and 3.0')
    rospy.init_node('phase0204_live_collector', anonymous=True, disable_signals=True)
    counts = Counter()
    statuses = Counter()
    failures = Counter()
    rejection_reasons = Counter()
    source_reasons = Counter()
    map_prepare_errors = Counter()
    invalid_maps = Counter()
    timings = defaultdict(list)
    map_age = []
    source_age = []
    phase_wall = defaultdict(list)
    errors = Counter()
    previous_start = {}
    regressions = 0
    max_dropped = 0
    max_coalesced = 0
    solver_calls = 0
    static_verified = 0
    dynamic_verified = 0
    latest_odom = [None]

    def odom(msg):
        latest_odom[0] = msg
        counts['/ego_truth/odom'] += 1

    def count(topic):
        def callback(_):
            counts[topic] += 1
        return callback

    def compact_map(msg):
        counts['collision_snapshot'] += 1
        if not msg.valid:
            invalid_maps[msg.reason] += 1
            return
        counts['valid_collision_snapshot'] += 1
        if msg.collision_schema != 1 or msg.collision_policy != 'cube_unknown_allowed_crop_blocked':
            errors['collision_contract'] += 1
        if len(msg.collision) != msg.shape[0] * msg.shape[1] * msg.shape[2]:
            errors['collision_size'] += 1
        age = (rospy.Time.now() - msg.header.stamp).to_sec() * 1000
        if math.isfinite(age) and age >= 0:
            map_age.append(age)

    def event(msg):
        nonlocal max_dropped, max_coalesced, regressions
        try:
            row = json.loads(msg.data)
            kind = row.get('event')
            counts[kind or 'unknown_event'] += 1
            if kind == 'map_prepare':
                value = row.get('map_prepare_ms')
                if isinstance(value, (int, float)):
                    timings['map_prepare_ms'].append(value)
                if row.get('error'):
                    map_prepare_errors[str(row['error'])] += 1
            elif kind == 'cycle' and row.get('goal_epoch', 0) > 0:
                counts['goal_cycles'] += 1
                statuses[str(row.get('status'))] += 1
                if row.get('status') == 'REJECTED':
                    rejection_reasons[str(row.get('reason'))] += 1
                for source, target in [('cycle_ms', 'cycle_ms'), ('queue_delay_ms', 'queue_delay_ms')]:
                    value = row.get(source)
                    if isinstance(value, (int, float)):
                        timings[target].append(value)
                max_dropped = max(max_dropped, row.get('diagnostic_dropped') or 0)
                max_coalesced = max(max_coalesced, row.get('map_updates_coalesced') or 0)
                if row.get('deadline_miss'):
                    counts['deadline_miss'] += 1
                if row.get('candidate_id', -1) >= 0:
                    counts['published_candidates'] += 1
                    key = (row.get('planner_session'), row.get('clock_epoch'))
                    start = row.get('execution_start')
                    if isinstance(start, (int, float)):
                        if key in previous_start and start < previous_start[key]:
                            regressions += 1
                        previous_start[key] = start
        except (ValueError, TypeError, KeyError):
            errors['invalid_event_json'] += 1

    def solve(msg):
        nonlocal solver_calls, static_verified, dynamic_verified
        try:
            row = json.loads(msg.data)
            counts['solve_details'] += 1
            failures[str(row.get('failure_phase') or 'none')] += 1
            solver_calls += len(row.get('solver_calls') or [])
            static_verified += bool(row.get('static_verified'))
            dynamic_verified += bool(row.get('dynamic_verified'))
            for phase in row.get('phase_trace') or []:
                if isinstance(phase.get('wall_ms'), (int, float)):
                    phase_wall[str(phase.get('phase'))].append(phase['wall_ms'])
            stamp = row.get('map_stamp')
            now = row.get('evaluation_time')
            if isinstance(stamp, (int, float)) and isinstance(now, (int, float)):
                source_age.append((now - stamp) * 1000)
        except (ValueError, TypeError, KeyError):
            errors['invalid_solve_json'] += 1

    def source(msg):
        try:
            row = json.loads(msg.data)
            counts['source_report'] += 1
            source_reasons[str(row.get('reason'))] += 1
        except (ValueError, TypeError):
            errors['invalid_source_json'] += 1

    subscribers = [
        rospy.Subscriber('/ego_truth/odom', Odometry, odom, queue_size=1),
        rospy.Subscriber('/ego_shadow/collision_snapshot', CollisionMap, compact_map, queue_size=1),
        rospy.Subscriber('/ego_shadow/dynamic_candidate_refiner/submission_events', String, event, queue_size=100),
        rospy.Subscriber('/ego_shadow/dynamic_candidate_refiner/solve_details', String, solve, queue_size=10),
        rospy.Subscriber('/ego_shadow/dynamic_candidate_refiner/source_report', String, source, queue_size=10),
    ]
    for topic in ('/ego_truth/depth', '/ego_shadow/waypoints',
                  '/ego_shadow/predictions', '/gazebo/model_states'):
        subscribers.append(rospy.Subscriber(topic, rospy.AnyMsg, count(topic), queue_size=1))
    goal_pub = rospy.Publisher('/ego_shadow/waypoints', RosPath, queue_size=1)
    hover_service = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
    get_physics = rospy.ServiceProxy('/gazebo/get_physics_properties', GetPhysicsProperties)
    set_physics = rospy.ServiceProxy('/gazebo/set_physics_properties', SetPhysicsProperties)
    hover_state = ModelState()
    hover_state.model_name = 'iris'
    hover_state.reference_frame = 'world'
    hover_state.pose.position.z = args.hover_z
    hover_state.pose.orientation.w = 1.0
    deadline = time.monotonic() + args.seconds
    next_goal = time.monotonic() + 10
    hover_ready = False
    while time.monotonic() < deadline and not rospy.is_shutdown():
        if not hover_ready:
            try:
                rospy.wait_for_service('/gazebo/set_physics_properties', timeout=0.1)
                physics = get_physics()
                zero = Vector3(0.0, 0.0, 0.0)
                fixed = set_physics(physics.time_step, physics.max_update_rate, zero, physics.ode_config)
                if fixed.success and hover_service(hover_state).success:
                    counts['gazebo_hover_updates'] += 1
                    hover_ready = True
                else:
                    counts['gazebo_hover_failures'] += 1
            except (rospy.ROSException, rospy.ServiceException):
                counts['gazebo_hover_failures'] += 1
        if (time.monotonic() >= next_goal and not counts['goal_cycles'] and
                counts['valid_collision_snapshot'] and latest_odom[0] is not None and
                goal_pub.get_num_connections()):
            state = latest_odom[0]
            stamp = rospy.Time.now()
            path = RosPath()
            path.header.frame_id = 'sim_world'
            path.header.stamp = stamp
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = args.goal_x
            pose.pose.position.y = args.goal_y
            pose.pose.position.z = state.pose.pose.position.z
            pose.pose.orientation.w = 1.0
            path.poses = [pose]
            goal_pub.publish(path)
            counts['goal_requests'] += 1
            next_goal = time.monotonic() + 10
        time.sleep(0.2)
    for subscriber in subscribers:
        subscriber.unregister()
    required = ('/ego_truth/depth', '/ego_truth/odom', '/gazebo/model_states', 'gazebo_hover_updates', 'goal_requests',
                'valid_collision_snapshot', 'map_prepare', 'goal_cycles', 'solve_details')
    missing = [name for name in required if not counts[name]]
    report = {
        'schema': 1, 'mode': 'live_gazebo_fixed_hover_shadow_no_bag', 'seconds': args.seconds,
        'hover_z': args.hover_z, 'gazebo_gravity_mps2': [0, 0, 0],
        'status': 'INCOMPLETE' if missing or errors or not counts['published_candidates'] else 'MEASURED_REQUIRES_REVIEW',
        'missing': missing, 'counts': dict(counts), 'cycle_status': dict(statuses),
        'rejection_reasons': dict(rejection_reasons), 'source_reasons': dict(source_reasons),
        'failure_phase': dict(failures), 'invalid_maps': dict(invalid_maps),
        'map_prepare_errors': dict(map_prepare_errors), 'errors': dict(errors),
        'timing_ms': {name: distribution(values) for name, values in timings.items()},
        'map_arrival_age_ms': distribution(map_age), 'selected_map_age_ms': distribution(source_age),
        'phase_wall_ms': {name: distribution(values) for name, values in phase_wall.items()},
        'solver_calls': solver_calls, 'static_verified': static_verified,
        'dynamic_verified': dynamic_verified, 'published_start_regressions': regressions,
        'ordinary_candidates': sum(statuses[name] for name in ('DYNAMIC_CANDIDATE', 'UNCHANGED_CANDIDATE', 'GOAL_HOLD')),
        'ordinary_candidate_ratio': round(sum(statuses[name] for name in ('DYNAMIC_CANDIDATE', 'UNCHANGED_CANDIDATE', 'GOAL_HOLD')) / counts['goal_cycles'], 4) if counts['goal_cycles'] else None,
        'diagnostic_dropped': max_dropped, 'map_updates_coalesced': max_coalesced,
        'limits': 'Online aggregate only. No voxel equivalence, independent prediction truth, or flight acceptance.'
    }
    args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')
    print(json.dumps({'status': report['status'], 'missing': missing, 'goal_cycles': counts['goal_cycles'],
                      'map_prepare_ms': report['timing_ms'].get('map_prepare_ms', {'n': 0})}))
    return 2 if report['status'] == 'INCOMPLETE' else 0


if __name__ == '__main__':
    raise SystemExit(main())
