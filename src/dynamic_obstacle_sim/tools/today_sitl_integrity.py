#!/usr/bin/env python3
"""Strict pre-goal and post-bag gates for an execution-enabled SITL run."""
import argparse
import json
from collections import Counter

import stage_A_capture_integrity as stage_a


EXECUTION_TOPICS = {
    '/ego_shadow/dynamic_candidate_refiner/execution_permit': 'ego_planner/CandidateExecutionPermit',
    '/ego_shadow/dynamic_candidate_refiner/cancel_before_id': 'std_msgs/Int64',
    '/dynamic_traj_server/status': 'std_msgs/String',
    '/ego_dynamic/position_cmd': 'quadrotor_msgs/PositionCommand',
    '/mavros/state': 'mavros_msgs/State',
    '/mavros/extended_state': 'mavros_msgs/ExtendedState',
    '/mavros/setpoint_raw/local': 'mavros_msgs/PositionTarget',
    '/gazebo/model_states': 'gazebo_msgs/ModelStates',
}


def preflight(timeout):
    import rosgraph
    import rospy
    base = stage_a.preflight(timeout, 'enabled')
    master = rosgraph.Master('/today_sitl_preflight')
    published, subscribed, _ = master.getSystemState()
    pubs, subs = dict(published), dict(subscribed)
    types = dict(master.getTopicTypes())
    topics = {}
    for name, expected in EXECUTION_TOPICS.items():
        topics[name] = dict(expected_type=expected, actual_type=types.get(name),
                            publishers=pubs.get(name, []), subscribers=subs.get(name, []))
        if topics[name]['actual_type'] != expected or not topics[name]['publishers']:
            base['errors'].append('execution_topic_missing_or_wrong_type:' + name)
    if rospy.get_param('/ego_shadow/dynamic_candidate_refiner/feasible_reference', False):
        base['errors'].append('A1_execution_guard_must_remain_enabled')
    base.update(mode='sitl_preflight', execution_topics=topics,
                passed=not base['errors'])
    return base


def inspect_bag(path):
    import rosbag
    base = stage_a.inspect_bag(path)
    # Invalid map messages are safety events worth retaining in the raw bag.
    # They do not invalidate earlier complete snapshots or their exact IDs.
    invalid_maps = [error for error in base['errors']
                    if error.startswith('invalid_or_empty_collision_snapshot_at_')]
    # A safety stop can invalidate subsequent maps while the recorder keeps
    # running.  Those rejected cycles are not fixed inputs and must be counted
    # separately; every PUBLISHED candidate still requires an exact map below.
    unpublished_missing = [error for error in base['errors']
        if error.startswith('missing_exact_solve_map:release_')]
    base['errors'] = [error for error in base['errors']
                      if error not in invalid_maps and error not in unpublished_missing]
    base['invalid_snapshot_events'] = len(invalid_maps)
    base['unmatched_rejected_cycles'] = len(unpublished_missing)
    counts = Counter(base['counts'])
    published = []
    permit_ids = set()
    active_ids = set()
    with rosbag.Bag(path) as bag:
        for topic, msg, _ in bag.read_messages(topics=[
                '/ego_shadow/dynamic_candidate_refiner/solve_details',
                '/ego_shadow/dynamic_candidate_refiner/execution_permit',
                '/dynamic_traj_server/status']):
            if topic.endswith('/solve_details'):
                data = json.loads(msg.data)
                if data.get('published'):
                    published.append(data)
            elif topic.endswith('/execution_permit') and not msg.revoked:
                permit_ids.add(int(msg.candidate_id))
            elif topic == '/dynamic_traj_server/status':
                try:
                    fields = dict(item.split('=', 1) for item in msg.data.split(';'))
                    if fields.get('event') == 'activated':
                        active_ids.add(int(fields['active_id']))
                except (KeyError, ValueError):
                    base['errors'].append('malformed_executor_status')
    index = {row['release_sequence']: row for row in base['fixed_input_index']}
    for row in published:
        release = row.get('release_sequence')
        match = index.get(release)
        if match is None or match['submission_map_match'] != 'MATCHED':
            base['errors'].append('published_candidate_missing_exact_final_map:' + str(release))
        if row.get('execution_authorized') and int(row.get('candidate_id', -1)) not in permit_ids:
            base['errors'].append('authorized_candidate_without_permit:' + str(release))
    for topic in EXECUTION_TOPICS:
        if counts[topic] == 0:
            base['errors'].append('execution_topic_not_recorded:' + topic)
    base.update(mode='sitl_bag', published_candidates=len(published),
                permit_ids=sorted(permit_ids), activated_ids=sorted(active_ids),
                passed=not base['errors'])
    return base


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=('preflight', 'bag'))
    parser.add_argument('--bag')
    parser.add_argument('--timeout', type=float, default=30.)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    if args.mode == 'bag' and not args.bag:
        parser.error('--bag is required for bag mode')
    result = preflight(args.timeout) if args.mode == 'preflight' else inspect_bag(args.bag)
    with open(args.output, 'w') as target:
        json.dump(result, target, indent=2)
    print(json.dumps({k: result.get(k) for k in (
        'passed', 'errors', 'valid_snapshots', 'complete_fixed_input_cycles',
        'published_candidates', 'permit_ids', 'activated_ids')}))
    return 0 if result['passed'] else 2


if __name__ == '__main__':
    raise SystemExit(main())
