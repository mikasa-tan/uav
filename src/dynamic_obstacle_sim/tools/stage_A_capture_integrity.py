#!/usr/bin/env python3
"""Preflight and postflight checks for stage A's exact collision-map evidence."""
import argparse
import json
import math
import sys
import time
from collections import Counter

REQUIRED = {
    '/clock': 'rosgraph_msgs/Clock',
    '/ego_shadow/collision_snapshot': 'plan_env/CollisionMap',
    '/ego_shadow/collision_status': 'plan_env/CollisionMap',
    '/ego_shadow/predictions': 'dynamic_obstacle_sim/ObstaclePredictionArray',
    '/ego_shadow/bspline': 'ego_planner/Bspline',
    '/ego_shadow/waypoints': 'nav_msgs/Path',
    '/ego_bridge/odom': 'nav_msgs/Odometry',
    '/ego_shadow/dynamic_candidate_refiner/solve_details': 'std_msgs/String',
    '/ego_shadow/dynamic_candidate_refiner/submission_events': 'std_msgs/String',
    '/ego_shadow/dynamic_candidate_refiner/source_report': 'std_msgs/String',
    '/ego_shadow/dynamic_candidate_refiner/source_trajectory': 'ego_planner/Bspline',
    '/ego_shadow/dynamic_candidate_refiner/trajectory': 'ego_planner/Bspline',
    '/grid_map/processing_timing': 'std_msgs/String',
}


def good_map(msg):
    shape = tuple(int(x) for x in msg.shape)
    count = math.prod(shape)
    return bool(msg.valid and len(shape) == 3 and all(x > 0 for x in shape) and
                count > 0 and len(msg.collision) == count and msg.map_id and msg.revision > 0 and
                math.isfinite(msg.resolution) and msg.resolution > 0)


def preflight(timeout, execution_mode='shadow'):
    import rospy
    import rosgraph
    from plan_env.msg import CollisionMap
    rospy.init_node('stage_A_capture_preflight', anonymous=True, disable_signals=True)
    master = rosgraph.Master('/stage_A_capture_preflight')
    published, subscribed, _ = master.getSystemState()
    types = dict(master.getTopicTypes())
    pubs, subs = dict(published), dict(subscribed)
    topics = {name: {'expected_type': typ, 'actual_type': types.get(name),
                     'publishers': pubs.get(name, []), 'subscribers': subs.get(name, [])}
              for name, typ in REQUIRED.items()}
    # The goal publisher is deliberately transient and is only started after this gate.
    errors = [name + ':missing_or_wrong_type' for name, x in topics.items()
              if name != '/ego_shadow/waypoints' and
              (x['actual_type'] != x['expected_type'] or not x['publishers'])]
    execution_enabled = bool(rospy.get_param('/ego_shadow/dynamic_candidate_refiner/execution_enabled', False))
    if execution_mode == 'shadow' and execution_enabled:
        errors.append('execution_enabled_must_be_false_for_A_shadow_capture')
    if execution_mode == 'enabled' and not execution_enabled:
        errors.append('execution_enabled_must_be_true_for_SITL_capture')
    sample = None
    received_full_map = False
    if not errors:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            try:
                msg = rospy.wait_for_message('/ego_shadow/collision_snapshot', CollisionMap, timeout=2.)
            except rospy.ROSException:
                continue
            sample = {'valid': bool(msg.valid), 'reason': msg.reason, 'map_id': msg.map_id,
                      'revision': int(msg.revision), 'shape': list(msg.shape),
                      'collision_bytes': len(msg.collision), 'stamp': msg.header.stamp.to_sec()}
            if good_map(msg):
                received_full_map = True
                break
        if not received_full_map:
            errors.append('valid_full_collision_snapshot_not_received')
    return {'mode': 'preflight', 'topics': topics, 'map_sample': sample, 'errors': errors, 'passed': not errors}


def inspect_bag(path):
    import rosbag
    snapshots = {}
    counts = Counter()
    details = []
    errors = []
    with rosbag.Bag(path, 'r') as bag:
        for topic, msg, stamp in bag.read_messages():
            counts[topic] += 1
            if topic == '/ego_shadow/collision_snapshot':
                if not good_map(msg):
                    errors.append('invalid_or_empty_collision_snapshot_at_' + str(stamp.to_sec()))
                else:
                    key = (msg.map_id, int(msg.revision))
                    snapshots[key] = {'stamp': msg.header.stamp.to_sec(), 'generated_at': msg.generated_at.to_sec(),
                                      'shape': list(msg.shape), 'resolution': msg.resolution,
                                      'origin': list(msg.origin), 'body_extent': msg.body_extent,
                                      'padding_cells': msg.padding_cells, 'collision_policy': msg.collision_policy,
                                      'collision_bytes': len(msg.collision),
                                      'scene_session': msg.scene_session, 'scene_sequence': int(msg.scene_sequence)}
            elif topic == '/ego_shadow/dynamic_candidate_refiner/solve_details':
                try:
                    data = json.loads(msg.data)
                    if data.get('source') is not None and data.get('goal') is not None:
                        details.append(data)
                except (TypeError, ValueError):
                    errors.append('malformed_solve_details_at_' + str(stamp.to_sec()))
    for name in REQUIRED:
        if not counts[name]:
            errors.append('missing_recorded_topic:' + name)
    matched = []
    for d in details:
        key = (d.get('map_id'), d.get('map_revision'))
        snap = snapshots.get(key)
        if snap is None:
            errors.append('missing_exact_solve_map:release_' + str(d.get('release_sequence')))
            continue
        if d.get('map_stamp') is None or abs(float(d['map_stamp']) - snap['stamp']) > 1e-6:
            errors.append('map_stamp_mismatch:release_' + str(d.get('release_sequence')))
            continue
        if d.get('map_scene_session') != snap['scene_session']:
            errors.append('map_scene_session_mismatch:release_' + str(d.get('release_sequence')))
            continue
        publication = d.get('publication_check') or {}
        final_key = (publication.get('final_map_id'), publication.get('final_map_revision'))
        final_snap = snapshots.get(final_key)
        if (publication.get('final_map_id') is None or publication.get('final_map_stamp') is None or
                publication.get('final_map_scene_session') is None):
            final_match = 'NOT_RECORDED'
        elif (final_snap is None or abs(float(publication['final_map_stamp']) - final_snap['stamp']) > 1e-6 or
                publication['final_map_scene_session'] != final_snap['scene_session']):
            final_match = 'FAIL'
            if d.get('published'):
                errors.append('missing_or_mismatched_submission_map:release_' + str(d.get('release_sequence')))
        else:
            final_match = 'MATCHED'
        matched.append({'release_sequence': d.get('release_sequence'), 'planner_session': d.get('planner_session'),
                        'clock_epoch': d.get('clock_epoch'), 'map_id': key[0], 'map_revision': key[1],
                        'map_stamp': snap['stamp'], 'map_generated_at': snap['generated_at'],
                        'shape': snap['shape'], 'resolution': snap['resolution'], 'origin': snap['origin'],
                        'body_extent': snap['body_extent'], 'padding_cells': snap['padding_cells'],
                        'collision_policy': snap['collision_policy'], 'collision_bytes': snap['collision_bytes'],
                        'map_scene_session': snap['scene_session'], 'map_scene_sequence': snap['scene_sequence'],
                        'prediction_stamp': (d.get('prediction') or {}).get('stamp'),
                        'source_traj_id': (d.get('source') or {}).get('id'),
                        'previous_traj_id': (d.get('previous') or {}).get('id'),
                        'slot_start': (d.get('reference') or {}).get('start'),
                        'state': d.get('state'), 'goal': d.get('goal'),
                        'settings': d.get('settings'),
                        'submission_map_id': final_key[0], 'submission_map_revision': final_key[1],
                        'submission_map_stamp': publication.get('final_map_stamp'),
                        'submission_map_match': final_match})
    if not snapshots:
        errors.append('no_valid_full_collision_snapshot')
    complete = sum(index.get('state') is not None and index.get('prediction_stamp') is not None
                   and index.get('source_traj_id') is not None for index in matched)
    if not details or not matched or complete == 0:
        errors.append('no_complete_fixed_input_with_exact_map')
    return {'mode': 'bag', 'bag': path, 'counts': dict(counts), 'valid_snapshots': len(snapshots),
            'goal_source_cycles': len(details), 'exact_solve_map_matches': len(matched),
            'complete_fixed_input_cycles': complete,
            'fixed_input_index': matched, 'errors': errors, 'passed': not errors}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('mode', choices=('preflight', 'bag'))
    parser.add_argument('--bag')
    parser.add_argument('--timeout', type=float, default=30.)
    parser.add_argument('--execution-mode', choices=('shadow', 'enabled'), default='shadow')
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    if args.mode == 'bag' and not args.bag:
        parser.error('--bag is required for bag mode')
    result = preflight(args.timeout, args.execution_mode) if args.mode == 'preflight' else inspect_bag(args.bag)
    with open(args.output, 'w') as out:
        json.dump(result, out, indent=2)
    print(json.dumps({'passed': result['passed'], 'errors': result['errors'],
                      'valid_snapshots': result.get('valid_snapshots'),
                      'exact_solve_map_matches': result.get('exact_solve_map_matches')}))
    return 0 if result['passed'] else 2


if __name__ == '__main__':
    sys.exit(main())
