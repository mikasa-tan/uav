#!/usr/bin/env python3
"""Read-only, stationary world/map diagnostic; never publishes TF or commands."""
import argparse
import json
import math
import tempfile
import threading
import time
from collections import Counter, deque
from pathlib import Path

import numpy as np


def pose_values(pose):
    p = np.array([pose.position.x, pose.position.y, pose.position.z], dtype=float)
    q = np.array([pose.orientation.x, pose.orientation.y,
                  pose.orientation.z, pose.orientation.w], dtype=float)
    if not np.isfinite(p).all() or not np.isfinite(q).all():
        raise ValueError('Non-finite pose')
    norm = np.linalg.norm(q)
    if not np.isfinite(norm) or abs(norm - 1.0) > 0.01:
        raise ValueError('Invalid quaternion norm')
    return {'p': p.tolist(), 'q_xyzw': (q / norm).tolist()}


def rotation(q):
    x, y, z, w = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def select_link(names):
    candidates = [n for n in names if n.startswith('iris::') and n.endswith('::base_link')]
    if len(candidates) != 1:
        raise ValueError('Expected one iris base_link; found: ' + repr(candidates))
    return candidates[0]


def pair_error(start, end, stamp, previous_stamp):
    if not all(math.isfinite(v) for v in (start, end, stamp, previous_stamp)):
        return 'nonfinite_time'
    if start <= 0 or end < start:
        return 'invalid_clock'
    if stamp <= previous_stamp:
        return 'repeated_or_old_pose'
    if end - start > 0.10 or max(abs(start-stamp), abs(end-stamp)) > 0.10:
        return 'time_gap_over_100ms'
    return None


def summarize(samples):
    if len(samples) < 2:
        return {'sample_count': len(samples), 'status': 'insufficient_samples'}
    world = np.array([s['link_world']['p'] for s in samples])
    mapped = np.array([s['mavros_map']['p'] for s in samples])
    angles, tilts = [], []
    model_offsets, model_angles = [], []
    for s in samples:
        rl = rotation(s['link_world']['q_xyzw'])
        rm = rotation(s['mavros_map']['q_xyzw'])
        rg = rotation(s['model_world']['q_xyzw'])
        delta = rm @ rl.T
        angles.append(math.atan2(delta[1, 0], delta[0, 0]))
        tilts.append(math.acos(np.clip(delta[2, 2], -1, 1)))
        model_offsets.append(rg.T @ (np.array(s['link_world']['p']) - s['model_world']['p']))
        model_angles.append(math.acos(np.clip((np.trace(rg.T @ rl)-1)/2, -1, 1)))
    yaw = math.atan2(np.sin(angles).mean(), np.cos(angles).mean())
    yaw_errors = np.arctan2(np.sin(np.array(angles)-yaw), np.cos(np.array(angles)-yaw))
    c, s = math.cos(yaw), math.sin(yaw)
    rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])
    translations = mapped - world @ rz.T
    translation = translations.mean(axis=0)
    return {
        'sample_count': len(samples),
        'ros_span_s': samples[-1]['mavros_stamp_s'] - samples[0]['mavros_stamp_s'],
        'candidate_yaw_only_map_from_world': {
            'translation_m': translation.tolist(), 'yaw_deg': math.degrees(yaw)},
        'translation_std_xyz_m': translations.std(axis=0, ddof=1).tolist(),
        'translation_max_deviation_m': float(np.linalg.norm(translations-translation, axis=1).max()),
        'yaw_std_deg': float(np.degrees(yaw_errors).std(ddof=1)),
        'relative_tilt_max_deg': math.degrees(max(tilts)),
        'link_position_span_xyz_m': np.ptp(world, axis=0).tolist(),
        'mavros_position_span_xyz_m': np.ptp(mapped, axis=0).tolist(),
        'model_to_link_translation_mean_m': np.mean(model_offsets, axis=0).tolist(),
        'model_to_link_rotation_max_deg': math.degrees(max(model_angles)),
        'max_clock_to_pose_gap_s': max(max(abs(s['call_start_s']-s['mavros_stamp_s']),
                                          abs(s['call_end_s']-s['mavros_stamp_s'])) for s in samples),
    }


def collect():
    import rospy
    from gazebo_msgs.msg import LinkStates
    from gazebo_msgs.srv import GetLinkState, GetModelState
    from geometry_msgs.msg import PoseStamped

    rospy.init_node('frame_alignment_probe', anonymous=True)
    if not rospy.get_param('/use_sim_time', False):
        raise ValueError('Expected /use_sim_time=true for this Gazebo diagnostic')
    links = rospy.wait_for_message('/gazebo/link_states', LinkStates, timeout=10)
    link_name = select_link(links.name)
    print('Using link:', link_name, flush=True)
    for service in ('/gazebo/get_link_state', '/gazebo/get_model_state'):
        rospy.wait_for_service(service, timeout=10)
    get_link = rospy.ServiceProxy('/gazebo/get_link_state', GetLinkState)
    get_model = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
    poses, lock = deque(maxlen=200), threading.Lock()

    def on_pose(msg):
        with lock:
            poses.append(msg)

    subscriber = rospy.Subscriber('/mavros/local_position/pose', PoseStamped, on_pose, queue_size=20)
    samples, rejected = [], Counter()
    last_stamp, last_clock = 0.0, 0.0
    deadline = time.monotonic() + 30.0
    print('Collecting 40 stationary pairs; keep Gazebo running and the aircraft still.', flush=True)
    try:
        while len(samples) < 40 and time.monotonic() < deadline and not rospy.is_shutdown():
            time.sleep(0.2)
            start = rospy.Time.now().to_sec()
            link = get_link(link_name, 'world')
            model = get_model('iris', 'world')
            end = rospy.Time.now().to_sec()
            if start < last_clock or end < start:
                raise ValueError('Simulation clock went backwards; rerun after the clock is stable')
            last_clock = end
            if not link.success or not model.success:
                raise ValueError('Gazebo query failed: ' + link.status_message + '; ' + model.status_message)
            with lock:
                available = list(poses)
            if not available:
                rejected['no_mavros_pose'] += 1
                continue
            msg = min(available, key=lambda p: abs(p.header.stamp.to_sec() - (start+end)/2))
            stamp = msg.header.stamp.to_sec()
            error = pair_error(start, end, stamp, last_stamp)
            model_stamp = model.header.stamp.to_sec()
            if not math.isfinite(model_stamp) or not start-0.1 <= model_stamp <= end+0.1:
                error = 'model_time_mismatch'
            if msg.header.frame_id != 'map' or model.header.frame_id != 'world':
                error = 'unexpected_frame'
            twist = link.link_state.twist
            velocities = np.array([[twist.linear.x, twist.linear.y, twist.linear.z],
                                   [twist.angular.x, twist.angular.y, twist.angular.z]])
            if not np.isfinite(velocities).all():
                error = 'nonfinite_twist'
            elif np.linalg.norm(velocities[0]) > 0.02 or np.linalg.norm(velocities[1]) > 0.03:
                error = 'aircraft_moving'
            if error:
                rejected[error] += 1
                continue
            # shortcut: an unstamped link service plus clock readings only bounds receipt timing;
            # use stamped ground-truth data and synchronized poses for moving-vehicle calibration.
            samples.append({'call_start_s': start, 'call_end_s': end, 'mavros_stamp_s': stamp,
                            'model_stamp_s': model_stamp, 'link_world': pose_values(link.link_state.pose),
                            'model_world': pose_values(model.pose), 'mavros_map': pose_values(msg.pose),
                            'link_velocity_world': velocities.tolist()})
            last_stamp = stamp
            if len(samples) % 10 == 0:
                print('Accepted pairs:', len(samples), flush=True)
    finally:
        subscriber.unregister()
    return {'link_name': link_name, 'rejected': dict(rejected), 'samples': samples,
            'diagnostic_only': True,
            'assumptions': 'Candidate assumes identical Gazebo base_link and MAVROS body axes/origin, '
                           'and gravity-aligned world/map. A stationary run cannot verify these assumptions.',
            'timing': 'GetLinkState has no timestamp. ROS clock readings are not exact acquisition times.',
            'summary': summarize(samples)}


def candidate_transform(report):
    summary = report['summary']
    if summary['sample_count'] < 30:
        raise ValueError('Need at least 30 accepted stationary pairs for diagnostic TF export')
    candidate = summary['candidate_yaw_only_map_from_world']
    t = candidate['translation_m']; yaw = math.radians(candidate['yaw_deg'])
    if len(t) != 3 or not np.isfinite(list(t)+[yaw]).all():
        raise ValueError('Invalid diagnostic transform')
    return dict(header=dict(frame_id='map'), child_frame_id='world',
                transform=dict(translation=dict(zip('xyz', t)),
                               rotation=dict(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2))))


def save_report(report, output=None):
    """Keep failed diagnostics, but never overwrite or emit a stale candidate file."""
    if output is None:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', prefix='frame_alignment_',
                                         suffix='.json', dir='.', delete=False) as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
        path = Path(stream.name)
    else:
        path = Path(output).expanduser()
        if path.suffix.lower() != '.json': raise ValueError('Alignment output must end in .json')
        if path.exists() or path.with_suffix('.yaml').exists():
            raise ValueError('Alignment output already exists; use a new current-session filename')
        with path.open('x', encoding='utf-8') as stream:
            json.dump(report, stream, indent=2, allow_nan=False)
    print('\n=== FRAME ALIGNMENT REPORT ===')
    print(json.dumps({k: v for k, v in report.items() if k != 'samples'}, indent=2))
    print('Saved:', path.resolve())
    config = path.with_suffix('.yaml')
    candidate = candidate_transform(report)
    with config.open('x', encoding='utf-8') as stream:
        stream.write('# Diagnostic only. Invalid after localization reset.\n'+
                     json.dumps(candidate, indent=2, allow_nan=False))
    return config


if __name__ == '__main__':
    try:
        parser = argparse.ArgumentParser(description=__doc__)
        parser.add_argument('--output', help='New .json path; exports the matching .yaml without overwriting old files')
        args = parser.parse_args()
        report = collect()
        config = save_report(report, args.output)
        print('Diagnostic TF config:', config.resolve())
        print('Diagnostic only. No TF or flight command was published.')
    except Exception as error:
        raise SystemExit('Probe stopped: ' + str(error))
