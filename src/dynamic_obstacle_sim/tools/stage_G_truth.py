#!/usr/bin/env python3
"""Offline Gazebo evidence for Stage G. Never imported by a flight node."""
import argparse
import gzip
import json
from pathlib import Path
import re
import sys

import numpy as np
import rosbag
from scipy.spatial.transform import Rotation

src = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(src / 'tools'), str(src / 'src')]
from stage_G_static import require, xyz

ROOM = {'floor', 'wall_east', 'wall_west', 'wall_north', 'wall_south', 'iris'}
RADIUS = .5


def contacts(path, begin, end):
    """Parse the top-level protobuf time, never a nested time in a contact."""
    clock = re.compile(rb'^time \{\n  sec: (\d+)\n  nsec: (\d+)\n\}\n', re.M)
    pair = re.compile(rb'^contact \{\n  collision1: "([^"\n]+)"\n  collision2: "([^"\n]+)"', re.M)
    stamps, events = [], []
    with gzip.open(path, 'rb') as stream:
        packet = []
        for line in stream:
            if line != b'\n':
                packet.append(line)
                continue
            if not packet:
                continue
            msg = b''.join(packet)
            packet = []
            hits = list(clock.finditer(msg))
            require(len(hits) == 1 and hits[0].end() == len(msg), 'invalid Gazebo contact time')
            sec, nsec = map(int, hits[0].groups())
            require(0 <= nsec < 10**9, 'invalid Gazebo nsec')
            stamp = sec * 10**9 + nsec
            stamps.append(stamp)
            if not begin <= stamp <= end:
                continue
            pairs = pair.findall(msg)
            require(msg.count(b'contact {') == len(pairs), 'unparsed contact')
            for a, b in pairs:
                if any(b'iris' in name.split(b'::') for name in (a, b)):
                    events.append(dict(stamp_s=stamp/1e9, collision1=a.decode(), collision2=b.decode()))
    require(not packet, 'truncated final contact packet')
    # Stage G physics publishes every millisecond. Only accept a large
    # pre-command inversion when a late packet fills an isolated hole and
    # delivery immediately resumes in the same complete, unique clock range.
    raw=np.asarray(stamps,dtype=np.int64)
    t=np.sort(raw)
    delta=np.diff(raw)
    require(len(t)>=2 and np.all(np.diff(t)>0),'duplicate or reset Gazebo contact clock')
    large=np.flatnonzero(delta <= -20_000_000)
    if len(large):
        require(np.all(np.diff(t)==1_000_000),'incomplete Gazebo clock around inversion')
    for i in large:
        require(raw[i]<begin and i+2<len(raw) and raw[i+2]==raw[i]+1_000_000
                and raw[i+1]>raw[0] and raw[:i+1].max()==raw[i]
                and raw[i+1]+1_000_000 in raw[:i],
                'Gazebo contact clock discontinuity')
    events.sort(key=lambda event:event['stamp_s'])
    inside = (begin <= t) & (t <= end)
    require(inside.sum() >= 2, 'insufficient Gazebo contact samples')
    lo = max(0, np.searchsorted(t, begin, side='right') - 1)
    hi = np.searchsorted(t, end, side='left') + 1
    require(np.all(np.diff(t[lo:hi])==1_000_000),'missing Gazebo command contact packet')
    return dict(arrival_inversions=int((delta<0).sum()),
                maximum_backstep_s=max(0,-int(delta.min()))/1e9,
                precommand_large_inversions=int((delta<=-20_000_000).sum()),
                message_count=int(inside.sum()), covered_command_interval=bool(t[0] <= begin and end <= t[-1]),
                maximum_message_gap_s=int(np.diff(t[lo:hi]).max()) / 1e9,
                iris_contact_count=len(events), events=events, raw=str(path))


def obstacle_metrics(spec, samples, vehicle):
    """Sphere vs measured oriented box, in world coordinates."""
    half = np.asarray(spec['size'], dtype=float) / 2
    require(half.shape == (3,) and np.all(half > 0) and np.isfinite(half).all(), 'bad extent')
    states = np.asarray(samples, dtype=float)
    require(np.isfinite(states).all() and len(states) == len(vehicle), 'bad obstacle poses')
    centers, v, quat = states[:, :3], states[:, 3:6], states[:, 6:]
    require(np.allclose(np.linalg.norm(quat, axis=1), 1., rtol=0, atol=1e-5), 'bad box rotation')
    local = Rotation.from_quat(quat).inv().apply(vehicle - centers)
    clearance = np.linalg.norm(np.maximum(abs(local) - half, 0), axis=1) - RADIUS
    k_cross = int(np.argmin(np.abs(vehicle[:, 0] - centers[:, 0])))
    crossing_snapshot = dict(
        uav_x=float(vehicle[k_cross, 0]), uav_y=float(vehicle[k_cross, 1]), uav_z=float(vehicle[k_cross, 2]),
        obs_x=float(centers[k_cross, 0]), obs_y=float(centers[k_cross, 1]),
        dx=float(abs(vehicle[k_cross, 0] - centers[k_cross, 0])))
    return dict(model=spec['model'], minimum_clearance_m=float(clearance.min()),
                movement_extent_m=np.ptp(centers, axis=0).tolist(),
                maximum_speed_mps=float(np.linalg.norm(v, axis=1).max()), samples=len(states),
                crossing_snapshot=crossing_snapshot)


def analyze(run):
    fp = run.parent / (run.name + '_fingerprint')
    meta = json.loads((fp / 'scenario.json').read_text())
    specs = meta['obstacles']
    open_world = bool(meta.get('open_world', False))
    expected_room = {'floor', 'iris'} if open_world else ROOM
    bodies = {o['model']: [] for o in specs}
    require(len(bodies) == len(specs) and not expected_room.intersection(bodies), 'invalid model IDs')
    unexpected, rows = set(), []
    with rosbag.Bag(str(run / 'scene.bag'), 'r') as bag:
        stamps = [m.header.stamp.to_nsec() for _, m, _ in
                  bag.read_messages(topics=['/mavros/setpoint_raw/local']) if m.type_mask == 2048]
        require(len(stamps) >= 2 and 0 < min(stamps) < max(stamps), 'no MAVROS PVA interval')
        begin, end = min(stamps), max(stamps)
        first = last = None
        for _, msg, stamp in bag.read_messages(topics=['/gazebo/model_states']):
            ns = stamp.to_nsec()
            if first is None:
                first = ns
            last = ns
            if not begin <= ns <= end:
                continue
            names = set(msg.name)
            require(len(names) == len(msg.name) == len(msg.pose) == len(msg.twist), 'bad model array')
            require(expected_room <= names and bodies.keys() <= names, 'missing Gazebo body')
            unexpected.update(names - expected_room - bodies.keys())
            i = msg.name.index('iris')
            rows.append((stamp.to_sec(), *xyz(msg.pose[i].position), *xyz(msg.twist[i].linear)))
            for model, samples in bodies.items():
                j = msg.name.index(model)
                pose = msg.pose[j]
                q = pose.orientation
                samples.append((*xyz(pose.position), *xyz(msg.twist[j].linear), *xyz(q), q.w))
        # Allow up to 20 ms shutdown flush tail between the final 50 Hz MAVROS setpoint
        # and the last /gazebo/model_states receipt; contacts still cover full [begin, end].
        require(first is not None and first <= begin < end and last >= end - 20_000_000,
                'incomplete model-state window')
    data = np.asarray(rows, dtype=float)
    require(len(data) >= 2 and np.isfinite(data).all(), 'insufficient Gazebo evidence')
    p, v = data[:, 1:4], data[:, 4:7]
    dt = np.diff(data[:, 0])
    increasing = dt > 0
    require(increasing.any() and np.all(dt >= 0), 'invalid receipt timestamps')
    # ModelStates has no header. Multiple receipts share one simulated clock tick.
    acc = np.diff(v, axis=0)[increasing] / dt[increasing, None]
    room = (p[:, 2].min() - RADIUS) if open_world else (min(6 - abs(p[:, 0]).max(), 5 - abs(p[:, 1]).max(), p[:, 2].min()) - RADIUS)
    metrics = [obstacle_metrics(o, bodies[o['model']], p) for o in specs]
    minimum = float(min([room] + [entry['minimum_clearance_m'] for entry in metrics]))
    physics = contacts(fp / 'gazebo_contacts_valid.log.gz', begin, end)
    return dict(scope='Actual MAVROS PVA output interval only', begin_s=begin/1e9, end_s=end/1e9,
                body_enclosing_sphere_m=RADIUS, open_world=open_world,
                uav_z_min=float(p[:, 2].min()), uav_z_max=float(p[:, 2].max()),
                uav_abs_y_max=float(np.abs(p[:, 1]).max()),
                room_inner_x=None if open_world else [-6, 6], room_inner_y=None if open_world else [-5, 5], floor_z=0,
                obstacles=metrics, unexpected_models=sorted(unexpected), sample_count=len(rows),
                max_sample_gap_s=float(dt.max()), minimum_sample_clearance_m=minimum,
                axis_speed_mps=abs(v).max(axis=0).tolist(),
                axis_acceleration_mps2=abs(acc).max(axis=0).tolist(),
                maximum_axis_speed_mps=float(abs(v).max()),
                maximum_axis_acceleration_from_velocity_mps2=float(abs(acc).max()),
                acceleration_positive_dt_pairs=int(increasing.sum()),
                acceleration_duplicate_receipt_times=int((~increasing).sum()),
                discrete_geometric_clear=minimum > 0 and not unexpected,
                contact_sensor='Gazebo physics contacts', gazebo_contacts=physics,
                continuous_collision_proof='Discrete model poses plus contact records only. No continuous proof.')


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    parser.add_argument('--stdout-only', action='store_true', help='read-only regression on archived runs')
    args = parser.parse_args()
    result = json.dumps(analyze(args.run), indent=2, allow_nan=False)
    if not args.stdout_only:
        with (args.run / 'truth_geometry.json').open('x') as out:
            out.write(result + '\n')
    print(result)
