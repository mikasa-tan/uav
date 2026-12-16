"""Offline T2 fixture and static certificate replay. Never imported by the planner."""
from collections import defaultdict
import json
import xml.etree.ElementTree as ET

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from dynamic_obstacle_sim.candidate_refiner import span_matrices
from dynamic_obstacle_sim.collision_monitor import Spline
from dynamic_obstacle_sim.static_free_space import FreeGrid, require_raw_depth

WALL = 'stage_G_static_wall'
PREFIX = '/ego_shadow/dynamic_candidate_refiner/'


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def xyz(p):
    return p.x, p.y, p.z


def fixture(fp, scene):
    wall, = scene['obstacles']
    model, = ET.parse(fp/'scenario.sdf').findall('model')
    size = model.findtext('link/collision/geometry/box/size')
    require(model.get('name') == wall['model'] == WALL and model.findtext('static') == 'true'
            and wall['static'] is True and list(map(float, size.split())) == wall['size'] == [.3,.6,2.]
            and not model.findall('.//pose'), 'unexpected T2 collision geometry')
    tf = yaml.safe_load((fp/'frame_alignment.yaml').read_text())
    require(tf['header']['frame_id'] == 'map' and tf['child_frame_id'] == 'world', 'alignment frames')
    t = tf['transform']
    rotation = Rotation.from_quat([t['rotation'][k] for k in 'xyzw'])
    center = np.array(wall['center_world'], dtype=float)
    mapped = rotation.apply(center) + [t['translation'][k] for k in 'xyz']
    require(center.shape == (3,) and np.allclose(mapped, [1.,0.,1.], atol=1e-6, rtol=0),
            'wall not at T2 conflict point')
    return center


def observe_wall(msg):
    require(msg.name.count(WALL) == msg.name.count('iris') == 1, 'missing or duplicate T2 body')
    pose = msg.pose[msg.name.index(WALL)]
    q = pose.orientation
    require(all(abs(x) <= 1e-6 for x in xyz(q)) and abs(abs(q.w)-1) <= 1e-6, 'rotated wall')
    return xyz(pose.position)


def check_probe(grid):
    # Check inside the known box, not the crop boundary or another object along the route.
    probe = np.linspace([.9,0.,1.2], [1.1,0.,1.2], 4)
    lo, hi = grid.indices(probe)
    require(np.all(lo >= grid.padding) and np.all(hi < grid.shape-grid.padding), 'wall outside crop')
    require(not grid.free_box(lo, hi), 'no blocking voxel at T2 wall')
    ok, reason = grid.verify([(np.eye(4), None)], probe)
    require(not ok and reason == 'static_intersects_occupied_or_boundary'
            and grid.last_verify_detail['layer'] in ('collision_mask', 'occupied'),
            'wall probe not rejected by occupancy')


def replay_maps(bag, permits, curves, params, cycles, *, curve_errors=None):
    require(permits and set(permits) == set(curves), 'trajectory/permit roster')
    require(params['require_static'] is True and params['planning_frame'] == 'map'
            and params['alignment_confirmed'] is True and params['robot_radius'] == .4
            and params['static_margin'] == .1 and params['max_map_age'] == 1., 'static configuration')
    published = [item for item in cycles if item['published']]
    committed = {item['candidate_id']: (item['final_map_id'], item['final_map_revision'])
                 for item in published}
    require(len(published) == len(permits) and set(committed) == set(permits),
            'commit/permit roster')
    needed = defaultdict(list)
    for cid, permit in permits.items():
        require(permit.map_id == params['alignment_map_id'] and permit.header.frame_id == 'map',
                'permit map identity')
        require(committed[cid] == (permit.map_id, permit.map_revision), 'commit/permit map mismatch')
        needed[permit.map_id, permit.map_revision].append(cid)
    ages, seen = [], set()
    for _, msg, _ in bag.read_messages(topics=['/ego_shadow/collision_snapshot']):
        key = (msg.map_id, msg.revision)
        if key not in needed:
            continue
        require(key not in seen, 'ambiguous map revision')
        seen.add(key)
        require_raw_depth(msg)
        grid = FreeGrid(msg, params['robot_radius'], params['static_margin'])
        check_probe(grid)
        for cid in needed[key]:
            p, curve = permits[cid], curves[cid]
            stamp = p.header.stamp.to_sec()
            require(not grid.freshness(stamp, params['max_map_age']), 'stale or future permit map')
            try:
                require(curve.p == 3 and abs(curve.start-p.start_time.to_sec()) <= 1e-8
                        and abs(curve.end-p.end_time.to_sec()) <= 1e-8, 'permit time mismatch')
                ok, reason = grid.verify(span_matrices(curve), curve.points)
                require(ok, reason)
            except ValueError as exc:
                if curve_errors is None:
                    raise
                curve_errors.append(f'candidate {cid} on map {key}: {exc}')
            ages.append(stamp-grid.stamp)
    require(seen == set(needed), 'missing permit map revision')
    return dict(permit_ids=sorted(permits), maps_checked=len(seen), curves_checked=len(ages)-len(curve_errors or []),
                max_map_age_s=max(ages))


def audit_maps(run, bag, cycles):
    config = yaml.safe_load((run/'params_ego_shadow.yaml').read_text())
    params = config['dynamic_candidate_refiner']
    require(config['planner']['grid_map']['external_collision'] is True
            and params['map_topic'] == '/ego_shadow/collision_snapshot', 'collision input configuration')
    permits, curves, errors = {}, {}, []
    for topic, m, _ in bag.read_messages(topics=[PREFIX+'trajectory', PREFIX+'execution_permit']):
        if topic.endswith('/trajectory'):
            require(m.traj_id not in curves, 'duplicate trajectory')
            curves[m.traj_id] = Spline(m.order, m.knots, [xyz(p) for p in m.pos_pts],
                                       m.start_time.to_sec(), m.traj_id)
        elif not m.revoked:
            require(m.candidate_id not in permits, 'duplicate permit')
            permits[m.candidate_id] = m
    return dict(replay_maps(bag, permits, curves, params, cycles, curve_errors=errors),
                curve_errors=errors)


def audit_wall(bag, fp, scene, begin, end):
    center = fixture(fp, scene)
    positions = []
    first = last = observed = None
    for _, m, t in bag.read_messages(topics=['/gazebo/model_states']):
        stamp = t.to_sec()
        if first is None:
            first = stamp
        last = stamp
        wall = observe_wall(m)
        if observed is None:
            # ModelStates rounds the requested pose. Use the measured pose for clearance.
            require(np.allclose(wall, center, atol=1e-5, rtol=0), 'wall pose mismatch')
            observed = wall
        require(wall == observed, 'wall moved')
        if begin <= stamp <= end:
            positions.append(xyz(m.pose[m.name.index('iris')].position))
    require(observed is not None, 'missing T2 model states')
    result = dict(observed_center_world=observed, obstacle=scene['obstacles'][0],
                  sample_count=len(positions), first_truth_s=first, last_truth_s=last,
                  begin_s=float(begin), end_s=float(end))
    if not positions or end <= begin:
        return result
    offsets = np.array(positions)-observed
    half = np.array(scene['obstacles'][0]['size'])/2
    clearance = np.linalg.norm(np.maximum(abs(offsets)-half, 0), axis=1) - .5
    result['minimum_clearance_m'] = float(clearance.min())
    result['clear_crossing'] = bool(offsets[0,0] < -half[0] and offsets[-1,0] > half[0]
                                    and np.any(abs(offsets[:,0]) <= half[0]) and np.all(clearance > 0))
    return result


def audit(run, fp, scene, begin, end, cycles):
    import rosbag
    result = {}
    with rosbag.Bag(str(run/'scene.bag')) as bag:
        for name, check, args in (
                ('wall', audit_wall, (bag, fp, scene, begin, end)),
                ('maps', audit_maps, (run, bag, cycles))):
            try:
                result.update(check(*args))
            except Exception as exc:
                result.setdefault('errors', {})[name] = f'{type(exc).__name__}: {exc}'
    return result
