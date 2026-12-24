"""Bounded Gazebo box-collision prior for shadow experiments, not sensor evidence."""
import ast
import hashlib
import json
import re

import numpy as np
from scipy.spatial.transform import Rotation

TAG = '|gazebo_static_prior:'
REASON = 'bounded_gazebo_static_prior_and_depth'


def parse_info(text):
    """Parse the brace/scalar subset emitted by Gazebo Model.DebugString()."""
    if not text or len(text) > 2000000:
        raise ValueError('gazebo_info_empty_or_oversized')
    pattern = re.compile(r'\s*("(?:\\.|[^"\\])*"|[{}:]|[^\s{}:"]+)')
    tokens, end = [], 0
    while end < len(text) and text[end:].strip():
        match = pattern.match(text, end)
        if not match: raise ValueError('gazebo_info_unrecognized_text')
        tokens.append(match.group(1)); end = match.end()
    index = 0

    def message(depth=0):
        nonlocal index
        if depth > 30: raise ValueError('gazebo_info_nesting_limit')
        result = {}
        while index < len(tokens) and tokens[index] != '}':
            key = tokens[index]; index += 1
            if not re.fullmatch(r'[a-zA-Z_][a-zA-Z_0-9]*', key) or index >= len(tokens):
                raise ValueError('gazebo_info_invalid_field')
            if tokens[index] == ':': index += 1
            if index >= len(tokens): raise ValueError('gazebo_info_truncated')
            value = tokens[index]; index += 1
            if value == '{':
                value = message(depth+1)
                if index >= len(tokens) or tokens[index] != '}': raise ValueError('gazebo_info_unclosed_message')
                index += 1
            elif value.startswith('"'):
                value = ast.literal_eval(value)
            elif value in ('}', ':'):
                raise ValueError('gazebo_info_invalid_scalar')
            result.setdefault(key, []).append(value)
        return result

    result = message()
    if index != len(tokens): raise ValueError('gazebo_info_trailing_text')
    return result


def one(msg, key):
    values = msg.get(key, [])
    if len(values) != 1: raise ValueError('gazebo_info_missing_or_duplicate:'+key)
    return values[0]


def transform(position, quaternion):
    p, q = np.asarray(position, float), np.asarray(quaternion, float)
    if (p.shape != (3,) or q.shape != (4,) or not np.isfinite(np.r_[p,q]).all() or
            abs(np.linalg.norm(q)-1.) > .01):
        raise ValueError('invalid_geometry_pose')
    out = np.eye(4); out[:3,3] = p; out[:3,:3] = Rotation.from_quat(q).as_matrix()
    return out


def info_pose(msg):
    p, q = one(msg, 'position'), one(msg, 'orientation')
    return transform([float(one(p,k)) for k in 'xyz'], [float(one(q,k)) for k in 'xyzw'])


def model_geometry(text, expected_name):
    msg = parse_info(text)
    if one(msg,'name') != expected_name or one(msg,'is_static') != 'true':
        raise ValueError('not_the_expected_static_model:'+expected_name)
    # shortcut: this room has rigid box links; reject nested/articulated/other shapes until needed.
    if msg.get('model') or msg.get('joint') or len(msg.get('link', [])) != 1:
        raise ValueError('require_single_rigid_link:'+expected_name)
    world_model = info_pose(one(msg,'pose'))
    link = one(msg,'link'); link_name = one(link,'name')
    world_link = world_model@info_pose(one(link,'pose'))
    boxes = []
    for collision in link.get('collision', []):
        geometry = one(collision,'geometry')
        if one(geometry,'type') != 'BOX': raise ValueError('unsupported_collision_geometry:'+expected_name)
        size_msg = one(one(geometry,'box'),'size')
        size = np.array([float(one(size_msg,k)) for k in 'xyz'])
        if not np.isfinite(size).all() or np.any(size <= 0) or np.any(size > 1000):
            raise ValueError('invalid_collision_size')
        # Shape.FillMsg supplies current dimensions, including Gazebo scaling; do not scale twice.
        boxes.append(dict(name=one(collision,'name'), size=size.tolist(),
                          world_from_box=(world_link@info_pose(one(collision,'pose'))).tolist()))
    if not boxes: raise ValueError('static_model_has_no_collision:'+expected_name)
    return dict(name=expected_name, id=int(one(msg,'id')), world_from_model=world_model.tolist(),
                link_name=link_name, world_from_link=world_link.tolist(), boxes=boxes)


def check_scene(models, states, mobile_names):
    if set(states)-set(mobile_names) != {m['name'] for m in models}:
        raise ValueError('gazebo_model_inventory_changed')
    for model in models:
        if not np.allclose(states[model['name']], model['world_from_model'], atol=1e-4, rtol=0):
            raise ValueError('static_model_moved:'+model['name'])


def prior_identity(raw_id, models, map_from_world, bounds, padding):
    if not raw_id or TAG in raw_id: raise ValueError('require_raw_depth_map_id')
    data = dict(models=models, map_from_world=np.asarray(map_from_world).round(9).tolist(),
                bounds=np.asarray(bounds).tolist(), padding=padding)
    digest = hashlib.sha256(json.dumps(data, sort_keys=True, allow_nan=False).encode()).hexdigest()
    return raw_id+TAG+digest


def alignment_map_id(map_id, reason):
    if TAG not in map_id:
        if reason == REASON: raise ValueError('prior_map_missing_provenance')
        return map_id
    raw, digest = map_id.rsplit(TAG, 1)
    if not raw or TAG in raw or reason != REASON or not re.fullmatch('[0-9a-f]{64}', digest):
        raise ValueError('invalid_prior_map_provenance')
    return raw


def rasterize(origin, shape, resolution, models, map_from_world, bounds, padding):
    """Full-voxel ROI containment and conservative map-axis bounds of actual collision boxes."""
    origin, shape = np.asarray(origin, float), np.asarray(shape, int)
    tf, bounds = np.asarray(map_from_world, float), np.asarray(bounds, float)
    if (origin.shape != (3,) or shape.shape != (3,) or np.any(shape <= 0) or
            np.prod(shape) > 2000000 or not np.isfinite(resolution) or resolution < .01 or
            bounds.shape != (2,3) or not np.isfinite(bounds).all() or np.any(bounds[1] <= bounds[0]) or
            tf.shape != (4,4) or not np.isfinite(tf).all() or not np.isfinite(origin).all() or
            not np.allclose(tf[3], [0,0,0,1]) or
            not np.allclose(tf[:3,:3].T@tf[:3,:3], np.eye(3), atol=1e-6) or
            abs(np.linalg.det(tf[:3,:3])-1) > 1e-6 or not 0 <= padding <= .5):
        raise ValueError('invalid_prior_raster_configuration')
    centers = origin+(np.indices(tuple(shape)).reshape(3,-1).T+.5)*resolution
    world_centers = (centers-tf[:3,3])@tf[:3,:3]
    world_half = np.abs(tf[:3,:3].T)@np.full(3,resolution/2)
    inside = np.all(world_centers-world_half >= bounds[0]+1e-6, axis=1) & np.all(
        world_centers+world_half <= bounds[1]-1e-6, axis=1)
    occupied = np.zeros(len(centers), bool)
    for model in models:
        for box in model['boxes']:
            pose = tf@np.asarray(box['world_from_box'])
            half = np.abs(pose[:3,:3])@(np.asarray(box['size'])/2)+padding+resolution/2+1e-6
            occupied |= np.all(np.abs(centers-pose[:3,3]) <= half, axis=1)
    return inside, occupied


def fuse(cells, inside, occupied):
    raw = np.asarray(cells)
    if raw.ndim != 1 or raw.shape != inside.shape or raw.shape != occupied.shape or not np.isin(raw,[-1,0,100]).all():
        raise ValueError('invalid_raw_map_cells')
    out = np.full(raw.shape, -1, np.int8)
    out[inside] = 0
    out[inside & (occupied | (raw == 100))] = 100
    return out
