#!/usr/bin/env python3
"""Replay saved geometry samples; no ROS, TF publication, fitting or threshold changes."""
import argparse
import json
from pathlib import Path
import sys

import numpy as np
from dynamic_obstacle_sim.geometry_check import frame_residuals


def checked_rotation(value):
    value = np.asarray(value, dtype=float)
    if (value.shape != (3,3) or not np.isfinite(value).all() or
            not np.allclose(value.T@value,np.eye(3),atol=1e-6,rtol=0) or
            abs(np.linalg.det(value)-1.) > 1e-6):
        raise ValueError('invalid_saved_rotation')
    return value


def vector(value):
    value = np.asarray(value,dtype=float)
    if value.shape != (3,) or not np.isfinite(value).all():
        raise ValueError('invalid_saved_position')
    return value


def summarize_faces(errors):
    result = {}
    for axis, values in enumerate(errors):
        values = np.asarray(values,float)
        finite = values[np.isfinite(values)]
        result[str(axis)] = dict(pixels=len(values),valid_pixels=len(finite),
            p95_m=float(np.percentile(finite,95)) if len(finite) else None,
            within_8cm_fraction=float(np.sum(finite <= .08)/len(values)) if len(values) else 0.)
    return dict(faces=result, sampled_depth_gate=all(
        face['pixels'] >= 100 and face['within_8cm_fraction'] >= .95 for face in result.values()))


def analyze(data):
    rays = np.asarray(data['rays'],float)
    if (rays.ndim != 2 or rays.shape[1] != 3 or not np.isfinite(rays).all() or
            not np.allclose(rays[:,2],1.,atol=1e-8,rtol=0)):
        raise ValueError('require_saved_axial_optical_rays')
    ids = sorted(int(key.split('_')[1]) for key in data.keys() if key.endswith('_depth'))
    if not ids: raise ValueError('no_saved_depth_frames')
    names = ('original_bridge','reference_position_only','reference_orientation_only','gazebo_reference')
    totals = {name:[[],[],[]] for name in names}
    frames = []
    for index in ids:
        get = lambda key: data['frame_'+str(index)+'_'+key]
        p, actual_p = vector(get('optical_world')), vector(get('reference_p'))
        rotation, actual_r = checked_rotation(get('camera_to_world')), checked_rotation(get('reference_r'))
        cube_p, cube_r = vector(get('cube_center')), checked_rotation(get('cube_r'))
        depth = np.asarray(get('depth'),float)
        stamp = float(get('stamp'))
        if depth.shape != (len(rays),) or not np.isfinite(stamp) or stamp <= 0:
            raise ValueError('invalid_saved_depth_or_stamp')
        # Residual rotates the reference camera's world axes into the inferred camera's world axes.
        delta = rotation@actual_r.T
        rpy = np.degrees([np.arctan2(delta[2,1],delta[2,2]),
                          np.arctan2(-delta[2,0],np.hypot(delta[0,0],delta[1,0])),
                          np.arctan2(delta[1,0],delta[0,0])])
        frame = dict(index=index,stamp=stamp, camera_world_position_error_xyz_m=(p-actual_p).tolist(),
            camera_world_position_error_norm_m=float(np.linalg.norm(p-actual_p)),
            camera_world_rotation_error_rpy_deg=rpy.tolist(),
            camera_world_rotation_error_angle_deg=float(np.degrees(np.arccos(np.clip((np.trace(delta)-1)/2,-1,1)))),
            cases={})
        for name, position, orientation in zip(names,(p,actual_p,p,actual_p),(rotation,rotation,actual_r,actual_r)):
            errors,_ = frame_residuals(depth,position,rays@orientation.T,cube_p,cube_r,np.full(3,.3))
            frame['cases'][name] = summarize_faces(errors)
            for axis in range(3): totals[name][axis].extend(errors[axis].tolist())
        frames.append(frame)
    cases = {name:summarize_faces(errors) for name,errors in totals.items()}
    gate = {name: result['sampled_depth_gate'] for name,result in cases.items()}
    if not gate['gazebo_reference']:
        hint = 'saved_reference_also_fails_check_data_and_visibility'
    elif gate['original_bridge']:
        hint = 'saved_subset_passes_cannot_override_full_live_report'
    elif gate['reference_orientation_only'] and not gate['reference_position_only']:
        hint = 'orientation_replacement_removes_sampled_failure'
    elif gate['reference_position_only'] and not gate['reference_orientation_only']:
        hint = 'position_replacement_removes_sampled_failure'
    else:
        hint = 'position_orientation_and_pixel_selection_effects_need_joint_review'
    return dict(diagnostic_only=True, execution_authorized=False, sampled_frames=len(ids),
        scope='Saved subset only. Reference substitution is a diagnostic, not a fitted transform or independent calibration.',
        diagnostic_hint=hint, sampled_cases=cases, frames=frames,
        rotation_convention='R_inferred_world_from_camera @ R_reference_world_from_camera.T; Rz(yaw) Ry(pitch) Rx(roll)',
        note='A large depth residual can be background selected by a shifted target projection; it is not a direct translation estimate.')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--samples',required=True)
    parser.add_argument('--report',help='Optional original JSON for comparison, never modified')
    parser.add_argument('--output')
    args=parser.parse_args()
    samples=Path(args.samples).expanduser()
    output=Path(args.output).expanduser() if args.output else samples.with_name(samples.stem+'_analysis.json')
    inputs=[samples.resolve()]
    if args.report: inputs.append(Path(args.report).expanduser().resolve())
    if output.resolve() in inputs: raise ValueError('output_must_not_overwrite_input')
    with np.load(str(samples),allow_pickle=False) as data:
        result=analyze(data)
    result['runtime']=dict(python=sys.executable,numpy=np.__version__,numpy_file=np.__file__)
    if args.report:
        report=json.loads(Path(args.report).expanduser().read_text(encoding='utf-8'))
        result['original_live_report']={key:report.get(key) for key in (
            'passed','frames','body_position_max_m','body_rotation_max_deg','map_id','ros_stamp','runtime')}
    output.write_text(json.dumps(result,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(json.dumps({key:value for key,value in result.items() if key != 'frames'},indent=2,allow_nan=False))
    for frame in result['frames']:
        print('Frame',frame['index'],'position error m:',frame['camera_world_position_error_xyz_m'],
              'rotation error RPY deg:',frame['camera_world_rotation_error_rpy_deg'])
    print('Saved:',output)


if __name__=='__main__':
    try: main()
    except Exception as error: raise SystemExit('Saved geometry analysis stopped: '+str(error))
