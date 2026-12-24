#!/usr/bin/env python3
"""Check live TF/body/depth geometry using three faces of a temporary cube, then bind the map epoch."""
import argparse
import json
import math
import sys
import threading
import time
import uuid
from collections import deque
from pathlib import Path

import numpy as np
import rospy
import message_filters
import tf2_ros
from tf.transformations import quaternion_from_matrix
from gazebo_msgs.srv import GetLinkState, GetModelState, SpawnModel, DeleteModel
from geometry_msgs.msg import Pose, PoseStamped
from sensor_msgs.msg import Image, CameraInfo
from gazebo_msgs.msg import LinkStates
from plan_env.msg import VoxelMap
from dynamic_obstacle_sim.collision_monitor import xyz
from dynamic_obstacle_sim.geometry_check import (evaluate_geometry, frame_residuals,
    three_face_rotation, residual_summary, OPTICAL_TO_GAZEBO)
from frame_alignment_probe import rotation as quaternion_rotation


def rotation(q):
    values = np.array([q.x, q.y, q.z, q.w])
    if not np.isfinite(values).all() or abs(np.linalg.norm(values)-1) > .01:
        raise ValueError('invalid_quaternion')
    return quaternion_rotation(values/np.linalg.norm(values))


def depth_values(image):
    kind = {'16UC1': 'u2', '32FC1': 'f4'}.get(image.encoding)
    if kind is None or image.width != 640 or image.height != 480:
        raise ValueError('require_640x480_depth')
    dtype = np.dtype(('>' if image.is_bigendian else '<')+kind)
    a = np.ndarray((image.height, image.width), dtype=dtype, buffer=image.data,
                   strides=(image.step, dtype.itemsize))[::2, ::2].astype(float).ravel()
    if image.encoding == '16UC1': a /= 1000.
    a[(a <= .3) | (a > 5.)] = np.nan
    return a


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--spawn-target', action='store_true', required=True,
                        help='Create and remove only this tool\'s uniquely named calibration cube')
    parser.add_argument('--output', default='step6_geometry_check.json')
    args = parser.parse_args(rospy.myargv()[1:])
    rospy.init_node('step6_geometry_check', anonymous=True)
    ns = '/ego_shadow/dynamic_candidate_refiner'
    rospy.set_param(ns+'/alignment_confirmed', False)
    rospy.set_param(ns+'/alignment_map_id', '')
    if not rospy.get_param('/use_sim_time', False): raise ValueError('require_simulation_time')
    for name in ('get_link_state', 'get_model_state', 'spawn_sdf_model', 'delete_model'):
        rospy.wait_for_service('/gazebo/'+name, timeout=8)
    link = rospy.ServiceProxy('/gazebo/get_link_state', GetLinkState)
    model = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
    spawn = rospy.ServiceProxy('/gazebo/spawn_sdf_model', SpawnModel)
    delete = rospy.ServiceProxy('/gazebo/delete_model', DeleteModel)
    body = link('iris::iris::base_link', 'world')
    if not body.success: raise ValueError(body.status_message)
    names = rospy.wait_for_message('/gazebo/link_states', LinkStates, timeout=8).name
    camera_names = [n for n in names if n.startswith('iris::') and n.endswith('D435i::camera_depth_frame')]
    if len(camera_names) != 1: raise ValueError('Cannot identify unique D435i depth link: '+repr(camera_names))
    camera_name = camera_names[0]
    actual_camera = link(camera_name, 'world')
    if not actual_camera.success: raise ValueError(actual_camera.status_message)
    p = np.array(xyz(body.link_state.pose.position)); rb = rotation(body.link_state.pose.orientation)
    if p[2] < 1.: raise ValueError('require_existing_stable_hover_above_world_z_1m')
    yaw = math.atan2(rb[1, 0], rb[0, 0]); c, s = math.cos(yaw), math.sin(yaw)
    rbox = np.array([[c,-s,0.],[s,c,0.],[0.,0.,1.]])
    center = p+rbox@np.array([2., .7, -.55])
    center[2] = max(.60, center[2])
    rbox = three_face_rotation(center, np.array(xyz(actual_camera.link_state.pose.position)))
    pose = Pose(); pose.position.x, pose.position.y, pose.position.z = map(float, center)
    matrix = np.eye(4); matrix[:3,:3] = rbox
    q = quaternion_from_matrix(matrix)
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = map(float, q)
    target = 'step6_geometry_'+uuid.uuid4().hex[:10]
    geometry = '<geometry><box><size>0.6 0.6 0.6</size></box></geometry>'
    sdf = ('<sdf version="1.6"><model name="'+target+'"><static>true</static><link name="body">'
           '<collision name="collision">'+geometry+'</collision><visual name="visual">'+geometry+
           '<material><ambient>0 1 1 1</ambient><diffuse>0 1 1 1</diffuse></material>'
           '</visual></link></model></sdf>')
    frames, poses = deque(maxlen=30), deque(maxlen=200)
    lock = threading.Lock()
    def pair(image, camera):
        with lock: frames.append((image, camera))
    def on_pose(msg):
        with lock: poses.append(msg)
    pose_sub = rospy.Subscriber('/mavros/local_position/pose', PoseStamped, on_pose, queue_size=100)
    images = message_filters.Subscriber('/ego_bridge/depth', Image, queue_size=2, buff_size=8000000)
    cameras = message_filters.Subscriber('/ego_bridge/camera_pose', PoseStamped, queue_size=20)
    sync = message_filters.TimeSynchronizer([images, cameras], 30); sync.registerCallback(pair)
    buf = tf2_ros.Buffer(); listener = tf2_ros.TransformListener(buf)
    fx, fy, cx, cy = [float(rospy.get_param('/ego_shadow/planner/grid_map/'+k)) for k in ('fx','fy','cx','cy')]
    if not np.isfinite([fx,fy,cx,cy]).all() or min(fx, fy) <= 0: raise ValueError('invalid_intrinsics')
    info = rospy.wait_for_message('/camera/depth/camera_info', CameraInfo, timeout=8)
    live_k = np.array([info.K[0],info.K[4],info.K[2],info.K[5]], dtype=float)
    if ((info.width,info.height) != (640,480) or not np.isfinite(live_k).all() or
            not np.allclose(live_k,[fx,fy,cx,cy],atol=.01,rtol=0)):
        raise ValueError('Planner intrinsics differ from depth CameraInfo: '+repr(live_k.tolist()))
    yy, xx = np.mgrid[0:480:2, 0:640:2]
    rays = np.stack(((xx.ravel()-cx)/fx, (yy.ravel()-cy)/fy, np.ones(xx.size)), axis=1)
    errors = [[], [], []]; positions = []; angles = []; count = 0
    reference_errors = [[], [], []]; normal_errors = [[], [], []]
    extrinsic_position = []; extrinsic_angle = []; snapshots = {}
    created = False; last_stamp = -1.; last_tf = None
    first_map = rospy.wait_for_message('/ego_shadow/voxel_snapshot', VoxelMap, timeout=8)
    if not first_map.valid: raise ValueError('map_invalid:'+first_map.reason)
    try:
        response = spawn(target, sdf, '/', pose, 'world')
        if not response.success: raise ValueError(response.status_message)
        created = True
        print('Temporary calibration cube:', target, 'world center:', center.tolist(), flush=True)
        deadline = time.monotonic()+30.
        while count < 30 and time.monotonic() < deadline and not rospy.is_shutdown():
            time.sleep(.2)
            with lock:
                if not frames or not poses: continue
                image, camera = frames[-1]
                stamp = image.header.stamp.to_sec()
                mav = min(poses, key=lambda m: abs(m.header.stamp.to_sec()-stamp))
            now = rospy.Time.now().to_sec()
            if stamp == last_stamp: continue
            if stamp < last_stamp: raise ValueError('clock_reset_during_geometry_check')
            last_stamp = stamp
            if not 0 <= now-stamp <= .1 or abs(mav.header.stamp.to_sec()-stamp) > .04: continue
            if camera.header.frame_id != 'map' or mav.header.frame_id != 'map': raise ValueError('wrong_pose_frame')
            gt = link('iris::iris::base_link', 'world'); cube = model(target, 'world')
            actual_camera = link(camera_name, 'world')
            if not gt.success or not cube.success or not actual_camera.success: raise ValueError('gazebo_pose_query_failed')
            if rospy.Time.now().to_sec()-stamp > .15: continue
            if np.linalg.norm(xyz(gt.link_state.twist.linear)) > .06 or np.linalg.norm(xyz(gt.link_state.twist.angular)) > .04:
                raise ValueError('hold_aircraft_still_during_geometry_check')
            tf = buf.lookup_transform('map', 'world', image.header.stamp, rospy.Duration(.05)).transform
            r, t = rotation(tf.rotation), np.array(xyz(tf.translation))
            signature = np.r_[t, r.ravel()]
            if last_tf is not None and np.max(abs(signature-last_tf)) > 1e-8: raise ValueError('alignment_changed_during_check')
            last_tf = signature
            positions.append(float(np.linalg.norm(r@xyz(gt.link_state.pose.position)+t-xyz(mav.pose.position))))
            delta = rotation(mav.pose.orientation).T@r@rotation(gt.link_state.pose.orientation)
            angles.append(float(np.degrees(np.arccos(np.clip((np.trace(delta)-1)/2, -1, 1)))))
            optical_world = (np.array(xyz(camera.pose.position))-t)@r
            camera_to_world = r.T@rotation(camera.pose.orientation)
            observed = depth_values(image)
            cube_center, cube_r = np.array(xyz(cube.pose.position)), rotation(cube.pose.orientation)
            errors_now, normal_now = frame_residuals(observed, optical_world, rays@camera_to_world.T,
                cube_center, cube_r, np.array([.3]*3))
            camera_gt = actual_camera.link_state.pose
            reference_p = np.array(xyz(camera_gt.position))
            reference_r = rotation(camera_gt.orientation)@OPTICAL_TO_GAZEBO
            ref_now, _ = frame_residuals(observed, reference_p, rays@reference_r.T,
                cube_center, cube_r, np.array([.3]*3))
            body_r, mav_r = rotation(gt.link_state.pose.orientation), rotation(mav.pose.orientation)
            actual_tbc = body_r.T@(reference_p-xyz(gt.link_state.pose.position))
            bridge_tbc = mav_r.T@(np.array(xyz(camera.pose.position))-xyz(mav.pose.position))
            extrinsic_position.append((bridge_tbc-actual_tbc).tolist())
            delta_bc = (body_r.T@reference_r).T@(mav_r.T@rotation(camera.pose.orientation))
            extrinsic_angle.append(float(np.degrees(np.arccos(np.clip((np.trace(delta_bc)-1)/2,-1,1)))))
            for axis in range(3):
                errors[axis].extend(errors_now[axis].tolist())
                normal_errors[axis].extend(normal_now[axis].tolist())
                reference_errors[axis].extend(ref_now[axis].tolist())
            if count in (0,14,29):
                for key, value in dict(depth=observed.astype(np.float32), optical_world=optical_world,
                    camera_to_world=camera_to_world, reference_p=reference_p, reference_r=reference_r,
                    cube_center=cube_center,cube_r=cube_r,stamp=stamp).items():
                    snapshots['frame_'+str(count)+'_'+key] = value
            count += 1
        report = evaluate_geometry(errors, positions, angles, count)
        reference = evaluate_geometry(reference_errors, [0.]*count, [0.]*count, count)
        report.update(version=2, target_layout='diagonal_facing_camera',
            runtime=dict(python=sys.executable,numpy=np.__version__,numpy_file=np.__file__,scipy_required=False),
            reference_depth=dict(passed=reference['passed'],faces=reference['faces'],reason=reference['reason']),
            signed_normal_error_m={str(i):residual_summary(e) for i,e in enumerate(normal_errors)},
            camera_link=camera_name,
            camera_reference_assumption='Supplied SDF depth sensor has identity pose within camera_depth_frame; Gazebo +X view converted to optical +Z',
            extrinsic_translation_error_xyz_m=np.mean(extrinsic_position,axis=0).tolist() if count else None,
            extrinsic_translation_norm_m=residual_summary(np.linalg.norm(extrinsic_position,axis=1)) if count else None,
            extrinsic_rotation_deg=residual_summary(extrinsic_angle))
        if not reference['passed']:
            report.update(passed=False,reason='gazebo_camera_reference_depth_failed')
        current_map = rospy.wait_for_message('/ego_shadow/voxel_snapshot', VoxelMap, timeout=8)
        if (not current_map.valid or current_map.map_id != first_map.map_id or
                not 0 <= rospy.Time.now().to_sec()-current_map.header.stamp.to_sec() <= 1.):
            report.update(passed=False, reason='map_changed_or_stale_during_check')
        report.update(map_id=current_map.map_id, ros_stamp=rospy.Time.now().to_sec(), target=target,
                      map_from_world_matrix=last_tf.tolist() if last_tf is not None else None,
                      intrinsics=dict(fx=fx,fy=fy,cx=cx,cy=cy))
        samples_path = Path(args.output).with_suffix('.npz')
        np.savez_compressed(str(samples_path),rays=rays,**snapshots)
        report['samples_file'] = str(samples_path)
        Path(args.output).write_text(json.dumps(report, indent=2, allow_nan=False), encoding='utf-8')
        print(json.dumps(report, indent=2, allow_nan=False), flush=True)
        if report['passed']:
            rospy.set_param(ns+'/alignment_map_id', current_map.map_id)
            rospy.set_param(ns+'/alignment_confirmed', True)
            print('Current shadow map confirmed. No flight command published.', flush=True)
        else:
            raise ValueError('Geometry check did not pass; confirmation remains false')
    finally:
        if created:
            response = delete(target)
            if not response.success: print('Could not remove own calibration target:', target, response.status_message)
        pose_sub.unregister()


if __name__ == '__main__':
    try: main()
    except Exception as error: raise SystemExit('Geometry check stopped: '+str(error))
