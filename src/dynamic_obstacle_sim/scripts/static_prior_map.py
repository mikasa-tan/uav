#!/usr/bin/env python3
"""Read Gazebo collision geometry; publish a bounded, explicitly labelled shadow map."""
import copy
import json
import subprocess
import threading
import time
from concurrent.futures import Future
from pathlib import Path

import numpy as np
import rospy
import tf2_ros
from dynamic_obstacle_sim.truth_input import TruthGuard
from gazebo_msgs.msg import ModelStates
from gazebo_msgs.srv import GetWorldProperties, GetModelProperties, GetModelState, GetLinkState
from std_msgs.msg import String
from plan_env.msg import VoxelMap
from dynamic_obstacle_sim.msg import DynamicObstacleArray
from dynamic_obstacle_sim.static_prior import (
    REASON, transform, model_geometry, check_scene, prior_identity, rasterize, fuse)


def pose_matrix(p):
    return transform([p.position.x,p.position.y,p.position.z],
                     [p.orientation.x,p.orientation.y,p.orientation.z,p.orientation.w])


class Node:
    audit_future = None
    audit_epoch = 0

    def __init__(self):
        self.raw = self.states = self.observations = None
        self.models = None
        self.cache_key = self.tf_signature = None
        self.audit_wall = 0.
        self.last_clock = None
        self.output_id = ''
        self.ns = '/ego_shadow/dynamic_candidate_refiner'
        self.frame = rospy.get_param('~planning_frame', 'map')
        mode = rospy.get_param('~geometry_source', 'mavros')
        if mode not in ('mavros','gazebo_truth') or (mode == 'gazebo_truth' and self.frame != 'sim_world'):
            raise ValueError('invalid_geometry_source_or_frame')
        self.truth_guard = TruthGuard() if mode == 'gazebo_truth' else None
        self.world = rospy.get_param('~gazebo_world', '')
        self.robot = rospy.get_param('~robot_model', 'iris')
        self.mobile = [self.robot]+list(rospy.get_param('~dynamic_models', ['room_obstacle_0']))
        if len(set(self.mobile)) != len(self.mobile): raise ValueError('duplicate_mobile_model')
        self.bounds = rospy.get_param('~bounds_world', [[-1.,-2.5,.15],[4.,2.5,2.3]])
        self.padding = float(rospy.get_param('~geometry_padding', .05))
        self.audit_path = Path(rospy.get_param('~audit_output', '~/step6_static_prior_audit.json')).expanduser()
        self.pub = rospy.Publisher('/ego_shadow/prior_voxel_snapshot', VoxelMap, queue_size=1)
        self.status = rospy.Publisher('~status', String, queue_size=1, latch=True)
        self.buf = tf2_ros.Buffer(); self.listener = tf2_ros.TransformListener(self.buf)
        self.world_srv = rospy.ServiceProxy('/gazebo/get_world_properties', GetWorldProperties)
        self.properties = rospy.ServiceProxy('/gazebo/get_model_properties', GetModelProperties)
        self.model_srv = rospy.ServiceProxy('/gazebo/get_model_state', GetModelState)
        self.link_srv = rospy.ServiceProxy('/gazebo/get_link_state', GetLinkState)
        rospy.Subscriber('/ego_shadow/voxel_snapshot', VoxelMap, self.raw_cb, queue_size=1, buff_size=4000000)
        rospy.Subscriber('/gazebo/model_states', ModelStates, self.states_cb, queue_size=1)
        rospy.Subscriber(rospy.get_param('~observation_topic', '/dynamic_obstacles/map'), DynamicObstacleArray, self.obs_cb, queue_size=1)
        if self.truth_guard is not None:
            rospy.Subscriber('/ego_truth/status', String, self.truth_cb, queue_size=1)

    def truth_cb(self, msg): self.truth_guard.update(msg.data, time.monotonic())
    def raw_cb(self, msg): self.raw = (msg, time.monotonic())
    def states_cb(self, msg): self.states = (msg, time.monotonic())
    def obs_cb(self, msg): self.observations = (msg, time.monotonic())

    def report(self, ready, reason, **details):
        self.status.publish(json.dumps(dict(ready=ready, reason=reason, evidence_mode=REASON,
            execution_authorized=False, **details), allow_nan=False))

    def invalid(self, raw, reason):
        if raw is not None:
            out = copy.copy(raw); out.valid = False; out.cells = []
            out.map_id = self.output_id or raw.map_id
            out.reason = reason; out.generated_at = rospy.Time.now()
            self.pub.publish(out)
        self.report(False, reason)

    def current_states(self):
        if self.states is None or time.monotonic()-self.states[1] > .5:
            raise ValueError('gazebo_model_states_stale')
        msg = self.states[0]
        if len(msg.name) != len(msg.pose) or len(set(msg.name)) != len(msg.name):
            raise ValueError('invalid_model_inventory')
        if self.robot not in msg.name: raise ValueError('robot_model_missing')
        return {name: pose_matrix(pose) for name,pose in zip(msg.name,msg.pose)}

    def check_dynamic_coverage(self, states, now):
        required = set(states).intersection(self.mobile)-{self.robot}
        if not required: return
        if self.observations is None or time.monotonic()-self.observations[1] > .5:
            raise ValueError('excluded_dynamic_models_have_no_fresh_observations')
        msg = self.observations[0]
        if msg.header.frame_id != self.frame or not 0 <= now-msg.header.stamp.to_sec() <= .3:
            raise ValueError('dynamic_observations_wrong_frame_or_stale')
        if not required.issubset({o.model_name for o in msg.obstacles}):
            raise ValueError('excluded_dynamic_model_not_tracked')

    def audit(self):
        world = self.world_srv()
        if not world.success or not 1 <= len(world.model_names) <= 40:
            raise ValueError('gazebo_world_inventory_failed')
        models, texts = [], {}
        for name in sorted(set(world.model_names)-set(self.mobile)):
            properties = self.properties(name)
            if not properties.success or not properties.is_static:
                raise ValueError('untracked_nonstatic_model:'+name)
            rospy.loginfo('Checking live collision geometry: %s', name)
            # shortcut: automatic selection assumes one Gazebo world; set gazebo_world for multi-world runs.
            command = ['gz','model','--model-name',name,'--info']
            if self.world: command += ['--world-name',self.world]
            result = subprocess.run(command,
                                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=8, check=True)
            texts[name] = result.stdout
            model = model_geometry(result.stdout, name)
            if len(properties.body_names) != 1 or len(properties.geom_names) != len(model['boxes']):
                raise ValueError('gazebo_collision_inventory_disagrees:'+name)
            model_state = self.model_srv(name, 'world')
            link_state = self.link_srv(model['link_name'], 'world')
            if (not model_state.success or not link_state.success or
                    not np.allclose(pose_matrix(model_state.pose), model['world_from_model'], atol=1e-4, rtol=0) or
                    not np.allclose(pose_matrix(link_state.link_state.pose), model['world_from_link'], atol=1e-4, rtol=0)):
                raise ValueError('gazebo_transport_ros_geometry_disagrees:'+name)
            models.append(model)
        if not models: raise ValueError('no_static_collisions_verified')
        check_scene(models, self.current_states(), self.mobile)
        self.audit_path.write_text(json.dumps(dict(models=models, gazebo_model_info=texts,
            bounds_world=self.bounds, geometry_padding=self.padding, excluded_mobile_models=self.mobile,
            gazebo_world_selection=self.world or 'first_world_on_gazebo_master',
            stamp=rospy.Time.now().to_sec(), scope='Live Gazebo static box geometry; shadow experiment only'),
            indent=2, allow_nan=False), encoding='utf-8')
        return models

    def refresh_audit(self):
        """Only the tick thread commits geometry; slow queries never stop map publication."""
        if self.audit_future is not None:
            epoch, future = self.audit_future
            if future.done():
                self.audit_future = None
                if epoch == self.audit_epoch:
                    try:
                        models = future.result()
                        check_scene(models, self.current_states(), self.mobile)
                    except Exception:
                        self.models = None
                        raise
                    self.models, self.audit_wall = models, time.monotonic()
                    # The identity key changes only if the geometry actually changed.
        if self.audit_future is None and (self.models is None or time.monotonic()-self.audit_wall >= 30.):
            future = Future()
            self.audit_future = (self.audit_epoch, future)
            def work():
                try: future.set_result(self.audit())
                except Exception as error: future.set_exception(error)
            threading.Thread(target=work, name='static_geometry_audit', daemon=True).start()
        if self.models is None:
            raise ValueError('checking_live_static_geometry')
        # shortcut: size-only edits are detected by the 30 s audit; model poses/inventory every tick.
        if time.monotonic()-self.audit_wall > 45.:
            raise ValueError('static_geometry_audit_overdue')

    def tick(self):
        raw = self.raw[0] if self.raw else None
        try:
            now = rospy.Time.now().to_sec()
            if self.last_clock is not None and now < self.last_clock:
                self.models = None; self.tf_signature = None
                self.audit_epoch += 1
                rospy.set_param(self.ns+'/alignment_confirmed', False)
            self.last_clock = now
            if (raw is None or not raw.valid or raw.header.frame_id != self.frame or raw.revision <= 0 or
                    time.monotonic()-self.raw[1] > .5 or not 0 <= now-raw.header.stamp.to_sec() <= .5):
                raise ValueError('raw_depth_map_invalid_or_stale')
            if self.truth_guard is not None:
                error = self.truth_guard.error(now, time.monotonic(), raw.header.stamp.to_sec())
                if error: raise ValueError(error)
                matrix = np.eye(4)  # sim_world is defined to coincide with Gazebo world.
            else:
                if (not rospy.get_param(self.ns+'/alignment_confirmed', False) or
                        rospy.get_param(self.ns+'/alignment_map_id', '') != raw.map_id):
                    raise ValueError('waiting_for_current_raw_map_geometry_confirmation')
                tf = self.buf.lookup_transform(self.frame,'world',raw.header.stamp,rospy.Duration(.05)).transform
                matrix = transform([tf.translation.x,tf.translation.y,tf.translation.z],
                                   [tf.rotation.x,tf.rotation.y,tf.rotation.z,tf.rotation.w])
            if self.tf_signature is not None and not np.allclose(matrix,self.tf_signature,atol=1e-8,rtol=0):
                rospy.set_param(self.ns+'/alignment_confirmed', False)
                self.tf_signature = None
                raise ValueError('alignment_changed_requires_geometry_recheck')
            self.tf_signature = matrix
            states = self.current_states()
            self.check_dynamic_coverage(states, now)
            if self.models is not None:
                check_scene(self.models, states, self.mobile)
            self.refresh_audit()
            check_scene(self.models, states, self.mobile)
            identity = prior_identity(raw.map_id, self.models, matrix, self.bounds, self.padding)
            key = (identity, tuple(raw.origin), tuple(raw.shape), raw.resolution)
            if key != self.cache_key:
                self.inside, self.occupied = rasterize(raw.origin,raw.shape,raw.resolution,
                    self.models,matrix,self.bounds,self.padding)
                self.cache_key = key
            cells = fuse(raw.cells,self.inside,self.occupied)
            # Retain acquisition time and raw revision; prior fusion must not refresh stale depth.
            if rospy.Time.now().to_sec()-raw.header.stamp.to_sec() > .5:
                raise ValueError('raw_map_stale_after_prior_fusion')
            check_scene(self.models, self.current_states(), self.mobile)
            if self.truth_guard is not None:
                error = self.truth_guard.error(rospy.Time.now().to_sec(), time.monotonic(), raw.header.stamp.to_sec())
                if error: raise ValueError(error)
            out = copy.copy(raw); out.map_id = identity; out.reason = REASON
            out.cells = cells.tolist(); out.generated_at = rospy.Time.now()
            self.output_id = identity
            self.pub.publish(out)
            self.report(True, 'bounded_prior_ready', map_id=identity, raw_map_id=raw.map_id,
                audit_pending=self.audit_future is not None,audit_age_s=time.monotonic()-self.audit_wall,
                revision=raw.revision, model_count=len(self.models),
                collision_count=sum(len(m['boxes']) for m in self.models),
                bounds_world=self.bounds, prior_free_cells=int(np.sum(cells==0)),
                occupied_cells=int(np.sum(cells==100)), unknown_cells=int(np.sum(cells==-1)))
        except (ValueError, TypeError, KeyError, SyntaxError, OverflowError, OSError, subprocess.SubprocessError,
                rospy.ROSException, rospy.ServiceException, tf2_ros.TransformException) as error:
            self.invalid(raw, str(error))
            if str(error).startswith(('gazebo_model_inventory_changed','static_model_moved')):
                self.models = None
                self.audit_epoch += 1


if __name__ == '__main__':
    rospy.init_node('static_prior_map')
    node = Node()
    # Wall sleep keeps stale-input invalidation alive when Gazebo pauses.
    while not rospy.is_shutdown():
        node.tick()
        time.sleep(.2)
