"""Stamped simulation poses and a fail-closed shadow input gate (no ROS dependency)."""
import json
from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from dynamic_obstacle_sim.geometry_check import OPTICAL_TO_GAZEBO


def rotation(q):
    q = np.asarray(q, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or abs(np.linalg.norm(q)-1.) > .01:
        raise ValueError('invalid_truth_quaternion')
    return Rotation.from_quat(q)


class TruthBuffer:
    def __init__(self, expected_translation, expected_quaternion, max_gap=.025):
        self.expected_p = np.asarray(expected_translation, dtype=float)
        self.expected_r = rotation(expected_quaternion)
        if self.expected_p.shape != (3,) or not np.isfinite(self.expected_p).all() or not 0 < max_gap <= .1:
            raise ValueError('invalid_truth_configuration')
        self.max_gap, self.session = max_gap, None
        self.samples = deque(maxlen=500)
        self.extrinsic_position = self.extrinsic_angle = 0.
        self.failed = None

    def add(self, stamp, session, body_p, body_q, camera_p, camera_q):
        if self.failed: raise ValueError(self.failed)
        if self.session is not None and (session != self.session or (self.samples and stamp < self.samples[-1][0])):
            self.failed = 'truth_session_changed_restart_step6'
            raise ValueError(self.failed)
        p, c = np.asarray(body_p, dtype=float), np.asarray(camera_p, dtype=float)
        if (not isinstance(session, str) or not session or not np.isfinite(stamp) or stamp <= 0 or
                p.shape != (3,) or c.shape != (3,) or not np.isfinite([p,c]).all()):
            raise ValueError('invalid_truth_state')
        rb, rc = rotation(body_q), rotation(camera_q)*Rotation.from_matrix(OPTICAL_TO_GAZEBO)
        self.extrinsic_position = float(np.linalg.norm(rb.inv().apply(c-p)-self.expected_p))
        self.extrinsic_angle = float((self.expected_r.inv()*rb.inv()*rc).magnitude())
        if self.extrinsic_position > .01 or self.extrinsic_angle > np.deg2rad(.5):
            self.failed = 'truth_camera_extrinsics_disagree_with_model'
            raise ValueError(self.failed)
        self.session = session
        if self.samples and stamp == self.samples[-1][0]: return
        self.samples.append((stamp, c, rc.as_quat()))

    def camera(self, stamp):
        if self.failed: raise ValueError(self.failed)
        if not np.isfinite(stamp) or len(self.samples) < 2:
            raise ValueError('waiting_for_truth_bracket')
        if stamp > self.samples[-1][0]: return None
        for a,b in zip(self.samples, list(self.samples)[1:]):
            if a[0] <= stamp <= b[0]:
                gap = b[0]-a[0]
                if gap > self.max_gap: raise ValueError('truth_pose_gap')
                ratio = (stamp-a[0])/gap
                q = Slerp([a[0],b[0]], Rotation.from_quat([a[2],b[2]]))([stamp]).as_quat()[0]
                return (1-ratio)*a[1]+ratio*b[1], q, gap
        raise ValueError('image_older_than_truth_buffer')


class TruthGuard:
    """Reject stale, invalid or changed sessions even if an old map is still published."""
    def __init__(self):
        self.data, self.received, self.session, self.failed = None, 0., None, None

    def update(self, text, wall_time):
        try:
            d = json.loads(text)
            if (not isinstance(d, dict) or d.get('frame') != 'sim_world' or
                    type(d.get('ready')) is not bool or not isinstance(d.get('session'), str)):
                raise ValueError('invalid_truth_status')
            if d['session']:
                if self.session is not None and self.session != d['session']:
                    self.failed = 'truth_session_changed_restart_step6'
                self.session = d['session']
            for key in ('image_stamp', 'input_start'):
                if not isinstance(d.get(key), (float,int)) or not np.isfinite(d[key]):
                    raise ValueError('invalid_truth_status_time')
            self.data, self.received = d, wall_time
        except (ValueError, TypeError):
            self.data = None

    def error(self, now, wall_time, map_stamp=None):
        if self.failed: return self.failed
        d = self.data
        if d is None: return 'waiting_for_truth_input'
        if not d['ready']: return 'truth_input:'+str(d.get('reason', 'invalid'))
        if not d['session'] or not 0 < d['input_start'] <= d['image_stamp']:
            return 'invalid_truth_status_time'
        if not -.02 <= now-d['image_stamp'] <= .3 or not 0 <= wall_time-self.received <= .5:
            return 'truth_input_stale'
        if map_stamp is not None and map_stamp < d['input_start']-1e-9:
            return 'map_predates_truth_input'
        return None
