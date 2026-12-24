"""Measured-start EGO requests avoiding recorded obstacles, with shadow time scaling."""
import math
import time
import numpy as np

from dynamic_obstacle_sim.collision_monitor import Spline
from dynamic_obstacle_sim.candidate_refiner import basis, derivative_matrix, span_matrices

class SourceValidationError(ValueError):
    def __init__(self,reason,details):
        super().__init__(reason)
        self.details=details

def source_clock_state(start,now):
    if not np.isfinite([start,now]).all():return 'invalid_source_clock'
    age=now-start
    if -0.02-1e-9<=age<-1e-9:return 'wait'
    if age<-1e-9:return 'source_from_future'
    if age>1.:return 'raw_ego_source_not_fresh'
    return 'ready'


def channel_details(grid, start, goal):
    """Diagnostic counts along the requested direction; never used as a clearance certificate."""
    start,goal = np.asarray(start,dtype=float),np.asarray(goal,dtype=float)
    distance = float(np.linalg.norm(goal-start))
    if not np.isfinite(distance) or distance < 1e-9: return {}
    samples = []
    for length in sorted(set([0.,min(.25,distance),min(.5,distance),min(1.,distance),distance])):
        point = start+(goal-start)*(length/distance)
        try: counts = grid.body_counts(point)
        except ValueError: counts = dict(outside=True)
        samples.append(dict(distance_m=length,position=point.tolist(),**counts))
    return dict(map_id=grid.map_id,map_revision=grid.revision,map_stamp=grid.stamp,
                body_extent_m=grid.body_extent,requested_goal=goal.tolist(),channel_samples=samples)


def observed_goal(grid, start, goal):
    """Validate the start and forward the unmodified user goal to EGO."""
    start, goal = np.asarray(start, dtype=float), np.asarray(goal, dtype=float)
    if start.shape != (3,) or goal.shape != (3,) or not np.isfinite([start, goal]).all():
        raise ValueError('invalid_goal_or_odometry')
    if not grid.free_box(*grid.indices(start[None, :])):
        raise ValueError('start_body_intersects_occupied_or_boundary')
    distance = float(np.linalg.norm(goal-start))
    if distance < .01:
        raise ValueError('goal_reached_within_1cm')
    # Let EGO find the static route to the actual user goal; never insert a stop.
    return goal.copy()


def prepare_source(spline, grid, now, position, velocity, max_speed, max_acc, goal=None, max_acc_z=None):
    """Keep the EGO curve, stretch its clock, then independently prove its whole static hull."""
    values = np.r_[now, position, velocity, max_speed, max_acc]
    if not np.isfinite(values).all() or min(max_speed, max_acc) <= 0 or spline.p != 3:
        raise ValueError('invalid_source_configuration')
    error = grid.freshness(now, 1.)
    if error: raise ValueError(error)
    state=source_clock_state(spline.start,now)
    if state!='ready':
        raise SourceValidationError('source_clock_wait' if state=='wait' else state,
            dict(check_time=now,source_start=spline.start,source_age=now-spline.start))
    if np.max(np.abs(velocity)) > max_speed+1e-5:
        raise ValueError('source_measured_axis_speed_exceeds_limit')
    if np.linalg.norm(spline.evaluate(spline.start)-position) > .05+np.linalg.norm(velocity)*max(0.,now-spline.start):
        raise ValueError('source_start_differs_from_measured_position')
    if goal is not None:
        goal = np.asarray(goal,dtype=float)
        if goal.shape != (3,) or not np.isfinite(goal).all():
            raise ValueError('invalid_source_goal')
        end_velocity = basis(spline)(spline.u[len(spline.points)], 1)@spline.points
        if np.linalg.norm(spline.evaluate(spline.end)-goal) > .05 and np.linalg.norm(end_velocity) < 1e-7:
            raise ValueError('source_stops_before_requested_goal')
    began=time.perf_counter()
    good, reason = grid.verify(span_matrices(spline), spline.points)
    verify_ms=(time.perf_counter()-began)*1000
    if not good: raise SourceValidationError('source_'+reason,
        dict(source_static_verify_ms=verify_ms,static_conflict=grid.last_verify_detail))
    v = float(np.abs(derivative_matrix(spline, 1)@spline.points).max())
    a = float(np.abs(derivative_matrix(spline, 2)@spline.points).max())
    scale = max(1., v/max_speed, math.sqrt(a/max_acc))*1.001
    if max_acc_z is not None:
        az = np.abs(derivative_matrix(spline, 2) @ spline.points[:,2]).max()
        j = np.abs(derivative_matrix(spline, 3) @ spline.points).max()
        scale = max(scale, 1.001 * max(math.sqrt(az/max_acc_z), (j/6.)**(1/3)))
    knots = (spline.u-spline.u[3])*scale
    out = Spline(3, knots, spline.points.copy(), now+.30, spline.traj_id)
    # This is a reference only; rolling optimization imposes the measured execution boundary.
    speed = float(np.abs(derivative_matrix(out, 1)@out.points).max())
    accel = float(np.abs(derivative_matrix(out, 2)@out.points).max())
    if speed > max_speed+1e-9 or accel > max_acc+1e-9:
        raise ValueError('retimed_source_dynamics_failed')
    return out, dict(source_static_verify_ms=verify_ms,time_scale=scale, speed_bound=speed, acceleration_bound=accel,
                     raw_speed_bound=v, raw_acceleration_bound=a,
                     start_error_m=float(np.linalg.norm(out.evaluate(out.start)-position)),
                     static_verified=True, execution_authorized=False)


class SourceSession:
    """Invalidates pending requests on episode, sample, map, goal or clock changes."""
    def __init__(self):
        self.session = self.index = self.map_id = None
        self.last_now = None
        self.request_stamp = None
        self.request_id = None
        self.next_request = 0.
        self.blocked_reason = None

    def invalidate(self):
        self.request_stamp = None
        self.request_id = None
        self.next_request = 0.
        self.blocked_reason = None

    def defer(self, reason, now):
        self.blocked_reason = reason
        self.next_request = now+1.

    def prediction_recovered(self, now):
        if self.blocked_reason == 'waiting_for_fresh_valid_prediction':
            self.next_request = min(self.next_request, now)
            self.blocked_reason = None
            return True
        return False

    def observe(self, session, index, map_id, now):
        changed = (self.session != session or self.map_id != map_id or
                   (self.index is not None and index < self.index) or
                   (self.last_now is not None and now < self.last_now))
        if changed: self.invalidate()
        self.session, self.index, self.map_id, self.last_now = session, index, map_id, now
        return changed

    def request(self, now, request_id=None):
        self.blocked_reason = None
        self.request_stamp, self.next_request = now, now+2.
        self.request_id = request_id

    def accepts(self, start, request_id=None):
        return (self.request_stamp is not None and start >= self.request_stamp
                and request_id == self.request_id)
