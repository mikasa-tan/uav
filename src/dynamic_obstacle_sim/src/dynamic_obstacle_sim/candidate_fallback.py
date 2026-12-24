"""Reuse, verified braking and cheap continuation certificates.

The original implementation rebuilt the braking OSQP workspace on every
fallback call.  That work sat on the normal planning thread and was paid even
when the normal candidate succeeded.  This module now keeps:

* a cached braking template / derivative matrices / sparse structure;
* a persistent OSQP workspace (``setup`` once per structure, ``update`` after);
* an explicit certificate binding a curve to the slot, start state, map,
  prediction, planner session and validity window;
* a cheap continuation certificate that re-verifies only the next 0.1 s of an
  already-executing trajectory.

Nothing here is a new avoidance solve, and no certificate is accepted after
its bound inputs change; callers must re-verify the short window they will
actually execute.
"""
from collections import OrderedDict, deque
from types import SimpleNamespace
import threading
import copy
import math
import time

import numpy as np
import osqp
from scipy import sparse

from dynamic_obstacle_sim.collision_monitor import Spline, assess, validate_prediction
from dynamic_obstacle_sim.candidate_refiner import (
    basis, crop, derivative_matrix, restrict, span_matrices)
from dynamic_obstacle_sim.rolling_reference import template
from dynamic_obstacle_sim.prediction_geometry import cover_execution
from dynamic_obstacle_sim.static_free_space import require_scene_coverage


def window_spans(curve, start, end):
    b = basis(curve)
    u_min = float(curve.u[3])
    u_max = float(curve.u[len(curve.points)])
    left = start-curve.start+u_min
    right = end-curve.start+u_min
    if left < u_min - 1e-9 or right > u_max + 1e-9 or right <= left:
        raise ValueError('window_outside_spline_domain')
    left = max(left, u_min)
    right = min(right, u_max)
    if right <= left:
        raise ValueError('window_outside_spline_domain')
    cuts = np.unique(np.r_[left, curve.u[(curve.u>left+1e-8)&(curve.u<right-1e-8)], right])
    return [(np.array([b(a), b(a)+(z-a)/3*b(a, 1),
                       b(z)-(z-a)/3*b(z, 1), b(z)]),
             curve.start+np.linspace(a, z, 4)-u_min)
            for a, z in zip(cuts[:-1], cuts[1:])]


from functools import lru_cache


@lru_cache(maxsize=32)
def _cached_deriv_matrix(knots_tuple, order_p, k):
    c = Spline(order_p, np.asarray(knots_tuple, float), np.zeros((len(knots_tuple) - order_p - 1, 3)), 1.0, -1)
    return derivative_matrix(c, k)


def _axis_bounds(curve, settings):
    kt = tuple(np.asarray(curve.u, float).tolist())
    p = int(getattr(curve, 'p', 3))
    d1 = _cached_deriv_matrix(kt, p, 1)
    d2 = _cached_deriv_matrix(kt, p, 2)
    speed = float(np.abs(d1 @ curve.points).max())
    acceleration = float(np.abs(d2 @ curve.points).max())
    z_limit = getattr(settings, 'max_acc_z', None)
    if z_limit is not None and np.abs(d2 @ curve.points[:,2]).max() > z_limit+1e-5:
        raise ValueError('fallback_axis_limit')
    if speed > settings.max_speed+1e-5 or acceleration > settings.max_acc+1e-5:
        raise ValueError('fallback_axis_limit')
    if getattr(settings,'tracking_mode','off')=='governed':
        d3 = _cached_deriv_matrix(kt, p, 3)
        jerk = float(np.abs(d3 @ curve.points).max())
        if (speed > settings.nominal_speed + 1e-5 or
                acceleration > settings.nominal_acc + 1e-5 or
                jerk > settings.nominal_jerk + 1e-5):
            raise ValueError('fallback_nominal_control_limit')
    return speed, acceleration


def certify(curve, pred, grid, now, settings, state=None, timings=None):
    """Full-curve reuse/brake certificate (historical behaviour)."""
    t0 = time.perf_counter()
    validate_prediction(pred, now, settings.max_age, settings.frame)
    if settings.require_static:
        if grid is None:
            raise ValueError('fallback_no_map')
        error = grid.freshness(now, settings.max_map_age)
        if error:
            raise ValueError(error)
        require_scene_coverage(grid, pred)
        good, reason = grid.verify(span_matrices(curve), curve.points)
        if not good:
            raise ValueError(reason)
    t1 = time.perf_counter()
    if timings is not None: timings['certify_static_ms'] = (t1 - t0) * 1000.
    speed, acceleration = _axis_bounds(curve, settings)
    error = 0.
    if state is not None:
        boundary = np.array([basis(curve)(curve.u[3], i)@curve.points for i in (0, 1, 2)])
        error = float(np.max(np.abs(boundary-state)))
        if error > 1e-5:
            raise ValueError('fallback_boundary_discontinuity')
    t2 = time.perf_counter()
    if timings is not None: timings['certify_kin_ms'] = (t2 - t1) * 1000.
    report = assess(curve, pred, now, settings.radius, True, margin=settings.margin,
                    horizon=curve.end-curve.start, check_start=curve.start, step=.01,
                    max_age=settings.max_age, planning_frame=settings.frame)
    t3 = time.perf_counter()
    if timings is not None: timings['certify_dynamic_ms'] = (t3 - t2) * 1000.
    if report['status'] != 'NOMINAL_CLEAR' or not report['full_window']:
        raise ValueError('fallback_dynamic:'+report['reason'])
    return dict(clearance_lower_bound=report['clearance_lower_bound'], dynamic_report=report,
                speed_bound=speed, acceleration_bound=acceleration, endpoint_error=error,
                static_verified=grid is not None, dynamic_verified=True,
                static_reason='fallback_full_curve_verified')


def certify_segment(curve, pred, grid, now, settings, start, end, state=None, timings=None):
    """Verify exactly the short segment that gets the next permit."""
    t0 = time.perf_counter()
    validate_prediction(pred, now, settings.max_age, settings.frame)
    if end <= start:
        raise ValueError('fallback_empty_execution_window')
    if settings.require_static:
        if grid is None:
            raise ValueError('fallback_no_map')
        error = grid.freshness(now, settings.max_map_age)
        if error:
            raise ValueError(error)
        require_scene_coverage(grid, pred)
        good, reason = grid.verify(window_spans(curve, start, end), curve.points)
        if not good:
            raise ValueError(reason)
    t1 = time.perf_counter()
    if timings is not None: timings['certify_static_ms'] = (t1 - t0) * 1000.
    speed, acceleration = _axis_bounds(curve, settings)
    error = 0.
    if state is not None:
        boundary = np.array([basis(curve)(curve.u[3], i)@curve.points for i in (0, 1, 2)])
        error = float(np.max(np.abs(boundary-state)))
        if error > 1e-5:
            raise ValueError('fallback_boundary_discontinuity')
    t2 = time.perf_counter()
    if timings is not None: timings['certify_kin_ms'] = (t2 - t1) * 1000.
    report = assess(curve, pred, now, settings.radius, True, margin=settings.margin,
                    horizon=end-start, check_start=start, step=.01,
                    max_age=settings.max_age, planning_frame=settings.frame)
    t3 = time.perf_counter()
    if timings is not None: timings['certify_dynamic_ms'] = (t3 - t2) * 1000.
    if report['status'] != 'NOMINAL_CLEAR' or not report['full_window']:
        raise ValueError('fallback_dynamic:'+report['reason'])
    return dict(clearance_lower_bound=report['clearance_lower_bound'], dynamic_report=report,
                speed_bound=speed, acceleration_bound=acceleration, endpoint_error=error,
                static_verified=grid is not None, dynamic_verified=True,
                static_reason='fallback_segment_verified')


# --------------------------------------------------------------------------
# Cached braking template and persistent workspace
# --------------------------------------------------------------------------

def _cached_structure(horizon):
    key = round(float(horizon), 9)
    structure = _structure_cache.get(key)
    if structure is None:
        structure = _build_structure(float(horizon))
        _structure_cache[key] = structure
    return structure


def _build_structure(horizon):
    knots, b, times, design, initial, terminal, inverse = template(horizon)
    n = len(knots)-4
    curve = Spline(3, knots, np.zeros((n, 3)), 1., 0)
    d1, d2 = derivative_matrix(curve, 1), derivative_matrix(curve, 2)
    eq = np.vstack((initial, terminal[1:]))
    a = sparse.csc_matrix(np.vstack((np.kron(eq, np.eye(3)),
                                     np.kron(d1, np.eye(3)),
                                     np.kron(d2, np.eye(3)))))
    h = np.kron(d1.T@d1+.02*d2.T@d2+1e-8*np.eye(n), np.eye(3))
    p = sparse.csc_matrix(np.triu(2*h))
    return dict(knots=knots, n=n, d1=d1, d2=d2, eq=eq, a=a, p=p, horizon=horizon)


_structure_cache = {}


class BrakeGenerator(object):
    """Persistent OSQP workspace for the fixed braking template."""
    max_workspaces = 4

    def __init__(self):
        self.workspaces = OrderedDict()
        self.setups = 0
        self.updates = 0
        self.solves = 0
        self.last_status = None

    def generate(self, state, start, settings, deadline):
        state = np.asarray(state, float)
        if state.shape != (3, 3) or not np.isfinite(state).all():
            raise ValueError('fallback_invalid_start_state')
        horizon = min(float(settings.horizon), 3.)
        s = _cached_structure(horizon)
        knots, n, d1, d2 = s['knots'], s['n'], s['d1'], s['d2']
        target = np.vstack((state, np.zeros((2, 3)))).ravel()
        lower = np.r_[target, -np.full(len(d1)*3, settings.max_speed),
                      -np.full(len(d2)*3, settings.max_acc)]
        upper = np.r_[target, np.full(len(d1)*3, settings.max_speed),
                      np.full(len(d2)*3, settings.max_acc)]
        key = (round(horizon, 9), n, settings.max_speed, settings.max_acc)
        solver = self.workspaces.pop(key, None)
        if solver is None:
            solver = osqp.OSQP()
            solver.setup(P=s['p'], q=np.zeros(n*3), A=s['a'], l=lower, u=upper,
                         verbose=False, eps_abs=1e-7, eps_rel=1e-7, max_iter=4000,
                         polishing=True)
            self.setups += 1
        else:
            solver.update(l=lower, u=upper)
            self.updates += 1
        self.workspaces[key] = solver
        while len(self.workspaces) > self.max_workspaces:
            self.workspaces.popitem(last=False)
        solver.warm_start(x=np.zeros(n*3), y=np.zeros(s['a'].shape[0]))
        remaining = deadline-time.perf_counter()
        if remaining <= .001:
            raise ValueError('brake_solver_budget')
        solver.update_settings(time_limit=max(.001, min(.02, remaining)))
        solved = solver.solve(raise_error=False)
        self.solves += 1
        self.last_status = solved.info.status
        if solved.info.status_val != 1 or solved.x is None or not np.isfinite(solved.x).all():
            raise ValueError('brake_solver:'+solved.info.status)
        return Spline(3, knots, solved.x.reshape(n, 3), start, -1)

    def stats(self):
        return dict(setups=self.setups, updates=self.updates, solves=self.solves,
                    status=self.last_status)


class BackupCertificate(object):
    __slots__ = ('curve', 'start', 'end', 'period_end', 'state', 'map_id', 'map_revision',
                 'map_stamp', 'scene_session', 'alignment_map_id', 'prediction_stamp',
                 'prediction_session', 'prediction_sequence', 'prediction_version',
                 'epoch', 'created_wall', 'source', 'stats', 'tracking')

    def __init__(self, curve, start, period, state, grid, pred, epoch, source, stats):
        self.curve = curve
        self.start = float(start)
        self.period_end = float(start+period)
        self.end = float(curve.end)
        self.state = np.asarray(state, float)
        self.map_id = getattr(grid, 'map_id', None)
        self.map_revision = getattr(grid, 'revision', None)
        self.map_stamp = getattr(grid, 'stamp', None)
        self.scene_session = getattr(grid, 'scene_session', None)
        self.alignment_map_id = getattr(grid, 'alignment_map_id', None)
        self.prediction_stamp = pred['stamp']
        self.prediction_session = pred.get('scene_session')
        self.prediction_sequence = pred.get('scene_sequence', 0)
        self.prediction_version = pred.get('prediction_version', 0)
        self.epoch = epoch
        self.created_wall = time.perf_counter()
        self.source = source
        self.stats = stats
        self.tracking = None

    def binding(self):
        return dict(start=self.start, period_end=self.period_end, map_id=self.map_id,
                    map_revision=self.map_revision, map_stamp=self.map_stamp,
                    scene_session=self.scene_session, prediction_stamp=self.prediction_stamp,
                    prediction_session=self.prediction_session,
                    prediction_sequence=self.prediction_sequence, epoch=self.epoch,
                    source=self.source,tracking=self.tracking)


class BackupManager(object):
    """Prepare next-slot backups off the planning critical path.

    ``request`` copies the immutable inputs and hands them to one latest-task
    worker.  The planning thread only calls ``take``, which re-validates the
    certificate against the *current* inputs and the *actual* propagated start
    state before returning a curve.
    """

    def __init__(self, on_error=None, generator=None, ros_now=None):
        from dynamic_obstacle_sim.latest_worker import LatestWorker
        self.generator = generator or BrakeGenerator()
        self._lock = threading.Lock()
        self._solver = threading.Lock()
        self._ros_now = ros_now
        self._closed = False
        self.generation = 0
        self.target = self.certificate = self.error = None
        self.requests = self.accepted = self.rejected = 0
        self.preparing = False
        self.last_take = self.activation = self.preparation = None
        self.history = deque(maxlen=8)
        self._on_error = on_error or (lambda error: None)
        self.worker = LatestWorker(self._prepare, self._on_error, 'backup_prepare')

    def shutdown(self):
        with self._lock:
            self._closed = True
            self._invalidate('shutdown')
        self.worker.shutdown()
        if hasattr(self.generator, 'shutdown'):
            self.generator.shutdown()

    def stats(self, start=None, now=None, epoch=None):
        with self._lock:
            cert = self.certificate
            match = bool(cert and start is not None and abs(cert.start-start)<1e-6)
            expired = bool(cert and now is not None and now>=cert.start)
            return dict(requests=self.requests, accepted=self.accepted, rejected=self.rejected,
                        generation=self.generation, preparing=self.preparing, current_slot=start,
                        target_slot=self.target[2] if self.target else None,
                        cache_present=cert is not None, slot_start=cert.start if cert else None,
                        slot_match=match, expired=expired,
                        slot_epoch_eligible=match and now is not None and not expired and cert.epoch==epoch,
                        preparation=self.preparation, last_take=self.last_take, activation=self.activation,
                        history=list(self.history), error=self.error, solver=self.generator.stats())

    def _invalidate(self, reason):
        if self.preparing:
            self.history.append(dict(generation=self.generation, start=self.target[2],
                                     result='superseded', reason=reason))
        self.generation += 1
        self.target = self.certificate = self.preparation = None
        self.preparing = False
        self.error = reason

    def invalidate(self, reason='invalidated'):
        with self._lock:
            self._invalidate(reason)

    def request(self, state, start, period, pred, grid, now, settings, epoch, tracking=None,
                expected_generation=None, deadline=None):
        return self._submit(state,start,period,pred,grid,now,settings,epoch,tracking,
                            False,expected_generation,deadline)

    def prepare_now(self, state, start, period, pred, grid, now, settings, epoch, expected_generation=None):
        """First motion requires a synchronous certificate, including a generation check."""
        return self._submit(state,start,period,pred,grid,now,settings,epoch,None,True,expected_generation,None)

    def _submit(self,state,start,period,pred,grid,now,settings,epoch,tracking,sync,expected,deadline):
        if pred is None or grid is None:
            raise ValueError('backup_missing_inputs')
        with self._lock:
            if expected is None: expected=self.generation
        # Never share the mutable Refiner or its solver workspaces. FreeGrid
        # publishes immutable geometry with its own synchronized numeric cache.
        keys=('horizon','max_speed','max_acc','max_acc_z','nominal_speed','nominal_acc','nominal_jerk',
              'tracking_mode','require_static','max_age','max_map_age','frame','radius','margin')
        frozen=SimpleNamespace(**{k:getattr(settings,k) for k in keys if hasattr(settings,k)})
        item=dict(state=np.asarray(state,float).copy(),start=float(start),period=float(period),
                  pred=copy.deepcopy(pred),grid=grid,now=float(now),settings=frozen,epoch=epoch,
                  tracking=copy.deepcopy(tracking),requested=time.perf_counter(),sync=bool(sync))
        with self._lock:
            if self._closed or self.generation!=expected: raise ValueError('superseded')
            if deadline is not None and time.perf_counter()>=deadline: raise ValueError('deadline_missed')
            self._invalidate(None)
            item['generation']=self.generation
            self.target=(self.generation,epoch,float(start))
            self.preparing=True
            if not sync:
                self.requests+=1
                self.worker.submit(item)
                return self.generation
        self._prepare(item)
        return item['generation']

    def _prepare(self, item):
        key=(item['generation'],item['epoch'],item['start'])
        worker_start=time.perf_counter()
        queue_ms=(worker_start-item['requested'])*1000.
        with self._lock:
            lock_wait_ms=(time.perf_counter()-worker_start)*1000.
            if key!=self.target: raise ValueError('superseded')
        settings=item['settings']
        began=time.perf_counter()
        solve_ms=None
        certify_ms=None
        cert_timings={}
        finished=None
        phase='solver_failed'
        cert=None
        solver_lock_wait_ms=None
        solver_diag=None
        try:
            t_sl=time.perf_counter()
            if not self._solver.acquire(False): raise ValueError('backup_solver_busy')
            solver_lock_wait_ms=(time.perf_counter()-t_sl)*1000.
            solve_began=time.perf_counter()
            try:
                # Strict 20 ms shared 3-axis budget for both sync and async backup solving.
                curve=self.generator.generate(item['state'],item['start'],settings,began+.020)
            finally:
                solve_ms=(time.perf_counter()-solve_began)*1000.
                solver_diag=getattr(self.generator,"last_diag",None)
                self._solver.release()
            phase='certification_failed'
            cert_began=time.perf_counter()
            projected=cover_execution(item['pred'],curve.end)
            end=min(curve.end,item['start']+item['period'])
            governed=getattr(settings,'tracking_mode','off')=='governed'
            if governed:
                stats=certify(curve,projected,item['grid'],item['now'],settings,item['state'],timings=cert_timings)
            else:
                stats=certify_segment(curve,projected,item['grid'],item['now'],settings,
                                      item['start'],end,item['state'],timings=cert_timings)
            certify_ms=(time.perf_counter()-cert_began)*1000.
            cert=BackupCertificate(curve,item['start'],item['period'],item['state'],item['grid'],
                projected,item['epoch'],'nominal_jerk_brake_full_horizon' if governed else 'brake_short_segment',
                dict(stats,prepare_ms=(time.perf_counter()-began)*1000.))
            cert.tracking=item.get('tracking')
            finished=self._ros_now() if self._ros_now else None
            if finished is not None and not item['now']<=finished<item['start']:
                phase='deadline_missed'
                raise ValueError('backup_clock_or_slot_expired')
            error=None
        except Exception as exc:
            error=str(exc)
            cert=None
        t_wb=time.perf_counter()
        with self._lock:
            if self.target!=key: raise ValueError('superseded')
            self.certificate=cert
            self.error=error
            self.preparing=False
            writeback_ms=(time.perf_counter()-t_wb)*1000.
            self.preparation=dict(generation=key[0],start=key[2],finished_ros=finished,
                before_slot=finished<key[2] if finished is not None else None,
                elapsed_ms=(time.perf_counter()-item['requested'])*1000.,
                worker_start=worker_start,queue_ms=queue_ms,lock_wait_ms=lock_wait_ms,
                solver_lock_wait_ms=solver_lock_wait_ms,solve_ms=solve_ms,certify_ms=certify_ms,
                certify_static_ms=cert_timings.get('certify_static_ms'),
                certify_kin_ms=cert_timings.get('certify_kin_ms'),
                certify_dynamic_ms=cert_timings.get('certify_dynamic_ms'),
                writeback_ms=writeback_ms,
                solver_diag=copy.deepcopy(solver_diag),
                result=phase if error is not None else 'certified',error=error)
            self.history.append(self.preparation)
        if error is not None: raise ValueError(error)

    def authorized(self, cid, generation, start):
        with self._lock:
            self.activation=dict(candidate_id=cid,generation=generation,start=start,activated=False)

    def acknowledge(self, state):
        with self._lock:
            a=self.activation
            if (a and not a['activated'] and a['candidate_id']==state['id']
                    and abs(a['start']-state['slot_start'])<1e-6
                    and a['start']-1e-6<=state['stamp']<state['until']):
                self.activation=dict(a,activated=True,stamp=state['stamp'],session=state['session'])

    def take(self, start, period, state, pred, grid, now, settings, epoch, max_state_error=0.03, measured_state=None):
        began=time.perf_counter()
        with self._lock:
            cert,generation=self.certificate,self.generation
        result,reason=self._validate(cert,start,period,state,pred,grid,now,settings,epoch,
                                     max_state_error,measured_state)
        with self._lock:
            if generation!=self.generation or cert is not self.certificate:
                result,reason=None,'backup_superseded'
            if result is None:self.rejected+=1
            else:
                self.accepted+=1
                result['backup_binding']['generation']=generation
            self.last_take=dict(generation=generation,start=start,result=reason,full_recheck=result is not None,
                                elapsed_ms=(time.perf_counter()-began)*1000.)
            return result,reason

    def _validate(self, cert, start, period, state, pred, grid, now, settings, epoch, max_state_error, measured_state):
        if cert is None:
            return None, 'backup_not_ready'
        if (not np.isfinite([start,period,now,cert.start,cert.period_end]).all()
                or period<=0 or start<=now or abs(cert.start-start)>1e-6
                or abs(cert.period_end-(start+period))>1e-6 or cert.end<start+period-1e-9):
            return None, 'backup_slot_mismatch'
        if cert.epoch != epoch:
            return None, 'backup_epoch_changed'
        if (grid is None or cert.map_id != getattr(grid, 'map_id', None) or
                cert.scene_session != getattr(grid, 'scene_session', None) or
                cert.alignment_map_id != getattr(grid, 'alignment_map_id', None)):
            return None, 'backup_map_session_changed'
        if pred is None or pred.get('scene_session') != cert.prediction_session:
            return None, 'backup_prediction_session_changed'
        try:
            validate_prediction(pred, now, settings.max_age, settings.frame)
            if (grid.revision<cert.map_revision or grid.stamp<cert.map_stamp or
                    pred['stamp']<cert.prediction_stamp or pred.get('scene_sequence',0)<cert.prediction_sequence
                    or pred.get('prediction_version',0)!=cert.prediction_version):
                return None,'backup_input_version_invalid'
            state=np.asarray(state,float)
            if state.shape!=(3,3) or not np.isfinite(state).all():
                return None,'backup_invalid_start_state'
            tracking_error=None
            if getattr(settings,'tracking_mode','off')=='governed':
                if measured_state is None:return None,'backup_actual_state_unavailable'
                measured_state=np.asarray(measured_state,float)
                if measured_state.shape!=(3,3) or not np.isfinite(measured_state).all():
                    return None,'backup_actual_state_invalid'
                tracking_error=np.linalg.norm(state-measured_state,axis=1)
                if np.any(tracking_error>np.array([.05,.1,.2])):return None,'backup_actual_state_inconsistent'
            error = float(np.max(np.abs(cert.state-np.asarray(state, float))))
            if error > max_state_error:
                return None, 'backup_start_state_changed'
            projected = cover_execution(pred, cert.curve.end)
            end = min(cert.curve.end, cert.start+period)
            if getattr(settings,'tracking_mode','off')=='governed':
                stats=certify(cert.curve,projected,grid,now,settings,state)
            else:
                stats = certify_segment(cert.curve, projected, grid, now, settings,
                                        cert.start, end, state)
        except (ValueError, TypeError, KeyError) as exc:
            return None, 'backup_invalid:'+str(exc)
        accepted_binding=cert.binding()
        accepted_binding.update(accepted_map_id=grid.map_id,accepted_map_revision=grid.revision,
                                accepted_map_stamp=grid.stamp,
                                accepted_prediction_stamp=projected['stamp'],
                                accepted_prediction_sequence=projected.get('scene_sequence',0),
                                prediction_version=cert.prediction_version,
                                revalidated_map=grid.revision!=cert.map_revision)
        if tracking_error is not None:accepted_binding['actual_state_error']=tracking_error.tolist()
        return dict(stats, status='FALLBACK_BRAKE', reason='verified_next_slot_backup',
                    candidate=cert.curve, reference=cert.curve, solve_prediction=projected,
                    endpoint_policy='emergency_brake', moving_without_internal_stop=False,
                    backup_binding=accepted_binding, fallback_failures=[]), 'backup_ready'


def continuation(active, start, pred, grid, now, settings, period=.1, state=None):
    """Re-certify the next permit window of an already-executing trajectory."""
    if active is None:
        raise ValueError('continuation_no_active_curve')
    end = min(active.end, start+settings.horizon)
    curve = restrict(active, start, end, min_spans=0, max_controls=64)
    if curve.start - start > 1e-9:
        raise ValueError('continuation_window_outside_domain')
    seg_start = max(start, curve.start)
    seg_end = min(curve.end, start+period)
    if seg_end-seg_start < period-1e-8:
        raise ValueError('continuation_window_too_short')
    projected = cover_execution(pred, curve.end)
    stats = certify_segment(curve, projected, grid, now, settings, seg_start,
                            seg_end, state)
    if getattr(settings,'forward_multi',False) and curve.end>seg_end+1e-8:
        ahead=assess(curve,projected,now,settings.radius,True,margin=settings.margin+.02,
                     check_start=seg_start,horizon=curve.end-seg_start,step=.01,
                     max_age=settings.max_age,planning_frame=settings.frame)
        stats['continuation_lookahead']=ahead
    return dict(stats, status='CONTINUATION', reason='recertified_active_segment',
                candidate=curve, reference=curve, solve_prediction=projected,
                endpoint_policy='active_continuation', moving_without_internal_stop=True,
                fallback_failures=[])


def fallback(previous, state, start, pred, grid, now, settings, deadline):
    """Historical two-mode fallback kept for compatibility and single tests."""
    failures = []
    if state is None or pred is None:
        return None
    generator = _shared_generator()
    for mode in ('reuse', 'brake'):
        if time.perf_counter()+.006 >= deadline:
            break
        try:
            if mode == 'reuse':
                if previous is None or previous.end-start < .5:
                    continue
                curve = crop(previous, start-.001, previous.end, .001, previous.end-start)
            else:
                curve = generator.generate(state, start, settings, deadline-.006)
            projected = cover_execution(pred, curve.end)
            stats = certify(curve, projected, grid, now, settings, state)
            if time.perf_counter() >= deadline:
                break
            return dict(stats, status='FALLBACK_'+mode.upper(), reason='verified_'+mode,
                        candidate=curve, reference=curve, solve_prediction=projected,
                        endpoint_policy='emergency_'+mode,
                        moving_without_internal_stop=mode == 'reuse', fallback_failures=failures)
        except (ValueError, KeyError, TypeError, osqp.OSQPException) as exc:
            failures.append(mode+':'+str(exc))
    return None


_shared = None


def _shared_generator():
    global _shared
    if _shared is None:
        _shared = BrakeGenerator()
    return _shared
