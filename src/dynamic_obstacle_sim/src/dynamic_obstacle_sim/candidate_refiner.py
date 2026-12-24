"""Fixed-knot nominal dynamic refinement. Output is a shadow candidate, never a flight clearance."""
from collections import OrderedDict, namedtuple
import math
import time
from functools import lru_cache

import numpy as np
import osqp
from scipy import sparse
from scipy.interpolate import BSpline
from scipy.linalg import solve_triangular

from dynamic_obstacle_sim.collision_monitor import Spline, assess, validate_prediction
from dynamic_obstacle_sim.box_geometry import signed_distance, support, separating_normal
from dynamic_obstacle_sim.static_free_space import require_scene_coverage
from dynamic_obstacle_sim.stage_timing import STAGES, measured, PhaseTrace
from dynamic_obstacle_sim.prediction_geometry import (
    boxes, cover_execution, model_breakpoints, forecast_shift,
    planning_uncertainty, directional_uncertainty,
)
from dynamic_obstacle_sim.rolling_reference import rolling_reference
from dynamic_obstacle_sim.feasible_reference import ReferenceProjector


def basis(spline):
    return cached_basis(tuple(spline.u))


@lru_cache(maxsize=64)
def cached_basis(knots):
    return BSpline(knots,np.eye(len(knots)-4),3,extrapolate=False)


def derivative_matrix(spline, order):
    matrix = np.eye(len(spline.points))
    knots, degree = spline.u, spline.p
    for _ in range(order):
        n = len(matrix)
        matrix = degree*np.diff(matrix, axis=0)/(knots[degree+1:n+degree]-knots[1:n])[:, None]
        knots, degree = knots[1:-1], degree-1
    return matrix


def insert_knot(knots, points, value):
    """One simple Boehm insertion; preserve the curve without repeated knots."""
    if np.any(np.abs(knots-value) < 1e-9):
        return knots, points
    k = int(np.searchsorted(knots, value)-1)
    if not knots[3] < value < knots[len(points)]:
        raise ValueError('insertion_outside_spline_domain')
    out = np.empty((len(points)+1, 3))
    out[:k-2] = points[:k-2]
    out[k+1:] = points[k:]
    for i in range(k-2, k+1):
        alpha = (value-knots[i])/(knots[i+3]-knots[i])
        out[i] = alpha*points[i]+(1-alpha)*points[i-1]
    return np.insert(knots, k+1, value), out


def restrict(spline, start, end, min_spans=12, max_controls=64):
    """Exact absolute-time restriction, inserting simple knots when needed.

    The returned curve is bit-for-bit the original curve on ``[start, end]``
    (same de Boor values and derivatives), so a continuation taken from an
    already-executing trajectory is C2 continuous with it.
    """
    if spline.p != 3:
        raise ValueError('require_cubic_ego_spline')
    start, end = max(float(start), spline.start), min(float(end), spline.end)
    if not np.isfinite([start, end]).all() or end <= start:
        raise ValueError('invalid_restriction_window')
    left, right = np.array([start, end])-spline.start+spline.u[3]
    u, p = spline.u.copy(), spline.points.copy()
    for value in (left, right):
        u, p = insert_knot(u, p, value)
    j, k = (int(np.argmin(abs(u-value))) for value in (left, right))
    # Coarse low-speed EGO knots otherwise leave only one movable control after C2 endpoint fixing.
    while k-j < min_spans:
        index = j+int(np.argmax(np.diff(u[j:k+1])))
        u, p = insert_knot(u, p, (u[index]+u[index+1])/2)
        k += 1
    if k-j+3 > max_controls:
        raise ValueError('candidate_control_point_limit')
    # The selected start can differ by roundoff when it coincides with an existing knot.
    return Spline(3, u[j-3:k+4], p[j-3:k], spline.start+u[j]-spline.u[3], spline.traj_id)


def crop(spline, now, prediction_end, lead, horizon):
    """Plan-window restriction: never starts before ``now + lead``."""
    if not np.isfinite([now, prediction_end, lead, horizon]).all() or min(lead, horizon) <= 0:
        raise ValueError('invalid_crop_window')
    start = max(spline.start, now+lead)
    end = min(start+horizon, prediction_end, spline.end)
    if end-start < .5-1e-9:
        raise ValueError('candidate_window_too_short')
    return restrict(spline, start, end, 12)


@lru_cache(maxsize=64)
def relative_spans_packed(knots, cuts):
    b = cached_basis(knots)
    knots_arr = np.asarray(knots)
    n = len(knots_arr) - 4
    boundaries = knots_arr[3:n+1]
    if cuts:
        values = np.asarray(cuts)
        boundaries = np.unique(np.r_[boundaries, values[(values > boundaries[0] + 1e-8) & (values < boundaries[-1] - 1e-8)]])
        boundaries = boundaries[np.r_[True, np.diff(boundaries) > 1e-8]]
    vals = b(boundaries)
    ders = b(boundaries, 1)
    dt3 = (np.diff(boundaries) / 3.0)[:, None]
    controls = np.stack((
        vals[:-1],
        vals[:-1] + dt3 * ders[:-1],
        vals[1:] - dt3 * ders[1:],
        vals[1:],
    ), axis=1)
    alpha = np.array([0.0, 1.0 / 3.0, 2.0 / 3.0, 1.0])
    times = boundaries[:-1, None] + np.diff(boundaries)[:, None] * alpha[None, :]
    return controls, times


@lru_cache(maxsize=64)
def relative_spans(knots, cuts):
    controls, times = relative_spans_packed(knots, cuts)
    return tuple((controls[i], times[i]) for i in range(len(controls)))


def span_matrices(spline, breakpoints=None):
    cuts = () if breakpoints is None else tuple(np.round(np.asarray(breakpoints) - spline.start + spline.u[3], 10))
    return [(control, spline.start + times - spline.u[3]) for control, times in relative_spans(tuple(spline.u), cuts)]


def span_matrices_packed(spline, breakpoints=None):
    cuts = () if breakpoints is None else tuple(np.round(np.asarray(breakpoints) - spline.start + spline.u[3], 10))
    controls, times = relative_spans_packed(tuple(spline.u), cuts)
    return controls, spline.start + times - spline.u[3]


@lru_cache(maxsize=32)
def fixed_qp_matrices(knots):
    curve=Spline(3,knots,np.zeros((len(knots)-4,3)),1.,0)
    n=len(curve.points);d1,d2=derivative_matrix(curve,1),derivative_matrix(curve,2)
    difference=np.diff(np.eye(n),n=2,axis=0)
    h3=np.kron(np.eye(n)+.1*difference.T@difference,np.eye(3))
    objective=h3+.1*np.kron(d2.T@d2,np.eye(3))
    return d1,d2,h3,objective


@lru_cache(maxsize=16)
def qp_structure(knots,arriving):
    n=len(knots)-4;b=cached_basis(knots)
    d1,d2,h3,objective=fixed_qp_matrices(knots)
    eq=np.array([b(knots[3],nu) for nu in (0,1,2)])
    if arriving:eq=np.vstack((eq,[b(knots[n],nu) for nu in (0,1,2)]))
    matrices=(np.eye(n*3),np.kron(eq,np.eye(3)),np.kron(d1,np.eye(3)),np.kron(d2,np.eye(3)))
    free=np.arange(9,n*3-(9 if arriving else 0))
    reduced_p=sparse.csc_matrix(np.triu(2*objective[np.ix_(free,free)]))
    return matrices,free,reduced_p


@lru_cache(maxsize=8)
def jerk_coordinates(knots):
    """Fixed initial C2 leaves one free XYZ control per cubic span.

    D maps their displacements to jerk increments. Use its triangular
    inverse T to avoid third differences of nearly equal solver variables.
    """
    curve=Spline(3,knots,np.zeros((len(knots)-4,3)),1.,0)
    d=derivative_matrix(curve,3)[:,3:]
    t=solve_triangular(d,np.eye(len(d)),lower=True)
    transfer=sparse.kron(t,np.eye(3),format='csc')
    h=fixed_qp_matrices(knots)[3][9:,9:]
    p=sparse.triu(transfer.T @ sparse.csc_matrix(2*h) @ transfer,format='csc')
    return sparse.kron(d,np.eye(3),format='csc'),transfer,p


@lru_cache(maxsize=16)
def static_qp_base(knots, arriving, governed):
    """Precompute and cache constant static constraint matrices for a knot vector."""
    structure, free, reduced_p = qp_structure(knots, arriving)
    matrices = list(structure)
    d3_len = 0
    if governed:
        curve = Spline(3, knots, np.zeros((len(knots) - 4, 3)), 1., 0)
        d3 = derivative_matrix(curve, 3)
        d3_len = len(d3)
        matrices.append(np.kron(d3, np.eye(3)))
    base_a = sparse.csc_matrix(np.vstack(matrices))
    base_reduced_full = base_a[:, free].tocsc()
    base_nonzero = np.asarray(base_reduced_full.getnnz(axis=1) > 0).ravel()
    base_reduced = base_reduced_full[base_nonzero].tocsc()
    base_reduced.sort_indices()
    jerk = transfer = transfer_dense = base_reduced_jerk = None
    if governed and not arriving:
        jerk, transfer, reduced_p = jerk_coordinates(knots)
        transfer_dense = transfer.toarray()
        base_reduced_jerk = (base_reduced @ transfer).tocsc()
        base_reduced_jerk.sort_indices()
    return (base_a, base_reduced, base_nonzero, free, reduced_p, d3_len,
            jerk, transfer, transfer_dense, base_reduced_jerk)


def first_forward_jerk(v, a, step, limit):
    """Minimum first-span jerk retaining recoverable forward motion.

    After this cubic span, cancelling negative acceleration with +limit
    costs a further a_end**2/(2*limit) of speed. Preserve up to the cruise
    stall threshold, without demanding an instantaneous C2 state change.
    """
    reserve = min(.05, v - min(a, 0.)**2 / (2 * limit))

    def recoverable(j):
        return (v + step * (a + .5 * j * step)
                - min(a + j * step, 0.)**2 / (2 * limit))

    lo, hi = -limit, limit
    if recoverable(lo) >= reserve:
        return lo
    for _ in range(24):
        mid = (lo + hi) / 2
        if recoverable(mid) < reserve:
            lo = mid
        else:
            hi = mid
    return hi


def crossing_yaw(position, obstacles):
    """Face the nearest tracked box even when the commanded velocity reverses."""
    if not obstacles:
        return []
    delta = min((np.asarray(o['position'])[:2] - position[:2] for o in obstacles),
                key=lambda v: v @ v)
    if not np.isfinite(delta).all() or delta @ delta < .01:
        return []
    return [math.atan2(delta[1], delta[0])]


def crossing_ahead(position, goal, obstacle):
    """Only bias the objective toward yielding for a track ahead of us."""
    forward = np.asarray(goal)[:2] - position[:2]
    return (np.asarray(obstacle['position'])[:2] - position[:2]) @ forward >= 0.


def conflict_weight(reference, prediction, padding):
    """Yield early to observed crossings, and more strongly to uncertain ones."""
    if not prediction['obstacles']:
        return 0.
    controls, times = span_matrices_packed(reference, model_breakpoints(prediction))
    hull = controls @ reference.points
    weight = 0.
    for obstacle in prediction['obstacles']:
        c, s = boxes(prediction, obstacle, times.ravel())
        rel = hull - c.reshape(hull.shape)
        half = s.reshape(hull.shape).max(axis=1) * .5
        sep = np.maximum(rel.min(axis=1), -rel.max(axis=1)) - half
        gap = np.linalg.norm(np.maximum(sep, 0), axis=1).min() - padding
        x = float(np.clip(1. - gap / .4, 0., 1.))
        # Keep forward progress for a well-observed track, but reserve
        # braking room for increases in its measured box before handover.
        strength = 1. if obstacle.get('bounded_risk') else .72
        weight = max(weight, strength*x*x*(3.-2.*x))
    return weight


def crossing_scale(scale, state, obstacles, origin=None, goal=None):
    """Delay reacceleration near a lost or reacquiring visual track."""
    # Reserve braking distance while the depth tracker accumulates motion history.
    if origin is not None and np.linalg.norm(state[0] - origin) < .45:
        scale = min(scale, .44)
    if obstacles and goal is not None:
        # Leave tracking headroom during sideways flight with the camera
        # pointed across or behind the direction of travel.
        forward = np.asarray(goal)[:2] - state[0, :2]
        nearest = min((np.asarray(o['position'])[:2] - state[0, :2] for o in obstacles),
                      key=lambda v: v @ v)
        if nearest @ forward < .5 * np.linalg.norm(nearest) * np.linalg.norm(forward):
            scale = min(scale, .55)
    if any(o.get('bounded_risk') and (goal is None or crossing_ahead(state[0], goal, o))
           and np.linalg.norm(np.asarray(o['position'])[:2] - state[0, :2]) < 2.6
           for o in obstacles):
        return min(scale, .04)
    return scale


def solve_active_set(upper_p, q, a, lower, upper, limit):
    """Solve the same shifted QP, expanding OSQP's upper Hessian once per call."""
    import daqp
    from types import SimpleNamespace
    h = upper_p.toarray()
    h += np.triu(h, 1).T
    x, cost, flag, stats = daqp.solve(
        h, q, a.toarray(order='C'), upper.copy(), lower.copy(),
        primal_tol=1e-9, dual_tol=1e-12, iter_limit=500, time_limit=limit)
    residual = np.inf
    if flag == 1 and np.isfinite(cost) and np.isfinite(x).all():
        ax = a @ x
        residual = float(max(0., np.max(lower - ax), np.max(ax - upper)))
    ok = flag == 1 and residual <= 1e-6
    info = SimpleNamespace(status='solved' if ok else 'daqp_rejected_%d' % flag,
                           status_val=1 if ok else -1, iter=stats['iterations'],
                           prim_res=residual, dual_res=float('nan'),
                           setup_time=stats['setup_time'], solve_time=stats['solve_time'],
                           run_time=stats['setup_time'] + stats['solve_time'])
    return SimpleNamespace(x=x, info=info)


def _separating_normals_batch(relative, size):
    q = np.abs(relative) - size * 0.5
    normal = np.sign(relative) * np.maximum(q, 0.0)
    norms = np.linalg.norm(normal, axis=1)
    outside = norms > 1e-9
    out = np.zeros_like(normal)
    out[outside] = normal[outside] / norms[outside, None]
    if not np.all(outside):
        inside_idx = np.flatnonzero(~outside)
        axes = np.argmax(q[inside_idx], axis=1)
        signs = np.where(relative[inside_idx, axes] >= 0.0, 1.0, -1.0)
        out[inside_idx, axes] = signs
    return out


def moves_without_internal_stop(spline,goal=None):
    """Find zero velocity on each quadratic velocity span, not only at samples."""
    spans = span_matrices(spline)
    # Differentiate adjacent control points BEFORE evaluating a span. Taking
    # differences of absolute Bezier positions creates cancellation errors at
    # a stationary C2 start: a true endpoint double root can split into a false
    # positive interior root. Keep the original root/rejection thresholds.
    n=len(spline.points)
    dc=3*np.diff(spline.points,axis=0)/(spline.u[4:n+3]-spline.u[1:n])[:,None]
    velocity=BSpline(spline.u[1:-1],dc,2)
    left=spline.u[3:n];width=np.diff(spline.u[3:n+1])
    coefficients=np.stack((velocity(left),width[:,None]*velocity(left,1),
                           .5*width[:,None]**2*velocity(left,2)),axis=1)
    # A velocity component separated from zero by its quadratic Bernstein
    # hull certifies motion throughout that span. Keep the exact root test
    # below for every ambiguous span, including near-stationary endpoints.
    v0, linear, quad = coefficients.transpose(1, 0, 2)
    hull = np.stack((v0, v0 + .5 * linear, v0 + linear + quad), axis=1)
    moving = np.any((hull.min(axis=1) > 2e-7) | (hull.max(axis=1) < -2e-7), axis=1)
    for index in np.flatnonzero(~moving):
        matrix, times = spans[index]
        coeff = coefficients[index]
        axis = int(np.argmax(np.max(np.abs(coeff), axis=0)))
        if np.max(np.abs(coeff[:, axis])) < 1e-8:
            if goal is not None and np.max(np.linalg.norm(matrix@spline.points-goal,axis=1))<=1e-5:continue
            return False
        roots = np.polynomial.polynomial.polyroots(coeff[:, axis])
        for t in [0., 1.]+[float(r.real) for r in roots if abs(r.imag)<1e-8 and 0.<r.real<1.]:
            if (index == 0 and t < 1e-8) or (index == len(spans)-1 and t > 1.-1e-8):
                continue
            if np.linalg.norm(coeff[0]+t*coeff[1]+t*t*coeff[2]) < 1e-7:
                if goal is not None and np.linalg.norm(spline.evaluate(times[0]+t*(times[-1]-times[0]))-goal)<=1e-5:continue
                return False
    return True


def verify(candidate, reference, prediction, now, radius, margin, max_speed, max_acc, max_age, free_grid=None, planning_frame='map', timings=None, deadline=None, max_acc_z=None):
    """Recompute dynamics/boundaries and use the existing independent de Boor distance checker."""
    if deadline is not None and time.perf_counter() >= deadline:
        raise ValueError('compute_budget_exceeded')
    a, b = basis(candidate), basis(reference)
    start, end = reference.u[3], reference.u[len(reference.points)]
    errors = [np.max(abs(a(start, nu)@candidate.points-b(start, nu)@reference.points)) for nu in (0, 1, 2)]
    if getattr(reference,'terminal_goal',None) is not None:
        errors += [np.max(abs(a(end,nu)@candidate.points-(reference.terminal_goal if nu==0 else 0.))) for nu in (0,1,2)]
    endpoint_error = float(max(errors))
    speed = float(np.abs(derivative_matrix(candidate, 1)@candidate.points).max())
    acceleration = np.abs(derivative_matrix(candidate, 2)@candidate.points)
    accel = float(acceleration.max())
    if deadline is not None and time.perf_counter() >= deadline:
        raise ValueError('compute_budget_exceeded')
    with measured(timings, 'dynamic_verify'):
        report = assess(candidate, prediction, now, radius, True, margin=margin,
                        horizon=candidate.end-candidate.start, step=.01, max_age=max_age,
                        check_start=candidate.start, planning_frame=planning_frame)
    goal=getattr(reference,'terminal_goal',getattr(reference,'goal_hold_target',None))
    moving = moves_without_internal_stop(candidate,goal)
    goal_hold=bool(goal is not None and np.max(np.linalg.norm(candidate.points-goal,axis=1))<.05
                   and speed<.05 and accel<.10)
    good = (endpoint_error <= 1e-5 and speed <= max_speed+1e-5 and accel <= max_acc+1e-5
            and (max_acc_z is None or acceleration[:,2].max() <= max_acc_z+1e-5)
            and (moving or goal_hold) and report['status'] == 'NOMINAL_CLEAR' and report['full_window'])
    if deadline is not None and time.perf_counter() >= deadline:
        raise ValueError('compute_budget_exceeded')
    with measured(timings, 'static_verify'):
        static_ok, static_reason = (free_grid.verify(span_matrices(candidate), candidate.points)
                                     if free_grid is not None else (False, 'static_not_requested'))
    good = good and (free_grid is None or static_ok)
    return good, dict(endpoint_error=endpoint_error, moving_without_internal_stop=moving,goal_hold=goal_hold,
                      speed_bound=speed, acceleration_bound=accel,
                      clearance_lower_bound=report['clearance_lower_bound'], dynamic_report=report,
                      static_verified=static_ok, static_reason=static_reason)


_BlindExit = namedtuple('_BlindExit', 'session stamp oid goal velocity early')


class Refiner:
    def __init__(self, robot_radius=.4, margin=.1, max_speed=1., max_acc=1.,
                 max_displacement=2., lead=.1, horizon=3., max_age=.2, budget=.09,
                 require_static=False, static_margin=.1, max_map_age=1., planning_frame='map',
                 feasible_reference=False):
        values = (robot_radius, max_speed, max_acc, max_displacement, lead, horizon, max_age, budget, max_map_age)
        if not all(math.isfinite(x) and x > 0 for x in values) or not math.isfinite(margin) or margin < 0:
            raise ValueError('invalid_refiner_configuration')
        if horizon > 10 or budget > 10:
            raise ValueError('refiner_work_limit')
        if not math.isfinite(static_margin) or static_margin < 0:
            raise ValueError('invalid_static_margin')
        if not planning_frame: raise ValueError('empty_planning_frame')
        self.max_acc_z = None
        self.frame = planning_frame
        self.radius, self.margin = robot_radius, margin
        self.max_speed, self.max_acc, self.displacement = max_speed, max_acc, max_displacement
        self.lead, self.horizon, self.max_age, self.budget = lead, horizon, max_age, budget
        self.require_static, self.static_margin, self.max_map_age = require_static, static_margin, max_map_age
        self.workspaces=OrderedDict()
        self.feasible_reference=bool(feasible_reference)
        self.reference_projector=ReferenceProjector()
        self.solver=None
        self.solver_structure=None
        self.tracking_mode='off'
        self.nominal_speed=.2; self.nominal_acc=.2; self.nominal_jerk=.2
        self.tracking_scale=1.
        self.tracking_measured=None
        self.control_profile=None
        self._track_history={}
        self._blind_exit = None
        self.z_bounds = None
        self._history_key=None
        self._history_stamp=-math.inf

    def _blind_crossing_velocity(self, prediction, state, goal):
        """Temporary reference bias only. Keep all collision inputs unchanged."""
        stamp = prediction['stamp']
        session = prediction.get('scene_session')
        axis = (goal - state[0])[:2]
        length = np.linalg.norm(axis)
        reach = self.nominal_speed * self.horizon
        if not session or length <= reach or not prediction['obstacles']:
            self._blind_exit = None
            return None
        axis = axis / length
        # Give lateral separation priority over cruise progress for at most
        # one horizon after the last qualifying observation. A farther track
        # on the opposite side can otherwise induce an early swing back.
        for track in prediction['obstacles']:
            visibility = track.get('tracking_state')
            if visibility not in ('unresolved', 'out_of_fov'):
                continue
            # Undo constant-velocity coasting to estimate the last seen side.
            age = track.get('state', stamp) - track['observation']
            drift = age * np.asarray(track['velocity'])
            # A lost track can coast away along the flight direction well
            # before visibility classification catches up. Do not steer on
            # a mere covariance spike, stationary track or closing motion.
            early = visibility == 'unresolved'
            if early and (not track.get('bounded_risk') or drift[:2] @ axis <= self.static_margin):
                continue
            rel = (np.asarray(track['position']) - drift - state[0])[:2]
            side = np.array([-axis[1], axis[0]])
            # Once abreast of the last observed box, starting a new detour
            # can slow the exit. Only initiate while its near face is ahead.
            extent = .5 * np.asarray(track.get('measured_size', track.get('size')))
            if early and abs(track['position'][2] - drift[2] - state[0, 2]) > extent[2] + self.radius + self.margin:
                continue
            half = extent[:2]
            near = rel @ axis - np.abs(axis) @ half - self.radius - self.margin
            if (age <= 0 or np.linalg.norm(rel) > reach or near <= 0
                    or abs(rel @ side) <= self.radius + self.margin):
                continue
            side *= np.sign(rel @ side)
            others = (np.asarray(o['position'])[:2] - state[0,:2]
                      for o in prediction['obstacles'] if o['id'] != track['id'])
            if any(other @ side < 0 and other @ axis > rel @ axis
                   and (not early or np.linalg.norm(other) <= reach + self.radius + self.margin)
                   for other in others):
                # Planning preference, still capped by tracking and known braking.
                if early:
                    # Bias the heading for one acceleration ramp. The lateral
                    # speed scale traverses one body extent in a symmetric
                    # accelerate/brake maneuver. The tail tracks EGO again.
                    lateral = math.sqrt(self.nominal_acc * (self.radius + self.margin))
                    velocity = self.nominal_speed * axis - lateral * side
                else:
                    velocity = self.nominal_speed * (.65 * axis - .35 * side)
                self._blind_exit = _BlindExit(session, stamp, track['id'], goal.copy(),
                                              np.r_[velocity, 0.], early)
                return self._blind_exit.velocity
        bias = self._blind_exit
        if bias is not None:
            record = prediction.get('retirements', {}).get(bias.oid)
            blind = any(o['id'] == bias.oid and o.get('tracking_state') in ('unresolved', 'out_of_fov')
                        for o in prediction['obstacles'])
            retired = (record and record['reason'] == 'expired_3s'
                       and bias.stamp <= record['stamp'] <= stamp)
            if (bias.session == session and np.array_equal(bias.goal, goal)
                    and (blind or retired) and 0 <= stamp - bias.stamp < self.horizon):
                return bias.velocity
            self._blind_exit = None
        return None

    def _update_track_history(self, prediction):
        """Maintain bounded per-session horizontal velocity history for planning uncertainty."""
        key = (prediction.get('scene_session'), prediction.get('frame'))
        stamp = float(prediction['stamp'])
        if (key != self._history_key
                or stamp < self._history_stamp - 1e-6
                or (math.isfinite(self._history_stamp) and stamp - self._history_stamp > 1.0)):
            self._track_history = {}
            self._history_key = key
            self._history_stamp = -math.inf
        if stamp <= self._history_stamp + 1e-6:
            return
        self._history_stamp = stamp
        cutoff = stamp - 0.65
        active_ids = set()
        for o in prediction.get('obstacles', ()):
            oid = o.get('id')
            vel = np.asarray(o.get('velocity', [0.0, 0.0, 0.0]), float)[:2]
            if oid is None or not np.isfinite(vel).all():
                continue
            active_ids.add(oid)
            hist = self._track_history.get(oid, [])
            hist.append((stamp, vel.copy()))
            hist = [item for item in hist if item[0] >= cutoff]
            if len(hist) > 12:
                hist = hist[-12:]
            self._track_history[oid] = hist
        for oid in list(self._track_history):
            if oid not in active_ids:
                hist = [item for item in self._track_history[oid] if item[0] >= cutoff]
                if hist:
                    self._track_history[oid] = hist
                else:
                    del self._track_history[oid]

    @staticmethod
    def _jerk_brake_distance(v_close, a_lim, j_lim):
        """Exact C1 piecewise jerk-limited arresting distance for closing speed >= 0."""
        a = max(float(a_lim), 1e-6)
        j = max(float(j_lim), 1e-6)
        vc = np.maximum(0.0, np.asarray(v_close, float))
        v_thresh = (a * a) / j
        return np.where(
            vc <= v_thresh,
            vc * np.sqrt(vc / j),
            (vc * vc) / (2.0 * a) + (vc * a) / (2.0 * j),
        )

    def _escape_margin(self, candidate, prediction, history, previous_prediction, solve_acc):
        """Vectorized lookahead escape margin under governed (solve_acc, nominal_jerk)."""
        obstacles = prediction.get('obstacles')
        if not obstacles:
            return math.inf
        t_lo = min(candidate.end, candidate.start + 0.25)
        times = np.linspace(t_lo, candidate.end, 15)
        u_q = candidate.u[3] + (times - candidate.start)
        b_cand = basis(candidate)
        p_pts = b_cand(u_q) @ candidate.points
        v_pts = b_cand(u_q, 1) @ candidate.points
        min_margin = math.inf
        for o in obstacles:
            centers, sizes = boxes(prediction, o, times)
            rel = p_pts - centers
            gaps = signed_distance(rel, sizes) - self.radius - self.margin
            normals = _separating_normals_batch(rel, sizes)
            u_params = planning_uncertainty(history, previous_prediction, prediction, o, times, candidate.start)
            sigma_n = directional_uncertainty(normals, times, candidate.start, *u_params)
            v_obs = np.asarray(o.get('velocity', [0.0, 0.0, 0.0]), float)
            v_close = np.maximum(0.0, -np.einsum('kd,kd->k', v_pts - v_obs[None, :], normals))
            d_brake = self._jerk_brake_distance(v_close, solve_acc, self.nominal_jerk)
            margin = float(np.min(gaps - sigma_n - d_brake))
            if margin < min_margin:
                min_margin = margin
        return min_margin

    def _planning_reserve(self, ref, prediction, state, previous_prediction, out, history=None):
        """Planning-only time-growing risk gate and soft lateral target.

        Never modifies published prediction boxes or production verify().
        """
        if self.tracking_measured is None:
            reserve = 0.02
        else:
            error = np.linalg.norm(np.asarray(self.tracking_measured) - state, axis=1)
            tube = float(error @ np.array([1.0, 0.1, 0.005]))
            reserve = 0.02 + tube
        out['planning_reserve_m'] = reserve
        obstacles = prediction.get('obstacles')
        if not obstacles or out['baseline_clearance'] > reserve + 0.58:
            out['planning_risk_margin_m'] = float(out['baseline_clearance'] - reserve)
            return reserve, None
        times = np.linspace(ref.start, ref.end, len(ref.points))
        ref_pts = ref.evaluate_many(times)
        best_eff_gap = math.inf
        best_required = reserve
        best_aim = None
        max_sigma = 0.0
        for track in obstacles:
            centers, sizes = boxes(prediction, track, times)
            relative = ref_pts - centers
            gaps = signed_distance(relative, sizes) - self.radius - self.margin
            normals = _separating_normals_batch(relative, sizes)
            u_params = planning_uncertainty(history, previous_prediction, prediction, track, times, ref.start)
            sigma_n = directional_uncertainty(normals, times, ref.start, *u_params)
            max_sigma = max(max_sigma, float(sigma_n.max()))
            eff_gap = gaps - (reserve + sigma_n)
            worst_k = int(np.argmin(eff_gap))
            if float(eff_gap[worst_k]) < best_eff_gap:
                best_eff_gap = float(eff_gap[worst_k])
                best_required = max(reserve, reserve + float(sigma_n[worst_k]))
                raw_def = reserve + sigma_n - gaps
                deficit = np.where(raw_def > 0.0, np.clip(raw_def, 0.0, 0.32), 0.0)
                best_aim = (relative, deficit, worst_k, track) if deficit.any() else None
        out['prediction_shift_m'] = float(max_sigma)
        out['planning_risk_margin_m'] = float(best_eff_gap)
        return best_required, best_aim

    def refine(self, spline, prediction, now, alignment_confirmed=False, free_grid=None,
               state=None, goal=None, previous=None, start_time=None, timeout=None):
        began = time.perf_counter()
        work_budget=self.budget if timeout is None else min(self.budget,max(0.,float(timeout)))
        out = dict(status='REJECTED', reason='no_trajectory', candidate=None, reference=None,
                   dynamic_verified=False, static_verified=False, execution_authorized=False,
                   qp_count=0, processing_ms=0., attempts=[], timing_ms=dict.fromkeys(STAGES, 0.),
                   endpoint_policy='rolling_goal_start_c2')
        timings = out['timing_ms']
        trace=PhaseTrace(getattr(self,'trace_enabled',True));out['phase_trace']=trace.rows;out['solver_calls']=[]
        deadline=began+work_budget
        governed=getattr(self,'tracking_mode','off')=='governed'
        multi = governed and getattr(self, 'forward_multi', False)
        weight = 0.
        solve_speed=min(self.max_speed,self.nominal_speed) if governed else self.max_speed
        solve_acc=min(self.max_acc,self.nominal_acc) if governed else self.max_acc
        best_fallback=None
        best_verified=None
        def budget(reserve=.015, phase=None):
            if time.perf_counter()+reserve>=deadline:
                out['budget_exit_phase']=phase or trace.active
                raise ValueError('compute_budget_exceeded')
        try:
            if spline is None:
                return out
            if not alignment_confirmed:
                raise ValueError('frame_alignment_unconfirmed')
            if prediction is None:
                raise ValueError('no_prediction')
            validate_prediction(prediction,now,self.max_age,self.frame)
            if spline.p!=3:raise ValueError('require_cubic_ego_spline')
            execution_start=now+self.lead if start_time is None else start_time
            if execution_start<=now:raise ValueError('candidate_start_missed')
            if self.require_static and free_grid is None:
                raise ValueError('no_static_map')
            if free_grid is not None:
                if free_grid.frame != self.frame: raise ValueError('static_map_wrong_frame')
                if free_grid.body_extent+1e-9 < self.radius+self.static_margin:
                    raise ValueError('static_map_body_padding_too_small')
                error = free_grid.freshness(now, self.max_map_age)
                if error: raise ValueError(error)
                require_scene_coverage(free_grid, prediction)
                out.update(map_id=free_grid.map_id, map_revision=free_grid.revision, map_stamp=free_grid.stamp)
            if state is None:
                # Validate freshness/geometry at receipt time, even when checking a future trajectory.
                with measured(timings, 'dynamic_verify'):
                    gate = assess(spline, prediction, now, self.radius, True, margin=self.margin,
                                  horizon=.01, max_age=self.max_age, check_start=max(now, spline.start), planning_frame=self.frame)
                if gate['status'] == 'UNKNOWN' and gate['reason'] not in ('between_samples_unresolved', 'partial_time_coverage'):
                    raise ValueError(gate['reason'])
            budget(0.0, 'pre_trajectory_prepare')
            early_exit = False
            with measured(timings, 'trajectory_prepare'):
                warm=None
                if state is None:
                    ref = crop(spline, now, prediction['stamp']+prediction['offsets'][-1], self.lead, self.horizon)
                else:
                    prediction=cover_execution(prediction,execution_start+self.horizon)
                    mode=getattr(self,'tracking_mode','off')
                    if mode=='controller_test':
                        from dynamic_obstacle_sim.tracking_reference import standard_profile,nominal_bounds
                        if self.control_profile is None or previous is None:
                            self.control_profile=standard_profile(state,goal,execution_start,
                                self.nominal_speed,self.nominal_acc,self.nominal_jerk)
                        profile=self.control_profile
                        shift=int(round((execution_start-profile.start)/.1))
                        if shift<0 or abs(execution_start-profile.start-shift*.1)>1e-6:
                            raise ValueError('control_test_slot_not_on_profile')
                        knots=tuple(np.arange(-3,34)*.1)
                        points=profile.points[shift:shift+33]
                        if len(points)!=33:
                            # After reaching the goal, generate another full
                            # stationary window and certify it afresh. Never
                            # extend the old permit or extrapolate motion.
                            end_basis=basis(profile)
                            endpoint=np.array([end_basis(profile.u[len(profile.points)],i)@profile.points for i in (0,1,2)])
                            if np.max(np.abs(endpoint[1:]))>1e-7 or np.linalg.norm(endpoint[0]-goal)>1e-6:
                                raise ValueError('control_test_profile_not_stationary')
                            points=np.vstack((points,np.tile(endpoint[0],(33-len(points),1))))
                        ref=Spline(3,knots,points,execution_start,spline.traj_id)
                        arriving=execution_start+self.horizon>=profile.motion_end
                        out['tracking_reference']=dict(mode=mode,nominal_bounds=nominal_bounds(ref),
                            local_goal=ref.evaluate(ref.end).tolist(),motion_end=profile.motion_end)
                    elif mode=='governed':
                        from dynamic_obstacle_sim.tracking_reference import governed_reference
                        ref_timings = {} if getattr(self, 'trace_enabled', True) else None
                        try:
                            scale = self.tracking_scale
                            cautious = getattr(self, 'cautious_crossing', False)
                            if cautious:
                                scale = crossing_scale(scale, state, [] if multi else prediction['obstacles'],
                                                       spline.points[0], goal)
                            if getattr(self, 'known_braking', False):
                                if free_grid is None:
                                    raise ValueError('known_free_evidence_required')
                                ray = state[1] if np.linalg.norm(state[1]) > .05 else goal-state[0]
                                # Start at the leading body surface; the camera cannot
                                # observe voxels occupied by the vehicle itself.
                                edge = free_grid.body_extent * ray / max(np.linalg.norm(ray), 1e-9)
                                distance = free_grid.body_extent + free_grid.known_distance(state[0]+edge, ray)
                                out['known_distance'] = float(distance)
                                available = max(0., distance-free_grid.body_extent-self.static_margin)
                                scale = min(scale, math.sqrt(2*solve_acc*available)/self.nominal_speed)

                            bias = self._blind_crossing_velocity(prediction, state, goal) if multi else None
                            early_exit = bias is not None and self._blind_exit.early
                            bias_duration = (self.nominal_acc / self.nominal_jerk
                                             if early_exit else self.horizon)
                            if bias is not None:
                                out['blind_exit_velocity'] = bias.tolist()

                            def reference_at(factor):
                                return governed_reference(spline,execution_start,state,self.horizon,goal,
                                    self.nominal_speed,self.nominal_acc,self.nominal_jerk,factor,
                                    self.tracking_measured,deadline=deadline,timings=ref_timings,
                                    preferred_velocity=bias, preferred_duration=bias_duration,
                                    z_bounds=getattr(self, 'z_bounds', None), max_acc_z=self.max_acc_z)

                            ref,info = reference_at(scale)
                            if multi and cautious:
                                # Record conflict weight for telemetry, but do not crush the
                                # reference speed before the QP attempts lateral passing.
                                weight = conflict_weight(ref, prediction, self.radius+self.margin)
                                out['crossing_conflict_weight'] = weight
                        except ValueError as exc:
                            if str(exc) == 'compute_budget_exceeded':
                                out['budget_exit_phase'] = 'governed_reference'
                            raise
                        if ref_timings is not None:
                            info['sub_timings_ms'] = ref_timings
                        out['tracking_reference']=dict(info,mode=mode,applied_scale=scale)
                        arriving=False
                        if previous is not None and previous.start <= execution_start < previous.end:
                            step = ref.u[4] - ref.u[3]
                            shift = int(round((execution_start - previous.start) / step))
                            if (previous.points.shape == ref.points.shape
                                    and np.allclose(previous.u, ref.u, atol=1e-9, rtol=0)
                                    and 0 < shift < len(ref.points) - 3
                                    and abs(execution_start - previous.start - shift * step) < 1e-8):
                                tail = previous.points[-1] + np.arange(1, shift + 1)[:, None] * (previous.points[-1] - previous.points[-2])
                                warm = np.vstack((previous.points[shift:], tail))
                                warm[:3] = ref.points[:3]
                            else:
                                from dynamic_obstacle_sim.rolling_reference import template
                                _, _, times, design, _, _, inverse = template(float(self.horizon))
                                guess = ref.evaluate_many(execution_start + times)
                                overlap = execution_start + times <= previous.end
                                if np.any(overlap):
                                    t_ov = np.clip(execution_start + times[overlap], previous.start, previous.end)
                                    guess[overlap] = previous.evaluate_many(t_ov)
                                warm = (inverse @ np.vstack((design.T @ guess, state)))[:len(ref.points)]
                    else:
                        ref,warm,arriving=rolling_reference(spline,execution_start,state,self.horizon,goal,previous)
                    if arriving: ref.terminal_goal=np.asarray(goal,float)
                out['solve_prediction']=prediction
                out['reference'] = ref
                if np.min(np.diff(ref.u)) < 1e-4:
                    raise ValueError('candidate_knots_too_close')
                if ref.end-ref.start < .5:
                    raise ValueError('candidate_window_too_short')
                b = basis(ref)
                for order, limit, reason in ((1, self.max_speed, 'fixed_endpoint_speed_exceeds_limit'),
                                             (2, self.max_acc, 'fixed_endpoint_acceleration_exceeds_limit')):
                    if np.max(np.abs(b(ref.u[3],order)@ref.points)) > limit+1e-5:
                        raise ValueError(reason)
            args = (ref, prediction, now, self.radius, self.margin, solve_speed, solve_acc, self.max_age, free_grid, self.frame)
            if self.feasible_reference and state is not None and getattr(ref,'terminal_goal',None) is None:
                d1,d2,_,_=fixed_qp_matrices(tuple(ref.u))
                if (np.max(np.abs(d1@ref.points)) > self.max_speed+1e-5 or
                        np.max(np.abs(d2@ref.points)) > self.max_acc+1e-5):
                    with measured(timings,'trajectory_prepare'):
                        with trace.phase('reference_projection'):
                            points,projection=self.reference_projector.project(
                                ref,d1,d2,self.max_speed,self.max_acc,deadline-.015)
                    out['reference_projection']=projection
                    if points is not None and time.perf_counter()+.005<deadline:
                        try:
                            projected=Spline(3,ref.u,points,ref.start,ref.traj_id)
                            with trace.phase('projected_reference_full_verify'):
                                projected_good,projected_stats=verify(projected,projected,prediction,now,
                                    self.radius,self.margin,self.max_speed,self.max_acc,self.max_age,
                                    free_grid,self.frame,timings=timings,max_acc_z=self.max_acc_z)
                            progress=float(np.linalg.norm(projected.evaluate(projected.end)-projected.evaluate(projected.start)))
                            if (projected_good and projected_stats['clearance_lower_bound']>.08 and
                                    progress>.05 and time.perf_counter()+.005<deadline):
                                out.update(status='DYNAMIC_CANDIDATE',reason='projected_reference_passes_full_checks',
                                    reference=projected,candidate=projected,dynamic_verified=True,
                                    baseline_status=projected_stats['dynamic_report']['status'],
                                    baseline_clearance=projected_stats['clearance_lower_bound'],**projected_stats)
                                return out
                            projection['verify_status']='failed_or_no_progress'
                        except (ValueError,TypeError,KeyError) as error:
                            projection['verify_status']='error:'+str(error)
            budget(0.0, 'post_trajectory_prepare')
            with trace.phase('baseline_verify'):
                try:
                    good, stats = verify(ref, *args, max_acc_z=self.max_acc_z, timings=timings, deadline=deadline)
                except ValueError as exc:
                    if str(exc) == 'compute_budget_exceeded':
                        out['budget_exit_phase'] = 'baseline_verify'
                    raise
            out['baseline_status'] = stats['dynamic_report']['status']
            out['baseline_clearance'] = stats['clearance_lower_bound']
            out['static_reason'] = stats['static_reason']
            out['endpoint_clearance'] = [min((float(signed_distance(ref.evaluate(t)-boxes(prediction,o,[t])[0][0],
                boxes(prediction,o,[t])[1][0]))
                -self.radius-self.margin for o in prediction['obstacles']), default=math.inf)
                for t in (ref.start, ref.end)]
            aim=None
            threshold=.08
            reserve=.02
            prior=None
            history=None
            risk_ok=True
            if multi and state is not None:
                prior=getattr(self,'_last_forecast',None)
                self._update_track_history(prediction)
                history=self._track_history
                out['closest_track']=stats['dynamic_report'].get('closest_obstacle_id')
                reserve,aim=self._planning_reserve(ref,prediction,state,prior,out,history=history)
                threshold=max(threshold,out.get('planning_reserve_m',.02))
                risk_ok=out.get('planning_risk_margin_m',math.inf)>0.
                self._last_forecast=prediction
            # The CV box can drift out of the corridor after observation loss.
            # Attempt a verified exit even when the baseline clears that box.
            if early_exit:
                risk_ok = False
            if good and stats['clearance_lower_bound']>threshold and risk_ok:
                out.update(status='GOAL_HOLD' if stats['goal_hold'] else 'UNCHANGED_CANDIDATE', reason=('baseline_passes_static_and_dynamic_checks'
                           if free_grid is not None else 'baseline_passes_dynamic_checks'),
                           candidate=ref, dynamic_verified=True, **stats)
                return out
            if multi and good and stats['clearance_lower_bound']>0.:
                # Keep an already-verified baseline as fallback so a failed QP search
                # does not discard a safe trajectory and drop into blind CONTINUATION.
                ref_prog = float((ref.evaluate(ref.end) - ref.evaluate(ref.start)) @ (
                    (ref.evaluate(ref.end) - ref.evaluate(ref.start)) / max(float(np.linalg.norm(ref.evaluate(ref.end) - ref.evaluate(ref.start))), 1e-8)))
                best_fallback = (ref_prog, dict(
                    status='GOAL_HOLD' if stats['goal_hold'] else 'UNCHANGED_CANDIDATE',
                    reason=('baseline_fallback_after_qp_search'
                            if free_grid is not None else 'baseline_fallback_dynamic_only'),
                    candidate=ref, dynamic_verified=True, **stats))
            if getattr(self,'tracking_mode','off')=='controller_test':
                # G1 must identify the prescribed controller response, never
                # silently replace its profile with a QP-generated curve.
                out['control_test_verification']=stats
                raise ValueError('control_test_full_verification_failed')
            if out['endpoint_clearance'][0]<=0:
                raise ValueError('initial_state_in_dynamic_risk')
            corridor_seed = ref.points
            if free_grid is not None and not stats['static_verified']:
                out['static_conflict']=free_grid.last_verify_detail
                if free_grid.last_verify_detail and free_grid.last_verify_detail['layer']=='boundary':raise ValueError('static_outside_map')
                # For uniform governed splines only the first three controls
                # fix the C2 boundary. Grow a certified box from their hull.
                # This degenerate seed is never a candidate or a warm start.
                if not multi or state is None or not out['static_conflict']:
                    raise ValueError('static_seed_intersects_occupied_or_boundary')
                # A box enclosing every jerk-limited position at a single
                # future instant suffices to disprove feasibility. Include
                # solver tolerances for all three initial derivatives.
                dt = min(1., ref.end - ref.start)
                middle = state[0] + state[1]*dt + .5*state[2]*dt**2
                spread = (self.nominal_jerk + 1e-5)*dt**3/6 + 3e-5
                lo = np.floor((middle - spread - free_grid.origin)/free_grid.resolution).astype(int)
                hi = np.floor((middle + spread - free_grid.origin)/free_grid.resolution).astype(int)
                if np.all(lo >= 0) and np.all(hi < free_grid.shape):
                    region = tuple(slice(a, b+1) for a, b in zip(lo, hi))
                    if not free_grid.center_free[region].any():
                        raise ValueError('static_reachable_set_blocked')
                corridor_seed = ref.points.copy()
                corridor_seed[3:] = ref.points[2]
                if not free_grid.free_box(*free_grid.indices(corridor_seed[:3])):
                    raise ValueError('static_seed_intersects_occupied_or_boundary')
                out['corridor_seed'] = 'fixed_c2_hull'
            budget()
            with measured(timings, 'qp_build'):
                with trace.phase('fixed_and_objective'):
                    n = len(ref.points)
                    knots_key = tuple(ref.u)
                    arriving_flag = getattr(ref, 'terminal_goal', None) is not None
                    d1, d2, h3, objective = fixed_qp_matrices(knots_key)
                    (base_a_static, base_reduced_static, base_nonzero_static, free, reduced_p,
                     d3_len, jerk, transfer, transfer_dense, base_reduced_static_jerk) = static_qp_base(
                        knots_key, arriving_flag, governed)
                    target = ref.points.ravel()
                    eq = np.array([b(ref.u[3], nu) for nu in (0, 1, 2)])
                    endpoints = (eq @ ref.points).ravel()
                    if arriving_flag:
                        endpoints = np.r_[endpoints, ref.terminal_goal, np.zeros(6)]
                    low = [target - self.displacement, endpoints,
                           np.full(len(d1) * 3, -solve_speed), np.full(len(d2) * 3, -solve_acc)]
                    high = [target + self.displacement, low[1], np.full(len(d1) * 3, solve_speed),
                            np.full(len(d2) * 3, solve_acc)]
                    if self.max_acc_z is not None:
                        low[3][2::3] = -min(solve_acc, self.max_acc_z)
                        high[3][2::3] = min(solve_acc, self.max_acc_z)
                    z_bounds = getattr(self, 'z_bounds', None)
                    if z_bounds is not None:
                        z_lo, z_hi = float(z_bounds[0]), float(z_bounds[1])
                        # Enforce cruise altitude corridor on free control points while
                        # preserving exact C2 initial boundary points [0..2].
                        low[0][11::3] = np.maximum(low[0][11::3], z_lo)
                        high[0][11::3] = np.minimum(high[0][11::3], z_hi)
                        high[0][11::3] = np.maximum(high[0][11::3], low[0][11::3])
                        # Coordinate QP free acceleration with TrackingGovernor throttle so
                        # lateral sprints cannot keep inflating tracking error during recovery.
                        if self.tracking_scale < 0.75:
                            acc_cap = max(0.25, solve_acc * max(0.55, float(self.tracking_scale)))
                            low[3][3:] = np.maximum(low[3][3:], -acc_cap)
                            high[3][3:] = np.minimum(high[3][3:], acc_cap)
                    if governed:
                        low.append(np.full(d3_len * 3, -self.nominal_jerk))
                        high.append(np.full(d3_len * 3, self.nominal_jerk))
                        # MVP04 follows the +X mission axis. A lateral detour
                        # can mask longitudinal reversal in the end-point score.
                        if (multi and z_bounds is not None and not arriving_flag
                                and goal[0] - state[0, 0] > .5):
                            low[-1][0] = first_forward_jerk(
                                state[1, 0], state[2, 0], ref.u[4] - ref.u[3], self.nominal_jerk)
                    controls_arr, times_arr = span_matrices_packed(ref, model_breakpoints(prediction))
                    # Solve displacements about the reference, keeping physical residual
                    # scales independent of the world's absolute position.
                    fixed = target.copy()
                    if arriving_flag:
                        fixed[-9:] = np.tile(ref.terminal_goal, 3)
                    preferred = target
                    if early_exit:
                        # Favor one body extent of progress into the clear side.
                        # Keep the C2 boundary, displacement bounds and all
                        # obstacle constraints anchored to the original reference.
                        shift = (self.radius + self.margin) * bias / np.linalg.norm(bias)
                        preferred = (ref.points + np.linspace(0., 1., n)[:, None]**2 * shift).ravel()
                    if (governed and getattr(self, 'cautious_crossing', False)
                            and not multi and any(crossing_ahead(state[0], goal, o)
                                                  for o in prediction['obstacles'])):
                        # Legacy single-obstacle cautious crossing pullback (disabled in
                        # forward_multi so the QP tracks forward progress while weaving).
                        along = np.asarray(goal) - state[0]
                        along /= max(np.linalg.norm(along), 1e-9)
                        preferred = (ref.points - np.linspace(0., 1., n)[:, None] * along).ravel()
                    # In forward_multi, reduced_q is finalized after lateral direction is known.
                    reduced_q = (2 * objective @ fixed - 2 * h3 @ preferred)[free]
                    if transfer is not None:
                        reduced_q = transfer.T @ reduced_q
            corridor_matrices = []
            if free_grid is not None:
                with measured(timings, 'corridor_build'):
                    spans_for_corridors = [(controls_arr[i], times_arr[i]) for i in range(len(controls_arr))]
                    corridors = free_grid.corridors(spans_for_corridors, corridor_seed, self.displacement, deadline - .015)
                out['corridor_count'] = len(corridors)
                with measured(timings, 'qp_build'):
                    eye_n = np.eye(n)
                    for control, lower_c, upper_c in corridors:
                        # Intersect identity corridors directly with the existing I_{3n} displacement box
                        # (100% mathematically identical feasible set, avoids 90 duplicate rows in A).
                        if control.shape == (n, n) and np.array_equal(control, eye_n):
                            low[0] = np.maximum(low[0], np.tile(lower_c, n))
                            high[0] = np.minimum(high[0], np.tile(upper_c, n))
                        else:
                            corridor_matrices.append(np.kron(control, np.eye(3)))
                            low.append(np.tile(lower_c, len(control)))
                            high.append(np.tile(upper_c, len(control)))
            direction = ref.evaluate(ref.end)-ref.evaluate(ref.start)
            dir_norm = float(np.linalg.norm(direction))
            dir_hat = direction / dir_norm if dir_norm > 1e-8 else np.array([1., 0., 0.])
            lateral = np.cross(direction, [0., 0., 1.])
            if np.linalg.norm(lateral) < 1e-8:
                lateral = np.array([1., 0., 0.])
            lateral /= np.linalg.norm(lateral)
            yield_dir = -dir_hat
            behind_dir = None
            behind_lat = None
            fast_crossing = False
            best_obs_dist = math.inf
            for o in prediction['obstacles']:
                vel = np.asarray(o.get('velocity', [0., 0., 0.]), float)
                v_norm = float(np.linalg.norm(vel))
                if v_norm > 0.05:
                    rel_o = np.asarray(o['position'], float) - ref.evaluate(ref.start)
                    ahead_o = float(rel_o @ dir_hat)
                    dist_o = float(np.linalg.norm(rel_o[:2]))
                    if not multi:
                        v_hat = -vel / v_norm
                        comb = 0.7 * yield_dir + 0.7 * v_hat
                        c_norm = float(np.linalg.norm(comb))
                        behind_dir = comb / c_norm if c_norm > 1e-8 else v_hat
                        if v_norm >= solve_speed * 0.9:
                            fast_crossing = True
                        break
                    elif ahead_o > -0.3 and dist_o < best_obs_dist:
                        best_obs_dist = dist_o
                        v_lat_comp = float(vel @ lateral)
                        if abs(v_lat_comp) > 0.05:
                            behind_lat = (-1.0 if v_lat_comp > 0.0 else 1.0) * lateral
                        else:
                            # Obstacle moving nearly parallel to path: pass on clearer side
                            obs_lat = float(rel_o @ lateral)
                            behind_lat = (-1.0 if obs_lat >= 0.0 else 1.0) * lateral
            shape = np.sin(np.linspace(0, .75*np.pi, n))**2
            shape[:3] = 0
            if arriving_flag:shape[-3:]=0
            relief_shape = np.minimum(1.0, np.linspace(0.0, 1.0, n) / 0.15)
            relief_shape[:3] = 0.0
            if arriving_flag:
                relief_shape[-3:] = 0.0
            if aim is not None:
                relative,deficit,worst_k,aim_track=aim
                # A local, signed offset only on the clearer side at worst risk.
                # Zero at fixed endpoints. No reduction of longitudinal speed.
                lat_rel=float(relative[worst_k] @ lateral)
                obs_vlat = float(np.asarray(aim_track.get('velocity', [0.0, 0.0, 0.0]), float) @ lateral)
                if getattr(self, 'z_bounds', None) is not None and abs(obs_vlat) > 0.15 and abs(lat_rel) < 0.8:
                    # Pass behind a clearly crossing obstacle rather than racing ahead of its nose.
                    side_sign = -1.0 if obs_vlat > 0.0 else 1.0
                elif abs(lat_rel) > 0.05:
                    side_sign = 1.0 if lat_rel > 0.0 else -1.0
                else:
                    side_sign = -1.0 if obs_vlat > 0.0 else 1.0
                offset=(side_sign*deficit*relief_shape)[:,None]*lateral
                preferred=(ref.points+offset).ravel()
                reduced_q=(2*objective@fixed-2*h3@preferred)[free]
                if transfer is not None:
                    reduced_q=transfer.T@reduced_q
            # Multi-obstacle velocity-aware weave seed: nudge each control point laterally
            # behind each conflicting obstacle near its closest approach along the horizon.
            weave_qseed = None
            if multi and prediction['obstacles']:
                ctrl_times = np.linspace(ref.start, ref.end, n)
                weave_offset = np.zeros((n, 3), dtype=float)
                any_nudge = False
                for o in prediction['obstacles']:
                    c_ctrl, s_ctrl = boxes(prediction, o, ctrl_times)
                    rel_ctrl = ref.points - c_ctrl
                    dists = np.linalg.norm(rel_ctrl[:, :2], axis=1)
                    k_min = int(np.argmin(dists))
                    if dists[k_min] < self.displacement + self.radius + self.margin + 0.5 * float(np.max(s_ctrl[k_min, :2])):
                        vel = np.asarray(o.get('velocity', [0., 0., 0.]), float)
                        v_lat_comp = float(vel @ lateral)
                        if abs(v_lat_comp) > 0.05:
                            side = -1.0 if v_lat_comp > 0.0 else 1.0
                        else:
                            side = -1.0 if float(rel_ctrl[k_min] @ lateral) < 0.0 else 1.0
                        dt_k = ctrl_times - ctrl_times[k_min]
                        bump = np.exp(-0.5 * (dt_k / 0.85) ** 2) * shape
                        weave_offset += (bump * side)[:, None] * lateral[None, :]
                        any_nudge = True
                if any_nudge:
                    max_mag = float(np.max(np.linalg.norm(weave_offset, axis=1)))
                    if max_mag > 1e-6:
                        weave_qseed = ref.points + weave_offset * (self.displacement / max(max_mag, 1.0))
                        weave_qseed[:3] = ref.points[:3]
                        if arriving_flag:
                            weave_qseed[-3:] = ref.points[-3:]
            if multi:
                ref_progress = float((ref.points[-1] - ref.points[0]) @ dir_hat)
                warm_advancing = (
                    warm is not None
                    and ref_progress > 0.05
                    and float((warm[-1] - warm[0]) @ dir_hat) >= 0.20 * ref_progress
                )
                seeds, names = [], []
                if warm_advancing:
                    seeds.append(None); names.append('previous')
                if weave_qseed is not None:
                    seeds.append(weave_qseed); names.append('weave')
                if behind_lat is not None:
                    seeds.extend([behind_lat, -behind_lat])
                    names.extend(['behind_lat', 'ahead_lat'])
                else:
                    seeds.extend([lateral, -lateral])
                    names.extend(['right', 'left'])
                seeds.append(np.zeros(3)); names.append('reference')
                if warm is not None and not warm_advancing:
                    seeds.append(None); names.append('previous')
                if getattr(self, 'z_bounds', None) is None:
                    seeds.extend([np.array([0., 0., 1.]), np.array([0., 0., -1.]), yield_dir])
                    names.extend(['up', 'down', 'yield'])
                else:
                    seeds.append(yield_dir)
                    names.append('yield')
            elif fast_crossing and governed and float(dir_hat @ (b(ref.u[3], 1) @ ref.points)) > 0.1:
                seeds = [yield_dir] + ([None] if warm is not None else []) + ([behind_dir] if behind_dir is not None else []) + [np.zeros(3), lateral, -lateral, np.array([0., 0., 1.]), np.array([0., 0., -1.])]
                names = ['yield'] + (['previous'] if warm is not None else []) + (['behind'] if behind_dir is not None else []) + ['reference', 'right', 'left', 'up', 'down']
            elif warm is not None:
                seeds = [None, yield_dir] + ([behind_dir] if behind_dir is not None else []) + [np.zeros(3), lateral, -lateral, np.array([0., 0., 1.]), np.array([0., 0., -1.])]
                names = ['previous', 'yield'] + (['behind'] if behind_dir is not None else []) + ['reference', 'right', 'left', 'up', 'down']
            else:
                seeds = [np.zeros(3), yield_dir]
                names = ['reference', 'yield']
                if behind_dir is not None:
                    seeds.append(behind_dir)
                    names.append('behind')
                seeds.extend([lateral, -lateral, np.array([0., 0., 1.]), np.array([0., 0., -1.])])
                names.extend(['right', 'left', 'up', 'down'])
            # Static/corridor rows and reference shift are identical for every seed.
            with trace.phase('shared_constraint_assembly'):
                base_l = np.concatenate(low)
                base_u = np.concatenate(high)
                if corridor_matrices:
                    corr_dense = np.vstack(corridor_matrices)
                    corr_a = sparse.csc_matrix(corr_dense)
                    base_a = sparse.vstack((base_a_static, corr_a), format='csc')
                    corr_free = corr_dense[:, free]
                    corr_nonzero = np.any(corr_free != 0.0, axis=1)
                    base_nonzero = np.r_[base_nonzero_static, corr_nonzero]
                    base_shift = np.r_[base_a_static @ fixed, corr_dense @ fixed]
                    if np.any((base_l - base_shift)[~base_nonzero] > 1e-5) or np.any((base_u - base_shift)[~base_nonzero] < -1e-5):
                        raise ValueError('fixed_control_boundary_infeasible')
                    corr_red_dense = corr_free[corr_nonzero]
                    if transfer is not None:
                        corr_red_t = sparse.csc_matrix(corr_red_dense @ transfer_dense)
                        base_reduced_t = sparse.vstack((base_reduced_static_jerk, corr_red_t), format='csc')
                        base_reduced_t.sort_indices()
                    else:
                        base_reduced_t = sparse.vstack((base_reduced_static, sparse.csc_matrix(corr_red_dense)), format='csc')
                        base_reduced_t.sort_indices()
                else:
                    base_a = base_a_static
                    base_nonzero = base_nonzero_static
                    base_shift = base_a_static @ fixed
                    if np.any((base_l - base_shift)[~base_nonzero] > 1e-5) or np.any((base_u - base_shift)[~base_nonzero] < -1e-5):
                        raise ValueError('fixed_control_boundary_infeasible')
                    base_reduced_t = base_reduced_static_jerk if transfer is not None else base_reduced_static
                base_rl = (base_l - base_shift)[base_nonzero]
                base_ru = (base_u - base_shift)[base_nonzero]
                initial_p = b(ref.u[3]) @ ref.points
                initial_v = b(ref.u[3], 1) @ ref.points
                initial_a = b(ref.u[3], 2) @ ref.points
                box_lo = low[0].reshape(n, 3)
                box_hi = high[0].reshape(n, 3)
            with trace.phase('prediction_geometry'):
                base_pad_levels = ([('const', self.radius + self.margin + .10),
                                    ('const', self.radius + self.margin + .02),
                                    ('const', self.radius + self.margin + .005)]
                                   if multi else [('const', self.radius + self.margin + .10)])
                disp_pad = self.displacement + self.radius + self.margin + (.65 if multi else .10)
                n_spans = len(controls_arr)
                hulls = np.einsum('kjn,nd->kjd', controls_arr, ref.points)
                hull_min = hulls.min(axis=1)
                hull_max = hulls.max(axis=1)
                mid_controls = np.tensordot(np.array([1., 3., 3., 1.]) / 8.0, controls_arr, axes=([0], [1]))
                flat_times = times_arr.ravel()
                obs_geometry = []
                has_risk_pad = False
                for obs_idx, o in enumerate(prediction['obstacles']):
                    budget()
                    centers_all, sizes_all = boxes(prediction, o, flat_times)
                    centers_k = centers_all.reshape(n_spans, 4, 3)
                    sizes_k = sizes_all.reshape(n_spans, 4, 3)
                    half_k = sizes_k * 0.5
                    active_mask = ~(
                        np.any(hull_max + disp_pad < (centers_k - half_k).min(axis=1), axis=1)
                        | np.any(hull_min - disp_pad > (centers_k + half_k).max(axis=1), axis=1)
                    )
                    active_idx = np.flatnonzero(active_mask)
                    if len(active_idx) == 0:
                        continue
                    c_act = centers_k[active_idx]
                    s_act = sizes_k[active_idx]
                    s_max = s_act.max(axis=1)
                    obs_mids = 0.5 * (c_act[:, 0, :] + c_act[:, -1, :])
                    t_act = times_arr[active_idx]
                    dt_03 = t_act[:, (0, 3)] - ref.start
                    u_info = None
                    if multi:
                        t_mid = 0.5 * (t_act[:, 0] + t_act[:, 3])
                        u_mid = planning_uncertainty(history, prior, prediction, o, t_mid, ref.start)
                        u_info = (t_mid, u_mid)
                        if float(u_mid[0].max()) > 1e-4:
                            has_risk_pad = True
                    obs_geometry.append((obs_idx, active_idx, c_act, s_max, obs_mids, dt_03, u_info))
                pad_levels = ([('risk', 1.0), ('risk', 0.5)] + base_pad_levels
                              if (multi and has_risk_pad) else base_pad_levels)
            out['seed_schedule']=[]
            ref_progress_check = float((ref.evaluate(ref.end) - ref.evaluate(ref.start)) @ dir_hat)
            pad_trials = [(pmode, pval, s_name, sd) for pmode, pval in pad_levels for s_name, sd in zip(names, seeds)]
            seen_seeds=set()
            prev_tier = None
            qp_found = False
            best_verified = None
            verified_count = 0
            goal_hat = dir_hat
            if goal is not None and state is not None:
                gv = np.asarray(goal, float) - state[0]
                gn = float(np.linalg.norm(gv))
                if gn > 1e-8:
                    goal_hat = gv / gn
            for cur_mode, cur_pad, seed_name, seed in pad_trials:
                cur_tier = (cur_mode, cur_pad)
                if prev_tier is not None and cur_tier != prev_tier:
                    if best_verified is not None:
                        out.update(**best_verified[1])
                        return out
                    if qp_found:
                        break
                    seen_seeds.clear()
                pad = cur_pad
                prev_tier = cur_tier
                if best_verified is not None and seed_name == 'yield':
                    continue
                with trace.phase('seed_total',seed_name):
                    remaining = work_budget-(time.perf_counter()-began)
                    if remaining <= .015:
                        if best_verified is not None:
                            out.update(**best_verified[1])
                            return out
                        if best_fallback is not None:
                            break
                        raise ValueError('compute_budget_exceeded')
                    with measured(timings, 'qp_build'):
                        with trace.phase('constraint_generation', seed_name):
                            if seed is None:
                                qseed = warm
                            elif getattr(seed, 'ndim', 1) == 2:
                                qseed = seed
                            else:
                                qseed = ref.points+shape[:, None]*self.displacement*seed
                            signature=qseed.tobytes()
                            if signature in seen_seeds:
                                out['seed_schedule'].append(dict(seed=seed_name,decision='duplicate_exact_seed'));continue
                            seen_seeds.add(signature)
                            out['seed_schedule'].append(dict(seed=seed_name,decision='admitted',remaining_ms=remaining*1000,reserved_ms=15.))
                            unreachable = False
                            block_rows = []
                            block_lowers = []
                            block_keys = []
                            for obs_idx, active_idx, c_act, s_max, obs_mids, dt_03, u_info in obs_geometry:
                                budget()
                                q_mids = mid_controls[active_idx] @ qseed
                                normals = _separating_normals_batch(q_mids - obs_mids, s_max)
                                if seed_name == 'yield':
                                    ahead = ((obs_mids - initial_p) @ dir_hat) > 0.0
                                    normals[ahead] = yield_dir
                                elif seed_name == 'behind' and behind_dir is not None:
                                    ahead = ((obs_mids - initial_p) @ dir_hat) > 0.0
                                    normals[ahead] = behind_dir
                                supp = np.einsum('kd,kd->k', np.abs(normals), s_max * 0.5)
                                if cur_mode == 'risk' and u_info is not None:
                                    t_mid, u_mid = u_info
                                    res_m = out.get('planning_reserve_m', 0.02)
                                    risk_scale = float(cur_pad)
                                    sig_mid = risk_scale * directional_uncertainty(normals, t_mid, ref.start, *u_mid)
                                    pad_mid = self.radius + self.margin + np.maximum(0.10, res_m + sig_mid)
                                else:
                                    pad_mid = pad
                                # Endpoint plane reachability check for index in (0, 3) using governed limits.
                                vel_proj = np.sign(normals) * initial_v[None, :]
                                t_ramp_max = np.maximum(0.0, (solve_speed - vel_proj) / solve_acc)
                                max_reach_0 = normals @ initial_p
                                abs_normals = np.abs(normals)
                                for ep_i, c_ep in ((0, c_act[:, 0, :]), (1, c_act[:, 3, :])):
                                    dt_ep = dt_03[:, ep_i]
                                    ramp = np.minimum(dt_ep[:, None], t_ramp_max)
                                    reachable = (vel_proj * ramp
                                                 + 0.5 * solve_acc * ramp * ramp
                                                 + solve_speed * (dt_ep[:, None] - ramp))
                                    required = np.einsum('kd,kd->k', normals, c_ep) + pad_mid + supp
                                    max_reach = max_reach_0 + np.einsum('kd,kd->k', abs_normals, reachable)
                                    if multi:
                                        # Integrate the existing per-axis jerk constraint
                                        # from the fixed C2 boundary, and intersect with static/displacement box.
                                        bound=(max_reach_0+(normals@initial_v)*dt_ep
                                               +.5*(normals@initial_a)*dt_ep**2
                                               +abs_normals.sum(axis=1)*self.nominal_jerk*dt_ep**3/6)
                                        max_reach=np.minimum(max_reach,bound+1e-5)
                                        c_ep_w = controls_arr[active_idx, 0 if ep_i == 0 else 3, :]
                                        w_pos = np.maximum(c_ep_w, 0.0)
                                        w_neg = np.minimum(c_ep_w, 0.0)
                                        ep_hi = w_pos @ box_hi + w_neg @ box_lo
                                        ep_lo = w_pos @ box_lo + w_neg @ box_hi
                                        box_reach = (np.einsum('kd,kd->k', np.maximum(normals, 0.0), ep_hi)
                                                     + np.einsum('kd,kd->k', np.minimum(normals, 0.0), ep_lo))
                                        max_reach = np.minimum(max_reach, box_reach + 1e-5)
                                    bad = np.flatnonzero(required > max_reach + 1e-7)
                                    if len(bad) > 0:
                                        bi = int(bad[0])
                                        unreachable = (float(dt_ep[bi]), float(required[bi]), float(max_reach[bi]))
                                        break
                                if unreachable:
                                    break
                                r_blk = (controls_arr[active_idx, :, :, None] * normals[:, None, None, :]).reshape(len(active_idx), 4, n * 3)
                                l_blk = np.einsum('kjd,kd->kj', c_act, normals) + (pad_mid + supp)[:, None]
                                block_rows.append(r_blk)
                                block_lowers.append(l_blk)
                                block_keys.append((active_idx, obs_idx))
                            if unreachable:
                                dt_u, req_u, reach_u = unreachable
                                out['attempts'].append(f'{seed_name}: pruned_unreachable_separation_plane(dt={dt_u:.3f},req={req_u:.4f},reach={reach_u:.4f})')
                                continue
                        budget()
                        with trace.phase('matrix_stack_reduce_csc', seed_name) as matrix_event:
                            if not block_rows:
                                dynamic_dense = np.empty((0, n * 3), dtype=float)
                                dynamic_l = np.empty(0, dtype=float)
                            elif len(block_rows) == 1:
                                dynamic_dense = block_rows[0].reshape(-1, n * 3)
                                dynamic_l = block_lowers[0].ravel()
                            else:
                                # Preserve exact (span_idx, obs_idx) row ordering for multi-obstacle equivalence.
                                sort_pairs = np.concatenate([
                                    idx * len(obs_geometry) + o_i for idx, o_i in block_keys
                                ])
                                order = np.argsort(sort_pairs, kind='mergesort')
                                dynamic_dense = np.concatenate(block_rows, axis=0)[order].reshape(-1, n * 3)
                                dynamic_l = np.concatenate(block_lowers, axis=0)[order].ravel()
                            dynamic_u = np.full(len(dynamic_l), np.inf)
                            shifted_l = dynamic_l - dynamic_dense @ fixed if len(dynamic_l) else dynamic_l
                            shifted_u = dynamic_u
                            dyn_free = dynamic_dense[:, free]
                            nonzero = np.any(dyn_free != 0.0, axis=1)
                            if np.any(shifted_l[~nonzero] > 1e-5) or np.any(shifted_u[~nonzero] < -1e-5):
                                out['attempts'].append(seed_name + ': fixed_control_boundary_infeasible'); continue
                            if np.any(nonzero):
                                dyn_red = dyn_free[nonzero]
                                if transfer is not None:
                                    dyn_red_sp = sparse.csc_matrix(dyn_red @ transfer_dense)
                                else:
                                    dyn_red_sp = sparse.csc_matrix(dyn_red)
                                aa = sparse.vstack((base_reduced_t, dyn_red_sp), format='csc')
                                aa.sort_indices()
                            else:
                                aa = base_reduced_t
                            rl = np.r_[base_rl, shifted_l[nonzero]]
                            ru = np.r_[base_ru, shifted_u[nonzero]]
                            matrix_event.update(n=aa.shape[1], m=aa.shape[0], A_nnz=aa.nnz, P_nnz=reduced_p.nnz)
                        # Leave numerical room only in movable inequality rows. Fixed C2
                        # boundary rows keep their exact physical limits, including 1 m/s.
                        interior=ru-rl>2e-4
                        rl=rl+np.where(interior & np.isfinite(rl),1e-4,0.)
                        ru=ru-np.where(interior & np.isfinite(ru),1e-4,0.)
                        seed_q = reduced_q
                        if multi and seed_name == 'yield' and behind_lat is not None:
                            # Break 1D straight-line zero-velocity degeneracy on yield fallback.
                            pref_y = (ref.points + (0.06 * shape)[:, None] * behind_lat[None, :]).ravel()
                            seed_q = (2 * objective @ fixed - 2 * h3 @ pref_y)[free]
                            if transfer is not None:
                                seed_q = transfer.T @ seed_q
                        elif (multi and aim is not None
                              and seed_name in ('behind_lat', 'ahead_lat', 'weave', 'right', 'left')):
                            # Align local lateral relief with the tested seed's corridor side
                            # so a stale dipped source reference does not pull escape seeds back.
                            seed_lat_disp = (qseed - ref.points) @ lateral
                            seed_sign = np.sign(seed_lat_disp)
                            pref_s = (ref.points + (seed_sign * aim[1] * relief_shape)[:, None] * lateral[None, :]).ravel()
                            seed_q = (2 * objective @ fixed - 2 * h3 @ pref_s)[free]
                            if transfer is not None:
                                seed_q = transfer.T @ seed_q
                        active_set = governed and getattr(self, 'active_set_qp', False)
                        if active_set:
                            warm_x_used = False
                            remaining = deadline - time.perf_counter() - .015
                            if remaining <= .001:
                                raise ValueError('compute_budget_exceeded')
                        else:
                            key=(tuple(free),aa.shape,aa.indptr.tobytes(),aa.indices.tobytes(),
                                 reduced_p.shape,reduced_p.indptr.tobytes(),reduced_p.indices.tobytes(),reduced_p.data.tobytes())
                            self.solver=self.workspaces.pop(key,None)
                            if self.solver is None:
                                self.solver=osqp.OSQP()
                                with trace.phase('osqp_setup',seed_name):
                                    self.solver.setup(P=reduced_p,q=seed_q,A=aa,l=rl,u=ru,verbose=False,
                                        eps_abs=1e-6,eps_rel=1e-5,max_iter=4000,polishing=True,
                                        rho=0.03,adaptive_rho_tolerance=2.0,adaptive_rho_interval=25)
                                self.solver_structure=key
                            else:
                                with trace.phase('osqp_update',seed_name):
                                    self.solver.update(q=seed_q,Ax=aa.data,l=rl,u=ru)
                            self.workspaces[key]=self.solver
                            while len(self.workspaces)>4:self.workspaces.popitem(last=False)
                            solver=self.solver
                            # Strict warm_x governance: inject warm_x only if feasible for current constraints.
                            warm_x_ctrl = qseed.ravel()[free] - fixed[free]
                            warm_x_vec = jerk @ warm_x_ctrl if transfer is not None else warm_x_ctrl
                            ax_warm = aa @ warm_x_vec
                            warm_x_used = bool(np.all(ax_warm >= rl - 1e-6) and np.all(ax_warm <= ru + 1e-6))
                            if warm_x_used:
                                solver.warm_start(x=warm_x_vec, y=np.zeros(aa.shape[0]))
                            else:
                                solver.warm_start(x=np.zeros(aa.shape[1]), y=np.zeros(aa.shape[0]))
                            remaining=work_budget-(time.perf_counter()-began)-.015
                            if remaining<=.001:raise ValueError('compute_budget_exceeded')
                            solver.update_settings(time_limit=min(.02 if self.budget<=.1 else .1,remaining))
                    with measured(timings, 'osqp_solve'):
                        with trace.phase('solve',seed_name):
                            if active_set:
                                solved = solve_active_set(reduced_p, seed_q, aa, rl, ru,
                                                          min(.008 if multi else .012, remaining))
                            else:
                                solved = solver.solve(raise_error=False)
                    out['solver_calls'].append(dict(backend="daqp" if active_set else "osqp",seed=seed_name,n=aa.shape[1],m=aa.shape[0],P_nnz=reduced_p.nnz,A_nnz=aa.nnz,
                        dynamic_rows=int(nonzero.sum()),coordinates='jerk' if transfer is not None else 'control',
                        status=solved.info.status,iterations=solved.info.iter,osqp_iters=int(solved.info.iter),
                        warm_x_used=warm_x_used,
                        **{k:float(getattr(solved.info,k,0.)) for k in ('setup_time','update_time','solve_time','polish_time','run_time','prim_res','dual_res')}))
                    if active_set:
                        call = out['solver_calls'][-1]
                        call['dual_res'] = None
                        call['osqp_iters'] = 0
                        if not np.isfinite(call['prim_res']):
                            call['prim_res'] = None
                    out['qp_count'] += 1
                    out['attempts'].append('%s: %s; iterations=%d; primal=%.3g; dual=%.3g; endpoint=rolling_goal_start_c2' % (
                        seed_name, solved.info.status, solved.info.iter, solved.info.prim_res,
                        solved.info.dual_res))
                    # A bounded iteration may already contain a feasible trajectory.
                    # Accept it only through the same original-unit residual and independent
                    # continuous checks; never label it as a converged optimum.
                    if solved.info.status_val not in (1,2,7,8) or solved.x is None or not np.isfinite(solved.x).all():
                        continue
                    solution=fixed.copy()
                    solution[free]+=transfer@solved.x if transfer is not None else solved.x
                    with trace.phase('original_unit_residual', seed_name):
                        res_base = base_a @ solution
                        if np.any(res_base < base_l - 1e-5) or np.any(res_base > base_u + 1e-5):
                            out['attempts'][-1] += '; rejected_constraint_residual'
                            continue
                        if len(dynamic_l):
                            res_dyn = dynamic_dense @ solution
                            if np.any(res_dyn < dynamic_l - 1e-5) or np.any(res_dyn > dynamic_u + 1e-5):
                                out['attempts'][-1] += '; rejected_constraint_residual'
                                continue
                    budget(.003)
                    candidate = Spline(3, ref.u, solution.reshape(n, 3), ref.start, ref.traj_id)
                    with trace.phase('candidate_verify', seed_name):
                        good, stats = verify(candidate, *args, max_acc_z=self.max_acc_z, timings=timings)
                        if governed:
                            from dynamic_obstacle_sim.tracking_reference import nominal_bounds
                            bounds=nominal_bounds(candidate)
                            stats['nominal_jerk_bound']=bounds[2]
                            good=good and bounds[2]<=self.nominal_jerk+1e-5
                    out['attempts'][-1] += '; verify=%s; static=%s; dynamic=%s; end_shift_m=%.4f' % (
                        good, stats['static_reason'], stats['dynamic_report']['status'],
                        np.linalg.norm(candidate.evaluate(candidate.end)-ref.evaluate(ref.end)))
                    if not good:out['attempts'][-1]+='; boundary=%.3g; speed=%.6g; acceleration=%.6g; moving=%s; full_window=%s' % (
                        stats['endpoint_error'],stats['speed_bound'],stats['acceleration_bound'],
                        stats['moving_without_internal_stop'],stats['dynamic_report']['full_window'])
                    if good:
                        cand_progress = float((candidate.evaluate(candidate.end) - candidate.evaluate(candidate.start)) @ dir_hat)
                        result_payload = dict(
                            status='GOAL_HOLD' if stats['goal_hold'] else 'DYNAMIC_CANDIDATE',
                            reason=('continuous_static_and_nominal_dynamic_checks_passed'
                                    if free_grid is not None else 'continuous_nominal_dynamic_check_passed'),
                            candidate=candidate, dynamic_verified=True,
                            solver_converged=solved.info.status_val==1,
                            solver_status=solved.info.status, **stats)
                        if (multi and not stats['goal_hold'] and ref_progress_check > 0.15
                                and cand_progress < 0.25 * ref_progress_check
                                and seed_name != 'yield'
                                and (work_budget - (time.perf_counter() - began)) > .025):
                            qp_found = True
                            if best_fallback is None or cand_progress > best_fallback[0]:
                                best_fallback = (cand_progress, result_payload)
                            continue
                        if multi and not stats['goal_hold']:
                            esc_margin = self._escape_margin(candidate, prediction, history, prior, solve_acc)
                            result_payload['escape_margin_m'] = esc_margin
                            end_rel = candidate.evaluate(candidate.end) - initial_p
                            lat_dev = float(np.linalg.norm((end_rel - float(end_rel @ goal_hat) * goal_hat)[:2]))
                            prog_ratio = min(cand_progress / max(ref_progress_check, 0.1), 1.2)
                            cand_score = (2.0 * min(esc_margin, 0.35)
                                          + 1.0 * min(float(stats['clearance_lower_bound']), 0.35)
                                          + 0.35 * prog_ratio
                                          - 0.15 * lat_dev)
                            if best_verified is None or cand_score > best_verified[0]:
                                best_verified = (cand_score, result_payload)
                            verified_count += 1
                            qp_found = True
                            if (esc_margin >= -0.02
                                    or cur_mode == 'risk' and esc_margin >= -0.06
                                    or verified_count >= 2
                                    or (work_budget - (time.perf_counter() - began)) <= .025):
                                out.update(**best_verified[1])
                                return out
                            continue
                        out.update(**result_payload)
                        return out
            if best_verified is not None:
                out.update(**best_verified[1])
                return out
            if best_fallback is not None:
                out.update(**best_fallback[1])
                return out
            raise ValueError('no_verified_candidate_in_fixed_search')
        except (ValueError, KeyError, TypeError, OverflowError) as error:
            if str(error) == 'compute_budget_exceeded' and best_verified is not None:
                out.update(**best_verified[1])
                return out
            if str(error) == 'compute_budget_exceeded' and best_fallback is not None:
                out.update(**best_fallback[1])
                return out
            out['failure_phase']=trace.failed or trace.active
            tb=error.__traceback__
            while tb.tb_next:tb=tb.tb_next
            out['failure_location']=dict(file=tb.tb_frame.f_code.co_filename,line=tb.tb_lineno)
            out['reason'] = str(error)
            return out
        except osqp.OSQPException as error:
            out['reason'] = 'solver_error:'+str(error)
            return out
        finally:
            if out.get('candidate') is not None:
                out['safety_record']=dict(map_id=getattr(free_grid,'map_id',None),map_revision=getattr(free_grid,'revision',None),
                    prediction_stamp=prediction['stamp'],start=out['candidate'].start,end=out['candidate'].end,
                    static_verified=out.get('static_verified',False),dynamic_verified=out.get('dynamic_verified',False),
                    scope='exact_candidate_and_inputs_only_latest_submission_checks_required')
            out['first_failure']=out.get('reason')
            out['processing_ms'] = (time.perf_counter()-began)*1000
            timings['other_solver'] = max(0., out['processing_ms']-sum(timings.values()))
            if out['processing_ms'] > work_budget*1000:
                out['primary_reason']=out['reason']
                out.update(status='REJECTED', reason='compute_budget_exceeded', candidate=None,
                           dynamic_verified=False, static_verified=False)
                out.pop('safety_record',None)
