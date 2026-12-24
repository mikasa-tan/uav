"""C2 references with explicit nominal motion limits; no collision permission here.

Every returned curve must still pass the production continuous validators and
latest-input submission transaction. The hard 1 m/s, 1 m/s² bounds are separate.
"""
from collections import OrderedDict
from functools import lru_cache
import math
import threading
import time
import numpy as np
from dynamic_obstacle_sim.collision_monitor import Spline

_SOURCE_PATH_CACHE = OrderedDict()
_SOURCE_PATH_CACHE_LOCK = threading.Lock()
_SOURCE_PATH_CACHE_MAX = 16


def clear_reference_caches():
    with _SOURCE_PATH_CACHE_LOCK:
        _SOURCE_PATH_CACHE.clear()
    _cached_uniform_knots.cache_clear()
    _cached_nominal_derivs.cache_clear()


@lru_cache(maxsize=16)
def _cached_uniform_knots(n_points, step):
    knots = np.arange(-3, n_points + 1, dtype=float) * step
    knots.setflags(write=False)
    return knots


@lru_cache(maxsize=32)
def _cached_nominal_derivs(knots_tuple, order_p):
    from dynamic_obstacle_sim.candidate_refiner import derivative_matrix
    u = np.asarray(knots_tuple, float)
    n = len(u) - order_p - 1
    curve = Spline(order_p, u, np.zeros((n, 3)), 1.0, 0)
    mats = tuple(derivative_matrix(curve, k) for k in (1, 2, 3))
    for m in mats:
        m.setflags(write=False)
    return mats


def _cached_source_path(source):
    """Immutable geometry-keyed 301-point path and cumulative arc-length cache.

    Binds spline order, start, end, full knot vector bytes, and full control
    point bytes (never traj_id alone) so any geometry/version mutation misses.
    """
    u_arr = np.ascontiguousarray(source.u, dtype=float)
    p_arr = np.ascontiguousarray(source.points, dtype=float)
    key = (int(source.p), float(source.start), float(source.end), u_arr.tobytes(), p_arr.tobytes())
    with _SOURCE_PATH_CACHE_LOCK:
        cached = _SOURCE_PATH_CACHE.get(key)
        if cached is not None:
            _SOURCE_PATH_CACHE.move_to_end(key)
            return cached, True
    ts = np.linspace(source.start, source.end, 301)
    path = np.ascontiguousarray(source.evaluate_many(ts), dtype=float)
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    cumlen = np.empty(len(path), dtype=float)
    cumlen[0] = 0.0
    np.cumsum(seg, out=cumlen[1:])
    px = np.ascontiguousarray(path[:, 0])
    py = np.ascontiguousarray(path[:, 1])
    pz = np.ascontiguousarray(path[:, 2])
    for arr in (path, seg, cumlen, px, py, pz):
        arr.setflags(write=False)
    entry = (path, cumlen, px, py, pz)
    with _SOURCE_PATH_CACHE_LOCK:
        _SOURCE_PATH_CACHE[key] = entry
        _SOURCE_PATH_CACHE.move_to_end(key)
        while len(_SOURCE_PATH_CACHE) > _SOURCE_PATH_CACHE_MAX:
            _SOURCE_PATH_CACHE.popitem(last=False)
    return entry, False


def from_jerks(state, jerks, start, step=.1, traj_id=0):
    s = np.asarray(state, float)
    p, v, a = s[0], s[1], s[2]
    j_arr = np.asarray(jerks, float)
    m = len(j_arr)
    points = np.empty((m + 3, 3), dtype=float)
    h2 = step * step
    h3 = h2 * step
    points[0] = p - step * v + (h2 / 3.0) * a
    points[1] = p - (h2 / 6.0) * a
    points[2] = p + step * v + (h2 / 3.0) * a
    for i in range(m):
        points[i + 3] = 3.0 * points[i + 2] - 3.0 * points[i + 1] + points[i] + h3 * j_arr[i]
    knots = _cached_uniform_knots(m + 3, float(step)).copy()
    return Spline(3, knots, points, start, traj_id)


def nominal_bounds(curve):
    d1, d2, d3 = _cached_nominal_derivs(tuple(np.asarray(curve.u, float).tolist()), int(getattr(curve, 'p', 3)))
    pts = curve.points
    return [
        float(np.max(np.abs(d1 @ pts))),
        float(np.max(np.abs(d2 @ pts))),
        float(np.max(np.abs(d3 @ pts))),
    ]


def standard_profile(state, goal, start, speed=.2, acceleration=.2, jerk=.2):
    """Deterministic straight S-curve, with a bounded initial-state correction.

    Four constant-jerk ramps and an integral number of cruise spans. A small
    initial measured velocity/acceleration is cancelled by a minimum-norm jerk
    correction over the first 3 s. All actual derivative bounds are checked.
    No online QP, map, truth, or feedback enters this test profile.
    """
    state = np.asarray(state, float)
    delta = np.asarray(goal)-state[0]
    distance = float(np.linalg.norm(delta))
    if distance < .1 or np.linalg.norm(state[1]) > .02 or np.linalg.norm(state[2]) > .04:
        raise ValueError('control_test_requires_stationary_start_and_nonzero_goal')
    direction = delta/distance
    h = .1
    ramp = math.ceil(max(speed/acceleration, math.sqrt(speed/jerk)) / h)*h
    nr = int(round(ramp/h))
    # Leave room for measured-state correction without claiming the configured
    # nominal maximum is the actually exercised peak.
    cruise = max(0, math.ceil((distance/(.85*speed)-2*ramp)/h))
    peak = distance/(cruise*h+2*ramp)
    j = peak/ramp**2
    scalar = np.r_[np.full(nr,j), np.full(nr,-j), np.zeros(cruise),
                   np.full(nr,-j), np.full(nr,j)]
    jerks = scalar[:,None]*direction
    n = min(30, len(jerks)); t = (n-1-np.arange(n))*h
    influence = np.array([h*(t*t/2+t*h/2+h*h/6), h*(t+h/2), np.full(n,h)])
    T = n*h
    residual = np.array([T*state[1]+.5*T*T*state[2], state[1]+T*state[2], state[2]])
    jerks[:n] -= influence.T@np.linalg.solve(influence@influence.T, residual)
    # Zero-motion extension supports full 3 s certification after arrival.
    curve = from_jerks(state, np.vstack((jerks,np.zeros((100,3)))), start)
    limits = nominal_bounds(curve)
    if np.any(np.array(limits)>np.array([speed,acceleration,jerk])+1e-6):
        raise ValueError('control_test_initial_correction_exceeds_nominal_limits:'+str(limits))
    curve.motion_end = start+len(jerks)*h
    return curve


class TrackingGovernor:
    def __init__(self, warning_pos=0.02, recovery_pos=0.03, warning_vel=0.04, recovery_vel=0.07, recovery_acc=0.15):
        self.previous = None
        self.scale = 1.
        self.warning_pos = float(warning_pos)
        self.recovery_pos = float(recovery_pos)
        self.warning_vel = float(warning_vel)
        self.recovery_vel = float(recovery_vel)
        self.recovery_acc = float(recovery_acc)

    def update(self, stamp, commanded, measured):
        error = np.linalg.norm(np.asarray(commanded)-np.asarray(measured),axis=1)
        growth = 0.
        if self.previous is not None and stamp>self.previous[0]:
            growth = (error[0]-self.previous[1])/(stamp-self.previous[0])
        self.previous = (stamp,float(error[0]))
        forecast = float(error[0]+.3*max(0.,growth))
        recovery = bool(error[0]>=self.recovery_pos or error[1]>=self.recovery_vel or error[2]>=self.recovery_acc or forecast>=self.recovery_pos+.01)
        warning = bool(error[0]>=self.warning_pos or error[1]>=self.warning_vel or forecast>=self.warning_pos+.01)
        target = 0. if recovery else (.5 if warning else 1.)
        # This affects future generated curves only. Their C2 start is fixed;
        # the jerk-limited construction makes an abrupt risk decision smooth.
        self.scale = max(target,self.scale-.25) if target<self.scale else min(target,self.scale+.05)
        return dict(state_error=error.tolist(),position_growth_mps=growth,
                    predicted_position_error=forecast,scale=self.scale,
                    recovery_requested=recovery,
                    reason='tracking_recovery' if recovery else ('tracking_warning' if warning else 'nominal'))


def governed_reference(source, start, state, horizon, goal, speed, acceleration, jerk, scale=1., measured=None,
                       deadline=None, timings=None, preferred_velocity=None,
                       preferred_duration=math.inf, z_bounds=None, max_acc_z=None):
    """Follow a reachable portion of the EGO geometry with bounded jerk.

    Preserve the exact commanded C2 state. Use a conservative braking-speed
    target near the final goal; never impose that remote goal as a 3 s equality.
    This is a reference generator, not a replacement for obstacle avoidance.
    """
    began = time.perf_counter()
    if deadline is not None and began >= deadline:
        raise ValueError('compute_budget_exceeded')
    state = np.asarray(state, float)
    px, py, pz = float(state[0, 0]), float(state[0, 1]), float(state[0, 2])
    vx, vy, vz = float(state[1, 0]), float(state[1, 1]), float(state[1, 2])
    ax, ay, az = float(state[2, 0]), float(state[2, 1]), float(state[2, 2])
    if measured is None:
        mx = my = mz = 0.0
    else:
        mm = np.asarray(measured, float) - state
        mx = float(1.2 * mm[0, 0] + 0.5 * mm[1, 0])
        my = float(1.2 * mm[0, 1] + 0.5 * mm[1, 1])
        mz = float(1.2 * mm[0, 2] + 0.5 * mm[1, 2])
    goal_arr = np.asarray(goal, float)
    gx, gy, gz = float(goal_arr[0]), float(goal_arr[1]), float(goal_arr[2])
    f0x, f0y, f0z = gx - px, gy - py, gz - pz
    f0_norm = math.sqrt(f0x * f0x + f0y * f0y + f0z * f0z)
    has_fwd = f0_norm > 0.05
    if has_fwd:
        fwdx, fwdy, fwdz = f0x / f0_norm, f0y / f0_norm, f0z / f0_norm
    else:
        fwdx = fwdy = fwdz = 0.0

    if timings is not None:
        tw0, tc0 = time.perf_counter(), time.thread_time()
    (path, cumlen, path_x, path_y, path_z), cache_hit = _cached_source_path(source)
    if timings is not None:
        timings['source_sampling_wall_ms'] = (time.perf_counter() - tw0) * 1000.
        timings['source_sampling_cpu_ms'] = (time.thread_time() - tc0) * 1000.
        timings['source_path_cache_hit'] = cache_hit

    h = 0.1
    h2_half = 0.5 * h * h
    h3_sixth = (h * h * h) / 6.0
    steps = int(round(horizon / h))
    js = np.empty((steps, 3), dtype=float)
    n_path = len(path)
    last_idx = n_path - 1
    look_dist = max(0.12, speed * 0.8)
    v_cap = speed if max_acc_z is not None else speed * 0.9
    v_scale = v_cap * scale
    if preferred_velocity is not None:
        preferred_speed = max(np.linalg.norm(preferred_velocity), 1e-9)
    a_cap = 0.9 * acceleration
    az_cap = a_cap if max_acc_z is None else min(a_cap, .9 * max_acc_z)
    j_cap = float(jerk)
    neg_a_cap = -a_cap
    neg_j_cap = -j_cap
    has_mismatch = (mx != 0.0 or my != 0.0 or mz != 0.0)

    if timings is not None:
        rw0, rc0 = time.perf_counter(), time.thread_time()
    for index in range(steps):
        if deadline is not None and time.perf_counter() >= deadline:
            raise ValueError('compute_budget_exceeded')
        dx_arr = path_x - px
        dy_arr = path_y - py
        dz_arr = path_z - pz
        nearest = int(np.argmin(dx_arr * dx_arr + dy_arr * dy_arr + dz_arr * dz_arr))
        target_arc = float(cumlen[nearest]) + look_dist
        offset = int(np.searchsorted(cumlen[nearest:], target_arc))
        look = nearest + offset
        if look > last_idx:
            look = last_idx
        dlx = float(path_x[look]) - px
        dly = float(path_y[look]) - py
        target_z = float(path_z[look])
        if z_bounds is not None:
            z_lo, z_hi = z_bounds
            z_pad = min(0.10, 0.25 * (z_hi - z_lo))
            if target_z < z_lo + z_pad: target_z = z_lo + z_pad
            elif target_z > z_hi - z_pad: target_z = z_hi - z_pad
        dlz = target_z - pz
        distance = math.sqrt(dlx * dlx + dly * dly + dlz * dlz)
        gdx = gx - px
        gdy = gy - py
        gdz = gz - pz
        goal_distance = math.sqrt(gdx * gdx + gdy * gdy + gdz * gdz)
        v_brake = math.sqrt(2.0 * 0.45 * a_cap * goal_distance)
        goal_cap = min(0.4 * goal_distance, v_brake)
        desired_speed = min(v_scale, goal_cap)
        inv_d = desired_speed / (distance if distance > 1e-9 else 1e-9)
        dvx = dlx * inv_d
        dvy = dly * inv_d
        dvz = dlz * inv_d
        if preferred_velocity is not None and index * h < preferred_duration:
            dvx, dvy, dvz = preferred_velocity * min(1., desired_speed / preferred_speed)
        if has_mismatch:
            decay = math.exp(-index * h / 1.2)
            dvx += mx * decay
            dvy += my * decay
            dvz += mz * decay
        if has_fwd and (dlx * fwdx + dly * fwdy + dlz * fwdz >= 0.0 or goal_distance < 0.10):
            proj = dvx * fwdx + dvy * fwdy + dvz * fwdz
            if proj < 0.0:
                dvx -= proj * fwdx
                dvy -= proj * fwdy
                dvz -= proj * fwdz
        dv_limit = min(v_cap, goal_cap)
        dv_norm = math.sqrt(dvx * dvx + dvy * dvy + dvz * dvz)
        if dv_norm > dv_limit:
            s_v = dv_limit / (dv_norm if dv_norm > 1e-9 else 1e-9)
            dvx *= s_v
            dvy *= s_v
            dvz *= s_v
        if z_bounds is not None:
            z_lo, z_hi = z_bounds
            vz_up = math.sqrt(2.0 * 0.45 * az_cap * max(0.0, z_hi - pz))
            vz_dn = math.sqrt(2.0 * 0.45 * az_cap * max(0.0, pz - z_lo))
            if dvz > vz_up: dvz = vz_up
            elif dvz < -vz_dn: dvz = -vz_dn
        dax = 1.5 * (dvx - vx)
        day = 1.5 * (dvy - vy)
        daz = 1.5 * (dvz - vz)
        if dax > a_cap: dax = a_cap
        elif dax < neg_a_cap: dax = neg_a_cap
        if day > a_cap: day = a_cap
        elif day < neg_a_cap: day = neg_a_cap
        if daz > az_cap: daz = az_cap
        elif daz < -az_cap: daz = -az_cap
        # Critically damped inner (v, a) loop (k_a = 4 * k_v = 6.0, zeta = 1.0)
        # prevents braking undershoot below zero velocity without reducing speed.
        jx = (dax - ax) * 6.0
        jy = (day - ay) * 6.0
        jz = (daz - az) * 6.0
        if jx > j_cap: jx = j_cap
        elif jx < neg_j_cap: jx = neg_j_cap
        if jy > j_cap: jy = j_cap
        elif jy < neg_j_cap: jy = neg_j_cap
        if jz > j_cap: jz = j_cap
        elif jz < neg_j_cap: jz = neg_j_cap
        js[index, 0] = jx
        js[index, 1] = jy
        js[index, 2] = jz
        px += h * vx + h2_half * ax + h3_sixth * jx
        py += h * vy + h2_half * ay + h3_sixth * jy
        pz += h * vz + h2_half * az + h3_sixth * jz
        vx += h * ax + h2_half * jx
        vy += h * ay + h2_half * jy
        vz += h * az + h2_half * jz
        ax += h * jx
        ay += h * jy
        az += h * jz
    if timings is not None:
        timings['governor_rollout_wall_ms'] = (time.perf_counter() - rw0) * 1000.
        timings['governor_rollout_cpu_ms'] = (time.thread_time() - rc0) * 1000.

    if deadline is not None and time.perf_counter() >= deadline:
        raise ValueError('compute_budget_exceeded')

    if timings is not None:
        jbw0, jbc0 = time.perf_counter(), time.thread_time()
    ref = from_jerks(state, js, start, traj_id=source.traj_id)
    if timings is not None:
        timings['jerk_to_bspline_wall_ms'] = (time.perf_counter() - jbw0) * 1000.
        timings['jerk_to_bspline_cpu_ms'] = (time.thread_time() - jbc0) * 1000.
        nbw0, nbc0 = time.perf_counter(), time.thread_time()
    bounds = nominal_bounds(ref)
    if timings is not None:
        timings['nominal_bounds_wall_ms'] = (time.perf_counter() - nbw0) * 1000.
        timings['nominal_bounds_cpu_ms'] = (time.thread_time() - nbc0) * 1000.
    if bounds[0] > speed + 1e-5 or bounds[1] > acceleration + 1e-5 or bounds[2] > jerk + 1e-5:
        raise ValueError('nominal_reference_bounds:' + str(bounds))
    end_gdist = math.sqrt((px - gx) ** 2 + (py - gy) ** 2 + (pz - gz) ** 2)
    if end_gdist < 0.05 and max(abs(vx), abs(vy), abs(vz)) < 0.02 and max(abs(ax), abs(ay), abs(az)) < 0.03:
        # Only mark truly stationary goal windows, without adding a terminal
        # equality that the generated curve does not satisfy.
        diff_g = ref.points - goal_arr
        if float(np.max(np.sqrt(np.einsum('ij,ij->i', diff_g, diff_g)))) < 0.05:
            ref.goal_hold_target = goal_arr.copy()
    return ref, dict(local_goal=ref.evaluate(ref.end).tolist(), nominal_bounds=bounds,
                     generation_ms=(time.perf_counter() - began) * 1000)
