"""Time-aligned AABBs and a conservative certificate for snapshot submission."""
import copy
import numpy as np


def model_breakpoints(prediction):
    offsets=np.asarray(prediction['offsets'],float);cuts=[]
    for o in prediction['obstacles']:
        if prediction.get('prediction_version') in (3,4,5):
            rate=np.asarray(o['size_rate']);cap=np.asarray(o['size_cap']);size=np.asarray(o['size'])
            cuts.extend(prediction['stamp']+(cap[rate>0]-size[rate>0])/rate[rate>0])
        for values in (o['positions'],o.get('sizes',np.tile(o['size'],(len(offsets),1)))):
            slopes=np.diff(values,axis=0)/np.diff(offsets)[:,None]
            indices=np.flatnonzero(np.max(np.abs(np.diff(slopes,axis=0)),axis=1)>1e-7)+1
            cuts.extend(offsets[indices]+prediction['stamp'])
    return np.asarray(cuts)


def boxes(prediction, obstacle, times):
    times = np.atleast_1d(np.asarray(times, float))
    knots = prediction['stamp']+np.asarray(prediction['offsets'],float)
    if knots.ndim!=1 or len(knots)<2 or not np.isfinite(knots).all() or np.any(np.diff(knots)<=0):
        raise ValueError('prediction_invalid_offsets')
    if not len(times) or not np.isfinite(times).all():raise ValueError('prediction_invalid_query_time')
    if times.min() < knots[0]-1e-8 or times.max() > knots[-1]+1e-8:
        raise ValueError('prediction_time_coverage')
    centers = np.asarray(obstacle['positions'],float)
    sizes = np.asarray(obstacle.get('sizes',np.tile(obstacle['size'],(len(knots),1))),float)
    if centers.shape != (len(knots),3) or sizes.shape != centers.shape:
        raise ValueError('prediction_box_sequence_shape')
    if not np.isfinite(centers).all() or not np.isfinite(sizes).all() or np.any(sizes<=0):
        raise ValueError('prediction_invalid_box_sequence')
    if prediction.get('prediction_version') in (3,4,5):
        sizes=np.minimum(np.asarray(obstacle['size'])+(times-knots[0])[:,None]*np.asarray(obstacle['size_rate']),obstacle['size_cap'])
        return np.column_stack([np.interp(times,knots,centers[:,i]) for i in range(3)]),sizes
    return tuple(np.column_stack([np.interp(times,knots,a[:,i]) for i in range(3)]) for a in (centers,sizes))


def cover_execution(prediction, end, max_extension=.4):
    """Explicit CV latency propagation, retaining both publication and observation clocks."""
    out=copy.deepcopy(prediction)
    last=out['stamp']+out['offsets'][-1]
    if end <= last+1e-8: return out
    if out.get('prediction_version',0) not in (2,3,4,5) or end-last>max_extension+1e-9:
        raise ValueError('prediction_execution_coverage_missing')
    extra=end-last
    out['offsets']=np.r_[out['offsets'],end-out['stamp']]
    for o in out['obstacles']:
        rate=np.asarray(o.get('size_rate',[0.,0.,0.]),float)
        if rate.shape!=(3,) or np.any(rate<0) or not np.isfinite(rate).all():
            raise ValueError('prediction_invalid_size_rate')
        o['positions']=np.vstack((o['positions'],np.asarray(o['positions'][-1])+extra*np.asarray(o['velocity'])))
        sizes=np.asarray(o.get('sizes',np.tile(o['size'],(len(out['offsets'])-1,1))),float)
        extended=sizes[-1]+extra*rate
        if out.get('prediction_version') in (3,4,5):extended=np.minimum(extended,o['size_cap'])
        o['sizes']=np.vstack((sizes,extended))
    out['latency_extension_s']=extra
    return out


def forecast_shift(old, current, obstacle, times):
    """Planning only. Compare predictions on their shared absolute time axis."""
    if (not old or not old.get('valid') or not current.get('scene_session')
            or old.get('scene_session') != current['scene_session']
            or old['frame'] != current['frame'] or old.get('prediction_version') != 5
            or not 0 < current['stamp']-old['stamp'] <= .2):
        return np.zeros(len(times))
    before=next((o for o in old['obstacles'] if o['id']==obstacle['id']),None)
    if before is None:
        return np.zeros(len(times))
    common=np.minimum(times,old['stamp']+old['offsets'][-1])
    a,_=boxes(old,before,common)
    b,_=boxes(current,obstacle,common)
    return np.linalg.norm(b[:,:2]-a[:,:2],axis=1)


def estimate_obstacle_accel(history, obstacle_id, current_stamp, current_vel):
    """Planning-only smoothed horizontal acceleration from recent observation history."""
    samples = history.get(obstacle_id) if history else None
    if not samples:
        return np.zeros(2, dtype=float)
    v_curr = np.asarray(current_vel, float)[:2]
    # Prefer a baseline sample 0.15..0.55 s ago to suppress 1-tick finite-difference noise
    # while capturing sustained deceleration/turning ahead of reversals.
    chosen = None
    for st, vel in samples:
        dt = current_stamp - st
        if 0.05 <= dt <= 0.60:
            chosen = (dt, vel)
            if dt <= 0.45:
                break
    if chosen is None:
        return np.zeros(2, dtype=float)
    dt, v_old = chosen
    acc = (v_curr - v_old) / dt
    mag = float(np.linalg.norm(acc))
    if not np.isfinite(mag) or mag <= 1e-9:
        return np.zeros(2, dtype=float)
    if mag > 0.80:
        acc = acc * (0.80 / mag)
    return acc


def planning_uncertainty(history, previous_prediction, current, obstacle, times, start_time=None):
    """Planning-only time-growing turning/acceleration uncertainty envelope.

    Never alters published prediction boxes or production verify() geometry.
    Returns (sigma_par, sigma_perp, axis_xy, acc_xy) over ``times``.
    """
    times = np.atleast_1d(np.asarray(times, float))
    t0 = float(times[0] if start_time is None else start_time)
    tau = np.clip(times - t0, 0.0, 2.5)
    vel_xy = np.asarray(obstacle.get('velocity', [0.0, 0.0, 0.0]), float)[:2]
    v_mag = float(np.linalg.norm(vel_xy))
    acc_xy = estimate_obstacle_accel(history, obstacle.get('id'), float(current['stamp']), vel_xy)
    a_mag = float(np.linalg.norm(acc_xy))
    shift = forecast_shift(previous_prediction, current, obstacle, times)
    if v_mag > 0.05:
        axis_xy = vel_xy / v_mag
        # Moving obstacles under CV carry baseline maneuver/turning uncertainty plus observed accel.
        a_eff = max(0.14, a_mag)
        if float(vel_xy @ acc_xy) < -0.005:
            # Sustained deceleration signals an approaching reversal/turnaround.
            a_eff = max(a_eff, min(0.70, 1.35 * a_mag + 0.05))
        par_cap = 0.50 if float(vel_xy @ acc_xy) < -0.005 else 0.38
    elif a_mag > 0.05:
        axis_xy = acc_xy / a_mag
        a_eff = max(0.14, a_mag)
        par_cap = 0.42
    else:
        axis_xy = np.zeros(2, dtype=float)
        a_eff = 0.0
        par_cap = 0.35
    sigma_par = np.minimum(par_cap, 0.5 * a_eff * (tau ** 2) + shift)
    sigma_perp = np.minimum(0.14, 0.25 * sigma_par)
    if obstacle.get('tracking_state') == 'coasting' and 'measured_size' in obstacle:
        # Coasting-to-unresolved transition expands the box isotropically in X and Y.
        width = float(min(obstacle['measured_size'][:2]))
        coast_floor = np.minimum(0.45, width * np.minimum(tau / 2.5, 1.0))
        sigma_par = np.maximum(sigma_par, coast_floor)
        sigma_perp = np.maximum(sigma_perp, coast_floor)
    return sigma_par, sigma_perp, axis_xy, acc_xy


def directional_uncertainty(normals, times, start_time, sigma_par, sigma_perp, axis_xy, acc_xy):
    """Project anisotropic planning uncertainty onto separating normals ``normals`` (K, 3)."""
    n_xy = np.asarray(normals, float)[:, :2]
    n_norm2 = np.sum(n_xy * n_xy, axis=1)
    if float(axis_xy @ axis_xy) > 0.5:
        c_par = np.abs(n_xy @ axis_xy)
        c_perp = np.sqrt(np.maximum(0.0, n_norm2 - c_par * c_par))
        base = c_par * sigma_par + c_perp * sigma_perp
    else:
        base = np.sqrt(n_norm2) * sigma_par
    tau = np.clip(np.asarray(times, float) - float(start_time), 0.0, 2.5)
    # Extra directional term when the obstacle is accelerating toward the UAV's side.
    a_toward = np.maximum(0.0, n_xy @ acc_xy)
    boost = np.minimum(0.15, 0.5 * a_toward * (tau ** 2))
    return np.minimum(0.52, base + boost)


def submission_change(candidate, old, latest, now, clearance, error_bound=0.,
                      max_age=.2, max_time_delta=.1, max_change=.1, reserve=.02):
    """A new box is contained in the old box enlarged by B, on every linear interval."""
    if not np.isfinite(error_bound) or error_bound<0 or np.isnan(clearance):
        return False,'submission_invalid_clearance',{}
    detail=dict(time_delta=latest['stamp']-old['stamp'],clearance=float(clearance),
                state_error_bound=float(error_bound),reserve=reserve)
    if not latest.get('valid') or latest['frame']!=old['frame']:
        return False,'submission_invalid_prediction',detail
    if latest.get('scene_session')!=old.get('scene_session'):
        return False,'submission_session_changed',detail
    if not 0<=now-old['stamp']<=max_age or not 0<=now-latest['stamp']<=max_age:
        return False,'submission_prediction_age',detail
    # ROS stamps use integer nanoseconds. Keep the existing 1 ns tolerance.
    elapsed_ns=round(latest['stamp']*1e9)-round(old['stamp']*1e9)
    if not -1<=elapsed_ns<=round(max_time_delta*1e9)+1:
        return False,'submission_prediction_time_delta',detail
    a={o['id']:o for o in old['obstacles']}; b={o['id']:o for o in latest['obstacles']}
    if set(a)!=set(b): return False,'submission_object_set_changed',detail
    times=np.unique(np.r_[candidate.start,candidate.end,
        old['stamp']+np.asarray(old['offsets']),latest['stamp']+np.asarray(latest['offsets']),model_breakpoints(old),model_breakpoints(latest)])
    times=times[(times>=candidate.start)&(times<=candidate.end)]
    maximum=0.
    for oid,o in a.items():
        other=b[oid]
        if o.get('tracking_state')!=other.get('tracking_state'):
            return False,'submission_risk_state_changed',detail
        c,s=boxes(old,o,times); d,r=boxes(latest,other,times)
        change=np.linalg.norm(d-c,axis=1)+np.linalg.norm(np.maximum((r-s)/2,0.),axis=1)
        maximum=max(maximum,float(change.max()))
    detail['environment_change_bound']=maximum
    detail['remaining_clearance']=float(clearance-maximum-error_bound)
    if maximum>max_change+1e-9: return False,'submission_environment_changed',detail
    if clearance-maximum-error_bound<=reserve: return False,'submission_clearance_reserve',detail
    return True,'snapshot_change_within_clearance',detail
