"""Read-only nominal box separation for EGO splines and fixed-frame CV centers."""
import math
import numpy as np
from scipy.interpolate import BSpline
from dynamic_obstacle_sim.box_geometry import signed_distance
from dynamic_obstacle_sim.prediction_geometry import boxes, model_breakpoints
from dynamic_obstacle_sim.risk_lifecycle import retirements, legal_retired_ids


class Spline:
    def __init__(self, degree, knots, points, start, traj_id):
        self.p, self.u, self.points = degree, np.asarray(knots, dtype=float), np.asarray(points, dtype=float)
        self.start, self.traj_id = float(start), int(traj_id)
        if (not isinstance(degree, int) or not 1 <= degree <= 5 or self.points.ndim != 2
                or self.points.shape[1] != 3 or not degree+1 <= len(self.points) <= 512
                or self.u.shape != (len(self.points)+degree+1,)
                or not np.isfinite(self.points).all() or not np.isfinite(self.u).all()
                or np.any(np.diff(self.u) <= 0) or not math.isfinite(self.start) or self.start <= 0):
            raise ValueError('Require finite EGO spline with strictly increasing knots')
        self.end = self.start+self.u[len(self.points)]-self.u[degree]
        derivative = degree*np.diff(self.points, axis=0)/(self.u[degree+1:len(self.points)+degree]-self.u[1:len(self.points)])[:,None]
        self.speed_bound = float(np.max(np.linalg.norm(derivative, axis=1)))
        if not math.isfinite(self.speed_bound) or not math.isfinite(self.end) or self.end <= self.start:
            raise ValueError('Invalid spline derivative/time range')

    def evaluate(self, absolute_time):
        if absolute_time < self.start-1e-9 or absolute_time > self.end+1e-9:
            raise ValueError('Outside spline domain; no endpoint extrapolation')
        x = np.clip(absolute_time-self.start+self.u[self.p], self.u[self.p], self.u[len(self.points)])
        k = int(np.clip(np.searchsorted(self.u, x, side='left')-1, self.p, len(self.points)-1))
        d = self.points[k-self.p:k+1].copy()
        for level in range(1, self.p+1):
            for i in range(self.p, level-1, -1):
                a = (x-self.u[i+k-self.p])/(self.u[i+1+k-level]-self.u[i+k-self.p])
                d[i] = (1-a)*d[i-1]+a*d[i]
        return d[self.p]

    def evaluate_many(self, times):
        times=np.asarray(times,float)
        if np.any(times<self.start-1e-9) or np.any(times>self.end+1e-9):
            raise ValueError('Outside spline domain; no endpoint extrapolation')
        return BSpline(self.u,self.points,self.p,extrapolate=False)(np.clip(
            times-self.start+self.u[self.p],self.u[self.p],self.u[len(self.points)]))


def seconds(stamp):
    if hasattr(stamp, 'to_sec'):
        return stamp.to_sec()
    return stamp.sec+stamp.nanosec/1e9


def xyz(v):
    return [v.x,v.y,v.z]


def prediction_data(message):
    """Strip ROS representation; numerical contract is checked by assess()."""
    if hasattr(message,'prediction_version') and message.prediction_version not in (2,3,4,5):
        raise ValueError('prediction_format_v2_v3_or_v4_required')
    return dict(stamp=seconds(message.header.stamp), frame=message.header.frame_id,
        prediction_version=getattr(message,'prediction_version',0),
        scene_session=getattr(message, 'scene_session', ''), scene_sequence=getattr(message, 'scene_sequence', 0),
        separation_version=getattr(message,'separation_version',0),
        resolved_risk_ids=list(getattr(message,'resolved_risk_ids',[])),
        retirements=retirements(message,seconds),
        valid=message.valid, status=message.status, offsets=[seconds(d) for d in message.time_offsets],
        obstacles=[dict(id=o.id, observation=seconds(o.observation_stamp), position=xyz(o.position_at_observation),
            velocity=xyz(o.velocity), size=xyz(o.size), radius=o.radius,
            tracking_state=getattr(o,'tracking_state','observed'), bounded_risk=getattr(o,'bounded_risk',False),
            risk_speed_bound=getattr(o,'risk_speed_bound',0.),
            measured_size=xyz(o.measured_size) if hasattr(o,'measured_size') else xyz(o.size),
            state=seconds(o.state_stamp) if hasattr(o, 'state_stamp') and seconds(o.state_stamp)>0 else seconds(o.observation_stamp),
            sizes=[xyz(s) for s in o.sizes] if getattr(o,'sizes',[]) else [xyz(o.size) for p in o.positions],
            size_cap=xyz(o.size_cap) if hasattr(o,'size_cap') else xyz(o.size),
            size_rate=xyz(o.size_rate) if hasattr(o,'size_rate') else [0.,0.,0.],
            positions=[xyz(p) for p in o.positions]) for o in message.obstacles])


def unknown(reason, traj_id=-1):
    return dict(status='UNKNOWN', reason=reason, traj_id=traj_id, checked_start=0., checked_end=0.,
        full_window=False, has_distance=False, clearance_lower_bound=float('nan'),
        clearance_sampled_min=float('nan'), closest_obstacle_id=0, closest_sample_time=0.,
        center_distance_at_closest_sample=float('nan'), has_candidate_interval=False,
        candidate_start=0., candidate_end=0., has_conflict_witness=False,
        witness_time=0., witness_obstacle_id=0, sample_count=0)


def observation_age_limit(prediction, obstacle, max_age):
    # A bounded unresolved box encloses the lost object's entire reachable set;
    # it retains its old observation time but requires a fresh scene/state stamp.
    if (prediction.get('separation_version') in (4,5) and prediction.get('scene_session')
            and obstacle.get('tracking_state')=='unresolved' and obstacle.get('bounded_risk') is True
            and np.linalg.norm(obstacle.get('velocity',[float('inf')]*3))<1e-9):
        speed=float(obstacle.get('risk_speed_bound',0.))
        measured=np.asarray(obstacle.get('measured_size',[]),dtype=float)
        ages=float(prediction['stamp'])+np.asarray(prediction['offsets'])-float(obstacle['observation'])
        sizes=np.asarray(obstacle.get('sizes',np.tile(obstacle['size'],(len(ages),1))))
        if (np.isfinite(speed) and speed>0 and measured.shape==(3,) and np.isfinite(measured).all()
                and np.all(measured>0) and sizes.shape==(len(ages),3)
                and np.all(sizes>=measured+2*speed*ages[:,None]-1e-6)):
            return float('inf')
    if prediction.get('separation_version')==6:return 3.
    return .5 if prediction.get('scene_session') else max_age


def validate_prediction(prediction,now,max_age=.2,planning_frame='map'):
    p=prediction; stamp=float(p['stamp']); offsets=np.asarray(p['offsets'],dtype=float)
    if p['frame']!=planning_frame:raise ValueError('prediction_wrong_frame')
    if not math.isfinite(stamp) or stamp<=0:raise ValueError('prediction_invalid_time')
    if now-stamp < -2e-9:raise ValueError('prediction_from_future')
    if now-stamp > max_age+1e-9:raise ValueError('prediction_stale')
    if not p['valid']:raise ValueError('prediction_invalid:'+str(p['status']))
    if (offsets.ndim!=1 or not 2<=len(offsets)<=1000 or not np.isfinite(offsets).all()
            or abs(offsets[0])>1e-9 or np.any(np.diff(offsets)<=0)):
        raise ValueError('prediction_invalid_offsets')
    if p.get('separation_version')==6:
        if p.get('prediction_version') not in (3,4,5):raise ValueError('bounded_risk_requires_v3')
        legal_retired_ids(p)
    obs=p['obstacles']
    if len(obs)>32:raise ValueError('obstacle_limit_exceeded')
    if (not obs and p['status']!='empty') or (obs and p['status']!='ready'):
        raise ValueError('prediction_inconsistent_status')
    ids=set(); checked=[]
    for o in obs:
        oid=o['id']; position=np.asarray(o['position'],dtype=float); velocity=np.asarray(o['velocity'],dtype=float)
        size=np.asarray(o['size'],dtype=float); tobs=float(o['observation']); state=float(o.get('state', tobs))
        centers=np.asarray(o['positions'],dtype=float)
        if not isinstance(oid,int) or not 0<=oid<=0xffffffff or oid in ids:raise ValueError('invalid_obstacle_id')
        ids.add(oid)
        if (any(v.shape!=(3,) or not np.isfinite(v).all() for v in (position,velocity,size))
                or np.any(size<=0) or not math.isfinite(state) or not tobs<=state<=stamp+2e-9
                or not math.isfinite(tobs) or tobs<=0 or tobs>stamp+2e-9
                or not -2e-9<=now-tobs<=observation_age_limit(p,o,max_age)+1e-9
                or not -2e-9<=now-state<=max_age+1e-9
                or centers.shape!=(len(offsets),3) or not np.isfinite(centers).all()):
            raise ValueError('invalid_or_stale_obstacle')
        if not np.allclose(centers,position+(stamp+offsets-state)[:,None]*velocity,rtol=0,atol=1e-6):
            raise ValueError('prediction_is_not_consistent_cv')
        if p.get('separation_version')==6 and now-tobs>=3.:raise ValueError('expired_active_risk')
        boxes(p,o,stamp+offsets)
        if p.get('prediction_version',0) in (2,3,4,5):
            sizes=np.asarray(o.get('sizes',[]),float);rate=np.asarray(o.get('size_rate',[]),float)
            expected=size+offsets[:,None]*rate if rate.shape==(3,) else np.empty((0,3))
            if p.get('prediction_version') in (3,4,5):
                cap=np.asarray(o.get('size_cap',[]),float);base=np.asarray(o.get('measured_size',[]),float)
                if (cap.shape!=(3,) or base.shape!=(3,) or not np.isfinite([cap,base]).all()
                        or np.any(base<=0) or np.any(size<base-1e-6) or np.any(size>cap+1e-6) or np.any(cap<base) or np.any(cap>3*base+1e-6)
                        or abs(cap[2]-base[2])>1e-6 or abs(size[2]-base[2])>1e-6
                        or (p['prediction_version']==3 and abs((size-base)[0]-(size-base)[1])>1e-6)
                        or abs((cap-base)[0]-(cap-base)[1])>1e-6
                        or rate.shape!=(3,) or abs(rate[0]-rate[1])>1e-6 or abs(rate[2])>1e-6):
                    raise ValueError('bounded_horizontal_size_contract')
                if p['prediction_version']==4:
                    floor = cap - (3.-(stamp-tobs))*rate
                    if (p.get('separation_version') != 6 or np.any(size < floor-1e-6)
                            or np.any(rate*3 > cap-base+1e-6)
                            or abs(cap[0]-base[0]-2*min(base[:2]))>1e-6):
                        raise ValueError('prediction_below_v3_floor')
                if p['prediction_version']==5:
                    if p.get('separation_version') != 6:
                        raise ValueError('prediction_below_v3_floor')
                    if o.get('tracking_state') not in ('observed', 'coasting'):
                        floor = cap - (3.-(stamp-tobs))*rate
                        if (np.any(size < floor-1e-6)
                                or np.any(rate*3 > cap-base+1e-6)
                                or abs(cap[0]-base[0]-2*min(base[:2]))>1e-6):
                            raise ValueError('prediction_below_v3_floor')
                    elif (np.any(size[:2] < base[:2] + 0.16 - 1e-6)
                          or np.any(cap[:2] < size[:2] - 1e-6)):
                        raise ValueError('prediction_v5_observed_floor')
                expected=np.minimum(expected,cap)
            if (sizes.shape!=(len(offsets),3) or rate.shape!=(3,) or not np.isfinite(rate).all()
                    or np.any(rate<0) or not np.allclose(sizes,expected,rtol=0,atol=1e-6)):
                raise ValueError('prediction_size_growth_contract')
        checked.append(o)
    return stamp,offsets,checked


def assess(spline, prediction, now, robot_radius, alignment_confirmed=False,
           margin=0., horizon=1., step=.02, max_age=.2, check_start=None, planning_frame='map'):
    result=unknown('no_trajectory', spline.traj_id if spline else -1)
    if not all(math.isfinite(v) for v in (now, robot_radius, margin, horizon, step, max_age)) or now<=0 or margin<0 or min(horizon,step,max_age)<=0:
        result['reason']='invalid_configuration';return result
    if robot_radius<=0:
        result['reason']='robot_radius_unconfirmed';return result
    if not alignment_confirmed:
        result['reason']='frame_alignment_unconfirmed';return result
    if spline is None:return result
    begin=now if check_start is None else check_start
    if not math.isfinite(begin) or begin<now-1e-9:
        result['reason']='invalid_check_start';return result
    if begin<spline.start:
        result['reason']='trajectory_not_started';return result
    if begin>=spline.end:
        result['reason']='trajectory_expired';return result
    if prediction is None:
        result['reason']='no_prediction';return result
    try:
        stamp,offsets,checked=validate_prediction(prediction,now,max_age,planning_frame)
        end=min(begin+horizon,spline.end,stamp+offsets[-1])
        if end<=begin:raise ValueError('no_time_overlap')
        count=int(math.ceil((end-begin)/step))+1
        if count>2000:raise ValueError('sample_limit_exceeded')
        # Include model breakpoints so the relative speed/growth bound holds per interval.
        cuts=model_breakpoints(prediction)
        times=np.unique(np.r_[np.linspace(begin,end,count),(stamp+offsets)[(stamp+offsets>begin)&(stamp+offsets<end)],cuts[(cuts>begin)&(cuts<end)]])
        # A positive lease remainder can be just a few ULPs. Keep both
        # endpoints and all distinct model cuts for such intervals.
        if end - begin > 1e-8:
            times=times[np.r_[True,np.diff(times)>1e-8]]
        aircraft=spline.evaluate_many(times)
        if not np.isfinite(aircraft).all():raise ValueError('nonfinite_spline_evaluation')
        result.update(checked_start=begin,checked_end=end,full_window=end>=begin+horizon-1e-9,sample_count=count)
        if not checked:
            result.update(status='NOMINAL_CLEAR' if result['full_window'] else 'UNKNOWN',
                          reason='explicit_empty_snapshot' if result['full_window'] else 'partial_time_coverage',
                          clearance_lower_bound=float('inf'))
            return result
        lower=float('inf');best=float('inf');candidate=float('inf');witness=float('inf')
        for o in checked:
            oid=o['id']
            centers,sizes=boxes(prediction,o,times)
            distances=np.linalg.norm(aircraft-centers,axis=1)
            gaps=signed_distance(aircraft-centers,sizes)-robot_radius-margin
            dt=np.diff(times)
            speed=(spline.speed_bound+np.linalg.norm(np.diff(centers,axis=0)/dt[:,None],axis=1)
                   +np.linalg.norm(np.diff(sizes,axis=0)/(2*dt[:,None]),axis=1))
            # Every time is within dt/2 of an endpoint; speed bounds the distance change.
            bounds=np.minimum(gaps[:-1],gaps[1:])-speed*np.diff(times)/2-1e-8
            if not np.isfinite(bounds).all():raise ValueError('nonfinite_distance_bound')
            lower=min(lower,float(np.min(bounds)))
            k=int(np.argmin(gaps))
            if gaps[k]<best:
                best=float(gaps[k]);result.update(closest_obstacle_id=oid,closest_sample_time=float(times[k]),
                    center_distance_at_closest_sample=float(distances[k]))
            possible=np.flatnonzero(bounds<=0)
            if len(possible) and times[possible[0]]<candidate:
                k=int(possible[0]);candidate=float(times[k]);result.update(has_candidate_interval=True,
                    candidate_start=candidate,candidate_end=float(times[k+1]))
            hit=np.flatnonzero(gaps<=0)
            if len(hit) and times[hit[0]]<witness:
                witness=float(times[hit[0]]);result.update(has_conflict_witness=True,witness_time=witness,witness_obstacle_id=oid)
        result.update(has_distance=True,clearance_lower_bound=lower,clearance_sampled_min=best)
        if result['has_conflict_witness']:result.update(status='NOMINAL_CONFLICT',reason='box_overlap_witness')
        elif not result['full_window']:result['reason']='partial_time_coverage'
        elif lower<=0:result['reason']='between_samples_unresolved'
        else:result.update(status='NOMINAL_CLEAR',reason='positive_continuous_nominal_bound')
        return result
    except (ValueError,KeyError,TypeError,OverflowError) as error:
        return unknown(str(error),spline.traj_id)


class Monitor:
    def __init__(self, **settings):
        self.settings=settings;self.spline=None;self.prediction=None;self.last_now=None
        self.trajectory_error=None;self.prediction_error=None

    def clock(self, now):
        if self.last_now is not None and now<self.last_now:
            self.spline=self.prediction=None
            self.trajectory_error='clock_reset';self.prediction_error=None
        self.last_now=now

    def set_spline(self, spline, now):
        self.clock(now)
        if self.spline and spline.start<self.spline.start:
            self.reject_spline('out_of_order_trajectory');return
        self.spline=spline;self.trajectory_error=None

    def reject_spline(self, reason):
        self.spline=None;self.trajectory_error=reason

    def set_prediction(self, prediction, now):
        self.clock(now)
        if self.prediction:
            previous=self.prediction
            if prediction.get("scene_session")==previous.get("scene_session") and prediction.get("scene_sequence",0)<previous.get("scene_sequence",0):return
            if prediction['stamp']<previous['stamp']-1e-9:
                return  # Ordinary late messages must not invalidate a newer snapshot.
            if prediction['stamp']==previous['stamp']:
                if prediction.get('scene_sequence',0)<previous.get('scene_sequence',0):
                    return
                if prediction.get('scene_sequence',0)==previous.get('scene_sequence',0):
                    def signature(p):
                        return repr((p.get('valid'),p.get('status'),p.get('frame'),p.get('prediction_version'),p.get('separation_version'),p.get('scene_session'),p.get('resolved_risk_ids'),p.get('retirements'),
                            np.asarray(p['offsets']).tolist(),
                            [(o['id'],np.asarray(o['positions']).tolist(),
                              np.asarray(o.get('sizes',o['size'])).tolist(),o.get('tracking_state'),o['observation'],
                              o.get('state'),o.get('bounded_risk'),o.get('risk_speed_bound'),
                              np.asarray(o['velocity']).tolist(),np.asarray(o.get('size_rate',[])).tolist(),
                              np.asarray(o.get('size_cap',[])).tolist(),np.asarray(o.get('measured_size',[])).tolist()) for o in p['obstacles']]))
                    if signature(prediction)==signature(previous):return
                    self.prediction=None;self.prediction_error='contradictory_prediction_version';return
        self.prediction=prediction;self.prediction_error=None

    def evaluate(self, now):
        self.clock(now)
        if self.trajectory_error or self.prediction_error:return unknown(self.trajectory_error or self.prediction_error)
        return assess(self.spline,self.prediction,now,**self.settings)
