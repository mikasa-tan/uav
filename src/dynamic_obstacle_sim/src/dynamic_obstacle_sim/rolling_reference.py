"""Fixed-knot moving-state references and bounded, timestamped acceleration estimates."""
from functools import lru_cache
import numpy as np
from scipy.interpolate import BSpline
from dynamic_obstacle_sim.collision_monitor import Spline


@lru_cache(maxsize=8)
def template(horizon):
    spans=int(round(horizon/.1)); step=horizon/spans
    knots=np.arange(-3,spans+4,dtype=float)*step
    n=spans+3
    b=BSpline(knots,np.eye(n),3,extrapolate=False)
    times=np.linspace(0,horizon,spans*4+1)
    design=b(times)
    initial=np.array([b(0,order) for order in (0,1,2)])
    terminal=np.array([b(horizon,order) for order in (0,1,2)])
    # Small smoothness regularization avoids oscillation in least-squares reference fitting.
    h=design.T@design+1e-5*np.eye(n)
    kkt=np.block([[h,initial.T],[initial,np.zeros((3,3))]])
    inverse=np.linalg.inv(kkt)
    return knots,b,times,design,initial,terminal,inverse


def rolling_reference(source,start,state,horizon=3.,goal=None,previous=None):
    knots,b,times,design,initial,terminal,inverse=template(float(horizon))
    state=np.asarray(state,float)
    if state.shape!=(3,3) or not np.isfinite(state).all():raise ValueError('invalid_moving_state')
    # Geometric progress is measured on the actual reference, independently of its old absolute clock.
    source_times=np.linspace(source.start,source.end,201)
    positions=source.evaluate_many(source_times)
    index=int(np.argmin(np.linalg.norm(positions-state[0],axis=1)))
    target_times=np.minimum(source.end,source_times[index]+times)
    samples=source.evaluate_many(target_times)
    reaches_goal=bool(goal is not None and np.linalg.norm(samples[-1]-goal)<.05
                      and source_times[index]+horizon>=source.end)
    rhs=np.vstack((design.T@samples,state))
    points=(inverse@rhs)[:len(knots)-4]
    ref=Spline(3,knots,points,start,source.traj_id)
    warm=None
    if previous is not None and previous.start<=start<previous.end:
        step=knots[4]-knots[3];shift=int(round((start-previous.start)/step))
        if (previous.points.shape==points.shape and np.allclose(previous.u,knots,atol=1e-9,rtol=0)
                and 0<shift<len(points)-3 and abs(start-previous.start-shift*step)<1e-8):
            # Preserve the exact previous curve on the overlap. Fitting a discontinuous
            # reference tail would perturb every span, including an active avoidance turn.
            tail=previous.points[-1]+np.arange(1,shift+1)[:,None]*(previous.points[-1]-previous.points[-2])
            warm=np.vstack((previous.points[shift:],tail))
            warm[:3]=points[:3]
        else:
            overlap=start+times<=previous.end
            guess=samples.copy();guess[overlap]=previous.evaluate_many(start+times[overlap])
            warm=(inverse@np.vstack((design.T@guess,state)))[:len(points)]
    return ref,warm,reaches_goal


class StateEstimator:
    def __init__(self):
        self.stamp=None;self.position=None;self.velocity=None;self.acceleration=np.zeros(3)
        self.acceleration_valid=False

    def update(self,stamp,position,velocity):
        p,v=np.asarray(position,float),np.asarray(velocity,float)
        if p.shape!=(3,) or v.shape!=(3,) or not np.isfinite(np.r_[stamp,p,v]).all():
            raise ValueError('invalid_measured_state')
        if self.stamp is not None:
            dt=stamp-self.stamp
            if dt<0:self.acceleration_valid=False
            elif dt==0:return
            elif .005<=dt<=.2:
                raw=(v-self.velocity)/dt
                if np.max(np.abs(raw))<=5.:
                    alpha=dt/(.1+dt)
                    self.acceleration=(1-alpha)*self.acceleration+alpha*raw
                    self.acceleration_valid=True
                else:self.acceleration_valid=False
            else:self.acceleration_valid=False
        self.stamp,self.position,self.velocity=stamp,p,v

    def at(self,now,start,previous=None):
        if self.stamp is None or not 0<=now-self.stamp<=.2:raise ValueError('moving_state_stale')
        acceleration=self.acceleration.copy()
        if not self.acceleration_valid:
            if previous is not None and previous.start<=now<previous.end:
                acceleration=BSpline(previous.u,previous.points,3)(now-previous.start+previous.u[3],2)
            elif np.max(np.abs(self.velocity))>.05:raise ValueError('moving_acceleration_unobserved')
            else:acceleration=np.zeros(3)
        dt=start-self.stamp
        state=np.array([self.position+dt*self.velocity+.5*dt*dt*acceleration,
                        self.velocity+dt*acceleration,acceleration])
        return state
