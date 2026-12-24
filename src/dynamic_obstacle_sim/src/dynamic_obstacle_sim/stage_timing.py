"""Wall-clock stage totals, including failed attempts."""
from contextlib import contextmanager
import time
import threading
import json
import sys
from functools import wraps


STAGES = ('corridor_build', 'qp_build', 'osqp_solve', 'static_verify',
          'dynamic_verify', 'trajectory_prepare', 'other_solver', 'submission_recheck')


@contextmanager
def measured(totals, stage):
    began = time.perf_counter()
    try:
        yield
    finally:
        if totals is not None:
            totals[stage] = totals.get(stage, 0.) + (time.perf_counter()-began)*1000.


class PhaseTrace:
    """Nested wall/CPU samples kept separate from legacy exclusive stage totals."""
    def __init__(self, enabled=True):
        self.enabled=enabled
        self.rows=[]
        self.active='entry'
        self.failed=None

    @contextmanager
    def phase(self, name, seed=None):
        if not self.enabled:
            yield {}
            return
        parent=self.active;self.active=name
        start=time.perf_counter();cpu=time.thread_time()
        row=dict(phase=name,seed=seed,start_mono=start)
        try:
            yield row
        except Exception as exc:
            row['error']=str(exc)
            if self.failed is None:self.failed=name
            raise
        finally:
            row.update(wall_ms=(time.perf_counter()-start)*1000,
                       thread_cpu_ms=(time.thread_time()-cpu)*1000)
            self.rows.append(row);self.active=parent


class TimedRLock:
    """Per-thread cumulative wait and outermost hold; nested acquisitions don't double count."""
    def __init__(self):
        self.lock=threading.RLock();self.local=threading.local()

    def totals(self):
        return (getattr(self.local,'wait',0.),getattr(self.local,'hold',0.))

    def __enter__(self):
        start=time.perf_counter();self.lock.acquire();now=time.perf_counter()
        self.local.wait=getattr(self.local,'wait',0.)+now-start
        depth=getattr(self.local,'depth',0)
        if not depth:self.local.start=now
        self.local.depth=depth+1
        return self

    def __exit__(self,*args):
        self.local.depth-=1
        if not self.local.depth:self.local.hold=getattr(self.local,'hold',0.)+time.perf_counter()-self.local.start
        self.lock.release()


def timed_callback(method):
    @wraps(method)
    def wrapped(self,*args,**kwargs):
        if not getattr(self,'performance_trace',True):return method(self,*args,**kwargs)
        start=time.perf_counter();cpu=time.thread_time()
        ros=sys.modules.get('rospy')
        received_ros=ros.Time.now().to_sec() if ros is not None else None
        lock=getattr(self,'lock',None)
        before=lock.totals() if isinstance(lock,TimedRLock) else (0.,0.)
        try:return method(self,*args,**kwargs)
        finally:
            end=time.perf_counter();after=lock.totals() if isinstance(lock,TimedRLock) else before
            row=dict(event='callback_timing',callback=method.__name__,start_mono=start,
                end_mono=end,wall_ms=(end-start)*1000,thread_cpu_ms=(time.thread_time()-cpu)*1000,
                lock_wait_ms=(after[0]-before[0])*1000,lock_hold_ms=(after[1]-before[1])*1000,
                thread_id=threading.get_ident())
            row['received_ros']=received_ros
            row.update(planner_session=getattr(self,'planner_session',None),clock_epoch=getattr(self,'clock_epoch',None))
            if method.__name__=='tick' and args:row['release_sequence']=getattr(args[0],'release_sequence',None)
            if args and hasattr(args[0],'header'):
                row['input_stamp']=args[0].header.stamp.to_sec()
                if received_ros is not None:row['input_age_ms']=(received_ros-row['input_stamp'])*1000
                for key in ('revision','scene_sequence','sample_index','traj_id'):
                    if hasattr(args[0],key):row[key]=getattr(args[0],key)
            # Diagnostics must not mask the callback's result or error.
            try:
                if hasattr(self,'event_pub'):self.event_pub.publish(json.dumps(row))
            except Exception:pass
    return wrapped
