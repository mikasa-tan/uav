#!/usr/bin/env python3
"""Offline only. Export a 20 Hz world ENU trace from a closed Stage G run."""
import argparse
import csv
import json
import math
from bisect import bisect_right
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HEADER = ['t'] + ['uav_'+k for k in 'x y z vx vy vz ax ay az yaw'.split()]
HEADER += [f'obs{i}_{k}' for i in (1,2) for k in 'x y vx vy r'.split()]
HEADER += [f'obs{i}_{k}' for i in (1,2) for k in 'est_x est_y est_vx est_vy est_sx est_sy state'.split()]
HEADER += 'min_clr track_err goal_x goal_y fov_deg fov_range planner_mode'.split()
MODES = dict(DYNAMIC_CANDIDATE='DYNAMIC', UNCHANGED_CANDIDATE='NOMINAL',
             GOAL_HOLD='HOVER', FALLBACK_BRAKE='BRAKE', CONTINUATION='CONTINUATION')


def xyz(p):
    return np.array([p.x,p.y,p.z])


def quat(q):
    return [q.x,q.y,q.z,q.w]


def sample(rows, t, gap=.1):
    """Linear interpolation inside bounded gaps only."""
    a = np.asarray(rows, float)
    times, ix = np.unique(a[:,0], return_index=True)
    y = np.column_stack([np.interp(t,times,col) for col in a[ix,1:].T])
    j = np.clip(np.searchsorted(times,t),1,max(1,len(times)-1))
    y[(t < times[0]) | (t > times[-1])] = np.nan
    if len(times)>1:
        y[(times[j]-times[j-1]>gap) & (t!=times[j]) & (t!=times[j-1])] = np.nan
    return y


def ulog_rows(path, analysis, truth):
    from pyulog import ULog
    offset = (analysis.get('clock_association',{}).get('px4_minus_ros_s') or {}).get('p50')
    if offset is None or not path.exists():
        return None
    names = ['vehicle_local_position_groundtruth','vehicle_attitude_groundtruth']
    streams = {d.name:d.data for d in ULog(str(path),message_name_filter_list=names).data_list}
    if not all(k in streams for k in names):
        return None
    p,q = (streams[k] for k in names)
    t = p['timestamp']*1e-6-offset
    enu = np.column_stack([p['y'],p['x'],-p['z'],p['vy'],p['vx'],-p['vz']])
    delta = sample(truth,t)[:,:3]-enu[:,:3]
    valid = np.isfinite(delta).all(axis=1)
    if valid.sum()<10:
        return None
    # Very large float32 local origins can quantize a stationary hover
    # by half a metre. Reconstruct those axes from the ENU truth velocity
    # instead, anchored to Gazebo on the overlap. Never integrate a gap.
    if np.any(np.abs(enu[:,:3]) >= 2**16):
        dt = np.diff(t)
        for axis in range(3):
            if np.max(np.abs(enu[:,axis])) < 2**16:
                continue
            velocity = enu[:,axis+3]
            if np.any((dt<=0)|(dt>.1)) or not np.isfinite(velocity).all():
                enu[:,axis] = np.nan
                continue
            integrated = np.r_[0.,np.cumsum(dt*(velocity[:-1]+velocity[1:])*.5)]
            delta[:,axis] += enu[:,axis]-integrated
            enu[:,axis] = integrated
            print('Integrated ULog axis',axis)
    bias = np.median(delta[valid],axis=0)
    enu[:,:3] += bias
    w,x,y,z = (q[f'q[{k}]'] for k in range(4))
    yaw = np.unwrap(np.pi/2-np.arctan2(2*(w*z+x*y),1-2*(y*y+z*z)))
    angle = sample(np.c_[q['timestamp']*1e-6-offset,yaw],t)
    print('ULog offset, ENU shift, overlap RMS',offset,bias,
          np.sqrt(np.mean((delta[valid]-bias)**2,axis=0)))
    return np.column_stack([t,enu,angle])


def estimates(messages, specs, rotation, shift):
    """Associate transverse lanes on observations only. Freeze during extrapolation."""
    owners, expired = {}, set()
    centers = [s.get('start_world',s.get('center_world')) for s in specs]
    for msg in messages:
        result = {}
        if msg.valid and msg.header.frame_id=='map':
            for oid,reason in zip(msg.retired_risk_ids,msg.retired_risk_reasons):
                if oid in owners and reason=='expired_3s':
                    expired.add(owners[oid])
            for i in range(len(specs)):
                result[i] = [None]*6+['expired' if i in expired else 'none']
            candidates = {}
            for ob in msg.obstacles:
                if not ob.positions or not centers:
                    continue
                pos = rotation @ (xyz(ob.positions[0])-shift)
                if ob.tracking_state=='observed':
                    # Offline label only. Separate the two transverse lanes by x.
                    distances = [abs(pos[0]-s[0]) if s is not None else math.inf for s in centers]
                    i = int(np.argmin(distances))
                    if distances[i] < .75 and distances.count(distances[i])==1:
                        owners[ob.id] = i
                    else:
                        continue
                if ob.id not in owners:
                    continue
                i = owners[ob.id]
                seen = ob.tracking_state=='observed'
                rank = (seen,ob.observation_stamp.to_sec())
                if i in candidates and candidates[i]>=rank:
                    continue
                candidates[i] = rank
                expired.discard(i)
                vel = rotation @ xyz(ob.velocity)
                size = np.abs(rotation) @ xyz(ob.size)
                result[i] = [*pos[:2],*vel[:2],*size[:2],'observed' if seen else 'unresolved']
        yield msg.header.stamp.to_sec(), result


def export(root, output):
    import rosbag
    data, fp = root/'data', root/'data_fingerprint'
    def load(path):
        return json.loads(path.read_text()) if path.exists() else {}
    scene = load(fp/'scenario.json')
    analysis = load(data/'stage_G_analysis.json')
    specs = scene.get('obstacles',[])
    align = json.loads((fp/'frame_alignment.yaml').read_text().split('\n',1)[1])['transform']
    shift = np.array([align['translation'][k] for k in 'xyz'])
    rotation = Rotation.from_quat([align['rotation'][k] for k in 'xyzw']).inv().as_matrix()
    goal_map = scene.get('goal_map',analysis.get('goal'))
    goal = (rotation @ (goal_map-shift))[:2] if goal_map is not None else [None,None]
    models = {'iris':[], **{s['model']:[] for s in specs}}
    preds, active, odom, outputs = [], [], [], []
    topics = ['/gazebo/model_states','/ego_shadow/predictions','/dynamic_traj_server/status',
              '/ego_bridge/odom','/mavros/setpoint_raw/local']
    with rosbag.Bag(str(data/'scene.bag')) as bag:
        for topic,m,receipt in bag.read_messages(topics):
            if topic==topics[0]:
                for name,rows in models.items():
                    if name in m.name:
                        k = m.name.index(name)
                        rows.append([receipt.to_sec(),*xyz(m.pose[k].position),
                                     *xyz(m.twist[k].linear),*quat(m.pose[k].orientation)])
            elif topic==topics[1]:
                preds.append(m)
            elif topic==topics[2]:
                fields = dict(p.split('=',1) for p in m.data.split(';') if '=' in p)
                if fields.get('event')=='activated':
                    active.append((float(fields['stamp']),float(fields['active_until']),int(fields['active_id'])))
            elif topic==topics[3]:
                odom.append([m.header.stamp.to_sec(),*xyz(m.pose.pose.position)])
            elif m.type_mask==2048:
                outputs.append([m.header.stamp.to_sec(),*xyz(m.position)])
    iris = np.asarray(models['iris'])
    qx,qy,qz,qw = iris[:,7:].T
    yaw = np.unwrap(np.arctan2(2*(qw*qz+qx*qy),1-2*(qy*qy+qz*qz)))
    truth = np.c_[iris[:,:7],yaw]
    ul = ulog_rows(data/'px4.ulg',analysis,truth)
    start,end = truth[0,0],truth[-1,0]
    if ul is not None:
        start,end = min(start,ul[0,0]),max(end,ul[-1,0])
    times = np.arange(math.ceil(start*20), math.floor(end*20)+1)/20
    u = sample(truth,times)
    if ul is not None:
        outside = (times<truth[0,0]) | (times>truth[-1,0])
        u[outside] = sample(ul,times[outside])
    # Five-point least-squares velocity slope, no extrapolation at edges.
    acc = np.full((len(times),3),np.nan)
    acc[2:-2] = (-2*u[:-4,3:6]-u[1:-3,3:6]+u[3:-1,3:6]+2*u[4:,3:6])/.5
    err = np.full(len(times),np.nan)
    if outputs and odom:
        out = np.asarray(outputs)
        e = np.linalg.norm(out[:,1:]-sample(odom,out[:,0]),axis=1)
        err = sample(np.c_[out[:,0],e],times)[:,0]
    obs, clear = [], []
    for s in specs:
        rows = models[s['model']]
        a = sample(rows,times) if rows else np.full((len(times),10),np.nan)
        half = np.array(s['size'])/2
        good = np.isfinite(a).all(axis=1)
        dist = np.full(len(times),np.nan)
        if good.any():
            local = Rotation.from_quat(a[good,6:]).inv().apply(u[good,:3]-a[good,:3])
            dist[good] = np.linalg.norm(np.maximum(abs(local)-half,0),axis=1)-.5
        clear.append(dist)
        obs.append(np.c_[a[:,[0,1,3,4]],np.where(good,np.linalg.norm(half[:2]),np.nan)])
    minimum = np.min(clear,axis=0) if clear else np.full(len(times),np.nan)
    est = sorted(estimates(preds,specs,rotation,shift),key=lambda r:r[0])
    et = [r[0] for r in est]
    active.sort()
    at = [r[0] for r in active]
    modes = {c['candidate_id']:MODES.get(c['status']) for c in analysis.get('cycles',[]) if c['published']}
    failure = (analysis.get('first_break') or {}).get('bag_stamp')
    with output.open('x',newline='') as f:
        writer = csv.writer(f)
        writer.writerow(HEADER)
        for k,t in enumerate(times):
            row = [t,*u[k,:6],*acc[k],math.atan2(math.sin(u[k,6]),math.cos(u[k,6]))]
            for i in range(2):
                row.extend(obs[i][k] if i<len(obs) else [None]*5)
            j = bisect_right(et,t)
            nearest = min(range(max(0,j-1),min(len(est),j+1)),key=lambda a:abs(et[a]-t),default=None)
            frame = est[nearest][1] if nearest is not None and abs(et[nearest]-t)<=.03 else {}
            for i in range(2):
                row.extend(frame.get(i,[None]*7))
            idx = bisect_right(at,t+1e-9)-1
            mode = modes.get(active[idx][2]) if idx>=0 and active[idx][1]>t else None
            if failure is not None and failure<=t<=truth[-1,0] and not mode:
                mode = 'FAIL'
            row.extend([minimum[k],err[k],*goal,math.degrees(1.571),10.,mode])
            writer.writerow(['' if isinstance(v,float) and math.isnan(v) else v for v in row])
    return validate(output)


def validate(path):
    with path.open() as f:
        rows = csv.DictReader(f)
        if rows.fieldnames!=HEADER:
            raise ValueError('bad header')
        count, previous, present = 0, None, dict.fromkeys(HEADER,0)
        for row in rows:
            if None in row or None in row.values():
                raise ValueError('bad column count')
            t = float(row['t'])
            if previous is not None and abs(t-previous-.05)>1e-8:
                raise ValueError('bad sample interval')
            for key,val in row.items():
                if val=='':
                    continue
                present[key]+=1
                if key.endswith('_state'):
                    if val not in ('observed','unresolved','expired','none'):
                        raise ValueError('bad state')
                elif key=='planner_mode':
                    if val not in [*MODES.values(),'FAIL']:
                        raise ValueError('bad mode')
                elif not math.isfinite(float(val)):
                    raise ValueError('nonfinite '+key)
            count+=1
            previous=t
    if count<2 or not present['uav_x']:
        raise ValueError('no vehicle trace')
    return dict(rows=count,columns=len(HEADER),bytes=path.stat().st_size,present=present)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('run',type=Path)
    parser.add_argument('--output',type=Path)
    args=parser.parse_args()
    print(json.dumps(export(args.run,args.output or args.run/'viz_trace.csv')))
