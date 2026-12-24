#!/usr/bin/env python3
"""Export every planning cycle and command from finalized bags; no flight actions."""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path
import numpy as np
from dynamic_obstacle_sim.collision_monitor import Spline, xyz
from dynamic_obstacle_sim.candidate_refiner import basis, derivative_matrix


def distribution(values):
    a=np.asarray(values,float)
    return dict(n=len(a),**dict(zip(('p50','p95','p99','max'),map(float,np.percentile(a,[50,95,99,100]))))) if len(a) else dict(n=0,p50=None,p95=None,p99=None,max=None)


def temporal_coverage(cycles):
    starts=[r['execution_start'] for r in cycles if 'execution_start' in r]
    if not starts:return None
    if any(b<a for a,b in zip(starts,starts[1:])):return None
    lo,hi=min(starts),max(starts)+.1
    intervals=sorted((r['execution_start'],r['execution_start']+.1) for r in cycles
        if 'execution_start' in r and r['status'] in ('DYNAMIC_CANDIDATE','UNCHANGED_CANDIDATE','GOAL_HOLD','FALLBACK_REUSE'))
    total=0.;right=lo
    for a,b in intervals:
        total+=max(0.,min(b,hi)-max(a,right,lo));right=max(right,b)
    return total/(hi-lo) if hi>lo else 0.


def cycle_summary(cycles):
    wall=[r['wall_start'] for r in cycles]
    periods=np.diff(wall)*1000 if len(wall)>1 else []
    fresh=[r for r in cycles if r['status'] in ('DYNAMIC_CANDIDATE','UNCHANGED_CANDIDATE','GOAL_HOLD')]
    conflict=[r for r in cycles if r.get('baseline_status')=='NOMINAL_CONFLICT']
    accepted=sum(r['status'] in ('DYNAMIC_CANDIDATE','UNCHANGED_CANDIDATE','GOAL_HOLD','FALLBACK_REUSE') for r in cycles)
    return dict(cycles=len(cycles),statuses=dict(Counter(r['status'] for r in cycles)),
        reasons=dict(Counter(r['reason'] for r in cycles)),period_ms=distribution(periods),
        cycle_ms=distribution([r['cycle_ms'] for r in cycles]),submit_ms=distribution([r['submit_ms'] for r in fresh]),
        queue_ms=distribution([r.get('queue_delay_ms',0) for r in cycles]),
        deadline_misses=sum(r.get('deadline_miss',False) or r['cycle_ms']>100 for r in cycles),
        verified_cycle_ratio=accepted/len(cycles) if cycles else 0.,
        verified_short_segment_ratio=temporal_coverage(cycles),
        fresh_plan_ratio=len(fresh)/len(cycles) if cycles else 0.,
        conflict_cycles=len(conflict),conflict_new_successes=sum(r['status']=='DYNAMIC_CANDIDATE' for r in conflict),
        stages={population:{key:distribution([r.get('timing_ms',{}).get(key,0) for r in rows
                  if r.get('timing_ms',{}).get(key,0)>0]) for key in ('corridor_build','qp_build','osqp_solve',
                    'static_verify','dynamic_verify','submission_recheck')}
                for population,rows in (('all',cycles),('conflict',conflict))})


def curve(data):
    return Spline(int(data['order']),data['knots'],data['points'],data['start'],data.get('id',0))


def main():
    import rosbag
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--directory',required=True)
    ap.add_argument('--warmup',type=float,default=10.);ap.add_argument('--expect-feasible',action='store_true')
    args=ap.parse_args();root=Path(args.directory);bags=sorted(root.glob('scene*.bag'))
    if not bags:ap.error('No finalized scene*.bag')
    cycles=[];events=[];commands=[];curves={};permits={};switches=[];activations=[];goals=[]
    measured=None;previous_velocity=None;previous_stamp=None;last_command_id=None;watermark=0;errors=[]
    base='/ego_shadow/dynamic_candidate_refiner'
    topics=[base+'/submission_events',base+'/solve_details',base+'/trajectory',base+'/execution_permit',base+'/cancel_before_id',
        '/ego_dynamic/position_cmd','/ego_shadow/candidate_handover/position_cmd','/dynamic_traj_server/status',
        '/ego_bridge/odom','/ego_truth/odom','/ego_shadow/waypoints','/mavros/setpoint_raw/local']
    def values(p,v,a):return {prefix+axis:float(value) for prefix,array in (('p_',p),('v_',v),('a_',a)) for axis,value in zip('xyz',array)}
    for bag_path in bags:
        with rosbag.Bag(str(bag_path),'r') as bag:
            for topic,msg,stamp in bag.read_messages(topics=topics):
                t=stamp.to_sec()
                if topic==base+'/submission_events':
                    event=json.loads(msg.data);events.append(event)
                    if event.get('event')=='cycle':cycles.append(event)
                elif topic==base+'/solve_details':
                    detail=json.loads(msg.data)
                    if detail.get('candidate') is not None:
                        c=curve(detail['candidate']);curves[detail['candidate_id']]=c
                elif topic==base+'/trajectory':
                    curves[msg.traj_id]=Spline(msg.order,msg.knots,[xyz(p) for p in msg.pos_pts],msg.start_time.to_sec(),msg.traj_id)
                elif topic==base+'/execution_permit':
                    if msg.revoked:watermark=max(watermark,msg.candidate_id+1)
                    else:permits[msg.candidate_id]=(msg.start_time.to_sec(),msg.end_time.to_sec(),msg.valid_until.to_sec(),msg.goal_epoch)
                elif topic==base+'/cancel_before_id':watermark=max(watermark,msg.data)
                elif topic.endswith('/odom'):
                    ot=msg.header.stamp.to_sec();v=np.array(xyz(msg.twist.twist.linear));a=None
                    if previous_stamp is not None and .005<=ot-previous_stamp<=.2:a=(v-previous_velocity)/(ot-previous_stamp)
                    measured=dict(stamp=ot,frame=msg.header.frame_id,p=xyz(msg.pose.pose.position),v=v,a=a)
                    previous_stamp,previous_velocity=ot,v
                elif topic=='/ego_shadow/waypoints':
                    if msg.poses:goals.append(dict(time=t,frame=msg.header.frame_id,position=xyz(msg.poses[0].pose.position)))
                elif topic=='/dynamic_traj_server/status':
                    if msg.data.startswith('event=activated;'):
                        activations.append(dict(time=t,**dict(field.split('=',1) for field in msg.data.split(';'))))
                else:
                    is_raw=topic=='/mavros/setpoint_raw/local';ct=msg.header.stamp.to_sec()
                    p,v,a=np.array(xyz(msg.position)),np.array(xyz(msg.velocity)),np.array(xyz(msg.acceleration_or_force if is_raw else msg.acceleration))
                    tid=-1 if is_raw else msg.trajectory_id
                    row=dict(time=ct,received=t,channel='mavros' if is_raw else 'executor',id=tid,frame=msg.header.frame_id,**values(p,v,a))
                    if is_raw:row['type_mask']=msg.type_mask
                    else:
                        permit=permits.get(tid);c=curves.get(tid)
                        row['permit_valid']=bool(permit and tid>=watermark and permit[0]<=ct<permit[2]+1e-8
                            and c is not None and abs(c.start-permit[0])<1e-6 and abs(c.end-permit[1])<1e-6)
                        if c is not None and c.start<=ct<=c.end:
                            ref=np.array([basis(c)(ct-c.start+c.u[3],k)@c.points for k in (0,1,2)])
                            row['curve_command_error']=float(np.max(np.abs(ref-np.array([p,v,a]))))
                        if last_command_id is not None and tid!=last_command_id and tid in curves and last_command_id in curves:
                            old,new=curves[last_command_id],curves[tid];sw=dict(old_id=last_command_id,new_id=tid,time=ct)
                            if old.start<=new.start<=old.end:
                                error=[float(np.max(np.abs(basis(new)(new.u[3],k)@new.points-
                                       basis(old)(new.start-old.start+old.u[3],k)@old.points))) for k in (0,1,2)]
                                sw.update(p_error=error[0],v_error=error[1],a_error=error[2])
                            else:sw['gap']=True
                            switches.append(sw)
                        last_command_id=tid
                    if measured is not None and measured['frame']==row['frame']:
                        row['odom_age']=ct-measured['stamp']
                        row.update({'measured_'+k:v for k,v in values(measured['p'],measured['v'],measured['a'] if measured['a'] is not None else [float('nan')]*3).items()})
                        row['position_error']=float(np.linalg.norm(p-measured['p']))
                        if goals and goals[-1]['frame']==measured['frame']:
                            row['goal_distance']=float(np.linalg.norm(np.array(goals[-1]['position'])-measured['p']))
                    commands.append(row)
    # Explicitly excluded warmup remains in CSV; no failures are removed from the formal interval.
    goal_cycles=[r for r in cycles if r.get('goal_epoch',0)>0]
    origin=(goal_cycles or cycles)
    cutoff=origin[0]['wall_start']+args.warmup if origin else 0
    formal=[r for r in cycles if r['wall_start']>=cutoff]
    timing=cycle_summary(formal);duration=formal[-1]['wall_start']-formal[0]['wall_start'] if len(formal)>1 else 0
    timing['warmup_s']=args.warmup;timing['formal_duration_s']=duration
    period=timing['period_ms'];submit=timing['submit_ms']
    timing['goal_present']=bool(goal_cycles)
    eligible=duration>=599. and args.expect_feasible and bool(goal_cycles)
    timing['performance_verdict']=('PASS_THIS_RUN' if eligible and period['n'] and 95<=period['p99']<=105
        and submit['n'] and submit['p99']<=90 and submit['max']<=100 and timing['deadline_misses']==0
        and timing['verified_short_segment_ratio'] is not None and timing['verified_short_segment_ratio']>=.99 and timing['conflict_new_successes']>0
        else 'NOT_PASSED')
    def export(name,rows):
        columns=list(dict.fromkeys(key for row in rows for key in row))
        with (root/name).open('w',newline='',encoding='utf-8') as stream:
            writer=csv.DictWriter(stream,fieldnames=columns);writer.writeheader()
            writer.writerows({k:json.dumps(v,ensure_ascii=False) if isinstance(v,(dict,list)) else v for k,v in row.items()} for row in rows)
    export('cycle_timing.csv',cycles);export('tracking_and_commands.csv',commands)
    export('activation_events.csv',activations);export('switch_continuity.csv',switches)
    (root/'submission_events.jsonl').write_text(''.join(json.dumps(e,ensure_ascii=False,allow_nan=False)+'\n' for e in events),encoding='utf-8')
    executor=[r for r in commands if r['channel']=='executor'];raw=[r for r in commands if r['channel']=='mavros']
    axis_stats={channel:{field:max((abs(r.get(field,0)) for r in rows),default=None)
        for field in ('v_x','v_y','v_z','a_x','a_y','a_z')} for channel,rows in (('executor',executor),('mavros',raw))}
    report=dict(timing=timing,command_axis_peaks=axis_stats,executor_samples=len(executor),mavros_samples=len(raw),
        commands_without_permit=sum(not r['permit_valid'] for r in executor),switches=len(switches),
        discontinuities=[s for s in switches if s.get('gap') or max(s.get(k,0) for k in ('p_error','v_error','a_error'))>1e-4],
        executor_period_ms=distribution(np.diff([r['time'] for r in executor])*1000),
        mavros_period_ms=distribution(np.diff([r['time'] for r in raw])*1000),
        goal_distances=distribution([r['goal_distance'] for r in executor if 'goal_distance' in r]),
        goal_reached_observed=any(r.get('goal_distance',float('inf'))<.15 and
            max(abs(r.get('measured_v_'+axis,float('inf'))) for axis in 'xyz')<.1 for r in executor),
        goals=goals,errors=errors,px4_internal_axis_limits='NOT_VERIFIED_REQUIRES_FIRMWARE_AND_ULOG',
        scope='Recorded reference/permit/timing evidence; each scenario, ROI cleanup and PX4 tracking require separate review.')
    (root/'rolling_report.json').write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
    print(json.dumps(dict(cycles=timing['cycles'],performance=timing['performance_verdict'],executor_samples=len(executor)),ensure_ascii=False))


if __name__=='__main__':main()
