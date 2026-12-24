#!/usr/bin/env python3
"""Offline ROS/PX4 tracking identification. Never feeds truth into the planner."""
import argparse,json,csv,re
from pathlib import Path
import numpy as np
import rosbag
from pyulog import ULog
from today_sitl_extract import inspect
from sitl_ulog import counts

def stats(x):
 a=np.asarray(x,float)
 return dict(n=len(a),mean=float(np.mean(a)),p50=float(np.percentile(a,50)),p95=float(np.percentile(a,95)),p99=float(np.percentile(a,99)),max=float(np.max(a))) if len(a) else None

def attempt_metrics(details):
 # Preserve every recorded release, including failures before a solve and
 # post-abort callbacks. Also report the active governor cohort separately.
 def summarize(rows):
  times=[r['processing_ms'] for r in rows if r.get('processing_ms') is not None]
  return dict(attempts=len(rows),failed=sum(not r.get('published') for r in rows),
              missing_times=len(rows)-len(times),processing_ms=stats(times))
 return dict(all_releases=summarize(details),
             governed=summarize([r for r in details if r.get('tracking_governor')]))

def progress_metrics(times,feedback,goal):
 # Whole command interval and the interior of the start-to-goal axis.
 # Integrate left samples over actual time, never discard negative velocities.
 direction=np.asarray(goal)-feedback[0,:3]
 length=float(np.linalg.norm(direction))
 if not length>0 or len(times)<2:return None
 direction/=length
 distance=(feedback[:,:3]-feedback[0,:3])@direction
 speed=feedback[:,3:6]@direction
 dt=np.diff(times)
 if np.any(dt<0):raise ValueError('nonmonotone output clock')
 def window(mask):
  if not mask.any():return None
  v=speed[:-1][mask];dur=dt[mask]
  return dict(duration_s=float(dur.sum()),minimum_mps=float(v.min()),
              stall_s=float(dur[(v>=0)&(v<.05)].sum()),reverse_s=float(dur[v<0].sum()),
              reverse_m=float(np.maximum(-v,0)@dur))
 return dict(axis=direction.tolist(),full=window(dt>0),
             cruise=window((dt>0)&(distance[:-1]>=.5)&(distance[:-1]<=length-.5)),
             cruise_endpoint_exclusion_m=.5,stall_threshold_mps=.05)

def xyz(v):return [v.x,v.y,v.z]
def analyze(run):
 commands=[];outputs=[];odom=[];details=[];truth=[];goal=None;revokes=[];permits={};command_ids=[]
 with rosbag.Bag(str(run/'scene.bag')) as b:
  bag_end=b.get_end_time()
  for topic,m,t in b.read_messages(topics=['/ego_dynamic/position_cmd','/mavros/setpoint_raw/local','/ego_bridge/odom','/ego_shadow/dynamic_candidate_refiner/solve_details','/gazebo/model_states','/ego_shadow/waypoints','/ego_shadow/dynamic_candidate_refiner/submission_events','/ego_shadow/dynamic_candidate_refiner/execution_permit']):
   if topic.endswith('position_cmd'):
    commands.append([m.header.stamp.to_sec()]+xyz(m.position)+xyz(m.velocity)+xyz(m.acceleration));command_ids.append(m.trajectory_id)
   elif topic.endswith('setpoint_raw/local') and m.type_mask==2048:outputs.append([m.header.stamp.to_sec()]+xyz(m.position)+xyz(m.velocity)+xyz(m.acceleration_or_force))
   elif topic.endswith('odom'):odom.append([m.header.stamp.to_sec()]+xyz(m.pose.pose.position)+xyz(m.twist.twist.linear))
   elif topic.endswith('solve_details'):details.append(json.loads(m.data))
   elif topic.endswith('submission_events'):
    event=json.loads(m.data)
    if event.get('event')=='revoke':revokes.append(dict(receipt=t.to_sec(),**event))
   elif topic.endswith('execution_permit') and not m.revoked:permits[m.candidate_id]=(m.start_time.to_sec(),m.valid_until.to_sec())
   elif topic.endswith('waypoints') and m.poses:goal=xyz(m.poses[0].pose.position)
   elif topic.endswith('model_states') and 'iris' in m.name:
    i=m.name.index('iris');truth.append([t.to_sec()]+xyz(m.pose[i].position)+xyz(m.twist[i].linear))
 c=np.array(commands);o=np.array(odom);m=np.array(outputs)
 result=inspect(run)
 result['attempt_metrics']=attempt_metrics(details)
 result['source_fingerprint']=str(run.parent/(run.name+'_fingerprint'))
 scenario=Path(result['source_fingerprint'])/'scenario.json'
 result['scenario']=json.loads(scenario.read_text()) if scenario.exists() else {'name':'G1'}
 result['goal']=goal
 if not len(c):
  result['tracking_status']='FAIL_NO_COMMANDS';return result
 p=np.array([np.interp(c[:,0],o[:,0],o[:,i]) for i in range(1,7)]).T
 pe=np.linalg.norm(c[:,1:4]-p[:,:3],axis=1);ve=np.linalg.norm(c[:,4:7]-p[:,3:6],axis=1)
 # Acceleration comparisons explicitly labelled diagnostic, with fit window.
 oa=np.empty((len(o),3));oa[:]=np.nan
 for k in range(4,len(o)):
  t=o[max(0,k-5):k+1,0];vel=o[max(0,k-5):k+1,4:7];t=t-t[-1]
  if np.ptp(t)>1e-5:oa[k]=np.linalg.lstsq(np.c_[np.ones(len(t)),t],vel,rcond=None)[0][1]
 aa=np.array([np.interp(c[:,0],o[:,0],oa[:,i]) for i in range(3)]).T
 ae=np.linalg.norm(c[:,7:10]-aa,axis=1)
 ages=[];unpermitted=[]
 for row in m:
  equal=np.where((c[:,0]<=row[0]+1e-6)&(np.max(np.abs(c[:,1:]-row[1:]),axis=1)<1e-8))[0]
  if len(equal):
   ages.append(row[0]-c[equal[-1],0]);cid=command_ids[equal[-1]];lease=permits.get(cid)
   if lease is None or not lease[0]-1e-6<=row[0]<lease[1]+1e-6:unpermitted.append(dict(time=float(row[0]),id=int(cid)))
 accepted=[d for d in details if d.get('published')]
 state_errors=[d['publication_check'].get('latest_state_error') for d in accepted]
 state_errors=[e for e in state_errors if e is not None]
 result.update(position_error_m=stats(pe),velocity_error_mps=stats(ve),acceleration_fit_error_mps2=stats(ae[np.isfinite(ae)]),
   state_error_by_order=[stats(np.array(state_errors)[:,i]) for i in range(3)] if state_errors else None,
   tracking_output_count=len(m),exact_output_matches=len(ages),command_age_s=stats(ages),
   authorized_command_duration_s=float(c[-1,0]-c[0,0]),
   nominal_config=next((d.get('tracking_governor') for d in accepted if d.get('tracking_governor')),None),
   controller_test_qp_calls=sum(len(d.get('solver_calls',[])) for d in accepted),
   task_end_goal_error=float(np.linalg.norm(p[-1,:3]-goal)) if goal else None,
   reached_and_stopped=bool(goal and np.linalg.norm(p[-1,:3]-goal)<.05 and np.linalg.norm(p[-1,3:6])<.03),
   commanded_peak_axis_speed=float(np.max(np.abs(c[:,4:7]))),commanded_peak_axis_acceleration=float(np.max(np.abs(c[:,7:10]))),
   performance_ms=stats([d['processing_ms'] for d in accepted]),
   governor_ms=stats([d['tracking_reference']['generation_ms'] for d in accepted if d.get('tracking_reference') and 'generation_ms' in d['tracking_reference']]))
 result['algorithm']['reference']=next((d['tracking_reference']['mode'] for d in accepted if d.get('tracking_reference')),'NOT_RECORDED')
 result['unpermitted_mavros_outputs']=unpermitted
 result['revocations_after_first_command']=[e for e in revokes if e['receipt']>=c[0,0]]
 log=run.parent/(run.name+'_fingerprint')/'launch.log'
 result['bridge_stops']=[]
 result['bridge_stops_after_capture']=[]
 if log.exists():
  for line in log.read_text(errors='replace').splitlines():
   match=re.search(r', ([0-9.]+)\]: HOLD: (.*?)\. Follow',line)
   if match and float(match[1])>=c[0,0]:
    field='bridge_stops' if float(match[1])<=bag_end else 'bridge_stops_after_capture'
    result[field].append(dict(time=float(match[1]),reason=match[2]))
 if len(m):
  feedback=np.array([np.interp(m[:,0],o[:,0],o[:,i]) for i in range(1,7)]).T
  result['actual_tracking_position_error_m']=stats(np.linalg.norm(m[:,1:4]-feedback[:,:3],axis=1))
  result['actual_tracking_velocity_error_mps']=stats(np.linalg.norm(m[:,4:7]-feedback[:,3:6],axis=1))
  if goal:result['forward_progress']=progress_metrics(m[:,0],feedback,goal)
  start_hold=None;longest=0.;completion=None
  for i,row in enumerate(m):
   stable=goal is not None and np.linalg.norm(feedback[i,:3]-goal)<.05 and np.linalg.norm(feedback[i,3:6])<.03 and np.linalg.norm(row[4:7])<.03
   if stable:
    if start_hold is None or (i and row[0]-m[i-1,0]>.08):start_hold=row[0]
    longest=max(longest,row[0]-start_hold)
    if longest>=2 and completion is None:completion=float(row[0])
   else:start_hold=None
  result['longest_authorized_goal_stop_s']=float(longest)
  result['goal_completion_time_s']=completion
  result['reached_and_stopped']=completion is not None
 with (run/'tracking_samples.csv').open('w') as f:
  w=csv.writer(f);w.writerow(['ros_time','position_error_m','velocity_error_mps','six_sample_accel_fit_error_mps2','ref_vx','measured_vx','ref_ax','measured_ax_fit'])
  w.writerows(zip(c[:,0],pe,ve,ae,c[:,4],p[:,3],c[:,7],aa[:,0]))
 if (run/'px4.ulg').exists():
  u=ULog(str(run/'px4.ulg'));(run/'px4_parameters.json').write_text(json.dumps(u.initial_parameters,indent=2))
  result['firmware']=u.msg_info_dict
  streams={d.name:d.data for d in u.data_list if d.multi_id==0}
  sp=streams.get('trajectory_setpoint');offset=[];matched=[]
  if sp is not None and len(m):
   ned=np.c_[m[:,2],m[:,1],-m[:,3],m[:,5],m[:,4],-m[:,6],m[:,8],m[:,7],-m[:,9]]
   for k in range(len(sp['timestamp'])):
    val=np.array([sp[f][k] for f in ['x','y','z','vx','vy','vz','acceleration[0]','acceleration[1]','acceleration[2]']])
    errors=np.max(np.abs(ned-val),axis=1);idx=int(np.argmin(errors))
    if errors[idx]<1e-5 and np.linalg.norm(m[idx,4:7])>.02:
     offset.append(float(sp['timestamp'][k]*1e-6-m[idx,0]));matched.append([float(m[idx,0]),float(sp['timestamp'][k]*1e-6)])
  result['clock_association']=dict(exact_moving_setpoint_matches=len(offset),px4_minus_ros_s=stats(offset),note='Clock offset plus sampling/transport; not a measured pure communication delay',pairs=matched)
  if offset and 'vehicle_local_position' in streams:
   d=streams['vehicle_local_position'];pt=d['timestamp']*1e-6-np.median(offset)
   pa=np.array([np.interp(c[:,0],pt,d[f])*sign for f,sign in [('ay',1),('ax',1),('az',-1)]]).T
   result['px4_acceleration_error_mps2']=stats(np.linalg.norm(c[:,7:10]-pa,axis=1))
   # Identification shifts response relative to the time-associated commanded
   # velocity. Descriptive fit only: gain/transients are not a pure delay.
   losses=[]
   for lag in np.arange(0,.501,.005):
    vel=np.array([np.interp(c[:,0]+lag,pt,d[f])*sign for f,sign in [('vy',1),('vx',1),('vz',-1)]]).T
    mask=(np.linalg.norm(c[:,4:7],axis=1)>.01)&(c[:,0]+lag<=c[-1,0])
    losses.append(float(np.mean((vel[mask]-c[mask,4:7])**2)) if mask.any() else float('inf'))
   result['velocity_response_fit']=dict(best_lag_s=float(np.argmin(losses)*.005),mse=min(losses),note='Descriptive velocity shift fit over 0..500ms; includes controller dynamics, not network latency')
  result['ulog_required_streams']=counts(streams)
 if result['scenario'].get('name') == 'T2':
  try:
   from stage_G_static import audit
   result['static_audit']=audit(run,scenario.parent,result['scenario'],min(m[:,0]),max(m[:,0]),result['cycles'])
  except Exception as exc:
   import traceback
   result['static_audit']=dict(error=str(exc),traceback=traceback.format_exc())
   traceback.print_exc()
 result['physical_collision_proof']='NOT_RECORDED: no contact sensor; Gazebo/ULog poses retained for geometry reconstruction'
 return result
if __name__=='__main__':
 parser=argparse.ArgumentParser();parser.add_argument('run');args=parser.parse_args();path=Path(args.run)
 result=analyze(path);(path/'stage_G_analysis.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))
