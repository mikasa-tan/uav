#!/usr/bin/env python3
"""Deterministic run06 evidence and conservative-reference fixed-input replay."""
import json,math,sys
from pathlib import Path
import numpy as np
import rosbag
from pyulog import ULog
from dynamic_obstacle_sim.static_free_space import FreeGrid
from dynamic_obstacle_sim.candidate_refiner import Refiner
from dynamic_obstacle_sim.collision_monitor import Spline
from dynamic_obstacle_sim.tracking_reference import TrackingGovernor

def curve(d):return Spline(d['order'],d['knots'],d['points'],d['start'],d['id'])
def run(root,out):
 out.mkdir(parents=True,exist_ok=True);rows=[];maps={};odom=[];commands=[];mav=[]
 with rosbag.Bag(str(root/'scene.bag')) as b:
  for topic,m,t in b.read_messages(topics=['/ego_shadow/collision_snapshot','/ego_shadow/dynamic_candidate_refiner/solve_details','/ego_bridge/odom','/ego_dynamic/position_cmd','/mavros/setpoint_raw/local']):
   if topic.endswith('collision_snapshot') and m.valid and len(m.collision)==math.prod(m.shape)>0:maps[(m.map_id,int(m.revision))]=m
   elif topic.endswith('solve_details'):
    d=json.loads(m.data)
    if 982<=d.get('release_sequence',-1)<=989:rows.append(d)
   elif topic.endswith('odom'):odom.append((m.header.stamp.to_sec(),[m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z],[m.twist.twist.linear.x,m.twist.twist.linear.y,m.twist.twist.linear.z]))
   elif topic.endswith('position_cmd'):commands.append((m.header.stamp.to_sec(),[getattr(getattr(m,k),a) for k in ['position','velocity','acceleration'] for a in 'xyz']))
   elif topic.endswith('setpoint_raw/local') and m.type_mask==2048:mav.append((m.header.stamp.to_sec(),[getattr(getattr(m,k),a) for k in ['position','velocity','acceleration_or_force'] for a in 'xyz']))
 (out/'run06_cycles_982_989.json').write_text(json.dumps(rows,indent=2))
 gov=TrackingGovernor();trend=[]
 for row in rows:
  errors=row['publication_check']['latest_state_error'];m=np.zeros((3,3));m[:,0]=errors
  trend.append(dict(cycle=row['release_sequence'],**gov.update(row['evaluation_time'],np.zeros((3,3)),m)))
 assert rows[-1]['reason']=='latest_moving_state_inconsistent'
 assert rows[-1]['publication_check']['latest_state_error'][0]>.05
 matches=[]
 for t,v in mav:
  candidates=[(s,w) for s,w in commands if s<=t and np.max(np.abs(np.array(v)-w))<1e-9]
  if candidates:matches.append((t,t-max(s for s,w in candidates)))
 o=np.asarray([r[0] for r in odom]);p=np.array([r[1] for r in odom]);errors=[]
 for t,v in commands:
  errors.append(np.linalg.norm(np.array(v[:3])-[np.interp(t,o,p[:,i]) for i in range(3)]))
 u=ULog(str(root/'px4.ulg'))
 (out/'run06_px4_parameters.json').write_text(json.dumps(u.initial_parameters,indent=2))
 evidence=dict(status='REPRODUCED',cycles=trend,command_count=len(commands),mavros_tracking_count=len(mav),exact_pva_matches=len(matches),command_age_s=[a for t,a in matches],interpolated_position_max=float(max(errors)),firmware=u.msg_info_dict,ulog_topics=[dict(name=d.name,instance=d.multi_id,count=len(d.data['timestamp'])) for d in u.data_list])
 (out/'run06_replay.json').write_text(json.dumps(evidence,indent=2))
 first=rows[0];key=(first['map_id'],first['map_revision']);msg=maps[key]
 assert msg.scene_session==first['map_scene_session'] and abs(msg.header.stamp.to_sec()-first['map_stamp'])<1e-6
 grid=FreeGrid(msg,.4,.1,planning_frame='map');results=[]
 for mode in ['off','controller_test','governed']:
  r=Refiner(require_static=True);r.tracking_mode=mode
  for repeat in range(3):
   result=r.refine(curve(first['source']),first['prediction'],first['evaluation_time'],True,grid,state=np.array(first['state']),goal=np.array(first['goal']),start_time=first['reference']['start'])
   results.append(dict(mode=mode,repeat=repeat,status=result['status'],reason=result['reason'],ms=result['processing_ms'],static=result.get('static_verified'),dynamic=result.get('dynamic_verified'),tracking=result.get('tracking_reference')))
 (out/'fixed_input_replay.json').write_text(json.dumps(results,indent=2))
 print(json.dumps(dict(evidence={k:v for k,v in evidence.items() if k not in ('ulog_topics','cycles','command_age_s')},fixed_input=results),indent=2))
if __name__=='__main__':run(Path(sys.argv[1]),Path(sys.argv[2]))
