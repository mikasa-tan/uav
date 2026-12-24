#!/usr/bin/env python3
"""Frozen real-map, ideal-feedback integration test; not live tracking evidence."""
import argparse,json,time
from pathlib import Path
import numpy as np
import rosbag
from dynamic_obstacle_sim.static_free_space import FreeGrid
from dynamic_obstacle_sim.collision_monitor import Spline
from dynamic_obstacle_sim.candidate_refiner import Refiner,basis

def main():
 p=argparse.ArgumentParser();p.add_argument('bag');p.add_argument('source');p.add_argument('output');args=p.parse_args()
 d=json.loads(Path(args.source).read_text());c=d['source']
 source=Spline(c['order'],c['knots'],c['points'],10.,c['id'])
 with rosbag.Bag(args.bag) as b:
  msg=next(m for _,m,_ in b.read_messages(topics=['/ego_shadow/collision_snapshot']) if m.map_id==d['map_id'] and m.revision==d['revision'] and len(m.collision))
 grid=FreeGrid(msg,.4,.1)
 assert not grid.active_risk_ids,'Static-only fixture requires no omitted active dynamic risk'
 r=Refiner(require_static=True);r.tracking_mode='governed';r.nominal_speed=r.nominal_acc=r.nominal_jerk=.17
 state=np.array([source.evaluate(source.start),np.zeros(3),np.zeros(3)]);previous=None;rows=[];arrived=False;stable=0
 for k in range(500):
  now=10+k*.1;grid.stamp=now
  if previous is not None:state=np.array([basis(previous)(.1,i)@previous.points for i in [0,1,2]])
  r.tracking_measured=state.copy()
  pred=dict(stamp=now,frame='map',valid=True,status='empty',prediction_version=3,offsets=np.arange(51)*.1,obstacles=[],scene_session=grid.scene_session,scene_sequence=grid.scene_sequence,separation_version=grid.separation_version,resolved_risk_ids=[],retirements={})
  result=r.refine(source,pred,now,True,grid,state,np.array([2,0,1.2]),previous,now+.1)
  rows.append(dict(cycle=k,reason=result['reason'],status=result['status'],ms=result['processing_ms'],static=result.get('static_verified'),dynamic=result.get('dynamic_verified'),state=state.tolist()))
  if result['candidate'] is None:break
  previous=result['candidate']
  stable=stable+1 if np.linalg.norm(state[0]-[2,0,1.2])<.05 and np.linalg.norm(state[1])<.03 else 0
  if stable>=20:arrived=True;break
 out=dict(status='PASS' if arrived else 'FAIL',scope='Frozen exact map geometry and production source; synthetic empty dynamic scene and ideal feedback. No flight/freshness claim.',cycles=rows,goal_reached=arrived)
 Path(args.output).write_text(json.dumps(out,indent=2));print(out['status'],len(rows),rows[-1])
if __name__=='__main__':main()
