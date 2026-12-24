#!/usr/bin/env python3
"""Read-only phase-01 timings. Uses ROS rosbag on Ubuntu, or exported JSONL locally."""
import argparse,json
from pathlib import Path
from collections import Counter,defaultdict
import numpy as np

def distribution(values):
 return dict(n=len(values),**dict(zip(('p50','p95','p99','max'),map(float,np.percentile(values,[50,95,99,100]))))) if values else dict(n=0)

def analyze(rows):
 phases=defaultdict(list);callbacks=defaultdict(list);cycles=[];solves=[]
 for r in rows:
  if 'phase_trace' in r:
   solves.append(r)
   for phase in r['phase_trace']:phases[phase['phase']].append(phase)
  if r.get('event')=='callback_timing':callbacks[r['callback']].append(r)
  if r.get('event')=='cycle' and r.get('goal_epoch',0)>0:cycles.append(r)
 starts=[r for r in cycles if r.get('candidate_id',-1)>=0]
 result=dict(schema=1,status='RECORDED_NOT_FLIGHT_ACCEPTANCE',solves=len(solves),cycles=len(cycles),
  phases={k:{field:distribution([r[field] for r in v]) for field in ('wall_ms','thread_cpu_ms')} for k,v in phases.items()},
  callbacks={k:{field:distribution([r[field] for r in v]) for field in ('wall_ms','thread_cpu_ms','lock_wait_ms','lock_hold_ms')} for k,v in callbacks.items()},
  failures=dict(Counter((r.get('failure_phase') or 'not_recorded')+':'+r.get('reason','') for r in solves)),
  solve_calls=sum(len(r.get('solver_calls',[])) for r in solves),
  published_start_regressions=[dict(previous=a['execution_start'],next=b['execution_start']) for a,b in zip(starts,starts[1:]) if b['execution_start']<a['execution_start'] and (a.get('planner_session'),a.get('clock_epoch'))==(b.get('planner_session'),b.get('clock_epoch'))],
  release_to_return_ms=distribution([r['cycle_ms']+r['queue_delay_ms'] for r in cycles]),
  skipped_releases=sum(r.get('missed_releases',0) for r in cycles),
  note='All goal-epoch cycles including warmup; nested seed_total includes child phases, do not sum; callback input age is not transport queue time; ROS clock resets require separate epochs.')
 if not solves or not cycles or not phases or 'tick' not in callbacks:result['status']='INCOMPLETE_TELEMETRY'
 return result

def main():
 p=argparse.ArgumentParser();p.add_argument('--directory',required=True);p.add_argument('--jsonl');a=p.parse_args();folder=Path(a.directory)
 rows=[]
 if a.jsonl:
  rows=[json.loads(s) for s in Path(a.jsonl).read_text().splitlines() if s.strip()]
 else:
  import rosbag
  topics=['/ego_shadow/dynamic_candidate_refiner/solve_details','/ego_shadow/dynamic_candidate_refiner/submission_events']
  for path in sorted(folder.glob('scene*.bag')):
   with rosbag.Bag(str(path)) as bag:
    for _,msg,_ in bag.read_messages(topics=topics):rows.append(json.loads(msg.data))
 result=analyze(rows);folder.mkdir(parents=True,exist_ok=True)
 (folder/'phase01_metrics.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
 print(json.dumps({k:result[k] for k in ('status','solves','cycles','solve_calls','skipped_releases')}))
 if result['status']=='INCOMPLETE_TELEMETRY':raise SystemExit(2)
if __name__=='__main__':main()
