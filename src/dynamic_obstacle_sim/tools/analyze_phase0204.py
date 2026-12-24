#!/usr/bin/env python3
"""Compact-map/per-cycle evidence audit; expected trace-off absence is explicit."""
import argparse,csv,json
from collections import Counter
from pathlib import Path
import numpy as np
from analyze_phase01 import analyze,distribution
from dynamic_obstacle_sim.static_free_space import FreeGrid,require_raw_depth

def main():
    import rosbag
    parser=argparse.ArgumentParser();parser.add_argument('--directory',type=Path,required=True)
    parser.add_argument('--trace',choices=['true','false'],required=True);args=parser.parse_args()
    folder=args.directory;bags=sorted(folder.glob('scene*.bag'))
    if not bags:raise ValueError('No finalized scene*.bag')
    rows=[];maps=[];legacy_maps=[];errors=[];raw={};compact_pending={};equivalence=[];tracks=[];predictions=[]
    def compare(key):
        if key not in raw or key not in compact_pending:return
        legacy=raw.pop(key);grid=compact_pending.pop(key)
        old=FreeGrid(legacy,.4,.1,legacy.header.frame_id)
        different=int(np.count_nonzero(old.center_free!=grid.center_free))
        equivalence.append(dict(revision=legacy.revision,different_voxels=different))
        if different:errors.append(dict(revision=legacy.revision,error='collision_mask_differs_from_legacy',different_voxels=different))
    for path in bags:
        with rosbag.Bag(str(path)) as bag:
            for topic,msg,stamp in bag.read_messages(topics=[
                '/ego_shadow/dynamic_candidate_refiner/solve_details','/ego_shadow/dynamic_candidate_refiner/submission_events',
                '/ego_shadow/collision_snapshot','/ego_shadow/voxel_snapshot','/visual_depth_tracker/status','/ego_shadow/predictions']):
                if topic.endswith(('/solve_details','/submission_events')):rows.append(json.loads(msg.data))
                elif topic.endswith('/status'):tracks.append(json.loads(msg.data))
                elif topic.endswith('/predictions'):
                    if msg.valid:
                        for o in msg.obstacles:
                            predictions.append(dict(id=o.id,stamp=msg.header.stamp.to_sec(),observation=o.observation_stamp.to_sec(),
                                positions=[[p.x,p.y,p.z] for p in o.positions],offsets=[t.to_sec() for t in msg.time_offsets]))
                elif topic.endswith('/voxel_snapshot'):
                    legacy_maps.append(dict(map_id=msg.map_id,revision=msg.revision,valid=msg.valid,reason=msg.reason,
                        age_ms=(stamp.to_sec()-msg.header.stamp.to_sec())*1000,bytes=len(msg.cells)))
                    if msg.valid:
                        raw[(msg.map_id,msg.revision)]=msg
                        compare((msg.map_id,msg.revision))
                        while len(raw)>8:del raw[next(iter(raw))]
                elif topic.endswith('/collision_snapshot'):
                    maps.append(dict(map_id=msg.map_id,revision=msg.revision,valid=msg.valid,reason=msg.reason,
                        age_ms=(stamp.to_sec()-msg.header.stamp.to_sec())*1000,bytes=len(msg.collision)))
                    if msg.valid:
                        try:
                            require_raw_depth(msg);grid=FreeGrid(msg,.4,.1,msg.header.frame_id)
                            compact_pending[(msg.map_id,msg.revision)]=grid
                            compare((msg.map_id,msg.revision))
                            while len(compact_pending)>8:del compact_pending[next(iter(compact_pending))]
                        except (ValueError,TypeError) as error:errors.append(dict(revision=msg.revision,error=str(error)))
    compact_count=len(maps)
    if not maps:maps=legacy_maps
    phase=analyze(rows)
    if args.trace=='false':phase['status']='TRACE_DISABLED' if phase['cycles'] else 'INCOMPLETE_TELEMETRY'
    (folder/'phase01_metrics.json').write_text(json.dumps(phase,indent=2),encoding='utf-8')
    cycles=[r for r in rows if r.get('event')=='cycle' and r.get('goal_epoch',0)>0]
    prepare=[r for r in rows if r.get('event')=='map_prepare']
    solves=[r for r in rows if 'phase_trace' in r]
    index={(r.get('planner_session'),r.get('clock_epoch'),r.get('release_sequence')):r for r in cycles}
    def key(r):return (r.get('planner_session'),r.get('clock_epoch'),r.get('release_sequence'))
    ranked=sorted(solves,key=lambda r:index.get(key(r),{}).get('cycle_ms',0),reverse=True)
    (folder/'slowest20.json').write_text(json.dumps([dict(cycle=index.get(key(r)),solve_details=r) for r in ranked[:20]],indent=2),encoding='utf-8')
    fields=['revision','map_prepare_ms','map_queue_ms','acquisition_stamp','received_ros','error','reused_numeric_cache']
    with (folder/'map_prepare.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=fields,extrasaction='ignore');writer.writeheader();writer.writerows(prepare)
    (folder/'prediction_samples.json').write_text(json.dumps(predictions),encoding='utf-8')
    trace_ok=args.trace=='false' or phase['status']=='RECORDED_NOT_FLIGHT_ACCEPTANCE'
    report=dict(status='RECORDED_REQUIRES_REVIEW' if cycles and prepare and maps and not errors and trace_ok else 'INCOMPLETE_OR_INVALID',
        trace=args.trace,cycles=len(cycles),map_prepare_ms=distribution([r['map_prepare_ms'] for r in prepare]),
        map_queue_ms=distribution([r.get('map_queue_ms',0.) for r in prepare]),
        map_prepare_errors=dict(Counter(str(r.get('error')) for r in prepare if r.get('error'))),
        selected_map_age_ms=distribution([(r['evaluation_time']-r['map_stamp'])*1000 for r in solves if r.get('map_stamp') is not None]),
        arrival_map_age_ms=distribution([r['age_ms'] for r in maps if r['valid']]),
        maps=len(maps),invalid_maps=dict(Counter(r['reason'] for r in maps if not r['valid'])),map_contract_errors=errors,
        voxel_equivalence=equivalence,compact_maps=compact_count,
        equivalence_status=('DIFFERENCE_FOUND' if any(r['different_voxels'] for r in equivalence) else 'PAIRED_SAMPLES_CHECKED') if equivalence else 'NOT_RECORDED_ENABLE_DIAGNOSTIC_LAYERS',
        ordinary_candidates=sum(r['status'] in ('DYNAMIC_CANDIDATE','UNCHANGED_CANDIDATE','GOAL_HOLD') for r in cycles),
        release_to_return_ms=phase['release_to_return_ms'],published_start_regressions=phase['published_start_regressions'],
        diagnostic_dropped=max((r.get('diagnostic_dropped',0) for r in cycles),default=0),
        map_updates_coalesced=max((r.get('map_updates_coalesced',0) for r in cycles),default=0),
        unassigned_foreground_pixels=distribution([r['unassigned_foreground_pixels'] for r in tracks if 'unassigned_foreground_pixels' in r]),
        note='All goal cycles including warmup. CPU/RSS is in process_usage.jsonl. No ground-truth prediction accuracy or closed-loop pass inferred.')
    (folder/'phase0204_metrics.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps({k:report[k] for k in ('status','cycles','maps','ordinary_candidates','diagnostic_dropped')}))
    if report['status']!='RECORDED_REQUIRES_REVIEW':raise SystemExit(2)
if __name__=='__main__':main()
