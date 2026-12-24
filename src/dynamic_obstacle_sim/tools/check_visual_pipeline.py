#!/usr/bin/env python3
"""Read-only capture. Does not restart objects, send goals, or command the aircraft."""
import argparse
from collections import Counter
import json
from pathlib import Path
import threading
import time
import numpy as np
from dynamic_obstacle_sim.collision_monitor import prediction_data
from dynamic_obstacle_sim.static_free_space import FreeGrid, require_raw_depth, require_scene_coverage
from dynamic_obstacle_sim.stage_timing import STAGES


def summarize(data):
    maps, visual, candidates = (data.get(k,[]) for k in ('maps','visual','candidates'))
    solved=[r for r in candidates if r.get('published') is True
            and r.get('static_verified') and r.get('dynamic_verified')
            and r.get('obstacle_geometry')=='world_aabb'
            and r.get('map_scene_session') and (r.get('dynamic_report') or {}).get('status')=='NOMINAL_CLEAR']
    avoided=[r for r in solved if r.get('baseline_status')=='NOMINAL_CONFLICT' and r.get('status')=='DYNAMIC_CANDIDATE']
    valid_maps=sum(r.get('joint_inputs_valid',False) for r in maps)
    versions={(r.get('map_id'),r.get('revision'),r['stamp']) for r in maps}
    summary=dict(visual_frames=len(visual),valid_visual_frames=sum(r.get('valid',False) for r in visual),
                 visual_statuses=dict(Counter(r.get('status') for r in visual)),
                 retired_dynamic_tracks=max((r.get('retired_dynamic_tracks',0) for r in visual),default=0),
                 joint_map_samples=valid_maps,map_versions=len(versions),map_frozen=len(maps)>1 and len(versions)==1,
                 cleaned_object_voxels=max((r['cleaned_voxels'] for r in maps),default=0),
                 restored_object_voxels=max((r.get('restored_voxels',0) for r in maps),default=0),
                 captured_goals=len(data.get('goals',[])),ego_source_messages=len(data.get('sources',[])),
                 source_statuses=dict(Counter(r.get('reason') for r in data.get('source_reports',[]))),
                 published_box_candidates=len(solved),avoidance_witnesses=len(avoided),
                 map_errors=dict(Counter(r['error'] for r in maps if 'error' in r)),
                 candidate_statuses=dict(Counter(r.get('reason') for r in candidates)),
                 status='VISUAL_SHADOW_WITNESS' if valid_maps and avoided else 'NOT_YET_VERIFIED',
                 execution_authorized=False,
                 scope='Online chain witness only; wall preservation and scene coverage require replay checks.')
    visual_ms=[r['processing_ms'] for r in visual if 'processing_ms' in r]
    if visual_ms:
        summary['visual_ms']=dict(zip(('p50','p95','max'),map(float,np.percentile(visual_ms,[50,95,100]))))
    summary['timing_ms']={}
    for group, rows in (('all',candidates), ('conflict',[r for r in candidates
                       if r.get('solve_baseline_status',r.get('baseline_status'))=='NOMINAL_CONFLICT'])):
        stages={}
        for stage in STAGES:
            values=[r['timing_ms'][stage] for r in rows
                    if r.get('timing_executed',{}).get(stage,r.get('timing_ms',{}).get(stage,0)>0)
                    and r.get('timing_ms',{}).get(stage) is not None]
            if values:
                stages[stage]=dict(n=len(values),mean=float(np.mean(values)),
                                  **dict(zip(('p50','p95','max'),map(float,np.percentile(values,[50,95,100])))))
            else:
                stages[stage]=dict(n=0,mean=None,p50=None,p95=None,max=None)
        summary['timing_ms'][group]=stages
    conflict=summary['timing_ms']['conflict']
    executed=[k for k in conflict if conflict[k]['n']]
    summary['dominant_conflict_stage']=max(executed,key=lambda k:conflict[k]['mean']) if executed else None
    summary['dynamic_cleanup_delta']=(maps[-1]['cleaned_voxels']-maps[0]['cleaned_voxels']) if maps else 0
    summary['map_input_valid_frames']=sum(r.get('map_input_valid',False) for r in visual)
    summary['lost_dynamic_frames']=sum(bool(r.get('lost_dynamic_ids')) for r in visual)
    summary['solver_entered']=sum((r.get('solver_processing_ms') or 0)>0 for r in candidates)
    summary['visible_detection_counts']=dict(Counter(str(r.get('detections','invalid_input')) for r in visual))
    summary['cleanup_verified']=False  # Requires a labelled ROI replay, not deletion counters.
    summary['track_states']=dict(Counter(t.get('state') for r in visual for t in r.get('track_states',{}).values() if t.get('dynamic')))
    summary['association_ambiguous_frames']=sum(r.get('ambiguous_association',False) for r in visual)
    summary['far_free_ray_pixels']=sum(r.get('far_free_ray_pixels',0) for r in visual)
    summary['usable_sources']=sum(r.get('reason')=='SOURCE_READY' for r in data.get('source_reports',[]))
    risks=[o for r in candidates for o in (r.get('prediction') or {}).get('obstacles',[]) if o.get('tracking_state')=='unresolved']
    summary['fallback_counts']=dict(Counter(r.get('status') for r in candidates if str(r.get('status','')).startswith('FALLBACK_')))
    summary['execution_permits_reported']=sum(r.get('execution_authorized',False) for r in candidates)
    summary['largest_unresolved_box_m']=max((max(max(size) for size in o.get('sizes',[o['size']])) for o in risks),default=0.)
    values=[r['source_static_verify_ms'] for r in data.get('source_reports',[]) if 'source_static_verify_ms' in r]
    summary['source_static_verify_ms']=dict(n=len(values),p50=float(np.median(values)) if values else None,
        p95=float(np.percentile(values,95)) if values else None,max=max(values) if values else None)
    if data.get('goals') and 'received_at' in data['goals'][0]:
        goal_time=data['goals'][0]['received_at']
        summary['candidate_statuses_after_goal']=dict(Counter(r.get('reason') for r in candidates
            if r.get('evaluation_time',0)>=goal_time))
    return summary


def main():
    import rospy
    from std_msgs.msg import String
    from plan_env.msg import VoxelMap
    from ego_planner.msg import Bspline
    from nav_msgs.msg import Path as GoalPath
    from dynamic_obstacle_sim.msg import ObstaclePredictionArray
    parser=argparse.ArgumentParser()
    parser.add_argument('--seconds',type=float,default=30.)
    parser.add_argument('--out',required=True)
    args=parser.parse_args(rospy.myargv()[1:])
    if not 0<args.seconds<=1800: parser.error('seconds must be in (0,1800]')
    rospy.init_node('check_visual_pipeline',anonymous=True)
    lock=threading.Lock()
    data=dict(maps=[],visual=[],candidates=[],source_reports=[],sources=[],goals=[],errors=[]); latest={}

    def prediction(msg):
        with lock:
            try: latest['prediction']=prediction_data(msg)
            except (ValueError,TypeError,AttributeError) as exc:
                latest.pop('prediction',None);data['errors'].append(str(exc))

    def mapping(msg):
        row=dict(stamp=msg.header.stamp.to_sec(),received_at=rospy.Time.now().to_sec(),
                 map_id=msg.map_id,revision=msg.revision,valid=msg.valid,
                 session=msg.scene_session,sequence=msg.scene_sequence,
                 reason=msg.reason,removed_ids=list(msg.removed_object_ids),cleaned_voxels=msg.cleaned_object_voxels,
                 restored_voxels=getattr(msg,'restored_object_voxels',0),
                 active_risk_ids=list(getattr(msg,'active_risk_ids',[])),
                 cleanup_revision=getattr(msg,'cleanup_revision',0),
                 fusion_ms=getattr(msg,'fusion_ms',None),
                 separation_version=getattr(msg,'separation_version',0))
        try:
            require_raw_depth(msg)
            if msg.reason!='depth_static_separated': raise ValueError('visual_map_required')
            # Preparing a voxel grid must not block receipt of current predictions.
            grid=FreeGrid(msg,.4,.1,msg.header.frame_id)
            with lock: pred=latest.get('prediction')
            now=rospy.Time.now().to_sec()
            error=grid.freshness(now,.5)
            if error: raise ValueError(error)
            if pred is None or not 0<=now-pred['stamp']<=.2:
                raise ValueError('prediction_stale_or_missing')
            require_scene_coverage(grid,pred)
            row['joint_inputs_valid']=True
        except (ValueError,TypeError,AttributeError) as exc:
            row['joint_inputs_valid']=False;row['error']=str(exc)
        with lock:
            data['maps'].append(row)

    def source(msg):
        with lock: data['sources'].append(dict(start=msg.start_time.to_sec(),id=msg.traj_id))

    def goal(msg):
        with lock: data['goals'].append(dict(frame=msg.header.frame_id,received_at=rospy.Time.now().to_sec(),
                    positions=[[p.pose.position.x,p.pose.position.y,p.pose.position.z] for p in msg.poses]))

    def record(key):
        def callback(msg):
            with lock:
                try: data[key].append(json.loads(msg.data))
                except ValueError: data['errors'].append('invalid_json:'+key)
        return callback

    subscribers=[rospy.Subscriber('/ego_shadow/predictions',ObstaclePredictionArray,prediction,queue_size=1),
                 rospy.Subscriber('/ego_shadow/voxel_snapshot',VoxelMap,mapping,queue_size=1),
                 rospy.Subscriber('/visual_depth_tracker/status',String,record('visual'),queue_size=10),
                 rospy.Subscriber('/ego_shadow/dynamic_candidate_refiner/solve_details',String,record('candidates'),queue_size=10),
                 rospy.Subscriber('/ego_shadow/dynamic_candidate_refiner/source_report',String,record('source_reports'),queue_size=10),
                 rospy.Subscriber('/ego_shadow/bspline',Bspline,source,queue_size=10),
                 rospy.Subscriber('/ego_shadow/waypoints',GoalPath,goal,queue_size=10)]
    end=time.monotonic()+args.seconds
    while not rospy.is_shutdown() and time.monotonic()<end: time.sleep(.05)
    for subscriber in subscribers: subscriber.unregister()
    with lock:
        summary=summarize(data)
        data['summary']=summary
        output=Path(args.out);output.parent.mkdir(parents=True,exist_ok=True)
        output.write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False),encoding='utf-8')
        print(json.dumps(summary,ensure_ascii=False,indent=2))


if __name__=='__main__': main()
