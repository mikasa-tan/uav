#!/usr/bin/env python3
"""Export matched image/map transactions for review without ROS on the review PC.

ROI checks are optional and explicit. Without annotated regions, cleanup is NOT
declared verified merely because occupancy counts or removed-ID counters changed.
"""
import argparse
from collections import Counter, OrderedDict
import json
from pathlib import Path
import numpy as np


def region_counts(cells,origin,resolution,region):
    lo=np.asarray(region['min'],float);hi=np.asarray(region['max'],float)
    if lo.shape!=(3,) or hi.shape!=(3,) or not np.isfinite([lo,hi]).all() or np.any(hi<=lo):
        raise ValueError('invalid_region_bounds')
    a=np.maximum(np.ceil((lo-origin)/resolution-.5).astype(int),0)
    b=np.minimum(np.floor((hi-origin)/resolution-.5).astype(int)+1,cells.shape)
    requested=np.maximum(np.floor((hi-origin)/resolution-.5).astype(int)+1-
                         np.ceil((lo-origin)/resolution-.5).astype(int),0)
    crop=cells[tuple(slice(int(x),int(y)) for x,y in zip(a,b))] if np.all(b>a) else np.array([])
    return dict(total=int(crop.size),occupied=int(np.count_nonzero(crop==100)),
                unknown=int(np.count_nonzero(crop==-1)),
                fully_in_crop=bool(crop.size and crop.size==int(np.prod(requested))))


def main():
    import rosbag
    from cv_bridge import CvBridge
    parser=argparse.ArgumentParser();parser.add_argument('--directory',required=True)
    parser.add_argument('--interval',type=float,default=4.)
    args=parser.parse_args()
    if not 1<=args.interval<=60:parser.error('interval must be in [1,60] seconds')
    root=Path(args.directory);bags=sorted(root.glob('scene*.bag'))
    if not bags:parser.error('No finalized scene*.bag files; inspect record.log')
    bridge=CvBridge();counts=Counter();visual_status=Counter();detector_status=Counter()
    arrays={};index=[];scenes=OrderedDict();pending={};first=None;last_export=-float('inf');map_versions=set()
    matched=set();roi_rows=[]
    regions=json.loads((root/'regions.json').read_text()).get('regions',[]) if (root/'regions.json').exists() else []
    if len({r['name'] for r in regions})!=len(regions):raise ValueError('duplicate_ROI_names')
    def attach(key,scene):
        if key not in pending:return
        i=pending.pop(key);prefix='f%d_'%i
        arrays[prefix+'depth']=bridge.imgmsg_to_cv2(scene.depth,desired_encoding='passthrough').copy()
        arrays[prefix+'labels']=bridge.imgmsg_to_cv2(scene.labels,desired_encoding='32SC1').copy()
        p=scene.camera_pose.pose.position;q=scene.camera_pose.pose.orientation
        index[i].update(depth_encoding=scene.depth.encoding,optical_pose=[p.x,p.y,p.z,q.x,q.y,q.z,q.w],
            image_stamp=scene.depth.header.stamp.to_sec(),image_matched=True,
            stationary_ids=list(scene.stationary_ids),dynamic_ids=list(scene.dynamic_ids))
        matched.add(i)
    topics=['/ego_shadow/depth_scene','/ego_shadow/depth_detections','/ego_shadow/voxel_snapshot',
            '/visual_depth_tracker/status','/ego_shadow/predictions','/ego_shadow/bspline',
            '/ego_shadow/waypoints','/ego_shadow/dynamic_candidate_refiner/solve_details']
    for bag_path in bags:
        with rosbag.Bag(str(bag_path),'r') as bag:
            for topic,msg,_ in bag.read_messages(topics=topics):
                counts[topic]+=1
                if topic.endswith('/status'):
                    try:visual_status[json.loads(msg.data).get('status','unknown')]+=1
                    except ValueError:visual_status['invalid_json']+=1
                elif topic.endswith('/depth_detections'):detector_status[msg.status]+=1
                elif topic.endswith('/depth_scene') and msg.valid:
                    key=(msg.session,msg.sequence);scenes[key]=msg;attach(key,msg)
                    while len(scenes)>100:scenes.popitem(last=False)
                elif topic.endswith('/voxel_snapshot') and msg.valid:
                    stamp=msg.header.stamp.to_sec()
                    if first is None:first=stamp
                    map_versions.add((msg.map_id,msg.revision))
                    if stamp-last_export<args.interval:continue
                    last_export=stamp;i=len(index);prefix='f%d_'%i
                    shape=tuple(msg.shape)
                    if len(msg.static_cells)!=int(np.prod(shape)) or msg.separation_version not in (4,5,6):
                        raise ValueError('V4/V5 layered map required; rebuild and restart all perception nodes')
                    arrays[prefix+'planning']=np.asarray(msg.cells,np.int8).reshape(shape)
                    arrays[prefix+'static']=np.asarray(msg.static_cells,np.int8).reshape(shape)
                    arrays[prefix+'pending']=np.asarray(msg.pending_cells,np.int8).reshape(shape)
                    if getattr(msg,'separation_version',0)>=5:
                        arrays[prefix+'inflated']=np.asarray(msg.inflated_cells,np.int8).reshape(shape)
                    index.append(dict(index=i,stamp=stamp,elapsed=stamp-first,frame=msg.header.frame_id,
                        session=msg.scene_session,sequence=msg.scene_sequence,revision=msg.revision,
                        separation_version=msg.separation_version,
                        fusion_ms=getattr(msg,'fusion_ms',None),
                        resolution=msg.resolution,origin=list(msg.origin),shape=list(shape),image_matched=False,
                        active_risk_ids=list(msg.active_risk_ids),removed_ids=list(msg.removed_object_ids),
                        pending_evidence=json.loads(getattr(msg,'pending_evidence_json','') or '[]'),
                        static_count=int(np.count_nonzero(arrays[prefix+'static']==100)),
                        pending_count=int(np.count_nonzero(arrays[prefix+'pending']==100))))
                    key=(msg.scene_session,msg.scene_sequence);pending[key]=i
                    if key in scenes:attach(key,scenes[key])
                    for region in regions:
                        if not region.get('from_s',0)<=stamp-first<=region.get('to_s',float('inf')):continue
                        stats=region_counts(arrays[prefix+'planning'],np.array(msg.origin),msg.resolution,region)
                        fraction=stats['occupied']/stats['total'] if stats['total'] else None
                        okay=stats['fully_in_crop'] and fraction is not None
                        if region['expect']=='free':
                            okay=okay and fraction<=region.get('max_occupied_fraction',.01)
                            okay=okay and stats['unknown']/max(stats['total'],1)<=region.get('max_unknown_fraction',.05)
                        elif region['expect']=='occupied':okay=okay and fraction>=region.get('min_occupied_fraction',.9)
                        else:raise ValueError('region expect must be free or occupied')
                        layers={name:region_counts(arrays[prefix+name],np.array(msg.origin),msg.resolution,region)
                                for name in ('static','pending','planning','inflated') if prefix+name in arrays}
                        roi_rows.append(dict(name=region['name'],elapsed=stamp-first,stats=stats,layers=layers,passed=bool(okay)))
    np.savez_compressed(root/'review_frames.npz',**arrays)
    (root/'frame_index.json').write_text(json.dumps(index,indent=2),encoding='utf-8')
    tested={r['name'] for r in roi_rows}
    coverage=bool(regions) and tested=={r['name'] for r in regions}
    report=dict(topic_counts=dict(counts),visual_statuses=dict(visual_status),detector_statuses=dict(detector_status),
        map_versions=len(map_versions),exported_frames=len(index),matched_frames=len(matched),
        unmatched_frames=[i for i in range(len(index)) if i not in matched],
        roi_results=roi_rows,cleanup_verdict=('PASS_ANNOTATED_REGIONS' if all(r['passed'] for r in roi_rows)
            else 'FAIL_ANNOTATED_REGIONS') if coverage else 'NOT_MEASURED_NO_COMPLETE_ROI_ANNOTATIONS',
        scope='Recorded observation and annotated ROI checks; not flight authorization or universal scene validation.',
        execution_authorized=False)
    (root/'replay_report.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
