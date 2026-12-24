#!/usr/bin/env python3
"""Freeze and diagnose a recorded static failure; never publishes or edits inputs.

Uses ROS1 rosbag when installed; alternatively pip rosbags. The C++ probe
queries the recorded C++ inflation mask, not the original running planner.
Ray intersections are geometric evidence, not an assertion that DDA executed.
"""
import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace as NS

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
from dynamic_obstacle_sim.collision_monitor import Spline
from dynamic_obstacle_sim.candidate_refiner import span_matrices
from dynamic_obstacle_sim.static_free_space import FreeGrid


def seconds(t):
    return t.to_sec() if hasattr(t, 'to_sec') else t.sec+t.nanosec/1e9


def messages(paths, topics):
    try:
        import rosbag
    except ImportError:
        from rosbags.highlevel import AnyReader
        for path in paths:
            with AnyReader([path]) as reader:
                connections=[c for c in reader.connections if c.topic in topics]
                for c,t,raw in reader.messages(connections=connections):
                    yield c.topic, t/1e9, reader.deserialize(raw,c.msgtype)
    else:
        for path in paths:
            with rosbag.Bag(str(path)) as bag:
                for topic,msg,t in bag.read_messages(topics=topics):
                    yield topic, t.to_sec(), msg


def image_array(msg):
    types={'16UC1':'u2','32FC1':'f4','32SC1':'i4'}
    if msg.encoding not in types: raise ValueError('unsupported_image_encoding:'+msg.encoding)
    dtype=np.dtype(('>' if msg.is_bigendian else '<')+types[msg.encoding])
    data=bytes(msg.data)
    if msg.step<msg.width*dtype.itemsize or len(data)<msg.height*msg.step:
        raise ValueError('invalid_image_stride')
    return np.ndarray((msg.height,msg.width),dtype=dtype,buffer=data,
                      strides=(msg.step,dtype.itemsize)).copy()


def dump(path, obj):
    path.write_text(json.dumps(obj,ensure_ascii=False,indent=2),encoding='utf8')


def sha(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(8*1024*1024),b''):h.update(block)
    return h.hexdigest()


def snapshot(m):
    return dict(map_id=m.map_id,revision=int(m.revision),stamp=seconds(m.header.stamp),
        frame=m.header.frame_id,session=m.scene_session,sequence=int(m.scene_sequence),
        valid=bool(m.valid),reason=m.reason,origin=list(m.origin),shape=list(map(int,m.shape)),
        resolution=m.resolution,fusion_ms=m.fusion_ms,
        evidence=json.loads(m.pending_evidence_json or '[]'),
        active_ids=list(map(int,m.active_risk_ids)))


def grid(m, radius, margin):
    # The production reader expects rospy.Time.to_sec, unlike rosbags generated types.
    return FreeGrid(NS(valid=m.valid,reason=m.reason,
        header=NS(frame_id=m.header.frame_id,stamp=NS(to_sec=lambda:seconds(m.header.stamp))),
        map_id=m.map_id,revision=m.revision,resolution=m.resolution,origin=m.origin,shape=m.shape,
        cells=m.cells,static_cells=m.static_cells,pending_cells=m.pending_cells),
        radius,margin,m.header.frame_id)


def curve(c):
    return Spline(c['order'],c['knots'],c['points'],c['start'],c.get('id',0))


def compare_curves(g, record):
    results={}
    for name in ('source','reference'):
        c=record.get(name)
        if not c: results[name]={'status':'NOT_RECORDED'};continue
        s=curve(c);spans=span_matrices(s)
        ok,reason=g.verify(spans,s.points)
        detail=g.last_verify_detail
        try:
            g.corridors(spans,s.points,record.get('settings',{}).get('displacement',2.))
            corridor='PASS'
        except ValueError as e: corridor=str(e)
        results[name]=dict(continuous_check_passed=ok,reason=reason,first_blocker=detail,
                           corridor_result=corridor)
    return results


def project(scene, cfg):
    depth=image_array(scene.depth).astype(float)
    if scene.depth.encoding=='16UC1':depth/=cfg['k_depth_scaling_factor']
    labels=image_array(scene.labels)
    if labels.shape!=depth.shape or abs(seconds(scene.labels.header.stamp)-seconds(scene.depth.header.stamp))>1e-8:
        raise ValueError('depth_label_mismatch')
    p=scene.camera_pose.pose.position;q=scene.camera_pose.pose.orientation
    camera=np.array([p.x,p.y,p.z]);rotation=Rotation.from_quat([q.x,q.y,q.z,q.w]).as_matrix()
    margin=int(cfg['depth_filter_margin']);step=int(cfg['skip_pixel'])
    if margin<0 or step<=0:raise ValueError('invalid_pixel_sampling')
    v,u=np.mgrid[margin:depth.shape[0]-margin:step,margin:depth.shape[1]-margin:step]
    d=depth[v,u];lab=labels[v,u]
    usable=np.isfinite(d)&(d>=cfg['depth_filter_mindist'])&(d<scene.sensor_depth_max-1e-6)&(lab!=-2)
    d=d[usable];u=u[usable];v=v[usable];lab=lab[usable]
    optical=np.column_stack(((u-cfg['cx'])*d/cfg['fx'],(v-cfg['cy'])*d/cfg['fy'],d))
    points=optical@rotation.T+camera
    return camera,points,u,v,lab,depth,labels


def ray_box(camera, ends, lower, upper):
    """Strict interior segment intersection; voxel-face-only contact is excluded."""
    direction=ends-camera;zero=np.abs(direction)<1e-12
    safe=np.where(zero,1.,direction)
    a=(lower-camera)/safe;b=(upper-camera)/safe
    near=np.where(zero,-np.inf,np.minimum(a,b));far=np.where(zero,np.inf,np.maximum(a,b))
    parallel_out=np.any(zero & ((camera<=lower)|(camera>=upper)),axis=1)
    enter=np.maximum(near.max(axis=1),0.);leave=np.minimum(far.min(axis=1),1.)
    return ~parallel_out & (leave-enter>1e-8)


def trace_voxel(scene, cfg, lower, resolution):
    camera,points,u,v,lab,depth,labels=project(scene,cfg)
    upper=lower+resolution;length=np.linalg.norm(points-camera,axis=1)
    global_low=np.array([-cfg['map_size_x']/2,-cfg['map_size_y']/2,cfg['ground_height']])
    global_high=global_low+np.array([cfg['map_size_x'],cfg['map_size_y'],cfg['map_size_z']])
    # Match GridMap's endpoint protection: -3 marks a far free-ray pixel and
    # must not protect either its endpoint or the one-voxel object halo.
    endpoint=(length<=cfg['max_ray_length'])&(lab!=-3)&np.all(points>=global_low+1e-4,axis=1)&np.all(points<=global_high-1e-4,axis=1)
    hit=endpoint&np.all(points>=lower,axis=1)&np.all(points<upper,axis=1)
    neighbor=endpoint&(lab!=0)&np.all(points>=lower-resolution,axis=1)&np.all(points<upper+resolution,axis=1)
    clipped=camera+(points-camera)*np.minimum(1.,cfg['max_ray_length']/np.maximum(length,1e-12))[:,None]
    # Far-return (-3) endpoints are specifically valid free-ray candidates;
    # invalid depth (-2) was removed by project(). The C++ map still decides
    # whether each traversed voxel is written after DDA and endpoint guards.
    crossings=ray_box(camera,clipped,lower,upper)&~hit
    protected=bool(hit.any() or neighbor.any())
    values,counts=np.unique(lab[hit],return_counts=True)
    rows=[dict(u=int(x),v=int(y),label=int(l),world=p.tolist()) for x,y,l,p in zip(u[hit],v[hit],lab[hit],points[hit])]
    crossing_ids=np.flatnonzero(crossings)
    crossing_rows=[dict(u=int(u[i]),v=int(v[i]),label=int(lab[i]),
        depth_m=float(np.linalg.norm(points[i]-camera)),
        far_free_ray=bool(lab[i]==-3),measured_endpoint=points[i].tolist(),
        clipped_endpoint=clipped[i].tolist()) for i in crossing_ids[:128]]
    return dict(stamp=seconds(scene.header.stamp),sequence=int(scene.sequence),
        endpoint_pixels=rows,label_counts={str(k):int(n) for k,n in zip(values,counts)},
        protected_by_endpoint_or_halo=protected,geometric_crossing_rays=int(crossings.sum()),
        crossing_ray_pixels_sample=crossing_rows,
        crossing_ray_pixels_omitted=max(0,int(crossings.sum())-len(crossing_rows)),
        potential_unprotected_free_rays=0 if protected else int(crossings.sum()),
        scope='Geometric evidence on sampled valid pixels; actual DDA/miss writes require map evidence or runtime trace.'),depth,labels


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--directory',type=Path,required=True,help='scene_*.bag and parameters.yaml')
    parser.add_argument('--out',type=Path,required=True,help='new, empty result directory')
    parser.add_argument('--parameters',type=Path,help='defaults to directory/parameters.yaml')
    parser.add_argument('--evaluation-time',type=float,required=True)
    parser.add_argument('--follow-seconds',type=float,default=3.)
    parser.add_argument('--history-seconds',type=float,default=3.)
    parser.add_argument('--cpp-probe',type=Path)
    args=parser.parse_args()
    if not np.isfinite([args.evaluation_time,args.follow_seconds,args.history_seconds]).all() or not 0<=args.follow_seconds<=30 or not 0<=args.history_seconds<=30:
        parser.error('invalid times; follow-seconds must be 0..30')
    root=args.directory.resolve();out=args.out.resolve();paths=sorted(root.glob('scene_*.bag'))
    parameters=(args.parameters or root/'parameters.yaml').resolve()
    if not paths:parser.error('No finalized scene_*.bag')
    if out==root or (out.exists() and any(out.iterdir())):parser.error('Output must be a new/empty directory, not the input')
    prefix='/ego_shadow/dynamic_candidate_refiner/'
    records=[]
    for topic,received,m in messages(paths,[prefix+'solve_details',prefix+'source_report']):
        d=json.loads(m.data);reason=d.get('reason','')
        if reason=='static_seed_intersects_occupied_or_boundary' or reason.startswith('source_static_intersects'):
            at=d.get('evaluation_time',d.get('check_time',d.get('stamp',received)))
            if abs(at-args.evaluation_time)<.05:records.append((abs(at-args.evaluation_time),received,d))
    if not records:raise ValueError('No matching static failure within 0.05 s; never substitutes another failure')
    _,received,record=min(records,key=lambda r:r[0])
    detail=record.get('static_conflict',{})
    map_id=record.get('map_id',detail.get('map_id'));revision=record.get('map_revision',detail.get('map_revision'))
    if not map_id or revision is None:raise ValueError('failure_has_no_exact_map_identity')
    if 'raw_source' in record:
        record['source']=dict(record['raw_source'],start=record['source_start'],id=record['source_traj_id'])
    selected=None
    for _,_,m in messages(paths,['/ego_shadow/voxel_snapshot']):
        if m.map_id==map_id and m.revision==revision:
            if selected is not None:raise ValueError('duplicate_map_identity_in_bags')
            selected=m
    if selected is None or not selected.valid:raise ValueError('exact_valid_map_not_recorded')
    cfg=yaml.safe_load(parameters.read_text())
    for part in map_id.split(':')[0].strip('/').split('/'):cfg=cfg[part]
    cfg=cfg['grid_map']
    settings=record.get('settings',{});g=grid(selected,settings.get('radius',.4),settings.get('static_margin',.1))
    comparison=compare_curves(g,record)
    blocker=next((comparison[n].get('first_blocker') for n in ('reference','source')
                  if comparison[n].get('first_blocker')),None)
    out.mkdir(parents=True,exist_ok=True)
    dump(out/'failure.json',record);dump(out/'map.json',snapshot(selected));dump(out/'map_parameters.json',cfg)
    np.savez_compressed(out/'map.npz',cells=np.array(selected.cells),static=np.array(selected.static_cells),
        pending=np.array(selected.pending_cells),inflated=np.array(selected.inflated_cells),
        origin=g.origin,shape=g.shape,resolution=g.resolution)
    report=dict(steps={'1_freeze':dict(map_id=map_id,revision=int(revision),received=received,
        radius=g.body_extent-settings.get('static_margin',.1),body_padding_voxels=g.padding),
        '2_same_map_curves':comparison,'3_first_blocker':blocker},limitations=[
        'Failure intervals identify the first unproved hull, not an exact physical contact time.',
        'Original EGO generation map version is not recorded; same-map replay cannot reconstruct that version.',
        'C++ probe uses exported inflation, not a live ROS query. Sampling is not a continuous safety proof.'])
    metas={};arrays={};stamp=seconds(selected.header.stamp)
    for _,_,m in messages(paths,['/ego_shadow/voxel_snapshot']):
        if m.valid and m.map_id==map_id and m.scene_session==selected.scene_session and stamp-args.history_seconds<=seconds(m.header.stamp)<=stamp+args.follow_seconds:
            key=int(m.scene_sequence);metas[key]=snapshot(m)
            arrays[key]=np.asarray(m.cells).reshape(m.shape)
    traces=[]
    for _,_,scene in messages(paths,['/ego_shadow/depth_scene']):
        seq=int(scene.sequence)
        if scene.session!=selected.scene_session or seq not in metas or not scene.valid:continue
        if abs(seconds(scene.header.stamp)-metas[seq]['stamp'])>1e-6:continue
        if not blocker or blocker.get('voxel') is None:continue
        lower=g.origin+np.array(blocker['voxel'])*g.resolution
        trace,depth,labels=trace_voxel(scene,cfg,lower,g.resolution)
        meta=metas[seq];idx=np.floor((lower+g.resolution/2-np.array(meta['origin']))/meta['resolution']).astype(int)
        inside=np.all(idx>=0) and np.all(idx<np.array(meta['shape']))
        trace.update(revision=meta['revision'],map_cell=int(arrays[seq][tuple(idx)]) if inside else None,
            map_evidence=next((r for r in meta['evidence'] if r['index']==idx.tolist()),None))
        trace['evidence_note']='Missing record may mean the 512-record export cap, not absence of evidence.'
        traces.append(trace)
        p=scene.camera_pose.pose.position;q=scene.camera_pose.pose.orientation
        np.savez_compressed(out/('scene_%d.npz'%seq),depth_m=depth,labels=labels,
            optical_pose=[p.x,p.y,p.z,q.x,q.y,q.z,q.w],stamp=seconds(scene.header.stamp))
    traces.sort(key=lambda r:r['stamp'])
    report['steps']['4_pixel_provenance']=dict(
        exact_scene=next((r for r in traces if r['sequence']==int(selected.scene_sequence)),{'status':'EXACT_SCENE_NOT_RECORDED_OR_NO_VOXEL'}),
        latest_recorded_hit=next((r for r in reversed(traces) if r['stamp']<=stamp and r['endpoint_pixels']),None),
        history_seconds=args.history_seconds)
    report['steps']['5_following_rays']=dict(frames=[r for r in traces if r['stamp']>=stamp],missing_sequences=sorted(set(metas)-{r['sequence'] for r in traces}),
        note='Only frames actually fused into recorded maps; free-ray candidates are not asserted to be applied misses.')
    query_rows=[]
    for name in ('source','reference'):
        if not record.get(name):continue
        s=curve(record[name]);times=np.linspace(s.start,s.end,max(2,int(np.ceil((s.end-s.start)/.005))+1))
        for t,p in zip(times,s.evaluate_many(times)):
            try:py_free=g.free_box(*g.indices(p[None,:]))
            except ValueError:py_free=False
            query_rows.append(dict(curve=name,time=float(t),position=p.tolist(),python_blocked=not py_free))
    low=[-cfg['map_size_x']/2,-cfg['map_size_y']/2,cfg['ground_height']]
    high=(np.array(low)+[cfg['map_size_x'],cfg['map_size_y'],cfg['map_size_z']]).tolist()
    (out/'cpp_grid.txt').write_text(' '.join(map(str,[*g.origin,*g.shape,g.resolution,*low,*high])))
    (np.asarray(selected.inflated_cells)==100).astype(np.uint8).tofile(out/'cpp_mask.bin')
    np.savetxt(out/'cpp_points.txt',np.array([r['position'] for r in query_rows]).reshape(-1,3),fmt='%.17g')
    cpp=dict(status='NOT_RUN',command='compile static_grid_query_probe.cpp and provide --cpp-probe')
    if args.cpp_probe:
        proc=subprocess.run([str(args.cpp_probe.resolve()),str(out/'cpp_grid.txt'),str(out/'cpp_mask.bin'),str(out/'cpp_points.txt')],capture_output=True,text=True,check=True,timeout=30)
        values=[int(v) for v in proc.stdout.split()]
        if len(values)!=len(query_rows):raise ValueError('cpp_query_count_mismatch')
        for row,value in zip(query_rows,values):row['cpp_recorded_mask']=value
        cpp=dict(status='EXECUTED_ON_RECORDED_MASK',samples=len(values),
                 unknown_crop=sum(v==-2 for v in values),
                 different_samples=sum(v!=-2 and (v!=0)!=r['python_blocked'] for v,r in zip(values,query_rows)))
    dump(out/'point_comparison.json',query_rows);report['steps']['6_cpp_python']=cpp
    report['verdict']='DIAGNOSTIC_ONLY_NOT_FLIGHT_ACCEPTANCE'
    dump(out/'diagnosis.json',report)
    sources=[*paths,parameters,Path(__file__).resolve(),
        Path(__file__).resolve().parents[1]/'src/dynamic_obstacle_sim/static_free_space.py',
        Path(__file__).resolve().parents[1]/'src/dynamic_obstacle_sim/candidate_refiner.py']
    if args.cpp_probe:sources.append(args.cpp_probe.resolve())
    dump(out/'manifest.json',dict(inputs=[dict(path=str(p),sha256=sha(p)) for p in sources],
        outputs=[dict(name=p.name,sha256=sha(p)) for p in sorted(out.iterdir()) if p.is_file()]))
    print(json.dumps(dict(out=str(out),blocker=blocker,cpp=cpp),ensure_ascii=False))


if __name__=='__main__':main()
