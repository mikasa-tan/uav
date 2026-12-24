#!/usr/bin/env python3
"""Audit recorded map timing and capped-risk lifecycle; no ROS publications."""
import argparse
import json
from collections import Counter
from pathlib import Path
import numpy as np
from diagnose_static_reference import messages,seconds
from dynamic_obstacle_sim.collision_monitor import prediction_data,validate_prediction
from dynamic_obstacle_sim.risk_lifecycle import retirements


def distribution(values):
    a=np.asarray(values,float)
    return dict(n=len(a),**dict(zip(('p50','p95','p99','max'),map(float,np.percentile(a,[50,95,99,100]))))) if len(a) else dict(n=0)


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--directory',type=Path,required=True)
    args=ap.parse_args();root=args.directory;bags=sorted(root.glob('scene*.bag'))
    if not bags:ap.error('No finalized bags')
    maps=[];risks=[];retired={};errors=[];timing=[];seen_maps=set()
    for topic,received,m in messages(bags,['/ego_shadow/voxel_snapshot','/ego_shadow/predictions','/grid_map/processing_timing']):
        if topic.endswith('processing_timing'):
            timing.append(json.loads(m.data));continue
        if topic.endswith('voxel_snapshot'):
            key=(m.map_id,m.revision)
            row=dict(stamp=seconds(m.header.stamp),received=received,valid=m.valid,reason=m.reason,
                map_id=m.map_id,revision=int(m.revision),separation_version=int(m.separation_version),
                active_ids=[int(i) for i in m.active_risk_ids],retirements=retirements(m,seconds),
                **{k:float(getattr(m,k,0.)) for k in ('fusion_ms','projection_ms','ray_fusion_ms',
                    'endpoint_fusion_ms','inflation_ms','snapshot_build_ms','visualization_ms')})
            row['first_revision']=key not in seen_maps;seen_maps.add(key);maps.append(row)
        else:
            try:
                p=prediction_data(m)
                if p['frame'] not in ('map','sim_world'):raise ValueError('unsupported_planning_frame')
                validate_prediction(p,p['stamp'],planning_frame=p['frame'])
                if p.get('separation_version')!=6:raise ValueError('expected_separation_v6')
                for oid,r in p['retirements'].items():retired[(p['scene_session'],oid)]=r
                for o in p['obstacles']:
                    if (p['scene_session'],o['id']) in retired:raise ValueError('retired_identity_reactivated')
                    risks.append(dict(stamp=p['stamp'],id=o['id'],age=p['stamp']-o['observation'],
                        state=o['tracking_state'],size=np.asarray(o['size']).tolist(),
                        cap=np.asarray(o['size_cap']).tolist(),velocity=np.asarray(o['velocity']).tolist()))
            except (ValueError,TypeError,KeyError) as exc:errors.append(dict(received=received,reason=str(exc)))
    unique=[r for r in maps if r['first_revision']]
    report=dict(map_samples=len(maps),distinct_maps=len(unique),valid_maps=sum(r['valid'] for r in maps),
        invalid_reasons=dict(Counter(r['reason'] for r in maps if not r['valid'])),
        stages={k:distribution([r[k] for r in unique]) for k in ('fusion_ms','projection_ms','ray_fusion_ms',
            'endpoint_fusion_ms','inflation_ms','snapshot_build_ms','visualization_ms')},
        acquisition_age_ms=distribution([(r['received']-r['stamp'])*1000 for r in maps]),
        retirements=dict(Counter(r['reason'] for r in retired.values())),risk_samples=len(risks),
        protocol_errors=errors,status='RECORDED_PROTOCOL_PASS' if any(r['valid'] for r in maps) and all(r['separation_version']==6 for r in maps) and risks and not errors else 'NOT_VERIFIED',
        scope='Endpoint fusion is nested in ray fusion. Does not prove ROI cleanup, 100 ms performance or PX4 execution.')
    for name,data in [('v7_report.json',report),('map_stage_timing.json',dict(maps=maps,publish=timing)),
                      ('risk_lifecycle.json',dict(samples=risks,retirements=[dict(session=s,id=i,**r) for (s,i),r in retired.items()],errors=errors))]:
        (root/name).write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
    print(json.dumps(report,ensure_ascii=False))


if __name__=='__main__':main()
