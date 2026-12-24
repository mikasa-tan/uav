#!/usr/bin/env python3
"""Replay the returned 640x480 Gazebo depth through the real portable C++ detector.

Tests the recorded 319.93484497 calibration, not ROS fusion or continuous tracking.
"""
import argparse,json,subprocess,tempfile
from pathlib import Path
import numpy as np

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--directory',required=True);ap.add_argument('--probe',required=True)
    ap.add_argument('--out',required=True);a=ap.parse_args()
    root=Path(a.directory);frames=json.loads((root/'frame_index.json').read_text());rows=[]
    with np.load(root/'review_frames.npz',allow_pickle=False) as data,tempfile.TemporaryDirectory() as temp:
        temp=Path(temp)
        for f in frames:
            if not f['image_matched']:continue
            depth=data['f%d_depth'%f['index']].astype('<f4')/(1000 if f['depth_encoding']=='16UC1' else 1)
            x,y,z,w=np.array(f['optical_pose'][3:]);q=np.array([x,y,z,w]);x,y,z,w=q/np.linalg.norm(q)
            r=np.array([[1-2*y*y-2*z*z,2*x*y-2*z*w,2*x*z+2*y*w],
                [2*x*y+2*z*w,1-2*x*x-2*z*z,2*y*z-2*x*w],[2*x*z-2*y*w,2*y*z+2*x*w,1-2*x*x-2*y*y]])
            with (temp/'in.bin').open('wb') as stream:
                stream.write(np.r_[319.9348449707031,319.9348449707031,320,240,r.ravel(),f['optical_pose'][:3]].astype('<f8').tobytes())
                stream.write(depth.astype('<f4').tobytes())
            run=subprocess.run([str(Path(a.probe).resolve()),str(temp/'in.bin'),str(temp/'labels.bin')],check=True,capture_output=True,text=True,timeout=20)
            labels=np.fromfile(temp/'labels.bin',dtype='<i4').reshape(480,640)
            sample=depth[1:-1:2,1:-1:2];out=labels[1:-1:2,1:-1:2]
            far=np.isfinite(sample)&(sample>5)&(sample<10)
            invalid=~np.isfinite(sample)|(sample<.2)|(sample>=10)
            assert np.all(out[far]==-3),'valid far rays were discarded'
            assert np.all(out[invalid]==-2),'invalid depth became clearing evidence'
            rows.append(dict(index=f['index'],far_free_rays=int(far.sum()),objects=json.loads(run.stdout)))
    report=dict(frames=len(rows),far_free_rays=sum(r['far_free_rays'] for r in rows),passed=True,rows=rows,
        scope='Actual C++ detection on recorded frames; not continuous tracking or ROS map replay')
    Path(a.out).write_text(json.dumps(report,indent=2),encoding='utf-8');print(json.dumps({k:v for k,v in report.items() if k!='rows'}))
if __name__=='__main__':main()
