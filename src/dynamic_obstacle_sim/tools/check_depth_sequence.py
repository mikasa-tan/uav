#!/usr/bin/env python3
"""Run the actual portable C++ detector output through the Python track/predict core."""
import csv
import json
from pathlib import Path
import sys
import numpy as np
from dynamic_obstacle_sim.visual_tracking import VisualTracker

def main():
    rows=list(csv.DictReader(Path(sys.argv[1]).open()))
    core=VisualTracker();timing=[];ids=set();valid=0
    sequence=(rows+list(reversed(rows)))*20
    for index,row in enumerate(sequence):
        p=np.array([float(row[k]) for k in ('x','y','z')])
        size=np.array([float(row[k]) for k in ('sx','sy','sz')])
        stamp=10.+index*float(row.get('dt',.04));core.update([dict(position=p,size=size,count=int(row['count']))] if int(row['count']) else [],stamp)
        result=core.predict(stamp);assert result['valid'],result['status']
        ids.update(core.dynamic_ids);valid+=1;timing.append(float(row['processing_ms']))
    assert len(ids)==1 and core.dynamic_ids==[1], (ids,core.dynamic_ids)
    assert abs(core.tracks[1]['x'][4]+.5)<.15,core.tracks[1]['x']
    report=dict(unique_cpp_frames=len(rows),replayed_frames=len(sequence),round_trips=20,
        valid_predictions=valid,dynamic_ids=sorted(ids),
        detector_ms=dict(p50=float(np.percentile(timing,50)),p95=float(np.percentile(timing,95)),max=max(timing)),
        scope='640x480 synthetic rays -> actual C++ detector -> Python tracking; not ROS or camera benchmark')
    target=Path(sys.argv[1]).with_suffix('.json');target.write_text(json.dumps(report,indent=2),encoding='utf-8')
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
