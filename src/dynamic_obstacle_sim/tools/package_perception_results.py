#!/usr/bin/env python3
"""Package small review evidence; bags remain separate to avoid huge zip files."""
import hashlib
import json
from pathlib import Path
import sys
import zipfile

def digest(path):
    value=hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda:stream.read(1024*1024),b''):value.update(block)
    return value.hexdigest()

def main():
    root=Path(sys.argv[1]).resolve()
    files=[p for p in root.rglob('*') if p.is_file() and p.suffix in ('.json','.jsonl','.yaml','.txt','.log','.npz','.png','.csv','.cpp','.hpp','.h','.c','.py','.sh','.bin')
           and p.name!='return_manifest.json']
    bags=list(root.rglob('scene*.bag'))
    required=('catkin_build.log','imports.log','python_tests.log','cpp_tests.log','bridge_tests.log',
              'schedule_tests.log','raycast_tests.log','source_manifest.json','versions.json',
              'v7_report.json','map_stage_timing.json','risk_lifecycle.json','check_candidate_handover.py',
              'visual_check.json','replay_report.json','review_frames.npz','frame_index.json',
              'rolling_report.json','cycle_timing.csv','submission_events.jsonl','tracking_and_commands.csv',
              'activation_events.csv','switch_continuity.csv','detector_tests.log','detector_sequence.json','wide_sequence.json',
              'parameters.yaml','topics.txt','nodes.txt','node_connections.txt','launch.log','record.log',
              'regions.json','static_map.png','dynamic_boxes.png')
    present={p.name for p in files}
    missing=[name for name in required if name not in present]
    manifest=dict(files=[dict(name=str(p.relative_to(root)),bytes=p.stat().st_size,
        sha256=digest(p)) for p in files],
        bags=[dict(name=str(p.relative_to(root)),bytes=p.stat().st_size,sha256=digest(p)) for p in bags],
        missing_review_files=missing,
        unfinished_bags=[str(p.relative_to(root)) for p in root.rglob('*.active')],execution_authorized=False)
    path=root/'return_manifest.json';path.write_text(json.dumps(manifest,indent=2),encoding='utf-8')
    with zipfile.ZipFile(root/'review_bundle.zip','w',zipfile.ZIP_DEFLATED) as out:
        for p in files+[path]:out.write(p,str(p.relative_to(root)))
    print('Return:',root/'review_bundle.zip')
    print('Retain all scene*.bag files; they contain the complete replay inputs.')
    if manifest['unfinished_bags']:print('WARNING: recording is not fully finalized; inspect record.log')
    if missing:
        print('Missing review evidence (partial package retained):',', '.join(missing))
        print('regions.json requires actual scene annotations; static_map.png and dynamic_boxes.png require saved views.')
        print('Exit code 2 means incomplete evidence; review_bundle.zip was still generated for diagnosis.')
    return 2 if missing or manifest['unfinished_bags'] or not bags else 0

if __name__=='__main__':sys.exit(main())
