#!/usr/bin/env python3
"""Narrow, reviewable patches for the checked upstream ROS 1 EGO layout.
Default: diff only. --apply: backup originals and write the displayed changes.
No git reset/checkout or automatic conflict resolution.
"""
import argparse
import difflib
from pathlib import Path

p = argparse.ArgumentParser()
p.add_argument('--ego-package', required=True, help='Output of rospack find ego_planner')
p.add_argument('--frame', default='map')
p.add_argument('--apply', action='store_true')
a = p.parse_args()
if not a.frame or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_/' for c in a.frame):
    raise SystemExit('Invalid frame')
root = Path(a.ego_package).resolve()
spec = [
    (root/'src/traj_server.cpp', [('cmd.header.frame_id = "world";', 'cmd.header.frame_id = "'+a.frame+'";', 1)]),
    (root.parent/'traj_utils/src/planning_visualization.cpp', [
        ('sphere.header.frame_id = line_strip.header.frame_id = "world";', 'sphere.header.frame_id = line_strip.header.frame_id = "'+a.frame+'"; // EGO_PX4_BRIDGE_FRAME_LIST', 1),
        ('sphere.header.frame_id = "world";', 'sphere.header.frame_id = "'+a.frame+'"; // EGO_PX4_BRIDGE_FRAME_SPHERE', 1),
        ('sphere.header.frame_id = line_strip.header.frame_id = "map";\n', 'sphere.header.frame_id = line_strip.header.frame_id = "'+a.frame+'"; // EGO_PX4_BRIDGE_FRAME_ARRAY\n', 1)
    ]),
    (root/'src/ego_replan_fsm.cpp', [
        ('if (msg->poses[0].pose.position.z < -0.1)', 'if (msg->poses.empty() || msg->poses[0].pose.position.z < -0.1)', 1),
        ('end_pt_ << msg->poses[0].pose.position.x, msg->poses[0].pose.position.y, 1.0;', 'end_pt_ << msg->poses[0].pose.position.x, msg->poses[0].pose.position.y, msg->poses[0].pose.position.z;', 1)
    ])
]
changes = []
for path, edits in spec:
    old = path.read_text()
    new = old
    for src, dst, count in edits:
        if src == dst:
            continue
        if new.count(src) == count:
            new = new.replace(src,dst)
        elif new.count(src) == 0 and new.count(dst) == count:
            pass
        else:
            raise SystemExit('Source differs from checked upstream: '+str(path)+'\nInspect manually; nothing has been written.')
    if new != old:
        backup = path.with_name(path.name+'.ego_px4_bridge.bak')
        if a.apply and backup.exists():
            raise SystemExit('Backup already exists; inspect manually: '+str(backup))
        changes.append((path,backup,old,new))
        print(''.join(difflib.unified_diff(old.splitlines(True),new.splitlines(True),fromfile=str(path),tofile=str(path)+' (adapted)')))
if a.apply:
    for path,backup,old,new in changes:
        backup.write_text(old)
        path.write_text(new)
    print('Applied',len(changes),'file changes; original files saved next to them as *.ego_px4_bridge.bak')
else:
    print('Preview only. Add --apply to write these exact changes.')
