#!/usr/bin/env python3
"""Read matching CameraInfo/depth and save EGO intrinsics; no sensor settings changed."""
import argparse
from pathlib import Path
import math
import rospy
import yaml
from sensor_msgs.msg import CameraInfo, Image

parser = argparse.ArgumentParser()
parser.add_argument('--config', required=True)
parser.add_argument('--output', required=True)
args = parser.parse_args(rospy.myargv()[1:])
cfg = yaml.safe_load(Path(args.config).read_text())
rospy.init_node('capture_ego_camera', anonymous=True)
info = rospy.wait_for_message(cfg['camera_info_topic'], CameraInfo, timeout=20)
img = rospy.wait_for_message(cfg['depth_topic'], Image, timeout=20)
if (info.width,info.height) != (640,480) or (img.width,img.height) != (640,480):
    raise SystemExit('Set the Gazebo depth sensor to 640x480 before continuing.')
if img.encoding not in ('16UC1','32FC1'):
    raise SystemExit('Need 16UC1 millimetres or 32FC1 metres; verify sensor plugin units.')
if info.header.frame_id != img.header.frame_id:
    raise SystemExit('CameraInfo and depth optical frames differ. Select the matching CameraInfo.')
if any(abs(x) > 1e-8 for x in info.D):
    raise SystemExit('This reference expects an ideal/rectified pinhole depth image with zero distortion.')
values = {'fx':info.K[0], 'fy':info.K[4], 'cx':info.K[2], 'cy':info.K[5]}
if not all(math.isfinite(x) for x in values.values()) or values['fx'] <= 0 or values['fy'] <= 0:
    raise SystemExit('Invalid camera intrinsics')
out = {'grid_map/'+k:float(v) for k,v in values.items()}
out['grid_map/k_depth_scaling_factor'] = 1000.0
path = Path(args.output).expanduser()
path.parent.mkdir(parents=True, exist_ok=True)
path.write_text('# Generated from '+cfg['camera_info_topic']+'; frame='+img.header.frame_id+'\n'+yaml.safe_dump(out,sort_keys=True))
print('Saved:', path)
print('Depth:', img.encoding, img.width, img.height, img.header.frame_id)
