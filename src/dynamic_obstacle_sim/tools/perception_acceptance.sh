#!/usr/bin/env bash
# Source visual_acceptance_env.bash first. This script never sends a flight command.
set -euo pipefail
workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
mode="${1:?Usage: perception_acceptance.sh build|capture|analyze|pack OUTPUT [SECONDS]}"
output="${2:?Specify an output directory}"
mkdir -p -- "$output"
output="$(cd -- "$output" && pwd)"
cd -- "$workspace_dir"
acceptance_python="${planenv_python:?Source visual_acceptance_env.bash first}"
case "$mode" in
  build)
    catkin_make -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE="$acceptance_python" \
      2>&1 | tee "$output/catkin_build.log"
    set +u
    source devel/setup.bash
    set -u
    mkdir -p "$output/runtime_tools"
    cp src/dynamic_obstacle_sim/tools/check_candidate_handover.py "$output/runtime_tools/"
    bash src/dynamic_obstacle_sim/tools/run_visual_acceptance.sh "$acceptance_python" "$output"
    "$acceptance_python" - <<'PY' > "$output/versions.json"
import json,sys,numpy,scipy,osqp,platform,os,subprocess
from pathlib import Path
def run(argv):
    r=subprocess.run(argv,capture_output=True,text=True)
    return dict(code=r.returncode,out=r.stdout.strip(),error=r.stderr.strip())
px4=run(['rospack','find','px4'])
versions=dict(python=sys.version,numpy=numpy.__version__,scipy=scipy.__version__,osqp=osqp.__version__,
    platform=platform.platform(),cpu=platform.processor(),cpu_count=os.cpu_count(),
    ros=run(['rosversion','-d']),mavros=run(['rosversion','mavros']),px4_package=px4,
    cpuinfo=Path('/proc/cpuinfo').read_text() if Path('/proc/cpuinfo').exists() else '')
if px4['code']==0:versions['px4_git']=run(['git','-C',px4['out'],'describe','--tags','--always','--dirty'])
print(json.dumps(versions,indent=2))
PY
    "$acceptance_python" - <<'PY' > "$output/source_manifest.json"
import hashlib,json
from pathlib import Path
paths=[]
for folder in ('src/onboard_detector','src/planner','src/dynamic_obstacle_sim','src/ego_px4_static_bridge','src/proposal_a_gazebo_env'):
    paths.extend(p for p in Path(folder).rglob('*') if p.is_file() and p.suffix in ('.py','.cpp','.h','.msg','.launch','.xml','.yaml','.rviz','.sh','.bash','.txt','.world','.sdf') and '__pycache__' not in str(p))
print(json.dumps([dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in sorted(paths)],indent=2))
PY
    ;;
  capture)
    seconds="${3:-120}"
    "$acceptance_python" -c 'import sys; assert 10<=float(sys.argv[1])<=1800' "$seconds"
    if compgen -G "$output/scene*.bag*" >/dev/null; then
      echo 'Use a new output directory for another capture; existing bags are retained.' >&2; exit 2
    fi
    rosparam dump "$output/parameters.yaml"
    rosnode list > "$output/nodes.txt"
    rostopic list -v > "$output/topics.txt"
    for node in /depth_detector /visual_depth_tracker /ego_shadow/planner /ego_shadow/dynamic_candidate_refiner /dynamic_traj_server /ego_offboard_bridge; do
      rosnode info "$node" >> "$output/node_connections.txt" 2>&1 || true
    done
    rosbag record --lz4 --buffsize=512 --split --duration=60 -O "$output/scene" \
      /clock /tf /tf_static /ego_truth/depth /ego_truth/camera_pose /ego_truth/odom /ego_truth/status \
      /ego_bridge/depth /ego_bridge/camera_pose /ego_bridge/odom \
      /ego_shadow/depth_detections /ego_shadow/depth_scene /visual_depth_tracker/status \
      /grid_map/processing_timing /ego_shadow/voxel_snapshot /ego_shadow/predictions /ego_shadow/waypoints \
      /ego_shadow/bspline /ego_shadow/static_occupancy /ego_shadow/pending_occupancy \
      /ego_shadow/occupancy /ego_shadow/occupancy_inflate /ego_shadow/tracked_obstacle_boxes \
      /ego_shadow/candidate_prediction_markers /ego_shadow/dynamic_candidate_refiner/source_report \
      /ego_shadow/dynamic_candidate_refiner/solve_details /rosout_agg /rosout \
      /ego_shadow/dynamic_candidate_refiner/trajectory /ego_shadow/dynamic_candidate_refiner/execution_permit \
      /ego_shadow/dynamic_candidate_refiner/cancel_before_id /ego_shadow/dynamic_candidate_refiner/submission_events \
      /ego_dynamic/position_cmd /dynamic_traj_server/status /ego_shadow/candidate_handover/position_cmd \
      /mavros/state /mavros/setpoint_raw/local /mavros/local_position/pose /mavros/local_position/velocity_local \
      > "$output/record.log" 2>&1 &
    recorder_pid=$!
    stop_recorder(){ kill -INT "$recorder_pid" 2>/dev/null || true; wait "$recorder_pid" || true; }
    trap stop_recorder EXIT
    "$acceptance_python" src/dynamic_obstacle_sim/tools/check_visual_pipeline.py \
      --seconds "$seconds" --out "$output/visual_check.json" 2>&1 | tee "$output/capture.log"
    stop_recorder
    trap - EXIT
    rosparam dump "$output/parameters.yaml"
    rosnode list > "$output/nodes.txt"
    rostopic list -v > "$output/topics.txt"
    : > "$output/node_connections.txt"
    for node in /depth_detector /visual_depth_tracker /ego_shadow/planner /ego_shadow/dynamic_candidate_refiner /dynamic_traj_server /ego_offboard_bridge; do
      rosnode info "$node" >> "$output/node_connections.txt" 2>&1 || true
    done
    "$acceptance_python" src/dynamic_obstacle_sim/tools/analyze_perception_bag.py --directory "$output"
    "$acceptance_python" src/dynamic_obstacle_sim/tools/analyze_rolling_planner.py --directory "$output"
    "$acceptance_python" src/dynamic_obstacle_sim/tools/analyze_v7_pipeline.py --directory "$output"
    ;;
  analyze)
    "$acceptance_python" src/dynamic_obstacle_sim/tools/analyze_perception_bag.py --directory "$output"
    "$acceptance_python" src/dynamic_obstacle_sim/tools/analyze_rolling_planner.py --directory "$output"
    "$acceptance_python" src/dynamic_obstacle_sim/tools/analyze_v7_pipeline.py --directory "$output"
    ;;
  pack)
    "$acceptance_python" src/dynamic_obstacle_sim/tools/package_perception_results.py "$output"
    ;;
  *) echo "Unknown mode: $mode" >&2; exit 2;;
esac
