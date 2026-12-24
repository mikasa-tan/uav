#!/usr/bin/env bash
# Isolated recorded-input shadow run; no flight controller or command bridge is launched.
set -euo pipefail
if [[ $# -lt 4 || $# -gt 6 ]]; then
  echo 'usage: bash replay_phase0204.sh INPUT_BAG_DIR NEW_RUN_DIR PYTHON true|false(trace) [true|false(optimized)] [true|false(diagnostic_layers)]' >&2
  exit 2
fi
input=$(realpath "$1"); result=$(realpath -m "$2"); py=$3; trace=$4; optimized=${5:-true}; layers=${6:-false}
for flag in "$trace" "$optimized" "$layers"; do [[ $flag == true || $flag == false ]] || exit 2; done
[[ ! -e "$result" ]] || { echo 'Output directory must be new; preserve old runs.' >&2; exit 2; }
repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)
cd "$repo"
[[ -f devel/setup.bash ]] || { echo 'Build the workspace first.' >&2; exit 2; }
shopt -s nullglob
bags=("$input"/scene*.bag); (( ${#bags[@]} > 0 )) || exit 2
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export ROS_MASTER_URI=http://127.0.0.1:11324
if rosnode list >/dev/null 2>&1; then echo '11324 is already in use. Stop the previous isolated test first.' >&2; exit 2; fi
mkdir -p "$result/capture"
"$py" src/dynamic_obstacle_sim/tools/phase0204_provenance.py --repo "$repo" --inputs "$input" --output "$result/provenance"
printf 'trace=%s\noptimized=%s\ndiagnostic_layers=%s\nROS_MASTER_URI=%s\n' "$trace" "$optimized" "$layers" "$ROS_MASTER_URI" > "$result/run_config.txt"
children=()
stop_pid() {
  local pid=$1
  kill -INT "$pid" 2>/dev/null || true
  for ((i=0;i<50;i++)); do kill -0 "$pid" 2>/dev/null || break; sleep .2; done
  if kill -0 "$pid" 2>/dev/null; then kill -TERM "$pid" 2>/dev/null || true; fi
  wait "$pid" 2>/dev/null || true
}
cleanup() {
  for ((j=${#children[@]}-1;j>=0;j--)); do stop_pid "${children[j]}"; done
}
trap cleanup EXIT INT TERM
roscore -p 11324 > "$result/roscore.log" 2>&1 & children+=("$!")
ready=false
for ((i=0;i<50;i++)); do if rosparam list >/dev/null 2>&1; then ready=true; break; fi; sleep .2; done
[[ $ready == true ]] || exit 3
rosparam set /use_sim_time true
roslaunch dynamic_obstacle_sim perception_replay.launch python_exec:="$py" rviz:=false \
  optimized_pipeline:="$optimized" performance_trace:="$trace" > "$result/launch.log" 2>&1 & children+=("$!")
sleep 5
rosparam dump "$result/parameters_start.yaml"
rosnode list > "$result/nodes_start.txt"
grep -q '/ego_shadow/dynamic_candidate_refiner' "$result/nodes_start.txt" || exit 3
if [[ $optimized == true ]]; then grep -q '/ego_shadow/collision_map' "$result/nodes_start.txt" || exit 3; fi
topics=(/clock /ego_truth/depth /ego_truth/camera_pose /ego_truth/odom /ego_truth/status /ego_shadow/waypoints
  /ego_shadow/collision_snapshot /ego_shadow/collision_status /grid_map/processing_timing
  /ego_shadow/depth_detections /ego_shadow/depth_scene /ego_shadow/predictions /visual_depth_tracker/status
  /ego_shadow/bspline /ego_shadow/dynamic_candidate_refiner/solve_details /ego_shadow/dynamic_candidate_refiner/submission_events
  /ego_shadow/dynamic_candidate_refiner/source_report /ego_shadow/dynamic_candidate_refiner/source_trajectory
  /ego_shadow/dynamic_candidate_refiner/trajectory /ego_shadow/dynamic_candidate_refiner/report
  /ego_shadow/dynamic_candidate_refiner/execution_permit /ego_shadow/dynamic_candidate_refiner/cancel_before_id)
if [[ $layers == true || $optimized == false ]]; then topics+=(/ego_shadow/voxel_snapshot); fi
rosbag record --split --duration=60 -O "$result/capture/scene" "${topics[@]}" > "$result/capture/record.log" 2>&1 & recorder=$!; children+=("$recorder")
"$py" src/dynamic_obstacle_sim/tools/phase0204_process_monitor.py --output "$result/process_usage.jsonl" > "$result/process_monitor.log" 2>&1 & monitor=$!; children+=("$monitor")
sleep 2
rosbag play --clock --rate 1.0 "${bags[@]}" --topics /ego_truth/depth /ego_truth/camera_pose /ego_truth/odom /ego_truth/status /ego_shadow/waypoints > "$result/play.log" 2>&1
sleep 3
stop_pid "$recorder";stop_pid "$monitor"
children=("${children[@]:0:2}")
rosparam dump "$result/capture/parameters.yaml"
rosnode list > "$result/capture/nodes.txt"
rostopic list -v > "$result/capture/topics.txt"
while IFS= read -r node; do rosnode info "$node" || true; done < "$result/capture/nodes.txt" > "$result/capture/node_connections.txt" 2>&1
active=("$result/capture/"*.active); (( ${#active[@]} == 0 )) || { echo 'Recording not finalized. Preserve .active files and record.log.' >&2; exit 4; }
# Analysis is explicitly awaited; no fixed sleep cleans up the master in the middle of capture.
set +e
"$py" src/dynamic_obstacle_sim/tools/analyze_rolling_planner.py --directory "$result/capture" > "$result/analyze_rolling.log" 2>&1; rolling_rc=$?
"$py" src/dynamic_obstacle_sim/tools/analyze_phase0204.py --directory "$result/capture" --trace "$trace" > "$result/analyze_phase0204.log" 2>&1; phase_rc=$?
set -e
printf 'rolling_exit=%s\nphase0204_exit=%s\n' "$rolling_rc" "$phase_rc" > "$result/analysis_exit_codes.txt"
"$py" - "$result" "$repo" <<'PY'
import hashlib,json,sys
from pathlib import Path
root=Path(sys.argv[1]);repo=Path(sys.argv[2])
before=json.loads((root/'provenance/source_manifest.json').read_text())
changed=[name for name,digest in before.items() if not (repo/name).is_file() or hashlib.sha256((repo/name).read_bytes()).hexdigest()!=digest]
(root/'source_changed_during_run.json').write_text(json.dumps(changed,indent=2),encoding='utf-8')
rows=[dict(path=p.relative_to(root).as_posix(),bytes=p.stat().st_size) for p in sorted(root.rglob('*')) if p.is_file()]
(root/'file_inventory.json').write_text(json.dumps(rows,indent=2),encoding='utf-8')
PY
(( rolling_rc == 0 && phase_rc == 0 ))
