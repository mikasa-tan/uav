#!/usr/bin/env bash
# Run after a shadow-planning launch is ready. Publish the goal only after READY_FOR_GOAL.
set -euo pipefail
if (( $# < 2 )); then
  echo 'usage: stage_A_data_capture.sh OUTPUT_DIR DURATION_SECONDS [--diagnostic-map]' >&2
  exit 2
fi
output_dir=$1
duration=$2
diagnostic=${3:-}
if [[ -e "$output_dir" ]]; then
  echo "output directory already exists: $output_dir" >&2
  exit 2
fi
if [[ ! $duration =~ ^[0-9]+$ ]] || (( duration < 10 )); then
  echo 'duration must be an integer >=10 seconds' >&2
  exit 2
fi
if [[ -n $diagnostic && $diagnostic != --diagnostic-map ]]; then
  echo 'unknown option' >&2
  exit 2
fi
source /opt/ros/noetic/setup.bash
source devel/setup.bash
mkdir -p "$output_dir"
tool=src/dynamic_obstacle_sim/tools/stage_A_capture_integrity.py
/usr/bin/python3 "$tool" preflight --timeout 30 --output "$output_dir/preflight.json"
hostname > "$output_dir/hostname.txt"
pwd > "$output_dir/pwd.txt"
git rev-parse HEAD > "$output_dir/git_head.txt"
git status --porcelain=v2 > "$output_dir/git_status.txt"
git diff --binary HEAD > "$output_dir/git_diff.patch"
rg --files src | rg '\.(c|cc|cpp|cu|h|hpp|py|launch|xml|yaml|yml|msg|srv|sh|sdf|world)$|(^|/)CMakeLists\.txt$|(^|/)package\.xml$' \
  | LC_ALL=C sort | xargs -r -d '\n' sha256sum > "$output_dir/source_sha256.txt"
uname -a > "$output_dir/uname.txt"
lscpu > "$output_dir/cpu.txt"
rosversion -d > "$output_dir/ros_distribution.txt"
for namespace in /ego_shadow /depth_detector /visual_depth_tracker /ego_offboard_bridge /dynamic_traj_server /mavros; do
  if rosparam get "$namespace" >/dev/null 2>&1; then
    rosparam dump "$output_dir/params_${namespace#/}.yaml" "$namespace"
  fi
done
for executable in devel/lib/ego_planner/ego_planner_node devel/lib/ego_planner/traj_server devel/lib/plan_env/collision_map_node; do
  if [[ -f $executable ]]; then
    sha256sum "$executable" >> "$output_dir/executable_hashes.txt"
    readelf -n "$executable" 2>/dev/null | rg 'Build ID:' >> "$output_dir/executable_build_ids.txt" || true
  fi
done
topics=(/clock /ego_shadow/collision_snapshot /ego_shadow/collision_status
  /ego_shadow/predictions /ego_shadow/bspline /ego_shadow/waypoints /ego_bridge/odom
  /ego_shadow/dynamic_candidate_refiner/solve_details
  /ego_shadow/dynamic_candidate_refiner/submission_events
  /ego_shadow/dynamic_candidate_refiner/source_report
  /ego_shadow/dynamic_candidate_refiner/source_trajectory
  /ego_shadow/dynamic_candidate_refiner/trajectory
  /grid_map/processing_timing
  /ego_shadow/dynamic_candidate_refiner/execution_permit
  /dynamic_traj_server/status /ego_dynamic/position_cmd /mavros/state /mavros/extended_state)
if [[ $diagnostic == --diagnostic-map ]]; then
  topics+=(/ego_bridge/depth /ego_bridge/camera_pose /ego_shadow/depth_scene /ego_shadow/voxel_snapshot)
fi
rosbag record --lz4 -O "$output_dir/scene.bag" "${topics[@]}" > "$output_dir/record.log" 2>&1 &
recorder=$!
stop_recorder() {
  if kill -0 "$recorder" 2>/dev/null; then
    kill -INT "$recorder"
    wait "$recorder" || true
  fi
}
trap stop_recorder EXIT INT TERM
sleep 3
if ! kill -0 "$recorder" 2>/dev/null; then
  echo 'rosbag recorder exited before goal publication' >&2
  exit 2
fi
echo "READY_FOR_GOAL: recorder=$recorder duration=${duration}s output=$output_dir"
sleep "$duration"
stop_recorder
trap - EXIT INT TERM
/usr/bin/python3 "$tool" bag --bag "$output_dir/scene.bag" --output "$output_dir/integrity.json"
echo "CAPTURE_COMPLETE: $output_dir/scene.bag"
