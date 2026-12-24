#!/usr/bin/env bash
# Execution-enabled SITL: goal is allowed only after READY_FOR_GOAL.
set -euo pipefail
if (( $# != 3 )) || [[ -e $1 ]] || [[ ! $2 =~ ^[0-9]+$ ]] || (( $2 < 10 )); then
  echo 'usage: today_sitl_capture.sh NEW_OUTPUT_DIR DURATION_SECONDS PRELAUNCH_FINGERPRINT_DIR' >&2
  exit 2
fi
out=$1
duration=$2
fingerprint=$3
if [[ ! -f $fingerprint/source_sha256.txt ]]; then
  echo 'missing prelaunch source fingerprint' >&2
  exit 2
fi
sha256sum -c "$fingerprint/source_sha256.txt" >/dev/null
if [[ -f $fingerprint/executable_sha256.txt ]]; then
  sha256sum -c "$fingerprint/executable_sha256.txt" >/dev/null
fi
source /opt/ros/noetic/setup.bash
source devel/setup.bash
mkdir -p "$out"
tool=src/dynamic_obstacle_sim/tools/today_sitl_integrity.py
/usr/bin/python3 "$tool" preflight --timeout 30 --output "$out/preflight.json"
for namespace in /ego_shadow /ego_offboard_bridge /dynamic_traj_server /mavros; do
  if rosparam get "$namespace" >/dev/null 2>&1; then
    rosparam dump "$out/params_${namespace#/}.yaml" "$namespace"
  fi
done
rosnode info /ego_shadow/dynamic_candidate_refiner > "$out/planner_node.txt"
rosnode info /dynamic_traj_server > "$out/executor_node.txt"
rosnode info /ego_offboard_bridge > "$out/bridge_node.txt"
topics=(/clock /ego_shadow/voxel_snapshot /ego_shadow/collision_snapshot /ego_shadow/collision_status
  /ego_shadow/predictions /ego_shadow/bspline /ego_shadow/waypoints /ego_bridge/odom
  /ego_shadow/dynamic_candidate_refiner/solve_details
  /ego_shadow/dynamic_candidate_refiner/submission_events
  /ego_shadow/dynamic_candidate_refiner/source_report
  /ego_shadow/dynamic_candidate_refiner/source_trajectory
  /ego_shadow/dynamic_candidate_refiner/trajectory
  /ego_shadow/dynamic_candidate_refiner/report
  /ego_shadow/dynamic_candidate_refiner/execution_permit
  /ego_shadow/dynamic_candidate_refiner/cancel_before_id
  /grid_map/processing_timing /dynamic_traj_server/status /ego_dynamic/position_cmd
  /ego_shadow/dynamic_candidate_refiner/cancel_candidate_id
  /ego_offboard_bridge/execution_events
  /ego_offboard_bridge/status
  /mavros/state /mavros/extended_state /mavros/local_position/pose
  /mavros/local_position/velocity_local /mavros/imu/data
  /mavros/setpoint_raw/target_local /mavros/time_reference
  /mavros/setpoint_raw/local /gazebo/model_states /gazebo/link_states
  /dynamic_obstacles /dynamic_obstacles/ground_truth)
date -u +'%Y-%m-%dT%H:%M:%SZ' > "$out/record_started_utc.txt"
rosbag record --lz4 -O "$out/scene.bag" "${topics[@]}" > "$out/record.log" 2>&1 &
recorder=$!
stop_recorder() {
  if kill -0 "$recorder" 2>/dev/null; then
    kill -INT "$recorder"
    local rc=0
    wait "$recorder" || rc=$?
    if (( rc != 0 && rc != 130 )); then echo "recorder failed: $rc" >&2; return "$rc"; fi
  else
    echo "recorder exited before planned stop" >&2
    return 2
  fi
}
trap stop_recorder EXIT INT TERM
sleep 3
if ! kill -0 "$recorder" 2>/dev/null; then
  echo 'rosbag recorder exited before goal publication' >&2
  exit 2
fi
export SITL_REQUIRED_TOPICS="${topics[*]}"
/usr/bin/python3 - <<'PY'
import os,sys
import rosgraph
master=rosgraph.Master('/today_sitl_record_subscriber_gate')
_,subscribed,_=master.getSystemState()
subs=dict(subscribed)
missing=[topic for topic in os.environ['SITL_REQUIRED_TOPICS'].split()
         if not any(node.startswith('/record_') for node in subs.get(topic,()))]
if missing:
    print('RECORDER_SUBSCRIBER_MISSING:',missing,file=sys.stderr)
    sys.exit(2)
print('RECORDER_SUBSCRIBERS_CONFIRMED')
PY
echo "READY_FOR_GOAL: recorder=$recorder duration=${duration}s output=$out"
sleep "$duration"
stop_recorder
trap - EXIT INT TERM
echo 'RECORDER_CLOSED'
/usr/bin/python3 "$tool" bag --bag "$out/scene.bag" --output "$out/integrity.json"
echo "CAPTURE_COMPLETE: $out/scene.bag"
