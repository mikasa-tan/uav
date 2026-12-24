#!/usr/bin/env bash
# Usage: bash run_visual_acceptance.sh [python] [output_directory]
set -e
set -o pipefail

workspace_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../.." && pwd)"
acceptance_python="${1:-${planenv_python:-python}}"
acceptance_python="$("$acceptance_python" -c 'import sys; print(sys.executable)')"
acceptance_output="${2:-$workspace_dir/artifacts/visual_acceptance_$(date +%Y%m%d_%H%M%S)}"
mkdir -p -- "$acceptance_output"
acceptance_output="$(cd -- "$acceptance_output" && pwd)"
cd -- "$workspace_dir"

if [[ ! -f devel/setup.bash ]]; then
  echo 'Missing devel/setup.bash; build the catkin workspace first.' >&2
  exit 1
fi
source devel/setup.bash
acceptance_site="$("$acceptance_python" -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
# The catkin package combines source modules with generated msg modules.
# Putting src/dynamic_obstacle_sim/src first hides that package.
# Keep planenv numerical libraries ahead of system/user site-packages too.
export PYTHONPATH="$workspace_dir/devel/lib/python3/dist-packages:$acceptance_site:$workspace_dir/src/dynamic_obstacle_sim/tests${PYTHONPATH:+:$PYTHONPATH}"

"$acceptance_python" - <<'PY' 2>&1 | tee "$acceptance_output/imports.log"
import sys
import dynamic_obstacle_sim
from plan_env.msg import DepthScene
from onboard_detector.msg import DepthDetections
from plan_env.msg import VoxelMap
from dynamic_obstacle_sim.msg import DynamicObstacleArray, ObstaclePredictionArray, PredictedObstacle
from ego_planner.msg import CandidateExecutionPermit
print('Python:', sys.executable)
print('dynamic_obstacle_sim:', dynamic_obstacle_sim.__file__)
print('ROS message imports: OK')
assert 'sensor_depth_max' in DepthScene.__slots__, 'rebuild v5 messages'
assert 'static_cells' in VoxelMap.__slots__, 'rebuild v4 map messages'
assert 'pending_evidence_json' in VoxelMap.__slots__, 'rebuild v5 map messages'
assert 'prediction_version' in ObstaclePredictionArray.__slots__
assert 'sizes' in PredictedObstacle.__slots__ and 'size_rate' in PredictedObstacle.__slots__
assert 'valid_until' in CandidateExecutionPermit.__slots__
assert 'live_track_ids' in DepthScene.__slots__
assert 'size_cap' in PredictedObstacle.__slots__
assert 'retired_risk_ids' in DepthScene.__slots__ and 'retired_risk_ids' in ObstaclePredictionArray.__slots__
assert 'endpoint_fusion_ms' in VoxelMap.__slots__
print('PERCEPTION_V7_MESSAGES: OK')
PY

"$acceptance_python" -m unittest -v \
  test_perception_v7 test_static_reference_diagnostics test_rolling_v6 test_rolling_acceptance test_visual_tracking test_perception_v5 test_perception_v4 test_cv_predictor test_candidate_publication \
  test_candidate_refiner test_shadow_source test_visual_acceptance \
  test_collision_monitor test_static_free_space test_truth_input \
  test_catkin_node_imports 2>&1 | tee "$acceptance_output/python_tests.log"

g++ -std=c++14 -Wall -Wextra -I src/planner/plan_env/include \
  src/planner/plan_env/test/object_occupancy_test.cpp \
  -o "$acceptance_output/object_occupancy_test" \
  2>&1 | tee "$acceptance_output/cpp_build.log"
"$acceptance_output/object_occupancy_test" 2>&1 | tee "$acceptance_output/cpp_tests.log"
g++ -std=c++14 -O2 -Wall -Wextra -I src/onboard_detector/include \
  src/onboard_detector/test/depth_clusters_test.cpp -o "$acceptance_output/depth_clusters_test" \
  2>&1 | tee "$acceptance_output/detector_build.log"
"$acceptance_output/depth_clusters_test" "$acceptance_output/detector_sequence.csv" 2>&1 | tee "$acceptance_output/detector_tests.log"
"$acceptance_python" src/dynamic_obstacle_sim/tools/check_depth_sequence.py \
  "$acceptance_output/detector_sequence.csv" 2>&1 | tee "$acceptance_output/detector_sequence.log"
"$acceptance_output/depth_clusters_test" "$acceptance_output/wide_sequence.csv" --wide \
  2>&1 | tee "$acceptance_output/wide_detector_tests.log"
"$acceptance_python" src/dynamic_obstacle_sim/tools/check_depth_sequence.py \
  "$acceptance_output/wide_sequence.csv" 2>&1 | tee "$acceptance_output/wide_sequence.log"
g++ -std=c++14 -O2 -I src/onboard_detector/include src/onboard_detector/test/depth_recording_probe.cpp \
  -o "$acceptance_output/depth_recording_probe" 2>&1 | tee "$acceptance_output/probe_build.log"
"$acceptance_python" -m unittest discover -s src/ego_px4_static_bridge/tests -p 'test_*.py' -v \
  2>&1 | tee "$acceptance_output/bridge_tests.log"
g++ -std=c++14 -O2 -Wall -Wextra -I src/planner/plan_manage/include \
  src/planner/plan_manage/tests/test_trajectory_schedule.cpp -o "$acceptance_output/trajectory_schedule_test" \
  2>&1 | tee "$acceptance_output/schedule_build.log"
"$acceptance_output/trajectory_schedule_test" 2>&1 | tee "$acceptance_output/schedule_tests.log"
g++ -std=c++14 -O2 -Wall -Wextra -I src/planner/plan_env/include -I /usr/include/eigen3 \
  src/planner/plan_env/test/raycast_continuity_test.cpp src/planner/plan_env/src/raycast.cpp \
  -o "$acceptance_output/raycast_continuity_test" 2>&1 | tee "$acceptance_output/raycast_build.log"
"$acceptance_output/raycast_continuity_test" 2>&1 | tee "$acceptance_output/raycast_tests.log"
g++ -std=c++14 -O2 -I src/planner/plan_env/include -I /usr/include/eigen3 \
  src/planner/plan_env/test/ray_recording_probe.cpp src/planner/plan_env/src/raycast.cpp \
  -o "$acceptance_output/ray_recording_probe" 2>&1 | tee "$acceptance_output/ray_probe_build.log"
echo "V7 offline acceptance passed. Logs: $acceptance_output"
