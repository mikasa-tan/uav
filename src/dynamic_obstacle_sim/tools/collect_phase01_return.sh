#!/usr/bin/env bash
# Collect provenance, rerun offline bag analyzers, and package Phase 01 evidence.
set -euo pipefail
if [[ $# -ne 3 ]]; then
  echo "usage: $0 REPO_ROOT INPUT_BAG_DIR RETURN_ROOT" >&2
  exit 2
fi
repo=$(realpath "$1"); input=$(realpath "$2"); out=$(realpath -m "$3")
mkdir -p "$out/provenance"
cd "$repo"
command -v python >/dev/null
command -v sha256sum >/dev/null
export OPENBLAS_NUM_THREADS=${OPENBLAS_NUM_THREADS:-1}
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-1}
export MKL_NUM_THREADS=${MKL_NUM_THREADS:-1}

git rev-parse HEAD > "$out/provenance/commit.txt"
git status --short > "$out/provenance/git_status.txt"
git diff --binary HEAD > "$out/provenance/source_diff.patch"
git ls-files -z | xargs -0 sha256sum > "$out/provenance/source_manifest.sha256"
find "$input" -maxdepth 1 -type f -name 'scene_*.bag' -print0 | sort -z | xargs -0 sha256sum > "$out/provenance/input_bags.sha256"
{
  date -Is
  uname -a
  lscpu
  free -b
  printf '\n--- thread environment ---\n'
  env | sort | grep -E '(^|_)(THREADS|NUM_THREADS)=' || true
  printf '\n--- Python packages ---\n'
  python - <<'PY'
import platform, sys
print('python', sys.version.replace('\n',' '))
print('platform', platform.platform())
for name in ('numpy','scipy','osqp','threadpoolctl'):
    try:
        m=__import__(name); print(name, getattr(m,'__version__','unknown'))
        if name=='threadpoolctl': print(m.threadpool_info())
    except Exception as e: print(name, 'UNAVAILABLE', repr(e))
PY
  printf '\n--- ROS ---\n'
  rosversion -d; rosversion roslaunch; rosversion rosbag
} > "$out/provenance/environment.txt" 2>&1

for run in "$out"/replay_*; do
  [[ -d "$run/capture" ]] || continue
  cap="$run/capture"
  python src/dynamic_obstacle_sim/tools/analyze_rolling_planner.py --directory "$cap" > "$run/analyze_rolling_planner.log" 2>&1
  python src/dynamic_obstacle_sim/tools/analyze_v7_pipeline.py --directory "$cap" > "$run/analyze_v7_pipeline.log" 2>&1
  python src/dynamic_obstacle_sim/tools/analyze_phase01.py --directory "$cap" > "$run/analyze_phase01.log" 2>&1
done

find "$out" -type f -printf '%P\t%s bytes\n' | sort > "$out/provenance/file_inventory.tsv"
archive="${out%/}_return_$(date +%Y%m%d_%H%M%S).tar.gz"
tar -czf "$archive" -C "$(dirname "$out")" "$(basename "$out")"
sha256sum "$archive" > "$archive.sha256"
printf 'Created %s\n' "$archive"
