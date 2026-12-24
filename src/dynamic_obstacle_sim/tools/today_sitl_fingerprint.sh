#!/usr/bin/env bash
# Run before roslaunch. The capture script verifies these hashes again.
set -euo pipefail
if (( $# != 1 )) || [[ -e $1 ]]; then
  echo 'usage: today_sitl_fingerprint.sh NEW_OUTPUT_DIR' >&2
  exit 2
fi
out=$1
mkdir -p "$out"
date -u +'%Y-%m-%dT%H:%M:%SZ' > "$out/created_utc.txt"
hostname > "$out/hostname.txt"
pwd > "$out/pwd.txt"
git rev-parse HEAD > "$out/git_head.txt"
git status --porcelain=v2 > "$out/git_status.txt"
git diff --binary HEAD > "$out/git_diff.patch"
find src -type f | grep -E '\.(c|cc|cpp|cu|h|hpp|py|launch|xml|yaml|yml|msg|srv|sh|bash|sdf|world)$|(^|/)CMakeLists\.txt$|(^|/)package\.xml$' \
  | LC_ALL=C sort | xargs -r -d '\n' sha256sum > "$out/source_sha256.txt"
for file in devel/lib/ego_planner/traj_server devel/lib/ego_planner/ego_planner_node devel/lib/plan_env/collision_map_node devel/lib/*.so; do
  if [[ -f $file ]]; then sha256sum "$file" >> "$out/executable_sha256.txt"; fi
done
uname -a > "$out/uname.txt"
lscpu > "$out/cpu.txt"
printf 'FINGERPRINT_READY: %s\n' "$out"
