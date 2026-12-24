#!/usr/bin/env bash
# Collect only after the simulated logger has confirmed full-log close.
set -euo pipefail
if (( $# != 2 )) || [[ ! -d $1 || ! -f $2/launch.log ]]; then
  echo 'usage: today_sitl_collect_ulog.sh RUN_DIR FINGERPRINT_DIR' >&2
  exit 2
fi
run=$1
fingerprint=$2
exec "${planenv_python:-/home/hanning/anaconda3/envs/planenv/bin/python}" -B "$(dirname "$0")/sitl_ulog.py" "$run" "$fingerprint"
