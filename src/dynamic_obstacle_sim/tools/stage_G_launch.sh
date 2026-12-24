#!/usr/bin/env bash
set -eo pipefail
if [[ $# != 2 || -e $1 ]]; then
 echo 'usage: stage_G_launch.sh NEW_FINGERPRINT_DIR controller_test|governed' >&2;exit 2
fi
fingerprint=$1
mode=$2
: "${SITL_RUN_ID:?Use tools/sitl.py run from the main agent}"
if [[ -z ${planenv_python:-} ]]; then source src/dynamic_obstacle_sim/tools/stage_G_env.bash; fi
bash src/dynamic_obstacle_sim/tools/today_sitl_fingerprint.sh "$fingerprint"
: "${ROS_LOG_DIR:?missing run log directory}"
if [[ $mode == mvp03 ]]; then
 export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
 exec taskset -c 4-15 roslaunch dynamic_obstacle_sim mvp03_dynamic_avoidance_sitl.launch mode:=governed nominal_speed:=0.75 nominal_acc:=0.45 nominal_jerk:=0.45 tracking_scale_cap:=0.85 > "$fingerprint/launch.log" 2>&1
fi
if [[ $mode == mvp04_high ]]; then
 export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
 exec taskset -c 4-11 roslaunch dynamic_obstacle_sim mvp04_high_speed_sitl.launch > "$fingerprint/launch.log" 2>&1
fi
if [[ $mode == mvp04 ]]; then
 export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
 exec taskset -c 4-11 roslaunch dynamic_obstacle_sim mvp04_open_active_sitl.launch mode:=governed nominal_speed:=0.75 nominal_acc:=0.45 nominal_jerk:=0.45 tracking_scale_cap:=0.85 > "$fingerprint/launch.log" 2>&1
fi
nominal=.2
if [[ $mode == governed ]]; then nominal=.17; fi
exec roslaunch dynamic_obstacle_sim stage_G_tracking_sitl.launch mode:="$mode" nominal_speed:="$nominal" nominal_acc:="$nominal" nominal_jerk:="$nominal" > "$fingerprint/launch.log" 2>&1
