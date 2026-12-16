#!/bin/bash
set -eo pipefail
d=$(dirname "$0")
/usr/bin/python3 -B tools/research_guard.py > "$d/guard.json"
/usr/bin/python3 -B tools/test_sitl.py -v Offline.test_t2_requires_wall_and_permit_map_replay Offline.test_bad_capture_and_missing_activations > "$d/report_tests.log" 2>&1
g++ -O2 -std=c++14 -Isrc/planner/plan_manage/include src/planner/plan_manage/tests/test_trajectory_schedule.cpp -o "$d/test_schedule"
"$d/test_schedule" > "$d/schedule.log"
source artifacts/step10_20261215/env.sh
python -B "$d/synthetic.py" > "$d/synthetic_after.jsonl"
python -B -m unittest -v test_stage_G_clock test_phase01 test_stage_C_execution_ack test_stage_C_slot_gap test_stage_B_backup test_stage_G_brake test_stage_G_governed test_stage_G_transaction test_shadow_source test_candidate_refiner test_t2_static test_static_free_space test_collision_monitor > "$d/regression.log" 2>&1
