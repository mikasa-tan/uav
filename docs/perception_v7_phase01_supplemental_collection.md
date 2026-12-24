# 阶段01补充采集与回传指令

本文按当前同步目录状态编写：已有 `v7_phase01/build_01` 与 `replay_01`。在 Ubuntu 项目同步副本运行命令，结果写入同步目录 `同步文件/v7_phase01`，Windows 端可直接复核。不要在实际飞行 master 上运行交接测试。

## 1. 补齐 replay_01 报告与追溯

打开 Ubuntu 终端：

```bash
cd ~/ego-planner
conda activate planenv
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
source devel/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export RETURN_ROOT="$HOME/同步文件/v7_phase01"
export INPUT_BAG_DIR="$HOME/perception_v7_return"
```

确认 `INPUT_BAG_DIR` 是产生 `replay_01` 的原始 `scene_0..3.bag` 目录。计算其 SHA 与 replay 运行记录对应；不要用采集后的 capture bag 作为输入 SHA。

```bash
python src/dynamic_obstacle_sim/tools/analyze_rolling_planner.py \
  --directory "$RETURN_ROOT/replay_01/capture" \
  > "$RETURN_ROOT/replay_01/analyze_rolling_planner.log" 2>&1
python src/dynamic_obstacle_sim/tools/analyze_v7_pipeline.py \
  --directory "$RETURN_ROOT/replay_01/capture" \
  > "$RETURN_ROOT/replay_01/analyze_v7_pipeline.log" 2>&1
python src/dynamic_obstacle_sim/tools/analyze_phase01.py \
  --directory "$RETURN_ROOT/replay_01/capture" \
  > "$RETURN_ROOT/replay_01/analyze_phase01.log" 2>&1
```

成功后 `replay_01/capture` 应出现 `rolling_report.json`、`cycle_timing.csv`、`v7_report.json`。保留三份命令日志；失败时原样保留日志，不创建空报告。`analyze_phase01.py` 当前输出已有的话会按原 bag 重算。

## 2. 采集源码、输入 SHA 与线程环境

运行下面的收集脚本。它记录当前 commit、完整工作树 diff、跟踪文件 SHA 清单、原始输入 bag SHA、CPU/内存、ROS 与 Python 科学计算包版本、线程变量及 `threadpoolctl` 可见线程池信息，并对每个已有 `replay_*` 目录重跑三个分析器，最终打包整个回传目录。

```bash
bash src/dynamic_obstacle_sim/tools/collect_phase01_return.sh \
  "$PWD" "$INPUT_BAG_DIR" "$RETURN_ROOT"
```

脚本位于 [collect_phase01_return.sh](../src/dynamic_obstacle_sim/tools/collect_phase01_return.sh)。执行前环境需要已激活 planenv、ROS Noetic，并 source 项目环境。输出包在 `~/同步文件/v7_phase01_return_时间.tar.gz`，旁边有 `.sha256`。完整 bag 较大，压缩可能需要数分钟。

## 3. 完成剩余五次固定录包回归

每次用新的隔离 ROS master 和新的输出目录。每个 `replay_ubuntu.sh` 会自己启动端口 11322 的 master，因此确认该端口空闲；不要同时运行两个 replay。每次保存原 bag SHA、实际参数和 `run_id`。先做三次 trace-on，再做三次 trace-off；当前 `replay_01` 计入 trace-on 第一次，所以还需 trace-on 两次、trace-off 三次。

trace-on（分别执行两次，目录名不可重复）：

```bash
bash artifacts/perception_v7_performance_architecture_review/replay_ubuntu.sh \
  "$INPUT_BAG_DIR" "$RETURN_ROOT/replay_02" "$planenv_python"
"$planenv_python" src/dynamic_obstacle_sim/tools/analyze_phase01.py \
  --directory "$RETURN_ROOT/replay_02/capture"
```

将第二次目录换为 `replay_03` 再执行。trace-off 需在隔离副本中建立 launch 副本，在 refiner 节点内部显式加入 `<param name="performance_trace" value="false"/>`；trace-on 对照也应留存显式 true 的 launch 副本。不要仅用 rosparam set 覆盖，launch 的 `clear_params` 会清掉预设值。把实际 launch 副本、diff 和参数快照放进每个 run 目录。trace-off 的三次输出目录使用 `replay_off_01..03`。每次调用同一脚本：

```bash
bash artifacts/perception_v7_performance_architecture_review/replay_ubuntu.sh \
  "$INPUT_BAG_DIR" "$RETURN_ROOT/replay_off_01" "$planenv_python"
"$planenv_python" src/dynamic_obstacle_sim/tools/analyze_phase01.py \
  --directory "$RETURN_ROOT/replay_off_01/capture"
```

之后将 `replay_off_01` 依次改为 `replay_off_02`、`replay_off_03`。各次必须使用相同输入 bag、回放速率、硬件、非 trace 参数和线程设置。运行结束后在 Ubuntu 执行第2节收集脚本，它会为这些目录生成其余分析报告并刷新总包。

## 4. 交接与时间边界专项

先读 [交接测试说明](../src/dynamic_obstacle_sim/CANDIDATE_HANDOVER_20261125_zh.md)。该 launch 只允许在 `127.0.0.1:11321` 隔离 master 上运行。用新终端启动独立 master：

```bash
export ROS_MASTER_URI=http://127.0.0.1:11321
roscore -p 11321
```

另开终端，同样 source planenv 和 `devel/setup.bash`，设定同一个 `ROS_MASTER_URI`，确认 `rosnode list` 仅含隔离测试节点，然后启动：

```bash
roslaunch dynamic_obstacle_sim candidate_handover_test.launch require_execution_permit:=true
```

第三终端运行文档指定的脚本并录制文档要求的 bag。回传完整终端日志、`candidate_handover_check.json`、对应 bag、参数快照及输入注入时间表。另需附阶段验收表列出的时隙倒退、撤销、时钟回退/session reset、source +19ms、odom +12ms、>20ms 未来、陈旧 odom、暂停 >200ms、迟到候选/过期许可/C2不一致的实际注入和观察记录。不要在业务/飞行 master 上发布 `/clock` 或候选测试消息。SITL 未运行时无需固件参数及 ULog；若运行 SITL，再一并回传 position_cmd、实际状态、固件参数和 ULog。

## 5. 回传清单

把文件留在同步目录，或使用收集脚本生成的 tar.gz。请确保压缩包包含：

- `build_01` 的 build/test 日志及版本环境；补入 `provenance/` 中源码 manifest、diff、commit、CPU/内存/线程环境和原始 bag SHA。
- `replay_01..03` 与 `replay_off_01..03` 的完整目录，包括四个 capture bag、record/launch/参数/节点/话题/连接日志、分析报告和分析器日志；另有实际 trace 参数所在 launch 与 diff。
- 交接专项 bag、JSON 检查报告、终端日志、参数和时钟/候选输入注入记录。
- 每次 run 的 ROS `run_id`、commit、输入 SHA、trace 开关值及硬件/线程设置可相互对应。

最慢20个 QP 周期可从原始 `solve_details` 与 `submission_events` 中按 wall 耗时关联提取；保留 phase/seed、QP 维度、solver_calls、失败与零求解样本。验收文档还要求 source/reference/state/previous/goal、map revision 和 prediction；若运行时遥测没有这些字段，应在汇总表标为“该消息未记录”，不能用空值解释为零或补造。SITL 专属数据按是否实际运行提交。
