# V7 五阶段路线与阶段01执行验收

日期：2026-12-09。依据`perception_v7_performance_architecture_review.md`。本轮已修改阶段01相关源码；阶段02–05未实施。没有修改保护体、分辨率、速度/加速度限制、3s规划时域、0.1s许可、QP数值容差或碰撞安全条件。

## 五阶段划分

|阶段|范围|进入下一阶段的条件|
|---|---|---|
|01 本轮|QP/种子/锁与回调计时，单调执行时隙，时间入口暂存|时隙回归通过；Ubuntu构建及回放通过；实际长尾可归因，明确计时开销|
|02|C++统一碰撞快照，取消Python重复膨胀和多层转换|碰撞/边界/未知/保护体等价；目标map_prepare≤15ms，年龄不退化|
|03|几何/矩阵/workspace复用、有界种子及安全证书|未进入solve的预算失败显著减少；原单位残差及连续安全不退化|
|04|地图/规划任务隔离、后台EGO源；边缘归属与预测误差|地图年龄下降、普通候选供给提高，墙面/动态清理/预测质量验证通过|
|05|固定bag回归、600s×3、Gazebo/PX4 SITL、Orin验收|release→commit P95≤90ms、>100ms<5%，未提交/失败全报；若仍不达标且热点证实，再迁移局部C++|

阶段01是后续优化的测量与正确性交接基础，**不代表已解决百毫秒长尾或通过动态飞行闭环**。本机无法执行ROS Noetic/catkin/PX4，相关验证在下面列为待执行。

## 本轮具体改动

|文件|内容|
|---|---|
|`src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/stage_timing.py`|新增PhaseTrace：phase/seed/start_mono/wall/thread_cpu/error；TimedRLock：每线程等待与最外层持锁时长；回调装饰器记录实际入口时间、观测年龄、CPU与锁开销|
|`.../candidate_refiner.py`|细分baseline_verify、fixed_and_objective、prediction_geometry、constraint_generation、matrix_stack_reduce_csc、osqp_setup/update、solve、original_unit_residual、candidate_verify、seed_total；记录QP维度/nnz、OSQP内部计时/迭代/状态/残差；异常保留failure_phase及文件行号，保留finally覆盖前原因|
|`src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py`|map/prediction/trajectory/odom/tick回调计时；独立source维护用时；solve_details附细分日志；planner_session/clock_epoch/release_sequence关联周期；committed_start高水位与求解前slot选择；未来odom暂存后释放，旧odom不覆盖新状态|
|`.../execution_slot.py`（新）|`max(now+lead,last_committed_start+.1)`选绝对时隙，超出现有.2s前瞻则明确`execution_slot_backpressure`；不修改求解完成后的轨迹时间|
|`.../shadow_source.py`|源轨迹小幅未来消息的等待入口从10ms统一到20ms；仍由现有200ms墙钟等待上限及实际ROS时钟判断释放|
|`src/dynamic_obstacle_sim/scripts/visual_depth_tracker.py`|worker遇≤20ms小未来检测暂存等待（condition等待5ms，至多200ms墙钟），追上后使用原stamp；真实未来/陈旧仍由check_input拒绝|
|`src/onboard_detector/src/depth_detector_node.cpp`|检测入口小未来等待上限20ms；增加200ms墙钟上限，避免暂停/慢时钟无限等待；不改image/pose时间戳|
|`src/dynamic_obstacle_sim/tools/analyze_phase01.py`（新）|读取录包或导出的JSONL，汇总细分计时、回调锁、失败阶段、调用数、跳释放、release→return及已发布起点倒退；缺遥测返回退出码2|
|`src/dynamic_obstacle_sim/tests/test_phase01.py`（新）|真实QP日志、原始94.244→94.236回归、前瞻背压、撤销/时钟reset、19ms源等待、未来odom暂存与乱序、锁等待/嵌套计时、失败phase、空验收数据测试|

`.../`表示`src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/`。原有测试断言未修改。阶段02的地图/阶段03的数学模型/阶段04的并发重构均未混入。

### 时隙与时间语义

只有成功提交更新committed_start，取消普通候选不清高水位，避免revoke后再次发布更早起点；失败尝试取消临时slot，不消耗永久未来时隙。ROS时钟回退或执行器session重启会清高水位和对应执行状态。交接继续使用执行器确认的许可轨迹，尚未激活candidate只作warm输入。

在原始例子中，now=94.136、上一提交start=94.244，下一slot应为94.344，但超过now+.2，因此本轮返回背压，不发布94.236，也不放宽预测/授权窗口。now≥94.144后才有机会在原前瞻内预约94.344。新的参考、状态传播、约束与验证全部使用选好的slot。发布前最新状态/C2/时效检查仍在。

小未来消息没有被判为“现在有效”：保持原stamp，等ROS时钟追上才消费；旧可用输入在有效期内仍可使用。未来超过20ms拒绝，等待超过200ms丢弃/失效，时钟回退清会话。该等待窗口是处理交付乱序，不是把旧输入有效期从200ms放宽。

### 计时口径和开关

原`timing_ms`继续保留，新的`phase_trace`与其独立。`seed_total`包含子phase，**不能把seed_total与所有子phase求和**；旧qp_build包含setup/update，不可再相加。matrix_stack_reduce_csc覆盖最终stack、shift/free切片/zero-row扫描及CSC，仍可按真实回传热点继续细分；没有宣称已经单独测到每个NumPy调用。

`solver_calls=[]`结合phase没有solve入口，才能判断未进入求解器；phase里有solve但无solver_calls可能是求解异常。failure_location保留精确源码行，不能仅凭最终compute_budget_exceeded猜阶段。所有日志都只是记录数值状态，不改变候选接受规则。

回调的`input_age_ms=received_ros-input_stamp`包括上游处理和传输，不是纯回调队列时间；锁等待是实际获取RLock耗时，重入锁持有仅最外层计一次。嵌套回调的锁hold不独立计入，父tick记录完整外层事务。已有cycle.queue_delay_ms是跳过错过释放之后的残余延迟；同时报告missed_releases。真正TCP入队时间仍需运输层探针，不把本次测量冒充该值。

节点参数`~performance_trace`默认true；启动时false关闭细分phase/回调/计时锁，保留旧stage、执行slot修复及轻量求解结果记录，用于同版本开销对照。参数只启动读取，运行中rosparam set不会热切换。普通launch若clear_params=true会清手工预设值，**A/B应在隔离launch副本的refiner node内部显式加**`<param name="performance_trace" value="false"/>`，true对照也同位置显式指定；回传该launch diff和实际参数，不捏造不存在的launch参数。

日志走已有solve_details/submission_events topic；订阅队列/录包可能丢失，必须比较发布周期数、callback_timing和solve_details按session/epoch/release_sequence的缺口。日志输出本身在callback wall计时结束后，还会影响下次释放，应以整个节点A/B衡量。空探针成本见`artifacts/perception_v7_phase01/probe_cost.json`，不等于ROS端总开销。

## 本地验证结果

`artifacts/perception_v7_phase01/run_checks.py`运行candidate_refiner、static_free_space、candidate_publication、perception_v7、rolling_v6及新增phase01测试，结果79项、78通过、1跳过，无失败。跳过项是旧V7报告工具测试，当前Windows缺PyYAML；Ubuntu已有planenv须补跑，未以修改断言掩盖。全部Python源码语法解析通过。C++ detector的ROS依赖编译、真实回调时间与实际执行交接尚未在本机测试。

## Ubuntu执行步骤

### 1. 保存当前运行版本，准备隔离副本

使用新的工作副本应用更新包，不直接覆盖正在运行的目录。更新包`artifacts/perception_v7_phase01/phase01_update.zip`按项目相对路径组织，manifest包含文件SHA。备份此前版本及参数；部署前比较manifest和自己的本地改动，禁止覆盖额外用户修改。停止旧节点后在副本进行构建，不升级生产依赖。

```bash
cd ~/ego-planner-phase01   # 换成你的隔离副本实际目录
conda activate planenv
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
export PHASE1_RUN="$HOME/v7_phase01/build_01"
mkdir -p "$PHASE1_RUN"
catkin_make -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE="$planenv_python" 2>&1 | tee "$PHASE1_RUN/catkin_build.log"
source devel/setup.bash
PYTHONPATH="$PWD/src/dynamic_obstacle_sim/src:$PWD/src/dynamic_obstacle_sim/tests:$PYTHONPATH" \
  "$planenv_python" -m unittest test_phase01 test_candidate_refiner test_static_free_space test_candidate_publication test_perception_v7 test_rolling_v6 \
  > "$PHASE1_RUN/python_tests.log" 2>&1
```

必须确认命令退出码、build日志及tests无失败；上述直接unittest不会沿用本机run_checks对PyYAML缺失的跳过标记。

### 2. 固定原录包回归及采集

沿用本轮审查已经提供的独立master回放脚本（它不发送飞行命令）：

```bash
export BAG_DIR="$HOME/perception_v7_return" # 包含原始scene_0..3.bag
bash artifacts/perception_v7_performance_architecture_review/replay_ubuntu.sh \
  "$BAG_DIR" "$HOME/v7_phase01/replay_01" "$planenv_python"
"$planenv_python" src/dynamic_obstacle_sim/tools/analyze_phase01.py \
  --directory "$HOME/v7_phase01/replay_01/capture"
```

用新目录replay_02、replay_03重复三次。旧四个bag是一次连续录制，不算四次独立试验。不要回放旧地图/旧候选和新节点输出到同一topic。检查`capture/parameters.yaml`中performance_trace=true及frame=sim_world，检查phase01_metrics状态不是INCOMPLETE_TELEMETRY。该分析器统计全部目标后周期（含warmup），与旧正式10s预热报告分母不同；共同使用旧rolling_report做正式窗口指标，新phase表用于逐周期热点定位。

再在同副本用明确trace=false的隔离launch做三次对照，保持输入、可视化、硬件、线程和参数一致。比较整个cycle P95和CPU、RSS、日志丢失；目标额外P95/CPU开销≤1%，未达到则降低非关键回调日志频率或异步输出后重验，不能直接带着高计时开销进入阶段02。

### 3. 时间/交接专门验收

```bash
roslaunch dynamic_obstacle_sim candidate_handover_test.launch require_execution_permit:=true
```

只在隔离ROS环境执行；现有handover工具采集方式见`docs/perception_v7_execution_acceptance_20261208.md`第6节。不要据此解锁实机。本阶段需以下边界，记录实际注入/时刻和输出：

|输入|通过条件|
|---|---|
|94.244→94.236历史时间组合|无倒退发布；超前瞻显示execution_slot_backpressure，后续时钟推进能恢复|
|已发候选后revoke/目标变化|committed_start不退，不能绕过执行器的顺序约束|
|执行器重启/ROS时钟回退|新session/epoch，旧许可和旧曲线失效，新鲜输入到齐才恢复|
|source未来19ms、odom未来12ms|先等待，再原stamp消费；不持续污染trajectory_error|
|未来>20ms、旧odom、时钟暂停>200ms|拒绝/丢弃；旧有效消息不会被乱序覆盖；不改stamp|
|迟到candidate/过期许可/C2不一致|继续拒绝，不为单调时隙绕过最新状态与连续安全检查|
|多种子/无解/预算不足|phase包含失败路径和种子；没有solve时不得伪报0ms求解成功|

真实传感器时钟注入代理本轮没有新增；可先用新单测验证逻辑，再在隔离回放测试夹具中记录延迟/乱序，不在飞行master直接发布/clock。Windows单测不能替代真实ROS线程与仿真交接。

## 阶段01通过门槛

1. Ubuntu Release构建及上述测试全过，原静态/动态连续检查、逐轴限制、3s/0.1s协议保持。
2. 固定bag三次无已发布start倒退；取消、restart/reset、短暂未来/真正陈旧均满足边界。异常时期普通候选不强制生成，但必须无未验证授权。
3. 有可关联的session/epoch/release_sequence、每seed phase、QP维度/nnz、setup/update/solve记录及callback锁指标，失败不丢。对QP P95/P99样本给出具体主耗时phase与wall/CPU差；当前代码完成了测量通路，**实际主因需回传确认**。
4. trace on/off三次开销对照完成；统计所有目标后周期及missed releases。阶段01不以实现≤100ms为通过前提，也不宣称已达到阶段05目标。

## 回传文件

将每次运行目录完整保留并打包，不只发phase01_metrics摘要：

- 本次源码manifest、实际源码diff/commit、catkin_build.log、python_tests.log、Python/NumPy/SciPy/OSQP/ROS版本、CPU/内存及线程环境。
- 三次trace-on及三次trace-off的实际launch/参数与diff；原bag文件SHA及对应run ID。
- 每个run的完整capture/scene*.bag、record.log、launch.log、parameters.yaml、nodes/topics/node_connections、solve_details及submission_events原始记录。
- `phase01_metrics.json`、原`rolling_report.json`、`cycle_timing.csv`及`v7_report.json`；缺文件请附错误，不用空表冒充。
- handover记录、候选/许可/执行器status、取消和激活时间、时钟异常注入记录；有SITL执行时附position_cmd、实际状态、固件参数/ULog。
- 最慢20个QP周期的session/epoch/release_sequence、全部phase和seed、source/reference/state/previous/goal、map revision、prediction及solver_calls，保留零求解和失败样本。

回传后首先核对版本和遥测完整性，再按phase定位长尾，核对时隙及时间异常恢复，最后决定阶段02实施；不根据单次成功候选或悬停结果判定通过。

## 回退

更新清单与逐文件diff在`artifacts/perception_v7_phase01/`；已有文件原文保存在before子目录。只对清单文件比较后恢复，不执行git reset或覆盖其他改动。新增文件在停止节点后可移出副本，恢复配套import并重新Release构建。关闭performance_trace只关闭计时，**不是回退时隙修复**。若回退旧调度版本，已知起点倒退风险重新存在，只允许影子回归，不授权实际执行。
