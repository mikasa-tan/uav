# 候选接收与切换修复：2026-11-25

本补丁基于当前 `step6_candidate_recovery_20261120` 工程。完成候选发布前地图复核、预测恢复重试、当前/待开始轨迹切换及私有验收入口。没有将动态候选连接到 MAVROS；`execution_authorized` 继续为 false。

## 修改后的行为

- 候选保留原始开始时间，提前收到时等待，到时切换。没有有效当前轨迹时不输出零位置的 READY 指令。
- 严格候选模式拒绝迟到、过期、重复、乱序及格式无效的消息；正常定时回调最多允许 0.05 s 的激活延迟，超过就拒绝，不移动时间轴。这个值是本轮时序验收设置，不是跟踪安全界。
- 严格模式不在轨迹结束后无限期输出终点悬停。普通静态 EGO 入口默认仍接受有效区间内的轨迹，并保持原有终点保持行为。
- 普通地图版本更新触发一次最新地图连续静态复核。地图再次变化、重检失败、输入过期、源轨迹变化或总处理超预算仍拒绝。
- 预测恢复到新鲜有效后，解除“等待预测”导致的一秒退避，下一次调度重新检查全部输入。其他故障的退避不被错误清除。
- 旧请求的迟到回复不再清空当前有效源轨迹。预测/地图会话重置、输入失效及新目标撤销旧候选。
- 私有 `cancel_before_id` 使用 Int64，含义为“编号小于该值的候选全部撤销”。因此撤销通知和轨迹消息跨话题乱序时，旧候选也不会重新启用；等于该编号的新候选可以通过。

轨迹服务器只做结构、顺序和时序检查，不能单独给出动态安全授权。本轮最新地图复核针对待发布候选；已提交轨迹的持续环境复核、运动中连续衔接、坐标转换和跟踪仍属于下一阶段。`command_frame` 只是输出坐标标签，不执行坐标转换。

## 1. Ubuntu 更新与编译

将 `step6_candidate_handover_20261125.zip` 放入 Ubuntu 的 `~/Downloads`。在本地工作区仍为 `~/ego-planner` 的前提下执行；路径不同则替换为实际路径。先停止需要重启的旧规划节点，再更新。

```bash
conda activate planenv
cd ~/ego-planner
tar -czf "$HOME/step6_before_handover_$(date +%Y%m%d_%H%M%S).tgz" \
  src/planner/plan_manage src/dynamic_obstacle_sim
unzip -o ~/Downloads/step6_candidate_handover_20261125.zip -d "$PWD"
source /opt/ros/noetic/setup.bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
catkin_make -j2 -DCATKIN_ENABLE_TESTING=ON \
  -DPYTHON_EXECUTABLE="$(python -c 'import sys; print(sys.executable)')"
source devel/setup.bash
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
python -m unittest discover -s src/dynamic_obstacle_sim/tests -q
./devel/lib/ego_planner/test_trajectory_schedule
```

预期 Python 回归全部通过、C++ 调度检查全部通过。新增头文件、测试目标和节点脚本入口，需要重新编译。

## 2. 独立 ROS 时序验收（无需 Gazebo/PX4）

使用两个新终端，均激活 planenv、进入工作区并 source 环境。此测试会发布可控 `/clock`，必须使用独立的 11321 主节点，不能在正在运行的仿真主节点上启动。

终端 A：

```bash
conda activate planenv
cd ~/ego-planner
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11321
roslaunch dynamic_obstacle_sim candidate_handover_test.launch
```

终端 B：

```bash
conda activate planenv
cd ~/ego-planner
source /opt/ros/noetic/setup.bash
source devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11321
python src/dynamic_obstacle_sim/tools/check_candidate_handover.py \
  --output "$HOME/candidate_handover_check.json"
```

测试 launch 仅在 `ROS_MASTER_URI` 为上述 11321 地址（或 `http://localhost:11321`）时设置测试时钟并启动节点；在其他主节点上不执行这些操作。脚本检测到其他业务节点时也会拒绝发布测试时钟。测试输入为 `/candidate_handover_test/input`，输出为 `/candidate_handover_test/position_cmd`，没有飞控入口。

通过条件：JSON 的 `passed=true`，所有 cases 通过；记录实际收到的指令和调度事件。检查包含提前到达、等待期间保持旧轨迹、重复/乱序/迟到/过期消息、激活超时、撤销、时钟回退、非法控制点及编号范围。测试结束后关闭终端 A；重复测试需重启测试服务器，避免沿用编号状态。

## 3. 真实 Step6 候选的私有观察

另开正常仿真终端，使用原有 ROS 主节点（通常为 11311），不要沿用第 2 节的 11321。按原方式启动 `step6_truth.launch`，本轮继续悬停。可使用 `loop:=true` 观察多次预测回合恢复。

在同一正常主节点下，额外启动私有轨迹服务器：

```bash
roslaunch dynamic_obstacle_sim candidate_handover_shadow.launch
```

该入口仅适用于现有 `sim_world` 真值影子规划配置。它订阅实际候选及撤销通知，输出 `/ego_shadow/candidate_handover/position_cmd`，不会接到 `/planning/pos_cmd` 或 MAVROS。源轨迹节点和此观察节点一起重启；生产者重启会重置候选编号，接收端不会自动把编号回退当成新会话。

开始记录：

```bash
rosbag record -O "$HOME/step6_candidate_handover.bag" \
  /clock /ego_shadow/predictions /ego_shadow/prior_voxel_snapshot \
  /ego_shadow/dynamic_candidate_refiner/trajectory \
  /ego_shadow/dynamic_candidate_refiner/source_trajectory \
  /ego_shadow/dynamic_candidate_refiner/source_report \
  /ego_shadow/dynamic_candidate_refiner/report \
  /ego_shadow/dynamic_candidate_refiner/solve_details \
  /ego_shadow/dynamic_candidate_refiner/cancel_before_id \
  /ego_shadow/candidate_handover/traj_server/status \
  /ego_shadow/candidate_handover/position_cmd
```

再在一个已配置 planenv 的终端，执行现有检查器：

```bash
python src/dynamic_obstacle_sim/tools/check_step6_truth.py \
  --goal 2.0 0.0 --seconds 45 --output "$HOME/step6_candidate_handover_check.json"
```

检查结束后停止录包。需要回传：

1. `candidate_handover_check.json`：真实 ROS 服务器的可控时序测试。
2. `step6_candidate_handover_check.json`：实际源轨迹、候选和输入状态。
3. `step6_candidate_handover.bag`：实际私有指令与候选逐条对应检查。

## 4. 日志解释与验收边界

`solve_details.publication_check` 包含 `solve_map_revision`、`checked_map_revision`（发生复核时）、`final_map_revision`、`recheck_ms`、`submission_time` 和 `start_lead_s`。外层原有 map 字段保留求解所用快照，CandidateReport 的 map 字段指向最后成功检查的快照。

`processing_ms` 包含精修及发布前复核，`solver_processing_ms` 保留精修阶段耗时。时长使用单调墙钟；轨迹/预测/提交时刻使用 ROS 时钟。发布前总预算仍为原配置 budget，复核不是无限追加时间。

`map_changed_again_before_publication` 表示一次重检后又发生地图变化；`latest_map_recheck_failed:*` 表示最新地图中实际验证未通过；`publication_budget_exceeded` 表示包含复核的处理超时。这些拒绝继续保留。

私有服务器不输出指令并不等于飞机已安全停车。通过本轮验收，只能确认候选发布与时序接收逻辑，不证明实际无人机跟踪、运动中轨迹拼接或完整动态避障任务已完成。

## 5. 本地验证

Windows 上已进行 Python 回归、同一 C++ 调度头文件的编译运行、Python 3.8 语法及 launch XML 检查。完整 ROS C++ 节点编译、真实 ROS 回调/传输时序与 Gazebo 新一轮运行，需按上面的 Ubuntu 步骤验收。

已有速度约束测试原本使用默认 1.0 m/s 求解，却断言 0.5 m/s。本补丁仅将该测试显式配置为 0.5 m/s，与测试名称和实际节点配置一致，没有修改优化器速度约束或默认值。
