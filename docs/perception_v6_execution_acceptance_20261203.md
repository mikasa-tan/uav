# V6 滚动动态规划：实施、执行与验收

日期：2026-12-03。依据 `docs/perception_v5_return_review_20261202.md` 中 2026-12-03 确认的实施要求。

**交付状态：本仓库实现与离线回归已完成；Ubuntu 的完整 catkin 编译、录包回放、100 ms 整机负载和 PX4 SITL 闭环仍须按下文运行。PX4 固件源码不在当前工作区，因此没有修改或验证飞控内部的逐轴控制限制。不能把本次交付称为整机动态飞行已经验收通过。**

## 1. 具体改动

### 1.1 固定求解输入与提交复核

涉及：`dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py`，`src/dynamic_obstacle_sim/{collision_monitor,prediction_geometry}.py`。

- 每轮读取并复制一份预测；求解期间的预测更新只写入最新缓存。普通预测、源轨迹更新不再增加撤销版本。
- 撤销用于目标代次、地图/预测会话、时钟复位、明确无效输入或当前执行短段出现风险。
- 相同时间戳、相同场景序号的重复内容被忽略；相同标识下矛盾内容拒绝。同时间戳的新场景可以进入缓存。
- 提交比较同一绝对时间上的旧/新长方体序列，不按“更新了几版”直接决定。检查旧输入与最新输入年龄、观测时间、对象集合、风险状态、地图身份与实际变化。
- 当前阈值：预测年龄 <=0.20 s；新旧预测时间差 <=0.10 s；全窗口框变化上界 B <=0.10 m；原净空 C 扣除 B 和最新实测状态传播的位置差 E 后，必须仍 >0.02 m。对象新增/消失、状态改变或不满足阈值，留待下一轮使用新快照求解。
- 提交前复核最新实测 p/v/a：与候选开始状态的差分别不得超过 0.05 m、0.10 m/s、0.20 m/s²。报告中保留 C/B/E、输入版本、撤销和拒绝的直接原因。
- 最新地图发生变化时重新做完整静态验证；构图在规划锁之外完成后交换完整地图。占据内容及几何不变时复用膨胀与前缀和，但更新场景/风险/时间元数据。
- V5 建图可能比预测定时发布先完成一帧。只在相同会话、格式一致、最新预测仍携带地图的**全部当前活动风险 ID**时允许这类序号差；旧的 resolved 列表不能代替当前风险。预测新鲜性与几何校验继续执行。

### 1.2 固定用户目标、3 s 滚动窗口与运动起点

涉及：`shadow_source.py`、新增 `rolling_reference.py`、`candidate_refiner.py`、EGO 的 `ego_replan_fsm.cpp`。

- `/ego_shadow/waypoints` 始终保存用户最终目标。EGO 静态轨迹提供参考方向；按当前实测位置在参考上寻找进度，而不是沿旧源轨迹的绝对时钟硬截取。
- 使用固定 3 s、0.1 s 节点间隔的三次 B 样条模板。窗口终点可以偏离源参考，解除窗口终端的固定位置/零速度/零加速度约束。
- 仅当参考到达用户最终目标且目标处于本轮范围时，才固定终端到真实目标并制动到零。到达目标附近后允许 `GOAL_HOLD`；正常途中轨迹仍检查无内部停顿。
- 以测得的位置、速度和经过时间检查/低通的速度差分加速度初始化；无法可靠估计时，优先采用仍有效的上一段加速度。运动中既无估计也无旧指令时拒绝，不擅自置零。
- 相邻周期用旧曲线在未来切换时刻的 p/v/a，且必须与实测传播状态一致，才保持 C2 连续。偏差超限不靠限幅制造假连续。
- 影子模式不假定上一候选已执行，始终从实测状态初始化。执行模式才采用经过实测一致性检查的旧指令边界。
- 上一解按绝对时刻平移后作热启动。参考请求与动态求解分开；静态参考可缓存，偏离参考超过约 0.3 m 或参考受阻时请求从实测状态重新生成。
- 对齐到 0.1 s 的下一轮直接平移上一解的控制点，保留重叠部分的精确几何，避免重新拟合尾部扰动整条绕行曲线。源请求不再把距离最终目标 25 cm 判成已经到达；近点判断收紧到 1 cm。
- EGO 静态参考空间范围从 6 m 调到 4 m，避免源曲线超出 5.5 m 局部地图再被 Python 拒绝；这不是将用户目标改为 4 m 处。动态候选时间范围仍为 3 s。

### 1.3 单轴限制、优化和计时

涉及：`candidate_refiner.py`、`static_free_space.py`、`shadow_source.py`、`planner.yaml`、执行器及桥接。

- 统一 `|vx|,|vy|,|vz| <=1 m/s`，`|ax|,|ay|,|az| <=1 m/s²`。加速度单位是 m/s²。
- 例如 `(0.8,0.8,0.8)` 合速度大于 1，但各轴合法，不再被球形速度约束拒绝。源重定时、固定起点、QP、独立曲线复核及执行链按相同口径检查；数值判定容差 1e-5。
- QP 和连续复核检查导数控制点包络；用于距离随时间变化的 Lipschitz 上界仍使用欧氏范数，这是距离数学界，不是速度限幅。
- 走廊改为二分扩展，缓存样条基础矩阵；线性匀速/线性长大风险框只在模型斜率真正变化处增加区间，不将每个 0.1 s 采样点机械切成新 QP 段。
- 整个参考控制包络位于同一自由长方体时只构建一个公共走廊，否则保留分段走廊。先用逐轴速度/加速度可达界排除必然不可行的分离平面。
- 消去固定的首端控制点及真正到达目标时的末端控制点；以参考的位移作为变量，并加入加速度平滑代价，改善 0.1 s 节点下的数值条件。仅对仍可调整的不等式留 1e-4 的数值余量；固定边界保持原始逐轴上限。
- OSQP 在矩阵稀疏结构相同的情况下更新数值并热启动。QP 装配保留有界规模的稠密工作数组再转 CSC；没有宣称已完成所有装配的纯稀疏迁移。若目标主机仍超时，以新计时定位后继续优化。
- 限时或达到迭代次数的结果不直接当成成功：只有原始单位下的全部约束残差 <=1e-5，并通过独立连续静态/动态、边界及逐轴复核才可采用。`solver_status` 和 `solver_converged` 保留是否充分收敛，不能把限时可行解称为已证明最优。基线净空太小、无法留下提交余量时继续进入优化。
- 固定起点风险、逐轴边界、输入有效性先检查。不同绕行种子只在剩余预算允许时尝试；找不到候选不等于证明全局无解。
- 在线求解预算 75 ms，单次 OSQP 至多 20 ms 且受剩余预算限制；为备用处理和提交留出时间。提交总预算 90 ms，规划触发周期 100 ms。错过候选开始时刻或超预算直接拒绝。
- 继续记录走廊、QP 建立、OSQP、静态验证、动态验证、提交复核，并新增全周期、排队、地图准备、备用处理、primary_reason。只设定预算不代表已经达到性能指标。

### 1.4 逐时刻长方体与射线清理

涉及：`PredictedObstacle.msg`、`ObstaclePredictionArray.msg`、`visual_tracking.py`、`prediction_ros.py`、`collision_monitor.py`、`plan_env/src/{grid_map,raycast}.cpp`。

- 发布预测格式 `prediction_version=2`：31 个时间点，0～3 s、间隔 0.1 s，每个时刻都有独立的完整长方体尺寸 `sizes[]`。`size` 仅表示当前框，`size_rate` 表示尺寸增长率。地图分离版本仍为 5，不要混淆两个版本号。
- 失联风险以最后观测位置为中心，近期框只包含已经过去的时间及当前预测时刻对应的可达范围，远期框逐渐扩大。不会把未来 3 s 的最大框提前套到现在，也不会超时删除真实不确定风险。
- 实际曲线从未来约 0.1 s 开始，因此其末端比消息的“现在+3 s”略晚。V2 明确用相同 CV/尺寸增长模型补偿最多 0.4 s 的执行起点延迟；原预测时间、真实观测时间不修改，补偿量记录为 `latency_extension_s`。这不是凭空获得了新观测。
- QP、连续碰撞复核、提交变化界与 RViz 预测框使用同一时变尺寸；仍不使用障碍半径 0.91 m 的球。
- 射线在重复体素处只跳过重复写入，仍继续遍历；视觉输入不再因端点落入重复格而跳过整条射线。真实表面端点仍受保护。
- DDA 使用连续射线方向，正确处理零方向、负坐标及终点边界，防止越过目标格而无法结束。
- 当前动态端点不写静态背景，确认运动仍撤销自己的历史贡献；自由射线按真实采集帧清理暂存表面证据。膨胀从剩余占据重新构建。C++ 和导出地图的虚拟天花板现在使用相同占据/膨胀语义。
- EGO 静态最终检查覆盖全曲线，不再只看前 2/3；Python 连续包络复核继续保留。

### 1.5 执行链与备用处理

新增消息位于 `ego_planner/msg/CandidateExecutionPermit.msg`，避免动态包与规划包产生循环依赖。

`候选 B 样条 + 匹配许可 → traj_server（100 Hz）→ /ego_dynamic/position_cmd → offboard_bridge（50 Hz）→ /mavros/setpoint_raw/local`。

- 许可绑定候选 ID、目标代次、原始起止时间、输入版本，正常只覆盖开始后的 0.1 s。当前曲线与待切换曲线分开，不能收到未来新 ID 就丢掉当前指令。
- 执行器要求曲线和许可一致才激活，检查逐轴导数和切换 C2；桥接检查有限值、逐轴速度/加速度和许可。传递位置、速度及加速度前馈，保持 MAVROS ROS 侧坐标约定。
- 新许可及曲线均已到达，但 100 Hz 执行器的新指令尚未到达 50 Hz 桥接时，最多等待切换后 30 ms；等待期间不输出过期指令，仍无新指令则退出动态跟随。
- 普通新规划失败不会撤销当前尚有效的 0.1 s。剩余时间允许时，先重新验证旧曲线续段，记为 `FALLBACK_REUSE`；再尝试从当前边界出发的受限、完整检查过的制动曲线，记为 `FALLBACK_BRAKE`。备用制动是失败处置，不算正常到目标的规划成功。
- 独立短段监视检查已授权片段是否仍安全。输入完全失效、备用段不通过或到期无新许可时停止授权。桥接停止失效的动态指令流，交给已配置的 PX4 Offboard-loss 行为；不会把“锁定当前位置”冒充验证过的制动。
- 新增 `dynamic_candidate_sitl.launch` 和完整仿真入口 `dynamic_candidate_sitl_full.launch`。后者只启动一个控制桥和候选执行器，源 EGO 输出不直接驱动飞控。无自动解锁/切换模式。
- 新增 `visual_acceptance_room.world`，只有地板和四面墙，无 `<state>`、保存的无人机或动态箱体。原 `11_room_only.world` 保留；相关仿真入口改用新文件。

**PX4 内部限制尚未完成。** 本仓库的参考链已按单轴限制；PX4 水平合速度参数不等于单轴盒约束，也不能据此保证实测无超调。须取得实际 PX4 版本和位置控制器源码，核查/修改控制器后构建 SITL，并回传 ULog。参考组合前馈及失去 Offboard 输入的行为参照官方说明，实际仍以安装固件为准：<https://docs.px4.io/main/en/flight_modes/offboard>。

## 2. 同步、构建与组件测试

同步本轮改动时必须包含 `src/dynamic_obstacle_sim`、`src/planner/plan_env`、`src/planner/plan_manage`、`src/planner/bspline_opt`、`src/ego_px4_static_bridge`、`src/proposal_a_gazebo_env` 和新文档。保留 Ubuntu 上尚未同步的个人修改。消息发生变化，必须停止旧节点、重新编译并重开会话。

本轮增量包为 `perception_v6_update_20261203.zip`，包含 65 个代码/配置/文档文件和 `v6_change_manifest.json`；适用于已有 V5 工作区，不是完整项目。将压缩包放到 Ubuntu 的 `~/Downloads/`，检查本地差异并保存个人修改后解压：

```bash
cd ~/ego-planner
unzip -l ~/Downloads/perception_v6_update_20261203.zip
unzip -o ~/Downloads/perception_v6_update_20261203.zip
```

解压不会删除旧文件或启动节点。不要把 Windows 下的 `devel`、`build` 或测试 `.exe` 复制成 Ubuntu 的运行产物。

每个 Ubuntu 终端：

```bash
cd ~/ego-planner
conda activate planenv
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
export RUN_DIR="$HOME/perception_v6_acceptance/shadow_01"
mkdir -p "$RUN_DIR"
```

构建及测试：

```bash
[ -e src/CMakeLists.txt ] || catkin_init_workspace src
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh build "$RUN_DIR"
source devel/setup.bash
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
```

通过要求：`catkin_build.log` 无编译失败；`imports.log` 有 `PERCEPTION_V6_MESSAGES: OK`；Python/桥接测试成功；对象占据、检测、调度器、射线测试通过。缺 DISPLAY 的 GUI 检查可单独标为 skipped；ROS 导入/消息序列化检查不得因没编译而忽略。

自动输出代码/消息/launch/world/SDF 哈希清单及主机、Python、OSQP、ROS/MAVROS、能定位到的 PX4 版本。编译失败就保留日志，不能继续运行旧二进制。

## 3. 先做影子在线验收

关闭旧仿真/规划会话。终端 A：

```bash
roscore
```

终端 B（已准备环境，先录包）：

```bash
rosparam set /use_sim_time true
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh capture "$RUN_DIR" 240
```

终端 C：

```bash
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$planenv_python" visual_input:=true loop:=true duration:=10.0 \
  gui:=true rviz:=true 2>&1 | tee "$RUN_DIR/launch.log"
```

按已有面板流程起飞到约 1.2 m 并稳定。终端 D 发送影子最终目标：

```bash
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'sim_world'}, poses: [{pose: {position: {x: 3.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"
```

影子模式 `execution_authorized=false` 正常，没有 `/ego_dynamic/position_cmd` 也是正常。它证明求解与发布，不证明无人机已执行避障。观察静态、待判定、膨胀地图和当前/未来风险框；LIVE observed 点云是相机瞬时观测，动态物体本身仍应出现在其中。

## 4. 原 V5 bag 回归

使用独立 master 和全新地图/跟踪会话。不要同时启动真实仿真或原录包中的预测/地图发布者。旧 bag 保留为输入，新输出写入另一个目录。

```bash
# 新终端，先完成环境准备
export ROS_MASTER_URI=http://127.0.0.1:11322
roscore -p 11322
```

其他回放终端也设置同一个 `ROS_MASTER_URI`，分别执行：

```bash
roslaunch dynamic_obstacle_sim perception_replay.launch python_exec:="$planenv_python"
```

```bash
export REPLAY_DIR="$HOME/perception_v6_acceptance/v5_replay_01"
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh capture "$REPLAY_DIR" 240
```

```bash
export V5_BAGS="$HOME/perception_v5_acceptance"
rosbag play --clock --rate 1.0 "$V5_BAGS"/scene_*.bag \
  --topics /ego_truth/depth /ego_truth/camera_pose /ego_truth/odom /ego_truth/status /ego_shadow/waypoints
```

这里只重放传感器、定位、几何状态及目标。不得播放旧 `/ego_shadow/depth_scene`、预测、地图、源或候选来覆盖新节点。

重点核对原 152/277/403 附近的旧残留、连续可见自由区域、贴墙与双物体。录包位置固定，不能用此步骤证明采用新规划之后的闭环运动。

## 5. 候选执行器许可测试（独立 master）

```bash
export ROS_MASTER_URI=http://127.0.0.1:11321
roscore -p 11321
```

两个其他终端同样设置 master，分别执行：

```bash
roslaunch dynamic_obstacle_sim candidate_handover_test.launch require_execution_permit:=true
```

```bash
"$planenv_python" src/dynamic_obstacle_sim/tools/check_candidate_handover.py   --permits --output "$RUN_DIR/candidate_handover_check.json"
```

应 `passed=true`：无许可不激活、旧 ID 继续到切换点、许可到期停止、撤销不复活、C2 跳变和轴超限拒绝。工具只允许上述隔离 master，不向 MAVROS 发指令。

## 6. MAVROS / PX4 SITL 闭环入口

完成影子与执行器测试后，关闭它们，回到默认 master。**本节是待验证的 SITL 执行流程，不是实机飞行说明。PX4 内部逐轴限制仍需补齐，先采集实际固件资料。**

在全新的 `RUN_DIR` 中启动采集，再启动完整候选仿真：

```bash
unset ROS_MASTER_URI
export RUN_DIR="$HOME/perception_v6_acceptance/sitl_01"
mkdir -p "$RUN_DIR"
# 可将 shadow_01 中本次相同版本的 build/test/versions/source_manifest 日志复制到这里。
# 终端 B：
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh capture "$RUN_DIR" 360
# 终端 C：
roslaunch dynamic_obstacle_sim dynamic_candidate_sitl_full.launch \
  python_exec:="$planenv_python" gui:=true rviz:=true \
  2>&1 | tee "$RUN_DIR/launch.log"
```

该入口依赖 Ubuntu 已有的 `px4/launch/mavros_posix_sitl_D435i.launch`；本仓库不能替代用户的 PX4 安装。不要同时启动 `static_avoidance.launch`、旧控制桥或旧 traj_server。

读取实际固件和参数，工具只读取，不修改飞控：

```bash
"$planenv_python" src/dynamic_obstacle_sim/tools/collect_runtime_context.py --out "$RUN_DIR"
# rospack 找不到实际源码时，明确指定：
# "$planenv_python" src/dynamic_obstacle_sim/tools/collect_runtime_context.py --out "$RUN_DIR" --px4-dir "$HOME/PX4-Autopilot"
rostopic info /mavros/setpoint_raw/local | tee "$RUN_DIR/setpoint_publishers.txt"
```

必须只有 `/ego_offboard_bridge` 一个指令发布者。先确认此固件的 Offboard-loss 处置及控制参数；不要把水平合量参数全部设为 1 来模拟单轴约束。

操作员选择起飞目标、再手动切换模式和解锁：

```bash
rosservice call /ego_offboard_bridge/takeoff "{}"
# 保持指令流至少 2 秒，再执行：
rosservice call /mavros/set_mode "{base_mode: 0, custom_mode: 'OFFBOARD'}"
rosservice call /mavros/cmd/arming "{value: true}"
```

稳定悬停后先做已有的几何验证，它会创建并移除自己唯一命名的校准方块，并只在成功时绑定当前地图 ID：

```bash
"$planenv_python" src/dynamic_obstacle_sim/tools/check_step6_geometry.py   --spawn-target --output "$RUN_DIR/geometry_check.json"
```

应 `passed=true`；校准方块移除后确认其区域已重新被自由射线清除。不要手工设 `alignment_confirmed=true` 跳过校准。随后启用跟随，并发送 **map** 系目标：

```bash
rosservice call /ego_offboard_bridge/follow "{data: true}"
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'map'}, poses: [{pose: {position: {x: 3.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"
```

几何校验或输入检查失败时回传原因。跟随因许可/跟踪等故障退出后，先查看原因并稳定飞机，再显式启用跟随；不要通过连续重启节点掩盖故障。新目标会使旧目标候选失效，场景重复测试在到达并稳定后重新开始。

至少分别采集正面横穿、往返穿越、贴墙、双物体、暂停再动、目标附近穿越；每场景单独目录。保留 PX4 此次运行的 ULog，并标明对应场景。

## 7. 查看结果与 100 ms 验收

采集脚本自动生成分层回放和滚动规划报表：

```bash
"$planenv_python" - "$RUN_DIR" <<'PY'
import json,sys
from pathlib import Path
p=Path(sys.argv[1])
for name in ('visual_check.json','rolling_report.json','replay_report.json'):
    data=json.loads((p/name).read_text())
    print(name)
    print(json.dumps(data.get('summary',data),ensure_ascii=False,indent=2))
PY
```

| 检查对象 | 必须看到的证据 |
|---|---|
| 静态源 | `SOURCE_READY`，无全段碰撞/边界的错误放行 |
| 预测 | V2、31 点、每对象 31 个尺寸；失联近期与远期尺寸不同 |
| 提交 | 持续预测更新时仍能发布；小变化通过，大变化/过期/风险缺失拒绝，原因明确 |
| 真正动态避障 | `baseline_status=NOMINAL_CONFLICT` 且 `status=DYNAMIC_CANDIDATE` 成功发布；仅 UNCHANGED 不算 |
| 运动与目标 | 正常途中 `moving_without_internal_stop=true`；只有真实目标附近 GOAL_HOLD 或失败备用制动可停止；最终实测到达目标 |
| 执行 | 有真实 executor/MAVROS 样本、无许可外输出、曲线切换 p/v/a 误差 <=1e-4、逐轴参考峰值 <=1+1e-5 |
| 清理与保墙 | 指定旧残留 ROI 在连续自由证据后消失，独立墙面 ROI 保持；不能只看 cleaned_voxels 计数 |
| 固件 | PX4 源码/版本、内部限幅和 ULog 单独核查；参考命令合规不代替实测与内部控制合规 |

正式性能测试每主要场景至少 10 分钟、至少三次独立重复。建议每次采集 620 秒，明确排除前 10 秒预热，保留全部原始行：

```bash
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh capture "$RUN_DIR" 620
"$planenv_python" src/dynamic_obstacle_sim/tools/analyze_rolling_planner.py   --directory "$RUN_DIR" --warmup 10 --expect-feasible
```

`--expect-feasible` 只用于已经确认正常可行的测试场景；它不是让无解场景自动通过。故障注入不加该选项，另行检查限时拒绝与备用处理。

验收口径沿用 V5 修订方案：触发间隔 p99 为 95～105 ms；新计划提交 p99 <=90 ms、最大 <=100 ms；正式可行场景零超时、有效短段比例 >=99%，真实冲突有重新优化成功。统计新规划、UNCHANGED、FALLBACK_REUSE、FALLBACK_BRAKE、REJECTED；续用不能冒充新解。`PASS_THIS_RUN` 仅是一轮记录的计时条件，不代表所有场景、清理、固件或飞行全部通过。

`cycle_timing.csv` 保留每周期和各阶段数据；`tracking_and_commands.csv` 的实测加速度是速度差分诊断，可能有噪声，最终以时间对齐的估计和 ULog 分析。ROS 时间/墙钟差用于识别慢速仿真；正式测试保持完整感知、地图、RViz、录包和 SITL 负载，记录 Gazebo 实时因子。

## 8. ROI、截图与回传清单

在每个 `RUN_DIR` 内提供 `regions.json`。坐标须来自对应 map/sim_world 实际场景，时间相对本次第一张有效地图；不要复制一个未经观察的范围。格式示例（示意值，必须改成实际区域）：

```json
{"regions":[
  {"name":"old_object_region","min":[1.9,-0.2,0.3],"max":[2.0,0.0,0.5],"expect":"free","from_s":20,"to_s":40,"max_occupied_fraction":0.01,"max_unknown_fraction":0.05},
  {"name":"independent_wall","min":[4.8,-0.2,0.8],"max":[4.9,0.2,1.4],"expect":"occupied","from_s":20,"to_s":40,"min_occupied_fraction":0.9}
]}
```

补好 ROI 后重算，不必重新录包：

```bash
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh analyze "$RUN_DIR"
```

保存 `static_map.png`（静态、待判定及膨胀分层可辨）和 `dynamic_boxes.png`（当前 ID、近期/远期风险框），另保存实际避障至目标的视频。不要只提供 LIVE observed 点云截图。

打包：

```bash
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh pack "$RUN_DIR"
```

工具即使材料缺失也保留 `review_bundle.zip`，同时返回非零退出码并在 `return_manifest.json` 列出缺项。每份文件和每个完整 bag 都有 SHA-256；bag 留在 ZIP 外，须一同回传。未完成的 `.active` 也会列出。

必回传：

1. `review_bundle.zip`：构建/导入/Python/桥接/C++ 日志、版本/源码清单、参数/节点/话题、visual_check、replay_report、review_frames.npz、frame_index、rolling_report。
2. `cycle_timing.csv`、`submission_events.jsonl`、`tracking_and_commands.csv`、`activation_events.csv`、`switch_continuity.csv`，通常已包含在 ZIP。
3. 本次全部 `scene_*.bag` 分片与清单；不要只传选出的成功片段。
4. `regions.json`、两张分层截图、场景说明及目标到达的视频/轨迹证据。
5. SITL 另附 `geometry_check.json`、`candidate_handover_check.json`、`px4_runtime_context.json`、`px4_controller_source/`、对应 `.ulg` 和实际机型/SDF/固件目录说明。ULog/视频保留在 ZIP 外单独回传。

收到后分别给出感知/清理、静态源、动态优化、提交、性能、执行与固件七项结论；任何单项通过都不替代整体验收。

## 9. 本次已完成的本地验证与边界

本地证据目录：`artifacts/perception_v6_implementation_20261203/`。

| 验证 | 本次结果 |
|---|---|
| Python 回归 | 268 项运行，267 项通过，1 项无 DISPLAY 的 GUI 检查跳过，0 失败；包括真实桥接回调的消息替身测试 |
| 连续滚动绕障 | 同一个障碍场景连续 73 次更新，保持 C2 衔接、绕过障碍，进入真实目标附近的 GOAL_HOLD；每轮曲线终端仍固定到真实目标，不是中间停车点 |
| 该合成用例耗时 | 本机求解 p50 30.44 ms、p95 46.14 ms、p99 47.51 ms、最大 48.65 ms，在线配置预算 75 ms；记录于 `offline_rollout_latest.json` / `offline_rollout.log` |
| C++ 调度器 | 47 个检查通过，含许可、时间、撤销与 ID 顺序 |
| C++ 射线 | 实际 RayCaster 及两个批量入口：零方向、负坐标、终点边界、共享格之后继续遍历，通过 |
| C++ 占据 / 检测 | 对象贡献重叠、保墙、往返清理、膨胀，以及检测像素归属用例通过 |
| 真实失败帧 | 原 152、277、403 帧中，两处旧残留探针现在均被自由射线访问；第 3492 帧也作对照，详见 `recorded_ray_regression.json` |
| 静态检查 | 两个验收 Bash 脚本语法通过；Python 3.8 语法、launch XML、新 world 解析通过 |

合成滚动用例假定实测状态精确跟随上一指令，使用固定障碍框；不包含相机、ROS 排队、最新预测提交复核、跟踪误差或 PX4。上述毫秒数不能用作 100 ms 整机达标结论。真实帧检查证明自由射线路径恢复，不等于已完成连续 333 帧的新 ROS 融合回放和全部墙面场景验收。

当前 Windows 环境没有运行 Ubuntu 的 catkin/ROS/Gazebo/PX4。第 2～8 节是完成部署与闭环验收所需的步骤；尤其应核查地图融合负载、提交通过比例、运动中加速度估计、连续切换及 Offboard-loss。PX4 源码和 ULog 回传前，飞控内部逐轴约束继续标记为未完成。
