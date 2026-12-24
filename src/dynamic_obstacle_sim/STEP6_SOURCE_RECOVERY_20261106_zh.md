# Step6：当前会话对齐、观测自由通道与回合重规划

2026-11-10 解释器约定：使用用户现有的 `planenv`，依赖修复见 [planenv 说明](PLANENV_zh.md)。先激活该环境，再按需 source ROS/工作空间并设置说明中的包路径。

2026-11-10：几何检查工具已修订，使用倾斜标定方块、Gazebo 相机对照并去掉 SciPy 依赖。部署和报告解释优先参考 [几何检查修订说明](GEOMETRY_CHECK_FIX_20261110_zh.md)；其余步骤保持不变。

适用：已安装此前 Step6，Gazebo/PX4/MAVROS/state_camera_bridge 可正常运行。本更新仍是影子候选验证，不向飞控发送候选。

## 本次改动与证据

- 当前会话未知是否重启，因此不使用旧 bag 的 TF 作为当前标定。先运行 probe 生成当前候选，再用临时方块的三个可见表面检查深度几何。通过后，工具为当前 shadow 地图设置确认标志，无需重启地图。
- 影子 EGO 每次只响应一个请求，从实际里程计起点求解，不沿未执行的旧轨迹继续虚拟前进。原控制系统的 EGO 默认行为不变。
- 回合、seed、样本回退、地图会话或时钟变化会使旧请求失效。预测恢复有效后自动请求新 EGO；保持同一目标时每 2 秒更新。请求时间的纳秒值作为影子样条 traj_id 回传，旧回合迟到结果不能冒充新结果。
- 目标先裁到沿目标方向、整机尺寸下已观测自由的直线通道内，最长 3 m。检查整条实际 EGO 样条的连续静态包络；未知、占据和地图外都不能通过。
- 对通过几何检查的 EGO 曲线按 s=max(1,V/0.5,sqrt(A/0.8))×1.001 延长时间。空间曲线不变，速度变为 V/s，加速度变为 A/s²；独立复查上界。原始样条和合格源样条分别记录。
- 只有悬停速度≤0.10 m/s、源起点与里程计距离≤0.05 m、调整后的初速度与里程计差≤0.05 m/s 才接收。这个容差不是闭环 C² 接续证明；候选仍不可执行。

11 月 6 日 bag 的 60 张真实地图全部存在当前整机起点覆盖不足；首、中、末样本分别有 955、967、1055 个未知体素，周围没有占据体素。前方存在整机可容纳的自由体素，但不能把二者之间的未知区域直接当成通道。此前“998/1331”来自另一个候选窗口的起点，两组统计不矛盾。

## 1 安装增量包

把 `step6_source_recovery_20261106.zip` 放到 Ubuntu 的 `~/Downloads`。只停止旧的 Step6 / alignment_check 终端，保留 Gazebo、PX4、MAVROS、state_camera_bridge 和原控制桥。不要同时启动两个 shadow planner 或两个 map/world TF 发布者。

```bash
cd ~/ego-planner
tar -czf "$HOME/step6_before_source_update_$(date +%Y%m%d_%H%M%S).tgz" \
  src/dynamic_obstacle_sim \
  src/planner/plan_manage/src/ego_replan_fsm.cpp \
  src/planner/plan_manage/include/plan_manage/ego_replan_fsm.h
unzip -o ~/Downloads/step6_source_recovery_20261106.zip -d ~/ego-planner
source /opt/ros/noetic/setup.bash
catkin_make -j2
source devel/setup.bash
```

本次修改了 EGO 的 C++，必须编译后启动新的影子实例。没有改 ROS 消息定义。Python 检查和候选节点均使用现有 planenv。

## 2 重新取得当前会话 TF 候选

飞机静止时运行；此命令不发布 TF 或飞行命令。如果悬停波动导致采样不足，可用原面板正常降落后采样，再在同一定位会话正常起飞。

```bash
cd ~/ego-planner
source devel/setup.bash
python3 src/dynamic_obstacle_sim/tools/frame_alignment_probe.py
```

记下输出最后的 `Diagnostic TF config:` 完整 `.yaml` 路径。下面仅把示例文件名 `frame_alignment_XXXX.yaml` 替换为**刚刚生成**的文件。先不启动移动障碍，给几何检查和补扫留出条件：

```bash
roslaunch dynamic_obstacle_sim step6_session.launch \
  python_exec:="$(python -c 'import sys; print(sys.executable)')" \
  alignment_file:="$HOME/ego-planner/frame_alignment_XXXX.yaml" \
  start_generator:=false alignment_confirmed:=false
```

若之前的生成器仍单独运行，先在它自己的终端 Ctrl+C。关闭节点不保证删除其 Gazebo 模型，应在 Gazebo 中确认旧障碍是否还存在；补扫时不要让它运动。原飞控和控制桥继续运行。

## 3 用独立深度几何确认对齐

用原控制面板保持已有约 1.2 m 稳定悬停。在另一个已 source 的终端运行：

```bash
cd ~/ego-planner
source devel/setup.bash
python src/dynamic_obstacle_sim/tools/check_step6_geometry.py \
  --spawn-target --output "$HOME/step6_geometry_check.json"
```

工具在机体前方 2 m、左侧 0.7 m、下方 0.55 m 放一个边长 0.6 m 的静态悬浮标定方块，使用唯一模型名，结束后只删除自己创建的方块。不移动飞机。

它比较当前 TF 变换后的 Gazebo base_link 与 MAVROS 位姿，并对同时间戳深度图/相机位姿进行三维射线与方块求交。检验使用光轴深度，不把欧氏距离当作深度。要求至少 20 帧、三个面各至少 100 个内点；每个面至少 95% 的预期像素误差≤0.08 m，缺失深度也算失败；机体位置最大差≤0.05 m、旋转最大差≤2°。

这些是本阶段影子实验的工程检查阈值，不是统计标定的误差上界，也不能保证相机全视场/运动中的精度。方块被货架遮挡、出视野或缺少一个可见面时会拒绝，不会放宽门槛。

成功输出 `passed: true` / `shadow_geometry_checks_passed`，并自动设置：

```text
/ego_shadow/dynamic_candidate_refiner/alignment_confirmed = true
/ego_shadow/dynamic_candidate_refiner/alignment_map_id = 当前地图ID
```

失败时回传 JSON 和终端错误，不要手动设 true。重启 shadow 建图、Gazebo/PX4 或重置定位之后重新检查。地图会话变化会使旧确认失效；不把保存的 YAML 当成永久标定。

## 4 补齐实际观测覆盖

若起点仍有未知，先按 [剩余未知体素诊断](FREE_SPACE_DIAGNOSTICS_20261110_zh.md) 区分机体包围球内的缺口与立方体角落，不仅凭未知总数反复补扫。

保持本次 shadow 地图节点运行，先执行只读检查：

```bash
python src/dynamic_obstacle_sim/tools/check_step6_free_space.py \
  --goal 2.0 0.0 1.2
```

- `start_body_not_observed_free`：查看 `start_body_cells`。未知数量不为零，需要补扫；占据数量不为零，需要核对实际碰撞体和残影。不能减小机体半径或把未知体素改为自由来取得通过。
- `no_observed_free_channel_at_least_50cm`：起点可容纳整机，但沿目标方向没有至少 0.5 m 的连续已观测通道。补扫、换一个已经看到的目标方向，或稍后增加绕拐角的路径搜索。
- `OBSERVED_CHANNEL_READY`：输出当前可用 `observed_subgoal`。这是实际目标方向上的局部子目标，不表示整条到最终目标的路线已经覆盖。

**补扫需要改变观测视角。** 在没有运动障碍时，沿你原来已经验证可正常执行的静态路线，用原面板/控制流程从侧面和前后观察起点周围约 0.5 m 的体积，以及拟用通道，最后回到稳定悬停点。不要在补扫中重启 shadow 地图，也不要把 shadow 子目标发给飞控。只在原地等待或只重复同一方向深度，无法补齐机后和近处盲区；仅原地转向也不保证足够。未知区域没有实际观测之前，程序不能生成声称已验证的轨迹。

标定方块删除后也可能暂留占据残影，需要实际深度重新观察并清除。反复执行上述只读检查，以覆盖结果为准。当前 bag 并不足以指定一条新的、已证明可执行的补扫飞行路线。

## 5 启动往返障碍，私有目标只发一次

保持第 2 步终端运行，在新终端启动原场景（已保留你当前 x=3 m 的配置和 8 s 往返行为）：

```bash
roslaunch proposal_a_gazebo_env dynamic_obstacles.launch \
  scenario:=crossing duration:=8.0 loop:=true start_delay:=3.0
```

确认预测 `ready/true` 后，将目标发给影子协调器：

```bash
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'map'}, poses: [{pose: {position: {x: 2.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"
```

程序后续自动更新，不需要每 8 秒手动重发。回合切换时短暂预测预热/拒绝是正常的；预热完成且地图/里程计有效后会发新请求。无自由通道时只报告阻塞，不能保证每个回合都产生可行轨迹。

分别观察：

```bash
rostopic echo /ego_shadow/dynamic_candidate_refiner/source_report
rostopic echo /ego_shadow/dynamic_candidate_refiner/report
```

源报告应出现 `requested_from_measured_odometry` → `SOURCE_READY`，并有速度上界≤0.5、加速度上界≤0.8、`static_verified=true`。候选报告再检查动态和静态同时为 True。`waiting_for_new_measured_start_source` 表示等待下一条实际起点源，避免拿悬停时已经虚拟前移的旧曲线继续精修。

话题：原始 EGO `/ego_shadow/bspline`；限速及静态检查后的源 `/ego_shadow/dynamic_candidate_refiner/source_trajectory`；动态候选 `/ego_shadow/dynamic_candidate_refiner/trajectory`。这些均不接飞控。影子样条 ID 是请求时间纳秒值，数值大属于预期。

## 6 回传一次完整验收

先开始录包，再发送一次私有目标；50 秒覆盖至少五次 8 秒回合变化。相机原图只需在几何失败时另录，避免本轮包过大。

```bash
rosparam dump "$HOME/step6_source_params.yaml" /ego_shadow
rosbag record --duration=50 -o "$HOME/step6_source_check" \
  /clock /ego_bridge/odom /ego_bridge/camera_pose /mavros/state \
  /dynamic_obstacles /dynamic_obstacles/map /ego_shadow/predictions \
  /ego_shadow/waypoints /ego_shadow/planner_waypoints /ego_shadow/bspline \
  /ego_shadow/voxel_snapshot \
  /ego_shadow/dynamic_candidate_refiner/source_report \
  /ego_shadow/dynamic_candidate_refiner/source_trajectory \
  /ego_shadow/dynamic_candidate_refiner/report \
  /ego_shadow/dynamic_candidate_refiner/trajectory \
  /gazebo/model_states /tf /tf_static /rosout
```

回传几何 JSON、自由空间检查输出、参数 YAML 和 bag。检查实际起点是否贴合悬停位置；每次回合新请求和匹配样条是否出现；源曲线限速及整机静态检查是否成立；动态候选是否双 True。

## 本轮边界

这里生成真实 EGO 的局部源曲线并验证影子候选，尚未实现未知空间探索、拐角绕路搜索、候选与正在执行轨迹的严格接续、失败制动或候选执行替换。候选通过只能证明当时地图快照和 CV 名义预测下的指定区间；不能据此宣称已实现闭环动态避障。Windows 已运行数值/消息回调测试；Ubuntu catkin 编译和真实 ROS/Gazebo 在线结果仍待本次部署验收。
