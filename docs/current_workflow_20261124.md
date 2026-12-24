# ego-planner 当前工作流程与数据流说明

> 后续更新（2026-11-27）：最新预测提交复核及无先验地图入口已实施；先验开关和对照入口已移除。当前运行命令、参数与验证边界以 [第一步实施记录](D:/ego-planner/docs/step1_depth_20261127.md) 为准。下文保留 11 月 24 日历史流程。

核查日期：2026 年 11 月 24 日。范围：当前 D:/ego-planner 源码与启动配置。

目前项目包含两条并行链路：一条通过 MAVROS 驱动 PX4 起飞、保持和跟随原 EGO 轨迹；另一条使用 Gazebo 真值位姿、深度地图和带噪声障碍观测，计算并检查动态避障候选。后者仍为影子规划：实际计算，但候选未交给飞控执行，execution_authorized 始终为 false。

最新的组合入口是 [step6_truth.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/step6_truth.launch)。旧版基于 MAVROS/world 标定的入口仍保留。本文按当前组合入口说明，并在末尾区分旧流程。逐个代码文件的职责见 [代码文件索引](D:/ego-planner/docs/code_file_index_20261124.md)。

## 1 文件夹各自承担什么工作

| 位置 | 内容与用途 |
| --- | --- |
| [src/planner](D:/ego-planner/src/planner) | 原 EGO 核心：状态机、局部地图、A*、B 样条优化、轨迹求值与可视化。 |
| [src/ego_px4_static_bridge](D:/ego-planner/src/ego_px4_static_bridge) | MAVROS 状态/深度适配、原 EGO 与 PX4 的控制桥、操作面板、静态避障启动入口。 |
| [src/proposal_a_gazebo_env](D:/ego-planner/src/proposal_a_gazebo_env) | 房间 world、PX4/Gazebo 启动封装、早期障碍场景与独立控制工具。 |
| [src/dynamic_obstacle_sim](D:/ego-planner/src/dynamic_obstacle_sim) | 障碍生成、坐标转换、CV 预测、真值输入、静态先验、源轨迹管理、候选优化、检查和记录工具。 |
| [src/uav_simulator](D:/ego-planner/src/uav_simulator) | 原仓库自带的 SO3 仿真、点云地图与工具包。当前 PX4 主流程不使用其 SO3 仿真，但仍使用其中的 quadrotor_msgs 消息包。 |
| [build](D:/ego-planner/build) | Catkin/CMake 编译缓存与中间文件；不是算法源码。 |
| [devel](D:/ego-planner/devel) | 编译生成的节点、动态库、消息接口、环境脚本。运行时通过 setup.bash 加入搜索路径。 |
| [artifacts](D:/ego-planner/artifacts) | 历次检查结果、分析脚本、运行依赖、回归数据、图片和更新记录；不是默认 launch 的算法入口。 |
| [docs](D:/ego-planner/docs) | 项目梳理、维护清单和本说明。 |
| [pictures](D:/ego-planner/pictures) | 原 README 的展示图片和动画。 |
| [dynamic_obstacle_bags](D:/ego-planner/dynamic_obstacle_bags) | 录包目录；是否写入由实际 rosbag 命令决定。 |
| 根目录 frame_alignment_*.json / *.yaml | 历次坐标标定结果；仅显式加载对应 YAML 时生效，不会自动成为最新标定。 |
| 根目录 step6_*.zip | 历次向 Ubuntu 分发的更新包；启动程序读取解压后的 src，不直接执行压缩包。 |
| 根目录 README.md | 主要介绍上游原版 EGO 演示，不能代替当前 PX4/Step6 的运行说明。 |
| .git、.vscode、.venv-dynamic-candidate | 版本记录、编辑器配置、历史 Python 环境目录；均不等于当前 planenv 运行环境。 |

源文件、生成文件、实验结果和分发备份用途不同。这里的“未被当前入口启动”不等于“可以直接删除”；本轮没有删除或移动任何项目文件。

## 2 一次启动实际拉起哪些程序

运行入口：

```bash
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$(python -c 'import sys; print(sys.executable)')" \
  loop:=true duration:=8.0
```

启动关系如下。文件名均可在后面的索引中定位。

```text
step6_truth.launch
├─ ego_px4_static_bridge/static_avoidance.launch
│  ├─ proposal_a_gazebo_env/px4_room_fixed.launch
│  │  └─ 外部 PX4/mavros_posix_sitl_D435i.launch
│  │     └─ Gazebo + PX4 SITL + MAVROS + D435i
│  ├─ sensors.launch → state_camera_bridge.py
│  ├─ planner.launch → ego_planner_node + traj_server
│  ├─ control.launch → offboard_bridge.py
│  └─ mission_panel.py
├─ step6_truth_session.launch
│  ├─ gazebo_truth_bridge.py
│  ├─ world → sim_world 恒等静态 TF
│  ├─ dynamic_obstacle_generator.py
│  ├─ obstacle_frame_bridge.launch → obstacle_frame_bridge.py
│  └─ ego_static_candidate_shadow.launch
│     ├─ static_prior_map.py
│     ├─ ego_planner_node，位于 /ego_shadow/planner
│     └─ candidate_refinement.launch
│        ├─ obstacle_cv_predictor.py
│        └─ dynamic_candidate_refiner.py
└─ RViz，加载 truth_shadow.rviz
```

这里启动了两个 EGO 实例：

- 原 EGO 使用 MAVROS 定位和 map 坐标，输出 /planning/bspline；原控制桥可以在明确启用跟随后执行它。
- 影子 EGO 使用 Gazebo 真值和 sim_world 坐标，输出 /ego_shadow/bspline；它接收私有目标，只生成候选来源，不连接 traj_server 或飞控。

[iris_fusion_truth.sdf](D:/ego-planner/src/dynamic_obstacle_sim/models/iris_fusion_truth.sdf) 把本地 iris2_imu_bias_check 机体、外部 D435i 模型和 libego_truth_state.so 组合起来。Gazebo 插件随模型加载，不是另一个需要手动 rosrun 的节点。

PX4、MAVROS、Gazebo、D435i 模型以及 PX4 中的自定义 launch 属于外部依赖。本仓库并不包含它们的完整实现。仅复制本项目文件到另一台电脑，还需要配置这些依赖。

## 3 总体数据流

```mermaid
flowchart TD
  G["Gazebo 房间、飞机、深度相机"] --> P["真值插件：同刻机体与相机位姿"]
  P --> T["真值桥：按图像时刻插值"]
  G --> D["深度图与相机内参"]
  D --> T
  T --> E["影子 EGO：深度建图与静态规划"]
  E --> R["原始 VoxelMap"]
  G --> A["静态几何核查"]
  R --> M["有限静态先验地图"]
  A --> M
  O["障碍生成器：运动模型与噪声"] --> G
  O --> F["坐标桥：world 到 sim_world"]
  F --> V["CV 预测：未来 5 秒"]
  U["私有目标 /ego_shadow/waypoints"] --> S["源管理：测量起点与自由子目标"]
  T --> S
  M --> S
  V --> S
  S --> E
  E --> B["原始 EGO B 样条"]
  B --> Q["源校验、时间缩放与候选精修"]
  M --> Q
  V --> Q
  Q --> C["独立静态与动态检查"]
  C --> Z["候选、报告、RViz、检查 JSON"]

  G --> X["PX4 与 MAVROS 定位"]
  X --> H["原状态桥、原 EGO 与控制桥"]
  H --> G
```

上图的候选输出止于检查与展示。当前没有从“候选”到“控制桥”的连接。

## 4 从仿真输入到地图

### 4.1 真值位姿与深度如何对齐

[Gazebo 真值插件](D:/ego-planner/src/dynamic_obstacle_sim/src/gazebo_truth_state_plugin.cpp) 在物理更新结束事件 WorldUpdateEnd 中，约以 100 Hz 读取机体世界位姿、世界速度及深度传感器位姿，发布 /ego_truth/state。消息包含 session_id，区分仿真会话或时间重置。

[gazebo_truth_bridge.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/gazebo_truth_bridge.py) 同时接收：

- /ego_truth/state：有时间戳的机体和相机状态；
- /camera/depth/image_raw：深度图；
- /camera/depth/camera_info：相机内参。

[truth_input.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/truth_input.py) 保存位姿缓冲，在深度图时间戳的前后两帧间插值：位置线性插值，姿态使用四元数球面插值。默认前后采样间隔不超过 0.025 s。它还将 Gazebo 相机的坐标约定转换成光学坐标，并检查固定相机安装关系。

检查包含：指定 link 名称、sim_world 坐标、有限数值、相机安装误差、640×480 图像、16UC1/32FC1 编码、内参匹配、时效和会话一致性。随后发布：

- /ego_truth/odom：机体在 sim_world 中的位置、姿态和世界速度；
- /ego_truth/camera_pose：图像采集时刻的光学相机位姿；
- /ego_truth/depth：同一张原始深度图，不是重新合成的深度；
- /ego_truth/status：是否就绪、原因、会话、匹配帧数等 JSON。

深度图本身的 header 仍表示相机光学坐标，配对的 camera_pose 表示该光学坐标在规划坐标中的位姿。不会把深度像素直接当成世界坐标。

### 4.2 EGO 如何把深度图变成体素地图

[grid_map.cpp](D:/ego-planner/src/planner/plan_env/src/grid_map.cpp) 同步深度和相机位姿，依据内参投影：

```text
相机点 = [(u-cx)·depth/fx, (v-cy)·depth/fy, depth]
规划坐标点 = 相机旋转 × 相机点 + 相机位置
```

[raycast.cpp](D:/ego-planner/src/planner/plan_env/src/raycast.cpp) 遍历相机到深度命中点之间的体素。grid_map 更新命中/穿越证据及占据概率，维护局部地图，并生成膨胀地图供原 EGO 避障使用。

当前基础配置：体素分辨率 0.1 m，地图尺寸 24×20×4 m，原 EGO 障碍膨胀参数 0.5 m。具体值来自 [planner.yaml](D:/ego-planner/src/ego_px4_static_bridge/config/planner.yaml)。

影子入口额外启用 VoxelMap 快照。它不是 RViz 占据点云，而是含自由、占据和未知状态的完整局部体素数据：

- 0：在发布者证据规则下判为自由；
- 100：占据或禁止；
- -1：未知或不确定。

[voxel_snapshot_policy.h](D:/ego-planner/src/planner/plan_env/include/plan_env/voxel_snapshot_policy.h) 定义深度有效性及三类体素的导出规则。无效深度不能凭空生成自由证据；近期命中和虚拟天花板按禁止区域处理。

真值入口快照间隔为 0.2 s；其他影子入口默认 0.5 s。header.stamp 保留最近完成融合所用的采集时间，generated_at 才是快照生成时间。反复发布旧数据不会让它变“新”。

### 4.3 为什么还需要有限静态先验

相机只看到一部分空间，机身附近或后方可能仍是未知，导致整机包络无法通过严格静态检查。当前真值入口因此启用了 [static_prior_map.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/static_prior_map.py)。

它通过 Gazebo 服务和 gz model --info 读取正在运行的静态模型碰撞几何，并与模型清单、模型/链接位姿交叉核对。[static_prior.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_prior.py) 将已验证的静态 box 保守栅格化。

当前 [static_prior.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/static_prior.yaml) 规定的补充区域为世界坐标：

```text
x ∈ [-1.0, 4.0]
y ∈ [-2.5, 2.5]
z ∈ [ 0.15, 2.3]
几何额外余量 = 0.05 m
```

融合规则：

1. 区域内且没有先验静态障碍、没有原始深度占据的体素，允许给出先验自由证据。
2. 区域内的原始深度占据与先验占据取并集。
3. 该派生地图的区域外保持未知，包括原始深度中已知自由的区域。
4. 不覆盖 EGO 内部原始地图，不清除动态障碍在深度地图中的占据或残留。

输出 /ego_shadow/prior_voxel_snapshot，map_id 附带静态几何、变换和区域参数的指纹。候选与源校验使用该地图；原始 C++ EGO 仍使用自己的深度地图，并没有直接订阅这个先验话题。

11 月 20 日版本将每 30 秒的完整几何复核放到后台线程，正常复核期间继续供图；清单和位姿仍持续核对。上次成功核查超过 45 秒、场景变化或输入失效时拒绝使用旧几何。当前实现只支持所检查的静态刚性 box 场景。

## 5 动态障碍如何产生和预测

### 5.1 障碍运动和观测

[dynamic_obstacle_generator.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/dynamic_obstacle_generator.py) 的 MotionSpec.state() 实现 crossing、head_on、constant_velocity、constant_acceleration、sharp_turn。节点读取 YAML，生成 Gazebo 方块，按设定模型驱动物体，并同时发布：

- /dynamic_obstacles/ground_truth：解析运动真值，用于对照和记录；
- /dynamic_obstacles：位置、速度加入可复现噪声的观测，用于后续预测；运动标签设为 unknown、发布加速度设为零，避免直接暴露设定运动模型。

当前真值入口实际加载 [truth_crossing.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/truth_crossing.yaml)：起点 (2,-2,0.8)，速度 (0,0.5,0) m/s，方块尺寸 0.6×0.6×1.6 m，碰撞近似半径 0.91 m。launch 默认 duration=8 s、loop=true，因此一程到 (2,2,0.8)，再用 8 s 返回，完整往返 16 s；初始等待 3 s。

loop=true 时，每个 episode 是一程。返程按原运动曲线的时间反演取位置，速度取反、加速度保持对应值。匀加速和急转弯也沿原轨迹返回；端点瞬时掉头，没有额外模拟平滑转向。loop=false 时结束后固定在终点，真值速度/加速度归零并继续发布；带噪声观测仍会波动。

当前物体更新 100 Hz，观测发布 20 Hz。episode、seed、sample_index 用于区分回合、复现噪声与检测重置。重启由 /dynamic_obstacles/restart 服务触发。

这里的“观测”是仿真生成器添加噪声得到的状态，不是由 D435i 图像经过检测、聚类、跟踪得到的障碍物识别结果。

### 5.2 坐标桥与 CV 预测

[obstacle_frame_bridge.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/obstacle_frame_bridge.py) 将 world 障碍观测转换到规划坐标。位置应用旋转和平移；速度和加速度只旋转；协方差按 RΣRᵀ 旋转，并检查时间、顺序和固定变换。真值模式定义 sim_world 与 Gazebo world 重合，输出 /dynamic_obstacles/sim_world。旧流程输出 /dynamic_obstacles/map。

[obstacle_cv_predictor.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/obstacle_cv_predictor.py) 是 ROS 包装；[cv_predictor.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/cv_predictor.py) 是预测算法：

1. 按障碍 ID 保留最近 0.5 s 历史。
2. 至少 3 个样本、时间跨度至少 0.1 s 才进入可用状态。
3. 对观测速度取平均，将历史位置先传播到最新观测时刻再平均。
4. 从最新观测时刻继续传播到查询时刻及未来偏移：
   p(t)=p_filtered+v_filtered·(t-t_observation)。
5. 输出 /ego_shadow/predictions；当前入口预测未来 5 s，间隔 0.1 s，约 20 Hz 发布。

预测器不读取 ground_truth 或运动模式标签；转弯、加速和返程仍按当前观测的匀速模型外推。冷启动、过期、回合切换或时间回退会产生无效/预热状态，下游不能把它当作“没有障碍物”。

当前是名义匀速预测，并未把协方差传播为概率安全管，也不能保证真实障碍之后一直符合预测。

## 6 私有目标如何成为 EGO 源轨迹

### 6.1 用户目标与局部子目标不是同一个量

用户把目标发到 /ego_shadow/waypoints，类型 nav_msgs/Path。当前节点只使用 poses[0] 的位置作为目标，不把整个 Path 当作已经求好的飞行轨迹。

真值模式要求 header.frame_id='sim_world'；此前使用 map 的命令适用于旧入口，不能原样用于当前真值入口。建议使用检查脚本发送目标，因为它会从当前真值里取得悬停高度，避免把 map 中的 z=1.2 当成 sim_world 的同一个高度。

[dynamic_candidate_refiner.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py) 先核对当前里程计、预测、地图、真值输入和速度。源规划目前要求悬停速度不超过 0.10 m/s。

[shadow_source.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/shadow_source.py) 的 observed_goal()：

- 先检查整机在当前位置是否有自由空间证据。
- 尝试向原目标取最长 3 m 的已知自由直线段。
- 若受阻，用二分缩短并留出退让距离。
- 若连 0.5 m 的直线子目标都没有，detour_goal() 在收缩后的自由网格中进行有限六邻接 A* 搜索，寻找有进展且可从当前位置直达的绕行子目标。
- 搜索受 12000 次展开和约 0.08 s 预算限制，可能失败；不会穿过未知区强行生成目标。

得到子目标后发布 /ego_shadow/planner_waypoints。原始目标保存在源管理器中；原始目标、局部子目标、最终候选终点可能三者不同。

真值模式输入有效时约每 0.5 s 请求一条新源；旧 MAVROS 影子模式约每 2 s。请求时间戳的纳秒数作为对应源轨迹编号，防止把上一个目标或回合的返回误当成当前结果。

### 6.2 C++ EGO 在收到子目标后执行什么

[ego_planner_node.cpp](D:/ego-planner/src/planner/plan_manage/src/ego_planner_node.cpp) 创建 EGOReplanFSM。

[ego_replan_fsm.cpp](D:/ego-planner/src/planner/plan_manage/src/ego_replan_fsm.cpp) 读取当前里程计，把子目标交给规划管理器。影子模式设置 shadow_single_plan=true，每个请求尝试一次，之后回到等待目标；不会把未执行轨迹当成飞机已经飞到的位置继续向前推算。

[planner_manager.cpp](D:/ego-planner/src/planner/plan_manage/src/planner_manager.cpp) 的主要步骤：

1. 用起点状态、目标和边界条件生成多项式参考。
2. 采样并通过 parameterizeToBspline 得到三次 B 样条初始控制点。
3. 检查初始曲线与膨胀静态地图的冲突。
4. [dyn_a_star.cpp](D:/ego-planner/src/planner/path_searching/src/dyn_a_star.cpp) 在空间栅格中寻找绕过占据区域的引导路径。
5. [bspline_optimizer.cpp](D:/ego-planner/src/planner/bspline_opt/src/bspline_optimizer.cpp) 用 L-BFGS 优化平滑性、碰撞与动力学代价。
6. [uniform_bspline.cpp](D:/ego-planner/src/planner/bspline_opt/src/uniform_bspline.cpp) 检查速度/加速度；必要时重新分配时间并精修。
7. 发布 /ego_shadow/bspline。

文件名 dyn_a_star 中的 dyn 不表示它预测了移动障碍；此处查询的是空间占据地图。原 EGO 可以避开当下深度里看到的障碍占据，但没有使用后面 CV 预测的“未来障碍位置”。

### 6.3 原始 EGO 源还要经过什么处理

prepare_source() 对实际 EGO 返回的整条曲线独立检查：

- 与当前请求匹配且原始源不超过 1 s；
- 起点与实测位置误差不超过 0.05 m；
- 全曲线在所选静态地图中可通过；
- 当前机体处于悬停条件；
- 时间缩放后的初始速度仍与实测速度相符。

它保持曲线几何不变，拉长节点时间，使导数界满足限制；新开始时刻设为 now+0.30 s。真值模式源轨迹预留余量，限速 0.4 m/s、限加速度 0.6 m/s²；候选可使用 0.5 m/s 和 0.8 m/s²。

校验后的源发布到 /ego_shadow/dynamic_candidate_refiner/source_trajectory，SOURCE_READY 报告记录实际轨迹编号、地图版本和缩放比例。回合、地图会话、目标或时钟变化会作废旧源并重新请求。

## 7 动态候选具体怎样生成

核心算法在 [candidate_refiner.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/candidate_refiner.py)。

### 7.1 截取可检查的时间窗口

候选开始时刻取源开始时刻与 now+0.15 s 中较晚者，结束时刻受源末尾、预测末尾及 4 s 候选时长共同限制。少于 0.5 s 的窗口拒绝。

crop() 通过 Boehm 插入节点精确截取 B 样条；粗源曲线细分到至少 12 个有效区间，最多 64 个控制点。细分增加优化自由度，但本身不改变源曲线形状。

### 7.2 源窗口已经通过时直接保留

先独立检查源窗口的静态空间、动态净间隙及运动学界。如果全部通过，返回 UNCHANGED_CANDIDATE：候选和源窗口重合。这个状态说明当前窗口可通过检查，不代表优化器成功修改了一条冲突轨迹。

### 7.3 有冲突时优化控制点

优化保持时间节点和窗口固定，以三维控制点坐标为变量，由 OSQP 解二次规划：

- 目标：尽量接近源轨迹，并减小控制点偏移的二阶差分。
- 位移：每个坐标的变化不超过 2 m；这不是整体欧氏距离严格不超过 2 m。
- 起点：保持位置、速度、加速度连续。
- 速度/加速度：通过导数控制点约束满足 0.5 m/s、0.8 m/s²。
- 静态：每段 Bezier 控制点必须位于已验证的自由走廊。
- 动态：曲线相对障碍 CV 轨迹的 Bezier 凸包必须与障碍分离。

它最多尝试参考、左右、上下五种分离方向种子，不是穷举所有可行路线。每次 OSQP 求解时间上限约 0.04 s，总算法预算 0.15 s；超时或没有通过独立验证就拒绝。

11 月 20 日加入的 local_stop 只在 gazebo_truth + manage_shadow_source 模式启用：冲突求解时允许终点在约束内调整，终端速度和加速度为零。旧模式仍固定源窗口两端的状态。原窗口本来通过时仍返回原窗口，不强制改成停车轨迹。

因此当前精修候选的终点可能提前停止或偏离原源终点，不能直接拼接原轨迹后半段，也没有保证这个局部终点就是用户最终目标。

### 7.4 求解成功还不等于发布成功

[static_free_space.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_free_space.py) 对体素自由空间按机体半径 0.4 m 加静态余量 0.1 m 作保守收缩。未知、占据和地图外都不可通过。它用 Bezier 凸包及递归细分检查整段曲线，而不是只检查几个离散点。

[collision_monitor.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/collision_monitor.py) 按同一绝对时间计算机器人样条与预测障碍的距离，并结合导数界和自适应细分检查采样间隙；无法证明整窗口通过时不会当作安全。

动态距离门槛含机器人半径、障碍半径和 0.1 m 余量。当前障碍半径 0.91 m 时，基础中心距离门槛为 1.41 m；QP 分离约束还加 0.04 m 数值余量，最终仍做独立验证。

ROS 节点在发布前再次检查：源是否被替换、地图是否更新/过期、预测是否仍有效、候选开始时刻是否已经错过。条件改变就撤销本次候选。

输出状态：

| 状态 | 含义 |
| --- | --- |
| UNCHANGED_CANDIDATE | 原源窗口通过，不需要改形。 |
| DYNAMIC_CANDIDATE | 修改后的候选通过独立检查；local_stop 模式可能改变局部终点。 |
| REJECTED | 当前无可发布候选，reason 给出具体失败原因。 |

所有状态都不授予飞行执行权限。当前动态结论只针对本次 CV 预测，不是对预测误差或真实闭环飞行的保证。

## 8 主要 ROS 话题如何连接

下表针对 step6_truth.launch 的默认配置。ROS 话题传输结构化消息；核心算法内部通过普通函数和内存数据结构调用，不会为每个函数再开一个节点。

| 话题 | 消息类型 | 发布者 → 消费者 | 数据作用 |
| --- | --- | --- | --- |
| /clock | rosgraph_msgs/Clock | Gazebo → ROS 节点 | 统一仿真时间。 |
| /camera/depth/image_raw | sensor_msgs/Image | D435i 插件 → 两个状态桥 | 深度像素。 |
| /camera/depth/camera_info | sensor_msgs/CameraInfo | D435i 插件 → 真值桥/内参工具 | 投影内参及尺寸。 |
| /ego_truth/state | dynamic_obstacle_sim/GazeboTruthState | 真值插件 → 真值桥 | 同时刻机体、传感器位姿与会话。 |
| /ego_truth/odom | nav_msgs/Odometry | 真值桥 → 影子 EGO、源管理器、检查器 | 真实仿真机体状态。 |
| /ego_truth/camera_pose | geometry_msgs/PoseStamped | 真值桥 → 影子 GridMap | 图像时刻的光学相机位姿。 |
| /ego_truth/depth | sensor_msgs/Image | 真值桥 → 影子 GridMap | 与相机位姿配对的深度。 |
| /ego_truth/status | std_msgs/String JSON | 真值桥 → 先验、候选、检查器 | 输入可用性与会话门槛。 |
| /gazebo/set_model_state | gazebo_msgs/ModelState | 障碍生成器 → Gazebo | 驱动障碍物位姿。 |
| /dynamic_obstacles/ground_truth | dynamic_obstacle_sim/DynamicObstacleArray | 生成器 → 日志/分析 | 障碍真值；不进入 CV。 |
| /dynamic_obstacles | 同上 | 生成器 → 坐标桥 | 带噪声 world 观测。 |
| /dynamic_obstacles/sim_world | 同上 | 坐标桥 → CV、先验、检查器 | 统一规划坐标后的障碍观测。 |
| /ego_shadow/predictions | dynamic_obstacle_sim/ObstaclePredictionArray | CV 节点 → 候选节点 | 预测中心、速度、时间与有效性。 |
| /ego_shadow/voxel_snapshot | plan_env/VoxelMap | 影子 GridMap → 静态先验 | 原始深度证据网格。 |
| /ego_shadow/prior_voxel_snapshot | plan_env/VoxelMap | 先验节点 → 源管理与精修 | 有限静态先验融合网格。 |
| /ego_shadow/static_prior/status | std_msgs/String JSON | 先验节点 → 检查器 | 地图证据、复核进度和有效性。 |
| /ego_shadow/waypoints | nav_msgs/Path | 用户/检查器 → 源管理器 | 原始请求目标。 |
| /ego_shadow/planner_waypoints | nav_msgs/Path | 源管理器 → 影子 EGO | 当前可达局部子目标和请求时间。 |
| /ego_shadow/bspline | ego_planner/Bspline | 影子 EGO → 源管理器 | 实际 C++ 算出的原始源曲线。 |
| /ego_shadow/dynamic_candidate_refiner/source_trajectory | ego_planner/Bspline | 源管理器 → 记录/分析 | 校验及时间缩放后的源曲线。 |
| /ego_shadow/dynamic_candidate_refiner/trajectory | ego_planner/Bspline | 精修器 → 记录/分析 | 通过检查的候选。 |
| /ego_shadow/dynamic_candidate_refiner/source_report | std_msgs/String JSON | 源管理器 → 检查器 | 请求、子目标、SOURCE_READY 或失败原因。 |
| /ego_shadow/dynamic_candidate_refiner/report | dynamic_obstacle_sim/CandidateReport | 精修器 → 检查器 | 状态、双检查、间隙、编号、地图版本、耗时。 |
| /ego_shadow/dynamic_candidate_refiner/solve_details | std_msgs/String JSON | 精修器 → 检查器/rosbag | 精确曲线、预测、参数、QP 状态及残差。 |
| /ego_shadow/dynamic_candidate_refiner/markers | visualization_msgs/MarkerArray | 精修器 → RViz/检查器 | 实时源、候选、目标和状态文字。 |
| /ego_shadow/dynamic_candidate_refiner/last_verified_markers | visualization_msgs/MarkerArray | 精修器 → RViz | 最近一次通过结果，属于历史显示。 |
| /ego_shadow/occupancy、occupancy_inflate、unknown | sensor_msgs/PointCloud2 | 影子 GridMap → RViz | 地图可视化，不替代完整自由证据。 |

主要消息定义分别见 [动态消息目录](D:/ego-planner/src/dynamic_obstacle_sim/msg)、[Bspline.msg](D:/ego-planner/src/planner/plan_manage/msg/Bspline.msg)、[VoxelMap.msg](D:/ego-planner/src/planner/plan_env/msg/VoxelMap.msg)。

Bspline 保存阶数、节点、控制点、开始时刻和轨迹编号，表示一条随时间变化的连续曲线；Path 在这里承载请求目标；PointCloud2 主要用于地图展示。三者不可互换。

## 9 原来的实际控制链路

原控制链路仍由 static_avoidance.launch 启动：

```text
MAVROS pose + velocity_local
  → state_camera_bridge.py → /ego_bridge/odom
深度图 + 插值相机位姿
  → /ego_bridge/depth、/ego_bridge/camera_pose
面板 / RViz 目标
  → /move_base_simple/goal
  → state_camera_bridge.py → /waypoint_generator/waypoints
  → 原 ego_planner_node → /planning/bspline
  → traj_server.cpp → /planning/pos_cmd
  → offboard_bridge.py → /mavros/setpoint_raw/local
  → MAVROS → PX4 → Gazebo 飞机运动
```

[state_camera_bridge.py](D:/ego-planner/src/ego_px4_static_bridge/scripts/state_camera_bridge.py) 同步 MAVROS 位置和世界速度，按图像时刻插值位姿并组合相机外参。该链路使用 map 坐标；它与 sim_world 真值链路分开。

[traj_server.cpp](D:/ego-planner/src/planner/plan_manage/src/traj_server.cpp) 约以 100 Hz 对原 EGO B 样条求位置、速度、加速度和航向，发布 PositionCommand。

[offboard_bridge.py](D:/ego-planner/src/ego_px4_static_bridge/scripts/offboard_bridge.py) 约以 50 Hz 发布 MAVROS PositionTarget。它提供 takeoff、hold、follow 等服务，检查状态、里程计/深度/指令时效、跟踪偏差和命令速度。ENU/NED 的 MAVROS 适配由相应插件处理，不应在候选路径上随意交换坐标轴。

[mission_panel.py](D:/ego-planner/src/ego_px4_static_bridge/scripts/mission_panel.py) 组织起飞、保持、目标、坐标路线、返回和降落等操作，检查 OFFBOARD、解锁和控制发布者。真值影子实验中，当前用途是起飞并稳定悬停；它没有把私有候选接管成执行轨迹。

现有 offboard_bridge 只订阅 /planning/bspline 和 /planning/pos_cmd，不订阅 /ego_shadow/dynamic_candidate_refiner/trajectory。缺少的后续工作包括候选接管、sim_world 到控制坐标适配、运动中连续接续、过期处理、再规划/停车策略和实际跟踪验证。

## 10 如何运行当前完整流程

以下为 Ubuntu ROS Noetic 环境中的命令，工作空间假设位于 ~/ego-planner；不是在当前 Windows PowerShell 中直接执行。使用已有 planenv 和已配置的 PX4/Gazebo 环境。

### 10.1 环境与编译

```bash
conda activate planenv
cd ~/ego-planner
source /opt/ros/noetic/setup.bash

planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"

catkin_make -j2 -DPYTHON_EXECUTABLE="$(python -c 'import sys; print(sys.executable)')"
source devel/setup.bash
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
```

新真值插件和自定义消息需要编译成功后再启动。若首次从 Windows 源码副本恢复到 Ubuntu，且缺少工作空间 src/CMakeLists.txt，应先在工作空间执行 catkin_init_workspace src，再编译。已有正常 Catkin 工作空间不需要重复初始化。

Python 科学计算依赖由 [requirements-candidate.txt](D:/ego-planner/src/dynamic_obstacle_sim/requirements-candidate.txt) 说明；ROS 相关 Python 包来自已加载的 ROS/工作空间环境。

### 10.2 启动并悬停

```bash
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$(python -c 'import sys; print(sys.executable)')" \
  loop:=true duration:=8.0
```

这个入口已经包含 static_avoidance 和影子 session，不需要再分别启动它们。用原面板起飞并保持约 1.2 m；该面板高度属于 MAVROS/map，影子目标高度由真值里程计读取。

### 10.3 发送目标并记录检查结果

在另一个已加载同样环境的终端：

```bash
python src/dynamic_obstacle_sim/tools/check_step6_truth.py \
  --goal 2.0 0.0 --seconds 60 \
  --output "$HOME/step6_workflow_check.json"
```

[check_step6_truth.py](D:/ego-planner/src/dynamic_obstacle_sim/tools/check_step6_truth.py) 会等待真值输入、先验地图和稳定悬停，重启一次障碍回合，然后向 /ego_shadow/waypoints 发送 sim_world 目标。z 使用当前真值高度。

它收集真实 EGO 源编号、源状态、候选报告、显示曲线、QP 细节和先验状态，写成指定 JSON。--seconds 是墙钟时长；仿真慢于实时，60 秒检查不一定跨过相同数量的仿真回合。工具结束后，规划节点只要仍运行并保留目标，就会继续请求源。

### 10.4 如何判读结果

| 检查结果 | 实际证明了什么 |
| --- | --- |
| STEP6_SHADOW_PASSED | 存在匹配真实源的 DYNAMIC_CANDIDATE，静态/动态双通过，原始净间隙为负、候选净间隙为正；获得本轮名义预测下的避让证据。 |
| DUAL_CHECK_PASSED_NO_AVOIDANCE_WITNESS | 有双通过候选，但没有满足“原先冲突、修改后通过”的证据。 |
| NO_VERIFIED_CANDIDATE | 本轮没有合格候选，结合 source_reports、reports、solve_details 看原因。 |
| CHECK_STOPPED / INPUT_INVALID_AT_END | 检查未完成或结束时输入不再满足条件；查看 JSON 原因。 |

RViz 橙色为本次完整源，青色为通过的候选，粉色目标为原始请求。UNCHANGED 时青色可能与橙色窗口重合；REJECTED 时没有当前青色候选。last_verified_markers 是历史结果，不能当作当前成功。

源编号变化才是重新规划的直接证据。因为飞机未执行候选，测量起点没有前进，新曲线外形相似并不表示节点没有工作。

### 10.5 精确复盘还要记录什么

solve_details 和检查 JSON 保存曲线、预测与地图版本，但不包含全部体素数组。需要精确复盘静态检查时，在检查前录制：

```bash
rosbag record --duration=80 -O "$HOME/step6_workflow.bag" \
  /clock /ego_truth/status /ego_truth/odom \
  /ego_shadow/prior_voxel_snapshot /ego_shadow/static_prior/status \
  /ego_shadow/predictions \
  /ego_shadow/dynamic_candidate_refiner/source_trajectory \
  /ego_shadow/dynamic_candidate_refiner/trajectory \
  /ego_shadow/dynamic_candidate_refiner/report \
  /ego_shadow/dynamic_candidate_refiner/solve_details
```

原始障碍 CSV 由 obstacle_logger.py 另行记录；plot_trajectories.py 读取这些 CSV 画真值/观测与误差图。这套 CSV 不包含地图和候选求解状态，不能独自重放整个规划过程。

## 11 旧入口与辅助文件怎样理解

| 入口/文件 | 当前定位 |
| --- | --- |
| [static_avoidance.launch](D:/ego-planner/src/ego_px4_static_bridge/launch/static_avoidance.launch) | 单独运行原 MAVROS/map 静态避障与控制；也被新组合入口包含。 |
| [step6_session.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/step6_session.launch) | 旧 MAVROS/map 影子流程；要求显式 alignment_file，必要时配合当前地图几何确认。 |
| [ego_static_candidate_shadow.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/ego_static_candidate_shadow.launch) | 影子 EGO 通用组合，被新旧 session 复用。 |
| [step6_truth_session.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/step6_truth_session.launch) | 已有真值模型仿真时的影子 session；不会单独加载 Gazebo/PX4。 |
| [dynamic_obstacles.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/dynamic_obstacles.launch) | 通用障碍生成实验入口，配置与房间包下的同名 launch 不同。 |
| [房间 dynamic_obstacles.launch](D:/ego-planner/src/proposal_a_gazebo_env/launch/dynamic_obstacles.launch) | 旧房间场景障碍入口；当前真值 session 直接加载 truth_crossing.yaml。 |
| alignment_check / cv_prediction / collision_monitor 及各 demo launch | 分阶段实验、对齐、预测与只读碰撞监测。 |
| candidate_refinement_demo / static_candidate_demo | 使用 fixture 构造的算法演示；不能冒充真实 EGO、相机、Gazebo 在线结果。 |
| [simple_run.launch](D:/ego-planner/src/planner/plan_manage/launch/simple_run.launch)、run_in_sim.launch | 上游 SO3/点云演示路线，不是当前 PX4 真值组合路线。 |

旧 map 流程通常先用 frame_alignment_probe.py 估计当前会话的 world/map 变换，再用 check_step6_geometry.py 对图像/几何做验证，最后检查自由通道和候选。真值流程不使用该手动标定门槛，而用 TruthBuffer/TruthGuard 检查同一仿真世界中的位姿、安装关系和时间。

旧文档中的 x=1.4、速度 1.0 m/s、4 s 运动等描述不代表当前默认配置。当前 truth_crossing.yaml 是 x=2、速度 0.5 m/s，launch 默认一程 8 s。部分旧 launch 注释还写有循环时瞬移，当前生成器实际已经实现沿原轨迹往返。以实际代码、launch 加载的 YAML 及后续覆盖参数为准。

## 12 当前实现程度与检查边界

已实现：可复现的障碍运动和观测；往返/终点保持；坐标桥；CV 预测；连续名义动态碰撞检查；原始深度证据网格；有限静态先验；测量起点源管理；真实 EGO 源规划；源时间缩放；静态走廊约束的动态精修；局部停车候选；独立检查；实时/历史显示；JSON 与 rosbag 复盘接口。

当前实验使用 Gazebo 真值位姿、已核查静态几何及合成带噪声障碍观测。未实现从深度图自主检测/跟踪动态障碍，也未完成候选交给 PX4 后的闭环动态避障。

本次核查依据当前源码、启动配置及消息接口，新增两份说明文档。未在 Windows 上启动 ROS/Gazebo 或重新编译验证在线效果。[11 月 20 日记录](D:/ego-planner/artifacts/candidate_recovery_20261120/manifest.json) 写有 153 项历史测试和“pending Ubuntu run”；这些是已有记录，不是本轮重新运行的结果。

