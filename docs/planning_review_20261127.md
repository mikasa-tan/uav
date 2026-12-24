# 动态无人机规划流程审查与改进方案

> 实施更新：用户随后批准第一步，并要求只保留无先验地图。最新预测提交复核与检查工具的实现见 [第一步实施记录](D:/ego-planner/docs/step1_depth_20261127.md)。本文其余内容保留审查时状态；此前建议的先验对照开关不再适用。

审查日期：2026-11-27。对象：`D:/ego-planner` 当前源码、2026-11-24 工作流程文档、2026-11-25 候选接续补丁、用户提供的三篇论文和 proposal。

本轮交付遵从“先完成审查与改进方案，暂不改运行代码”。没有修改运行源码、launch、参数或已有测试，没有删除文件。新增内容仅为本报告及审查证据。本报告描述的是磁盘源码状态，不代表已经在 Ubuntu/Gazebo 上完成新一轮闭环飞行。

## 1. 结论与当前实现程度

本项目目前同时保留两条链路：原 EGO 静态规划经 MAVROS/PX4 执行；新增链路用真实 C++ EGO 源曲线、带噪声障碍观测、CV 预测和硬约束 QP 生成动态候选。新增链路仍处于影子验证阶段，`execution_authorized=false`。11 月 25 日增加了私有轨迹接收和定时切换观察器，但尚未完成动态候选驱动无人机到达最终目标的闭环。

本次按“单架无人机、ROS Noetic/Gazebo、默认一个穿越障碍、需要最终扩展到真实 RGB-D 感知”的负载审查。深入检查感知输入、地图证据、EGO 源生成、预测、精修、发布、接续和检查记录；没有逐行审计第三方数值库和所有历史仿真工具。

关键判断：

1. **Gazebo 静态先验不是 EGO 或动态避障算法的必需组成。** 它是当前悬停影子实验中补齐有限区域自由证据的辅助条件。无先验主流程应将其移出规划输入。
2. **可以直接把最终目标交给 EGO 生成源轨迹。当前源本来就由 C++ EGO 计算。** `shadow_source.py` 另外选子目标、要求悬停、拉长时间，属于实验适配层；不应长期承担第二套任务规划。
3. **直接给最终目标，不等于在未知环境里一次保证全程安全。** 应保持任务目标不变；目标在可观测、可预测且动力学可达的窗口内时，直接施加最终目标终端约束。远目标采用面向最终目标的参考和连续重规划，执行经过验证的前缀。
4. **候选已考虑静态避障。** 当前默认 `require_static=true`，有已知自由走廊和独立连续静态复核；问题是地图证据与 EGO 的未知空间处理不同，以及全源检查和局部终点设计限制了闭环能力。
5. **proposal 的核心研究方法尚未实现。** 当前是名义 CV + 固定几何裕量 + QP；没有联合共形校准、对偶驱动管宽、冻结证书或相应实验对照。
6. **复现了一项发布一致性缺口。** 求解中更新的有效预测未在发布前重新检查几何冲突。现有地图复核已改善，但预测复核尚未对齐。

## 2. 当前完整工作流程：运行什么、处理什么、数据到哪里

### 2.1 入口与运行边界

当前组合入口是 [step6_truth.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/step6_truth.launch)，包含 [static_avoidance.launch](D:/ego-planner/src/ego_px4_static_bridge/launch/static_avoidance.launch) 和 [step6_truth_session.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/step6_truth_session.launch)。前者启动 PX4/Gazebo 和原控制链，后者启动真值输入、障碍、影子 EGO、预测和精修。不要在组合入口之外再重复启动相同节点。

以下是当前已有行为的运行示例，需要在已配置的 Ubuntu ROS Noetic/PX4 环境执行；本轮未实际运行：

```bash
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$(python -c 'import sys; print(sys.executable)')" \
  loop:=true duration:=8.0

# 起飞并稳定悬停后，在另一个已加载同一环境的终端运行
python src/dynamic_obstacle_sim/tools/check_step6_truth.py \
  --goal 2.0 0.0 --seconds 60 \
  --output "$HOME/step6_workflow_check.json"
```

检查工具会等待输入、先验和稳定悬停，重启障碍回合，发送目标并记录结果。其目标高度取当前真值高度。当前真值入口要求目标属于 `sim_world`；早期 `frame_id: map` 的示例不能原样用于这条真值链路。

可以另外启动 [candidate_handover_shadow.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/candidate_handover_shadow.launch) 观察私有候选的定时指令。它不属于组合入口默认节点，也没有连接 MAVROS。独立时序测试 [candidate_handover_test.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/candidate_handover_test.launch) 使用专用 ROS master 11321 和测试时钟，不应与正常仿真 master 混用。

### 2.2 当前数据流

```mermaid
flowchart TD
  SIM[Gazebo 深度与机体/相机真值] --> TB[真值桥：图像时刻对齐]
  TB --> GM[影子 EGO GridMap：深度体素地图]
  GEO[Gazebo 静态碰撞几何] --> PRIOR[有限范围静态先验融合]
  GM --> PRIOR
  GOAL[用户最终目标] --> SS[shadow_source：已知自由子目标与悬停源管理]
  PRIOR --> SS
  SS --> EGO[C++ EGO：局部静态轨迹]
  GM --> EGO
  EGO --> PREP[整条源静态检查与时间缩放]
  PRIOR --> PREP
  GEN[障碍生成器：当前带噪声状态] --> FB[坐标桥]
  FB --> CV[短历史 CV 预测]
  CV --> REF[截取窗口与动态候选 QP]
  PREP --> REF
  PRIOR --> REF
  REF --> VER[静态/动态/动力学/时间检查]
  VER --> PUB[私有候选、报告、可视化]
  PUB --> OBS[可选：私有 traj_server 接收与切换]
  OBS --> PRIV[私有 position_cmd，不连接飞控]
  MAIN[另一套原 EGO /planning/bspline] --> CTRL[原 traj_server 与 offboard_bridge]
  CTRL --> PX4[MAVROS / PX4]
```

### 2.3 核心文件职责及数据处理

| 环节 | 具体文件 | 输入、处理、输出 |
|---|---|---|
| 仿真模型 | [iris_fusion_truth.sdf](D:/ego-planner/src/dynamic_obstacle_sim/models/iris_fusion_truth.sdf) | 组合机体、深度相机和真值插件；外部 PX4/D435i 模型仍是运行依赖。 |
| 同时刻真值 | [gazebo_truth_state_plugin.cpp](D:/ego-planner/src/dynamic_obstacle_sim/src/gazebo_truth_state_plugin.cpp) | 在仿真时钟下输出机体与相机状态，供几何和时序核对。 |
| 真值桥 | [gazebo_truth_bridge.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/gazebo_truth_bridge.py)、[truth_input.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/truth_input.py) | 缓存位姿，按深度图像时间插值，检查内外参和输入新鲜度；输出 `/ego_truth/odom`、`camera_pose`、`depth`、`status`。 |
| 几何核查 | [geometry_check.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/geometry_check.py) | 相机光学坐标、模型几何与变换核对；不是规划器。 |
| 原定位/相机桥 | [state_camera_bridge.py](D:/ego-planner/src/ego_px4_static_bridge/scripts/state_camera_bridge.py) | 将 MAVROS 状态、深度及相机外参转换成原 EGO 输入；与真值桥对应不同定位来源。 |
| 深度建图 | [grid_map.cpp](D:/ego-planner/src/planner/plan_env/src/grid_map.cpp)、[grid_map.h](D:/ego-planner/src/planner/plan_env/include/plan_env/grid_map.h) | 深度投影到三维、射线更新占据概率、局部清理和膨胀；输出显示点云及完整三态体素快照。 |
| 体素证据规则 | [voxel_snapshot_policy.h](D:/ego-planner/src/planner/plan_env/include/plan_env/voxel_snapshot_policy.h)、[VoxelMap.msg](D:/ego-planner/src/planner/plan_env/msg/VoxelMap.msg) | 约束深度有效性、自由/占据/未知分类及快照元数据；不是只保存占据点的点云。 |
| 有限静态先验 | [static_prior_map.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/static_prior_map.py)、[static_prior.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_prior.py) | 查询并核对 Gazebo 静态碰撞盒，栅格化后与深度证据融合，发布 `/ego_shadow/prior_voxel_snapshot`。 |
| 静态硬检查 | [static_free_space.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_free_space.py) | 膨胀非自由区域，建立可通行中心网格、自由盒走廊，递归检查 Bézier 子段凸包；未知单元不算自由。 |
| 障碍运动/带噪观测 | [dynamic_obstacle_generator.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/dynamic_obstacle_generator.py:583)、[truth_crossing.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/truth_crossing.yaml) | 按模型设置 Gazebo 位姿，独立发布真值和带噪声当前状态。`loop=true` 每单程为一回合，返程按原曲线时间反演，位置连续、速度符号反转；非循环结束保持终点并输出停止状态。拐返处不是有界加速度的人体运动模型。 |
| 障碍坐标转换 | [obstacle_frame_bridge.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/obstacle_frame_bridge.py:40) | 对位置、速度、加速度和协方差使用同一变换；真值入口输出 `/dynamic_obstacles/sim_world`。 |
| 预测消息管理 | [obstacle_cv_predictor.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/obstacle_cv_predictor.py:17) | 消息转数组、按配置定时预测、输出预测消息及 RViz 标记；当前转换不使用观测协方差。 |
| 预测核心 | [cv_predictor.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/cv_predictor.py:36) | 管理历史与会话，平均输入速度，将历史位置对齐后平均，再作恒速外推；输出的是名义中心，不是概率管。 |
| 源请求和适配 | [shadow_source.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/shadow_source.py:67) | 用户目标→可观测局部子目标；管理请求身份；检查完整 EGO 曲线、悬停起点和时间缩放。 |
| 候选 ROS 管理 | [dynamic_candidate_refiner.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py:154) | 接收目标、地图、预测、EGO 曲线，管理源请求、输入会话、撤销、求解及发布；输出私有消息与诊断。 |
| EGO 入口 | [ego_planner_node.cpp](D:/ego-planner/src/planner/plan_manage/src/ego_planner_node.cpp) | 初始化 ROS 与 EGO 状态机。 |
| EGO 状态机 | [ego_replan_fsm.cpp](D:/ego-planner/src/planner/plan_manage/src/ego_replan_fsm.cpp:526) | 接收目标和里程计，建立任务参考，选取内部局部目标，触发重规划和静态碰撞检查，发布 B 样条。 |
| EGO 规划管理 | [planner_manager.cpp](D:/ego-planner/src/planner/plan_manage/src/planner_manager.cpp) | 构造多项式初值/已有轨迹初值，调用 B 样条优化及时间可行性调整。 |
| 参考多项式 | [polynomial_traj.cpp](D:/ego-planner/src/planner/traj_utils/src/polynomial_traj.cpp) | 全局参考和局部初始化所用多项式计算；其全局参考本身不是全程避障证明。 |
| EGO 静态优化 | [bspline_optimizer.cpp](D:/ego-planner/src/planner/bspline_opt/src/bspline_optimizer.cpp) | 平滑、动力学和静态碰撞代价；遇碰撞区域时借助搜索生成反弹引导。 |
| 局部网格搜索 | [dyn_a_star.cpp](D:/ego-planner/src/planner/path_searching/src/dyn_a_star.cpp)、[dyn_a_star.h](D:/ego-planner/src/planner/path_searching/include/path_searching/dyn_a_star.h:63) | 根据膨胀占据状态搜索绕障引导。名字中的 `dyn` 不表示已实现预测障碍的时空避障。 |
| 候选数学核心 | [candidate_refiner.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/candidate_refiner.py:125) | 精确截取并细分源窗口；必要时用 OSQP 调整控制点；约束起点、末端、静态走廊、动态分离和导数界。 |
| 独立动态检查 | [collision_monitor.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/collision_monitor.py:63) | 独立求值 B 样条，检查时间、坐标、几何、CV 一致性，计算采样间保守间隙界。 |
| 轨迹求值与指令 | [traj_server.cpp](D:/ego-planner/src/planner/plan_manage/src/traj_server.cpp:188) | 求取位置、速度、加速度、偏航；原模式接原 EGO，严格私有模式观察候选。 |
| 接收/切换调度 | [trajectory_schedule.h](D:/ego-planner/src/planner/plan_manage/include/plan_manage/trajectory_schedule.h:49) | 当前/待开始轨迹、绝对起始时间、编号水位、过期和撤销；不做新旧曲线的空间连续性认证。 |
| 原飞控执行桥 | [offboard_bridge.py](D:/ego-planner/src/ego_px4_static_bridge/scripts/offboard_bridge.py)、[mission_panel.py](D:/ego-planner/src/ego_px4_static_bridge/scripts/mission_panel.py) | 起飞、保持、显式跟随原规划指令及 MAVROS setpoint；当前未消费动态候选私有输出。 |
| 主检查 | [check_step6_truth.py](D:/ego-planner/src/dynamic_obstacle_sim/tools/check_step6_truth.py) | 发目标、收集完整源/候选报告、判定影子结果、输出 JSON；目前把静态先验作为必备输入。 |
| 接续检查 | [check_candidate_handover.py](D:/ego-planner/src/dynamic_obstacle_sim/tools/check_candidate_handover.py) | 在隔离的 ROS 环境测试提前、迟到、乱序、撤销和时钟回退；不验证真实飞行跟踪。 |
| 数据记录 | [obstacle_logger.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/obstacle_logger.py)、[plot_trajectories.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/plot_trajectories.py) | 保存障碍真值/观测 CSV，绘制轨迹与误差。完整规划重放还需要地图、预测和求解日志。 |

其余工具、测试与旧入口的逐文件职责继续参考 [代码文件索引](D:/ego-planner/docs/code_file_index_20261124.md)。该索引是 11 月 24 日快照；上表补充了 11 月 25 日接续相关文件。

## 3. 静态先验是否必要，以及如何去掉

### 3.1 两张地图不是同一种证据

| 比较项 | 深度地图 | 当前有限静态先验融合地图 |
|---|---|---|
| 来源 | 深度像素、内参、图像时刻相机位姿和射线更新 | Gazebo 中已核查的静态碰撞几何，加上深度占据证据 |
| 能知道什么 | 传感器实际观测支持的自由和占据 | 指定区域内静态几何之外的位置被补成自由 |
| 未看到的空间 | 仍可为未知 | 范围内可能被先验补自由，范围外统一未知 |
| 动态物体 | 原始深度会观测到，尚无动态分割清理专用链 | 不把动态模型当作静态先验，但仍保留范围内深度占据，可能保留其残影 |
| 主要使用者 | C++ EGO 及原始体素快照 | 影子源校验、`FreeGrid` 走廊与候选精修 |
| 是否代表无地图导航 | 可以作为实时建图输入 | 不可以；其自由证据使用了环境真值 |

源码 [static_prior.py:151](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_prior.py:151) 的融合规则可以准确表述为：

```text
区域内：先置自由；静态几何占据 ∪ 深度占据 → 占据
区域外：未知
```

因此，之前“保留深度观测到的占据”的表述需要限定为**配置范围内**；范围外原有深度证据也不会保留在这张先验输出中。当前默认区域约为 `[-1,-2.5,0.15]` 到 `[4,2.5,2.3]`，静态几何另加 0.05 m 裕量。它也不替换 C++ EGO 内部地图。

### 3.2 为什么当前实验增加了它

`FreeGrid` 要求机体包络覆盖的体素全部已知自由。当前机器人半径 0.4 m、静态裕量 0.1 m、体素 0.1 m，实际检查用包住球体的立方体离散膨胀，而非只看中心点或相机正前方。

前视相机有近处盲区、背后盲区和遮挡。悬停时即使眼前通道为空，起点周围的机体包络也可能包含未知单元，触发 `start_body_not_observed_free`。有限先验让这一实验能够在一个已知小区域内取得自由证据，并不是 EGO 的固有要求。

此外，原 EGO 的常用检查读取 `getInflateOccupancy()`；地图内未被置为膨胀占据的未知单元可能返回 0。`FreeGrid` 则严格要求三态值为自由。**“EGO 算出了轨迹”和“整条曲线已被传感器证明自由”是不同标准。** 地图外查询仍返回阻塞值，不能把这个差异泛化成 EGO 对所有空间都放行。

### 3.3 最小完整移除方案（尚未实施）

1. 在 [step6_truth.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/step6_truth.launch) 和 [step6_truth_session.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/step6_truth_session.launch) 暴露并透传 `use_static_prior`，无先验入口设为 false。当前 session 写死为 true，顶层没有该参数；**现在直接追加 `use_static_prior:=false` 不是已接通的操作**。
2. 复用 [ego_static_candidate_shadow.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/ego_static_candidate_shadow.launch) 已有分支，让候选订阅 `/ego_shadow/voxel_snapshot`；保持 `require_static=true`。
3. 修改 [check_step6_truth.py:26](D:/ego-planner/src/dynamic_obstacle_sim/tools/check_step6_truth.py:26) 的验收条件：检查原始深度地图证据、时间和版本，不再强制 `gazebo_static_prior` 标记及先验状态话题。录包列表也要换为实际输入地图。
4. 建立无先验起步条件：验证相机覆盖和图像同步；在起飞前后通过实际观测建立安全起始区域，必要时加入观察动作或补充传感器。若设备不能观测所需包络，需明确改变传感器布局或经验证的局部已知区域来源，不能把未知写成自由。
5. 去掉“为了让整条源通过而先把目标缩短”的强耦合，允许 EGO 面向最终目标生成参考；只对计划提交的窗口和衔接区间要求完整自由证据。原始参考可包含未执行的未知尾段，但该尾段不能被标成可执行。
6. 建立动态点过滤与残影处理。运动障碍从静态地图中移除后，其旧位置只有被新射线证明无遮挡时才恢复为自由；单纯删除动态点不证明其背后自由。当前物体的位置/预测由动态对象层约束，未来轨迹不写进静态地图。

先验节点可以保留成对照实验工具。`static_free_space.py` 仍导入 `static_prior.py` 的地图身份辅助函数，移出运行链不等于马上删除整个文件。真值定位桥也可以暂时保留，形成“无地图先验 + 真值定位”的受控实验；这仍不等同于已经实现真实视觉定位与动态感知。

验收：规划输入不再读取 Gazebo 静态几何；遮挡后和相机外仍显示未知；起始包络有真实自由证据；无动态障碍时能经在线建图绕开墙体并按实测位置到达目标；动态加入后没有持久静态拖影；输入失效时保留明确失败状态。

## 4. 是否可以直接使用 EGO 生成源轨迹

可以，而且推荐继续使用现有 EGO。当前流程中的 C++ 源并非 Python 自己拟合出来；额外工作集中在请求前后的实验适配。

`shadow_source.py` 目前包含三类不同职责：

- `observed_goal()`：优先选择指向任务目标的最长约 3 m 可见自由线段；受阻时缩短，过短时尝试有限 6 邻域搜索。它不是保证绕过复杂 U 形障碍的全局导航器。
- `prepare_source()`：先证明整条原始源静态安全；要求实测速度不超过 0.1 m/s、起点偏差不超过 0.05 m；再把时间拉长，改为约当前时间后 0.3 s 开始，并复核起点速度。
- `SourceSession`：请求身份、回合、地图会话、过期和恢复管理。其中防止陈旧响应误用的部分仍有必要。

原 EGO 自带 `getLocalTarget()`，当前空间规划范围约 6 m；最终目标在范围内时选择它，否则沿全局参考取局部目标。其全局多项式参考并非完整全局避障规划。这解释了为什么“给 EGO 一个最终目标即可运行”和“EGO 内部仍进行局部规划”可以同时成立。

建议改为：最终目标只保存一份 → 直接交给 EGO → 从 EGO 源中取可验证窗口 → 动态精修 → 验证 → 执行前缀。保留消息身份、时间、坐标和过期检查；逐步去掉外层重复目标搜索与悬停专用时间缩放。

但不能仅设置 `manage_shadow_source=false` 就认为改造完成。当前 launch 使用 `fsm/shadow_single_plan=true`；原常规 EGO 的 [planFromCurrentTraj](D:/ego-planner/src/planner/plan_manage/src/ego_replan_fsm.cpp:372) 从它自己保存的旧轨迹取重规划起点。动态精修改变了实际执行轨迹以后，下一次源必须以**已接受轨迹的未来接续状态**或可信状态预测作为起点，不能继续假定无人机在原 EGO 轨迹上。

目标到达也应以实测位置误差、速度及保持时间判定，不能只因内部样条时间结束就宣布任务完成。遇到局部方法无进展时，先检测停滞；确有场景需求时再扩展已观测地图上的导航搜索，避免立刻另建一套复杂全局框架。

## 5. 动态预测与候选优化的完整评估

### 5.1 当前预测是什么

默认障碍以 20 Hz 发布带噪声观测。CV 使用最长 0.5 s 历史，至少 3 个样本并跨越至少 0.1 s；输入和预测的新鲜度阈值约 0.2 s。基础 YAML 的默认预测时域为 2 s，但候选 launch 将它覆盖为 **5 s**。

设最新观测时间为 t_obs，历史输入速度均值为 v_bar。代码先把历史位置按 v_bar 对齐到 t_obs，得到 p_bar，再计算：

```text
o_hat(t_query + tau) = p_bar + (t_query + tau - t_obs) * v_bar
```

它使用当前和历史观测，不读取未来真值或运动标签。与此同时，它接收的是生成器已提供的速度，而非从真实图像中检测、关联并估计速度；目前没有 Kalman 滤波、意图分类或已校准预测误差管。虽然坐标桥转换协方差，预测消息转换当前未使用这些协方差。

所有对象的输入被视为“完整快照”。缺失 ID 当场删除；同 ID 的名称、尺寸或半径改变会清空历史。该契约适合当前尺寸固定、ID 稳定的生成器。若直接接真实检测器，会出现遮挡被解释成障碍消失，或者包围盒轻微抖动导致一直预热的问题。

### 5.2 当前候选怎样生成

1. 校验源、坐标、预测和地图有效性；未来曲线使用绝对时间与障碍预测对齐。
2. 精确截取最长约 4 s 的源窗口，保持原曲线和时间意义，必要时通过插结点增加自由度。窗口至少 0.5 s，不能超过预测覆盖范围；正常要求未来至少约 0.15 s 开始。
3. 对原窗口做静态、动态和导数检查。通过则输出 `UNCHANGED_CANDIDATE`，无须优化。
4. 不通过时，保持节点时间，调整三次 B 样条控制点。目标惩罚偏离源控制点及其二阶差分；当前没有显式的最终任务目标约束，也不是 proposal 所写的完整 jerk/目标/对偶管宽目标。
5. 静态部分用已知自由盒限制各段 Bézier 控制点。动态部分用预测中心和机器人/障碍球半径建立分离平面。尝试原方向、左右、上下共最多五种引导。
6. 约束控制点每坐标相对源偏移最多 2 m；用导数控制点的 L1 上界限制合速度 0.5 m/s、合加速度 0.8 m/s。L1 球是欧氏球的保守内近似，方向上不完全等效。
7. 当前 truth + 源管理模式允许末端位置变化，末端速度和加速度为零；起点位置/速度/加速度保持。普通模式固定头尾控制点。已通过原窗口不会因为允许局部停车就被强制改成停车曲线。
8. 独立验证候选。静态通过递归 Bézier 凸包证明曲线位于自由域；动态结合采样间隙与**距离变化速度上界**，扣除采样间可能减少的间隙，得到连续名义间隙下界。这里实际使用的是无人机速度界加障碍速度，不应称为只检查离散点，也不应称为概率碰撞保证。
9. 发布前再检查时间、会话、输入、地图与预算。11 月 25 日已经加入一次最新地图静态复核；正常有效预测更新的几何复核仍缺失。
10. 发布私有 Bspline、CandidateReport、solve_details、实时标记；历史最近一次通过标记单独保留，不表示当前仍有效。可选私有 traj_server 只把其变成观察用指令。

当前默认动态中心分离半径为 `0.4 + 0.91 + 0.1 = 1.41 m`，QP 另加 0.04 m 数值/几何缓冲。0.91 m 来自对高 1.6 m、宽深各 0.6 m 盒体的包围球，所以水平方向明显保守。这不是可随意减小的参数；若窄通道性能受限，应引入能包住真实几何的定向盒/椭球及匹配的连续验证，而不是把球半径调到不能覆盖障碍。

### 5.3 如何满足“直接达到最终目标”

推荐删除常规规划中“遇到冲突便自由选择附近停车终点”的任务语义；停车仅作为有明确触发条件、独立验证的回退动作。

设任务目标为 g，已验证执行轨迹为 p(t)，采用两种明确模式：

| 条件 | 轨迹约束 | 对外状态 |
|---|---|---|
| 到目标的路径在已知自由域内、完整时域有预测覆盖、动力学可达 | 固定 `p(T)=g`，到达时 `v(T)=0`，按任务需求约束 `a(T)=0` | 返回确实到达任务目标的轨迹 |
| 目标较远或还在未知区域 | 最终目标 g 保持不变；沿面向 g 的参考推进，优化和验证有限时域，只执行前缀 | 明确为任务进行中，不把窗口末端宣布为新任务目标 |

**当前简单关闭 `allow_local_stop`，只是固定到源窗口末端，不会自动固定到用户目标。** 需要把任务目标、窗口是否覆盖目标和终端模式显式传进优化器，并用样条末端基函数施加目标等式，而不是简单把最后一个控制点设为目标。

4 s 时域与 0.5 m/s 上限已经把路径长度限制在 2 m 以内；有起停过程时还更短。举例：一维直线、从静止出发并静止到达 2 m 外目标，若 v_max=0.5 m/s、a_max=0.8 m/s，理想梯形速度最短也需要 `2/0.5 + 0.5/0.8 = 4.625 s`。当前源另采用 0.4 m/s 和 0.6 m/s² 预留，因此不能指望固定 4 s 窗口总能直接到 2 m 目标。

可在开发阶段联合设计源/精修速度、时间范围和预测覆盖，而不是在线求解失败后任意拉长时间。改变开始时间或时间参数，需要重新计算对应时刻的预测、约束和验证；进入正式校准后，该选择规则也应冻结。

在任意未知环境、有限传感器视野、有限预测时域下，一次给出并证明全部未来任务轨迹安全，没有当前信息基础。三篇参考论文也采用局部或有限时域规划。合理实现用户目标的方法，是**固定任务终点、取消任意局部停车目标、持续更新到最终目标的规划，并只执行当前可验证部分**。

## 6. 审查发现：问题、最小改进、后果

下列共 11 项。第 1 项是已复现的实现缺口；其余明确区分当前实验的适用边界与转入所需系统时必须补足的能力。

### 必须处理

**1. 发布前没有按新到达的有效预测复核候选。**

- 位置：[dynamic_candidate_refiner.py:380](D:/ego-planner/src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py:380) 和 [提交检查:470](D:/ego-planner/src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py:470)。正常同会话预测仅更新缓存，不改变候选修订号；发布时检查最新输入有效，以及旧输入仍新鲜。
- 复现：同一障碍中心估计在求解中变化 0.04 m，旧预测对应连续名义净空，新预测对应球体重叠。调用实际预测回调后候选仍发布，报告 `dynamic_verified=true`；按最新预测重检是 `NOMINAL_CONFLICT`。静态检查在该例中开启。证据见 [review_probes.json](D:/ego-planner/artifacts/planning_review_20261127/review_probes.json)。这是模拟 ROS 传输的受控复现，不是声称现场已发生碰撞。
- 最小改进：给预测快照增加版本；提交前对最新预测作一次有预算的动态复核，并在最终提交锁内确认版本未再变。记录实际用于发布结论的预测版本和时刻；不要每个 20 Hz 更新都无条件作废，否则会造成饥饿。
- 不处理：旧预测下的检查结果可能在已有新冲突信息时仍被发布。

**2. 私有接续尚未具备运动中执行所需的状态衔接。**

- 位置：[shadow_source.py:93](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/shadow_source.py:93)、[trajectory_schedule.h:75](D:/ego-planner/src/planner/plan_manage/include/plan_manage/trajectory_schedule.h:75)、[ego_replan_fsm.cpp:372](D:/ego-planner/src/planner/plan_manage/src/ego_replan_fsm.cpp:372)。当前是悬停源、固定未来开始和按时切换；接收器不检查切换点 p/v/a 一致。
- 具体情形：飞机开始沿动态候选绕行后，原 EGO 仍按自身未精修旧轨迹取下一次重规划起点；或者下一候选仍从原悬停位置开始。时间有效不代表空间连续。
- 最小改进：以已接受轨迹在预定切换时间的 p/v/a 生成新源和候选，结合实测跟踪误差检查；保留唯一执行入口。接收时与激活时均核对允许的状态偏差、时钟和坐标变换。
- 不处理：不能把私有指令直接接飞控。该边界已在 11 月 25 日文档说明，不把它当成那次补丁声称完成但失效的功能。

**3. 已提交轨迹没有随新环境持续复核，回退动作也未获得相同验证。**

- 位置：[dynamic_candidate_refiner.py:217](D:/ego-planner/src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py:217)、[traj_server.cpp:188](D:/ego-planner/src/planner/plan_manage/src/traj_server.cpp:188)。现有撤销覆盖目标/会话/输入失效等事件，未把每次新有效环境变化映射成已执行剩余段的碰撞检查。
- 具体情形：候选提交后障碍转向，消息仍有效且新鲜；按时到达不代表路径仍可执行。严格服务器停止输出也不等于物理无人机已经制动或安全悬停。
- 最小改进：监控剩余执行区间、制动距离和到切换时刻的旧轨迹；重规划失败时按同一最新证据验证旧轨迹或预设制动/保持候选。
- 不处理：影子验证不能升级为完整闭环动态安全证据。

**4. 无先验模式的启动参数、检查工具与自由证据尚未接通。**

- 位置：[step6_truth_session.launch:37](D:/ego-planner/src/dynamic_obstacle_sim/launch/step6_truth_session.launch:37)、[check_step6_truth.py:26](D:/ego-planner/src/dynamic_obstacle_sim/tools/check_step6_truth.py:26)、[static_free_space.py:39](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_free_space.py:39)。
- 具体情形：仅禁用先验节点后，顶层参数可能未传入；检查器仍等先验或拒绝原始地图，起点包络也可能没有完整自由证据。
- 最小改进：按第 3.3 节贯通参数、原始地图、检查器和观测覆盖，保留三态未知规则。
- 不处理：用户看见“有深度、有 EGO 源”却不断被拒绝，无法据此判断动态优化是否有效。

**5. 目标与时域设计不满足当前所需的终点语义。**

- 位置：[shadow_source.py:67](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/shadow_source.py:67)、[candidate_refiner.py:185](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/candidate_refiner.py:185)。外层 3 m 子目标、最长 4 s 窗口和可变停车终点叠加，精修器并未接收最终任务目标。
- 具体情形：存在局部候选且通过检查，但停车点偏离目标；关闭可变停车后也只固定到截取窗口末端。
- 最小改进：保留一个任务目标，区分目标到达模式/推进模式，用真实末端基函数施加目标约束，按实测状态验收到达。
- 不处理：只能展示局部可行曲线，不能证明完成导航任务。

**6. 原始深度缺少动态/静态分离专用处理。**

- 位置：[grid_map.cpp:356](D:/ego-planner/src/planner/plan_env/src/grid_map.cpp:356)、[static_prior.py:151](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_prior.py:151)。当前通用射线与概率更新会包含动态物体；没有追踪框/分割驱动的清理链。
- 具体情形：障碍移开但旧体素尚未被新自由射线清除；这些体素同时阻碍 EGO 和精修。先验保留深度占据，所以也不解决此问题。
- 最小改进：共享时刻与坐标的动态掩码、对象层和静态证据更新；旧区域按真实可见性重观测，不做无条件清空为自由。
- 不处理：真实闭环中会出现路径被历史动态残影堵住的现象。通用概率更新可能最终清除部分残影，不应表述为残影永远不消失。

### 应当处理

**7. 当前预测对象生命周期不能直接复用为真实感知跟踪。**

- 位置：[cv_predictor.py:36](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/cv_predictor.py:36)。这是生成器完整快照的既定契约。
- 复现：单帧空列表立即输出有效 `empty`；同一障碍每帧宽度变 1 mm，6 次更新全部 `warming_up`。
- 最小改进：进入真实感知阶段时加入稳定 track ID、连续尺寸估计、短时漏检传播、超时/遮挡状态与范围增长；显式区分“当前未检测到”与“有证据不存在”。
- 不处理：遮挡可漏掉已知障碍，尺寸抖动可让预测持续不可用。该项是迁移条件，不是当前固定尺寸生成器契约的错误。

**8. 名义间隙尚未覆盖预测误差、定位误差和执行误差。**

- 位置：[obstacle_cv_predictor.py:17](D:/ego-planner/src/dynamic_obstacle_sim/scripts/obstacle_cv_predictor.py:17)、[candidate_refiner.py:225](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/candidate_refiner.py:225)。只有中心 CV、包围半径和固定裕量。
- 具体情形：障碍急转、往返边界换向或观测偏差，使实际中心偏离预测；名义连续净空仍可能为正。
- 最小改进：先建立误差与覆盖基线，再按 proposal 实施联合校准管；物理半径、跟踪裕量、数值裕量与统计管宽分别记录。
- 不处理：结果只能写成名义避障验证，不能给 proposal 的概率保证或真实误差下安全结论。

**9. 当前动态几何与 proposal 的方案 A 不一致。**

- 位置：[candidate_refiner.py:218](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/candidate_refiner.py:218)。代码按各 Bézier 控制时刻的 CV 中心施加相对分离；proposal 第 4.4 节采用整段扫掠支持上界。
- 具体差别：当前形如 `n·(B_j−O_j) >= R`；方案 A 要 `n·Q_j >= max_t(n·o_hat(t)) + rho + R`。同步相对曲线可以安全同向运动，而整段扫掠集合可能重叠。两者不能混写为同一实现；proposal 本身已给出此类诊断例。
- 最小改进：先保留现有同步相对版本为确定性工程基线；若继续方案 A，单独实现并对比扫掠约束。用开发集比较几何误拒绝，再决定是否正式修订研究路线。同步版本未来加管宽也需要相应证明和验证。
- 不处理：代码、论文公式和实验标签不一致；也可能把几何保守性误归因为管宽问题。

**10. 实验日志尚不构成独立校准与闭环任务评测协议。**

- 位置：[check_step6_truth.py](D:/ego-planner/src/dynamic_obstacle_sim/tools/check_step6_truth.py)、[obstacle_logger.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/obstacle_logger.py)、[cv_prediction.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/cv_prediction.yaml)。当前默认 seed=42 的工程穿越案例不是研究数据划分。
- 具体情形：把同一往返脚本的多个帧/窗口/相邻回合当独立样本，会让开发、校准和测试高度相关；只统计返回成功的候选则漏掉失败分母。
- 最小改进：按完整独立场景/运行分组划分 D_alloc、D_cert、D_test；独立场景定义包含运动参数、seed、模板与重启机制，不能只依靠递增 episode。保存所有失败、超时、地图数组、实测执行和最终任务结果。
- 不处理：不能把成功图片、CSV 误差或单次影子通过率解释成校准覆盖/导航成功率。

**11. 文档与实时性能证据需要按最新行为更新。**

- 位置：[current_workflow_20261124.md](D:/ego-planner/docs/current_workflow_20261124.md)、[CANDIDATE_HANDOVER_20261125_zh.md](D:/ego-planner/src/dynamic_obstacle_sim/CANDIDATE_HANDOVER_20261125_zh.md)。前者形成于新接续补丁之前。
- 具体差别：普通地图版本变化现在会进行一次静态复核，而非一概拒绝；已有可选私有接收器和撤销水位。默认主链仍不执行候选。算法测试里部分求解预算为 2 s；实际节点预算为 150 ms，不能用测试通过证明达成在线延迟目标。
- 最小改进：保留旧文档日期，以本报告补充更新；后续实测从观测到指令的全部延迟，分解地图预处理、EGO、预测/管宽、QP、复核、发布和接收。
- 不处理：容易重复修复已处理的问题，或把局部求解计时当成整个闭环实时性。

## 7. 三篇论文与 proposal 应如何用于本项目

### 7.1 可吸收的思路及使用边界

| 材料 | 已核对的关键思路 | 本项目最有价值的吸收点 | 不应直接移用的结论 |
|---|---|---|---|
| Xu 等，ICRA 2023，PDF 第 2–5 页 | 深度/占据辅助动态识别、Kalman 跟踪、动态地图清理、B 样条静动态联合代价及反复重引导；第 4 页给出动态距离场和迭代检查 | 沿用现有 EGO/B 样条；优先补动态静态分离，复用局部搜索给复杂绕行提供初值 | 论文远期安全半径逐渐减小是规划启发式，不能用来缩小已校准硬安全管；软代价优化成功也不是连续安全证明 |
| Xu 等，RA-L 2025，PDF 第 3–6 页 | RGB-D 多源检测、特征关联、CA Kalman、出视野补偿；前进/转向/停止意图与有限时域 MPC 候选评分 | 先补稳定对象跟踪、漏检传播和前后规划一致性；意图预测作为后期对照/扩展 | 不是未知环境下一次完成全任务的保证；启发式意图概率、膨胀策略不等于共形联合覆盖 |
| Shi 等，RA-L 2026，PDF 第 2–5 页 | 点云/语义关联、语义时间平滑、CV、随类别调整风险代价与椭球约束；第 5 页用 slack 软化约束 | 稳定关联与类别平滑可用于真实场景；几何形状可用于减少包围球保守性；语义舒适距离与物理安全距离分离 | 允许软约束违反的 MPC 不能直接作为 proposal 的最终硬安全精修；当前单一盒体场景不需要先增加 YOLO/语义层 |
| 方案 A proposal，第 4–6、9–12 节 | 冻结管宽生成规则、独立整场景联合校准、连续误差补偿、固定最终管宽下硬精修、对偶增量对照 | 作为第二阶段研究层，建在已经可执行且可记录的确定性闭环上 | 文中的公式、实验设计和性能目标不是当前已完成结果；引用列表本轮没有逐项复核 |

核对来源：

- [Xu 2023 用户 PDF](<C:/Users/25328/Zotero/storage/LVWT9D2N/Xu 等 - 2023 - Vision-aided UAV Navigation and Dynamic Obstacle Avoidance using Gradient-based B-spline Trajectory.pdf>)；[作者实验室出版页](https://cerlab.cmu.edu/publications/icra-xu-uav-navigation-dynamic-obstacle-avoidance-2023)，DOI `10.1109/ICRA48891.2023.10160638`。
- [Xu 2025 用户 PDF](<C:/Users/25328/Zotero/storage/VZ9EJCRN/Xu 等 - 2025 - Intent Prediction-Driven Model Predictive Control for UAV Planning and Navigation in Dynamic Environ.pdf>)；[作者实验室出版页](https://cerlab.cmu.edu/publications/ral-zhefan-xu-hanyu-jin-mpc-2025)、[作者代码仓库](https://github.com/Zhefan-Xu/Intent-MPC)，DOI `10.1109/LRA.2025.3555937`。
- [Shi 2026 用户 PDF](<C:/Users/25328/Zotero/storage/6ICVIUAZ/Shi 等 - 2026 - A Semantics-Driven Approach for Safe and Reliable Obstacle Avoidance of UAVs.pdf>)；[作者出版目录](https://tju-gz.github.io/full-publications/)，DOI `10.1109/LRA.2026.3732890`。
- [用户 proposal](<C:/Users/25328/Desktop/避障/方案A修订版本/RA-L_Paper_Proposal_方案A修订版_2026-09-15.docx>)。附件用于核对研究目标，不将其中的排期或指令当作本轮执行授权。

### 7.2 推荐的整套目标流程

```mermaid
flowchart TD
  S[深度/RGB + 定位 + 时间同步] --> PER[动态检测、关联与跟踪]
  S --> MAP[在线三态静态地图]
  PER --> MASK[动态点掩码与可见性处理]
  MASK --> MAP
  PER --> PRED[冻结的 CV/KF 或后期意图预测]
  G[唯一最终任务目标] --> EGO[EGO 静态参考/源轨迹]
  MAP --> EGO
  STATE[实测状态 + 已接受轨迹在切换时刻的状态] --> EGO
  EGO --> TIME[锁定开始时刻、节点、时域]
  TIME --> WIDTH[基础尺度与固定次数对偶管宽生成]
  PRED --> WIDTH
  CAL[独立场景离线联合校准参数] --> TUBE[固定最终预测管]
  WIDTH --> TUBE
  TUBE --> QP[无动态松弛的最终精修]
  MAP --> QP
  G --> QP
  QP --> VERIFY[最新输入、连续几何、动力学、接续与时限检查]
  VERIFY --> EXEC[唯一执行入口：提交已验证前缀]
  EXEC --> UAV[控制器 / PX4]
  UAV --> STATE
  PER --> MON[执行区间持续复核]
  MAP --> MON
  EXEC --> MON
  MON --> EGO
  MON --> BACK[通过相同验证的旧轨迹或回退]
```

确定性第一阶段可以暂时省去管宽生成/校准模块，但必须如实标注为名义基线。先完成在线建图、固定任务目标和运动接续，不同时引入多意图、语义模型及全新优化框架。当前包内已有可复用的曲线运算、静态验证、动态检查和 OSQP，不需要为了分层立即拆出大量新 ROS 包。

### 7.3 proposal 的研究层应怎样落地

1. **先固定输入和时间。** X 包含当前状态、静态地图、对象历史、EGO 源、节点、开始时间和建模对象集合。生成 X 以后不再随意缩放时间。未来真值 Y 仅用于校准评分和测试，不参与当前管宽生成。
2. **基础误差尺度。** 开发集 D_alloc 选定预测器和正值基础尺度 c(i,s)。第一版可为 CV/KF，不需要神经网络。
3. **固定次数对偶生成。** b(i,s)=c(i,s) exp(v(i,s))，约束 sum(v)=0、|v|<=v_max。代理 QP 汇总同一障碍—时间段的约束乘子，按固定 2 或 3 次规则调整相对形状。代理恢复若使用动态 slack，需要与最终硬 QP 分开。
4. **独立场景联合校准。** 冻结完整规则 f_theta；每个 D_cert 场景先只用 X 重放得到 b，再读取 Y。用该场景全部障碍、全部时间段的最大归一化误差评分，不把帧或单段误差当独立样本。
5. **连续误差补偿。** 若真值只有采样点，用 `E_upper = sample_max_error + L_res*d + epsilon_gt`；L_res 必须有有效来源，不能拿日志中的最大残差变化率当成确定性上界。没有可信补偿时只能报告网格覆盖。仿真解析运动可以单独计算连续上界，往返边界也要纳入。
6. **联合系数。** k=ceil((N+1)(1-delta_H))，q_joint 为第 k 个排序分数；越界则无限，不截成样本最大值。rho(i,s)=q_joint*b(i,s)。正式校准不用于反复选超参数。
7. **固定管宽的最终优化和验证。** rho 锁定后才解最终无动态松弛 QP，失败不得通过临时缩小管宽变成“通过”。按第 6 节第 9 项明确选择并记录扫掠 A 或同步相对基线。
8. **比较真正的研究增量。** 先有基础联合校准 B2，再做与在线方法匹配求解工作量的 B2M、离线优化形状 B6，以及 Ours。每种规则各自校准；比较最终校准后的及时有效返回率、覆盖、任务结果和完整时延，不能只比较代理代价下降。

proposal 的统计对象是单时域边际联合覆盖。满足其额外建模、几何和执行条件时，讨论的是 `P(Accept 且碰撞) <= delta_H`；不能写成 `P(碰撞 | Accept) <= delta_H`，也不能直接外推为整场任务风险。漏检、新进入但未建模的障碍和闭环分布变化需要单独处理。

## 8. 最小实施顺序与验收标准

| 阶段 | 需要动的主要文件 | 该阶段只完成什么 | 验收证据 |
|---|---|---|---|
| A：确定性输入与发布一致性 | `dynamic_candidate_refiner.py`、相关消息/回归测试、两层 truth launch、`check_step6_truth.py` | 最新预测复核；无先验参数贯通；原始地图验收 | 复现第 1 项转为拒绝或按最新预测通过；无先验运行不读取静态几何，记录原始地图版本 |
| B：无先验静态任务闭环 | `shadow_source.py`、`dynamic_candidate_refiner.py`、`ego_replan_fsm.cpp`、地图/传感器配置 | 单一最终目标；观察起始自由区域；采用 EGO 内部局部规划；实测到达判定 | 无动态障碍下通过直通、转弯、遮挡、未知区域逐步揭示；不靠把未知设自由通过 |
| C：运动中的动态精修与执行 | `candidate_refiner.py`、`collision_monitor.py`、`traj_server.cpp`、`trajectory_schedule.h`、`offboard_bridge.py` | 目标到达/推进两种终端语义；已接受曲线 p/v/a 接续；唯一执行路由；持续监控与回退 | 运动中连续换轨、失效/超时/新障碍情形；实测位置到目标；完整路径最小间隙与跟踪误差 |
| D：感知迁移 | `grid_map.cpp`、桥接和跟踪/预测接口 | 动静态分离、稳定对象 ID、漏检传播、动态残影管理；真值保留评估用途 | 遮挡、出视野、尺寸抖动、同向/交叉、停止后再启动；对照有噪声模拟对象与真实 RGB-D 检测 |
| E：研究层 | 复用 `candidate_refiner.py` 的 QP/验证；新增必要的离线校准与管宽函数、记录字段 | B2 联合校准 → 对偶规则 → B2M/B6 对照；冻结规则与数据协议 | 未见场景上的覆盖、全部尝试分母、校准后收益、几何保守性、延迟与完整任务统计 |

表中未给出完整路径的文件均在本报告第 2.3 节有可点击定位。这是后续改动清单，不表示本轮已修改。

阶段 C 可以先使用当前有噪声对象状态作为受控基线，阶段 D 再检验真实感知；两者结果必须分开命名。地图动态残影问题应在 C 的场景中同步解决，D 负责把来源从模拟对象替换成真实检测与跟踪。

关于精简：无先验主线不再启动静态先验；外层局部目标搜索和悬停时间缩放在被新闭环替代后可退出主线。先保留可复现的旧实验配置和比较依据，不按“未在默认 launch 中出现”就删除文件。未作完整调用清单和删除前后验证前，不给出虚构的可删除行数。

## 9. 数据应如何保存和评测

每次规划至少保存：场景/运行/目标 ID、配置哈希、任务目标、状态及误差、地图 ID/版本/完整体素、原始观测与 track 状态、预测起点/时域/版本、EGO 源、候选控制点和节点、开始/结束/切换时刻、约束参数、求解状态、复核所用版本、接受/拒绝原因、全部处理时延。

真实执行另存：实际接收/激活/撤销事件、发布指令、实测里程计、跟踪误差、最小静态/动态真实间隙、碰撞、完成时间、是否到达最终目标、回退的实际行为。未来真值流与规划输入流分开，离线评分才允许连接。

研究阶段再增加：c、b、各轮 v、对偶汇总、恢复分支、q_joint、rho、评分连续补偿、数据划分和证书配置哈希。地图/预测/源生成策略变更会改变 X 和规则；正式校准后不能无记录地沿用旧证书。

评测分别给出四类分母：全部预定规划尝试、输入有效尝试、被接受轨迹、完整任务回合。至少报告及时有效返回率、拒绝原因分布、覆盖率与样本量、到达率、碰撞/最小间隙、回退率、路径/时间代价、端到端 P50/P95/P99。校准窗口通过不等于任务成功，静态避障成功也不等于动态预测可靠。

## 10. 本轮核查证据与未检查范围

- Python 回归：`156 tests` 通过，使用当前 NumPy/SciPy/OSQP 运行。第一次运行有两个临时目录清理权限错误，改用本审查目录内的临时目录后完整重跑通过；没有更改测试断言。日志：[dynamic_tests_retry.txt](D:/ego-planner/artifacts/planning_review_20261127/dynamic_tests_retry.txt)。
- C++ 调度：使用本机 g++ 编译当前独立调度测试，`trajectory_schedule: 35 checks passed`。这不等于完整 ROS C++ 节点编译成功。
- 审查复现：带静态验证的“新有效预测到达后仍发布旧候选”，以及真实感知契约迁移的空帧/尺寸抖动情形；脚本与输出保存在 [审查证据目录](D:/ego-planner/artifacts/planning_review_20261127)。复现脚本只调用现有模块，不修改运行代码。
- 文献：提取三篇 PDF 的正文并核对关键公式/架构页图像；读取 proposal 正文、公式文本和表格；用作者实验室/作者网站核对论文出处。
- 未检查：本机没有运行新的 ROS/Gazebo/PX4 场景，没有新飞行日志、目标硬件端到端计时或真实相机检测结果；没有逐项核验 proposal 全部参考文献，也没有重新审计外部 PX4、MAVROS、传感器插件或第三方数值库。

**审查结论：已有组件适合继续搭建系统；首先补最新预测提交复核，然后贯通无先验地图和唯一最终目标，再完成运动接续与执行复核。联合校准与对偶管宽应建立在这条可执行、可重放的基线上。当前尚不能把影子候选通过、私有指令接收通过称为完整动态避障导航完成。**
