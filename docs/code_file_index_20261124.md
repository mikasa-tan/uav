# ego-planner 逐文件职责索引

核查日期：2026 年 11 月 24 日。配套阅读：[完整工作流程](D:/ego-planner/docs/current_workflow_20261124.md)。

本索引逐项说明当前核心代码、节点包装、辅助工具和测试，并列出上游仿真代码的用途。已与文件清单核对：src 中排除第三方 ODE 和消息生成目录后的 140 个源码文件均有路径索引。头文件与对应实现共享一项说明时，两条具体路径均给出。第三方 ODE 库、自动生成的 ROS 消息绑定、build/devel 产物以及 artifacts 中历次分析副本按来源归类，不把它们当作独立业务模块重复解释。

“库”表示由其他代码调用，不需要单独运行；“节点”表示由 roslaunch/rosrun 启动的进程；“工具”通常手动执行。当前默认链路指 step6_truth.launch。

## 1 原 EGO 核心

以下五个包都属于当前核心依赖。src/planner/plan_manage 的 ROS 包名是 ego_planner，因此运行命令写 roslaunch ego_planner，而不是 plan_manage。

| 文件 | 具体职责 |
| --- | --- |
| [src/planner/plan_manage/src/ego_planner_node.cpp](D:/ego-planner/src/planner/plan_manage/src/ego_planner_node.cpp) | 节点入口。初始化 ROS 和 EGOReplanFSM，再进入回调循环；原控制链和影子链各启动一个实例。 |
| [src/planner/plan_manage/src/ego_replan_fsm.cpp](D:/ego-planner/src/planner/plan_manage/src/ego_replan_fsm.cpp)<br>[src/planner/plan_manage/include/plan_manage/ego_replan_fsm.h](D:/ego-planner/src/planner/plan_manage/include/plan_manage/ego_replan_fsm.h) | 规划状态机。接收里程计和目标，管理等待、生成、执行、重规划和紧急停止；影子模式每个请求只尝试一次，从实测位置开始，输出对应请求编号的 Bspline。 |
| [src/planner/plan_manage/src/planner_manager.cpp](D:/ego-planner/src/planner/plan_manage/src/planner_manager.cpp)<br>[src/planner/plan_manage/include/plan_manage/planner_manager.h](D:/ego-planner/src/planner/plan_manage/include/plan_manage/planner_manager.h) | 规划调度库。创建 GridMap 与 B 样条优化器，生成全局多项式参考和局部初值，调用 A* 引导、反弹优化、动力学检查及时间重分配，保存局部轨迹。 |
| [src/planner/plan_manage/include/plan_manage/plan_container.hpp](D:/ego-planner/src/planner/plan_manage/include/plan_manage/plan_container.hpp) | 内存数据容器。保存全局多项式、局部位置/速度/加速度样条、起始时间、时长、编号及规划参数；不是独立节点。 |
| [src/planner/plan_manage/src/traj_server.cpp](D:/ego-planner/src/planner/plan_manage/src/traj_server.cpp) | 轨迹执行采样节点。订阅原 /planning/bspline，约 100 Hz 求位置、速度、加速度和航向，输出 PositionCommand。当前没有为影子候选启动第二个 traj_server。 |
| [src/planner/plan_env/src/grid_map.cpp](D:/ego-planner/src/planner/plan_env/src/grid_map.cpp)<br>[src/planner/plan_env/include/plan_env/grid_map.h](D:/ego-planner/src/planner/plan_env/include/plan_env/grid_map.h) | 深度地图库。同步深度/位姿、投影、概率融合、局部清理、障碍膨胀和地图查询；另按配置导出 VoxelMap 与显示点云。 |
| [src/planner/plan_env/src/raycast.cpp](D:/ego-planner/src/planner/plan_env/src/raycast.cpp)<br>[src/planner/plan_env/include/plan_env/raycast.h](D:/ego-planner/src/planner/plan_env/include/plan_env/raycast.h) | 体素射线遍历。枚举相机到深度命中点之间经过的网格，为 GridMap 提供穿越与命中更新基础。 |
| [src/planner/plan_env/include/plan_env/voxel_snapshot_policy.h](D:/ego-planner/src/planner/plan_env/include/plan_env/voxel_snapshot_policy.h) | 快照证据规则。判断有效深度，将概率、近期命中和禁止区域转换为自由/占据/未知三态，供 Python 静态校验使用。 |
| [src/planner/path_searching/src/dyn_a_star.cpp](D:/ego-planner/src/planner/path_searching/src/dyn_a_star.cpp)<br>[src/planner/path_searching/include/path_searching/dyn_a_star.h](D:/ego-planner/src/planner/path_searching/include/path_searching/dyn_a_star.h) | 空间网格 A*。在 GridMap 膨胀占据中寻找引导路径；不是基于 CV 的时间空间动态障碍预测器。 |
| [src/planner/bspline_opt/src/bspline_optimizer.cpp](D:/ego-planner/src/planner/bspline_opt/src/bspline_optimizer.cpp)<br>[src/planner/bspline_opt/include/bspline_opt/bspline_optimizer.h](D:/ego-planner/src/planner/bspline_opt/include/bspline_opt/bspline_optimizer.h) | 原 EGO 优化器。找出与静态占据冲突的控制点段，利用 A* 路径生成避障方向；组合平滑、碰撞、动力学/拟合代价，调用 L-BFGS。 |
| [src/planner/bspline_opt/src/uniform_bspline.cpp](D:/ego-planner/src/planner/bspline_opt/src/uniform_bspline.cpp)<br>[src/planner/bspline_opt/include/bspline_opt/uniform_bspline.h](D:/ego-planner/src/planner/bspline_opt/include/bspline_opt/uniform_bspline.h) | B 样条数学库。控制点参数化、de Boor 求值、求导、时间范围和速度/加速度可行性检查、时间调整。 |
| [src/planner/bspline_opt/include/bspline_opt/lbfgs.hpp](D:/ego-planner/src/planner/bspline_opt/include/bspline_opt/lbfgs.hpp) | 第三方 L-BFGS 求解器的单头文件实现；原 EGO 优化使用它，Python 候选精修使用 OSQP。 |
| [src/planner/bspline_opt/src/gradient_descent_optimizer.cpp](D:/ego-planner/src/planner/bspline_opt/src/gradient_descent_optimizer.cpp)<br>[src/planner/bspline_opt/include/bspline_opt/gradient_descent_optimizer.h](D:/ego-planner/src/planner/bspline_opt/include/bspline_opt/gradient_descent_optimizer.h) | 通用梯度下降求解器。当前仍被 CMake 编入库，但核查到的 EGO 主优化路径调用 L-BFGS，未见该类的实际调用。 |
| [src/planner/traj_utils/src/polynomial_traj.cpp](D:/ego-planner/src/planner/traj_utils/src/polynomial_traj.cpp)<br>[src/planner/traj_utils/include/traj_utils/polynomial_traj.h](D:/ego-planner/src/planner/traj_utils/include/traj_utils/polynomial_traj.h) | 多项式参考轨迹构造与求值，包括位置及导数；为规划管理器提供参考和初值，不等于最终碰撞验证后的轨迹。 |
| [src/planner/traj_utils/src/planning_visualization.cpp](D:/ego-planner/src/planner/traj_utils/src/planning_visualization.cpp)<br>[src/planner/traj_utils/include/traj_utils/planning_visualization.h](D:/ego-planner/src/planner/traj_utils/include/traj_utils/planning_visualization.h) | 发布目标、全局参考、初始路径、A* 路径和优化结果的 RViz Marker；显示坐标随规划 frame 参数变化。 |

## 2 PX4 适配与操作面板

| 文件 | 具体职责 |
| --- | --- |
| [src/ego_px4_static_bridge/scripts/state_camera_bridge.py](D:/ego-planner/src/ego_px4_static_bridge/scripts/state_camera_bridge.py) | 节点。接收 MAVROS 位姿与 ENU 世界速度，生成 /ego_bridge/odom；按图像时间插值位姿并组合光学外参，输出 camera_pose/depth；把 RViz/面板 PoseStamped 目标转换为原 EGO 的 Path 目标。 |
| [src/ego_px4_static_bridge/scripts/offboard_bridge.py](D:/ego-planner/src/ego_px4_static_bridge/scripts/offboard_bridge.py) | 节点。维持 MAVROS setpoint 发布，提供起飞、保持、启用跟随与查询服务；从 /planning/pos_cmd 接收原 EGO 指令，检查超时、状态与跟踪偏差。 |
| [src/ego_px4_static_bridge/scripts/mission_panel.py](D:/ego-planner/src/ego_px4_static_bridge/scripts/mission_panel.py) | 操作界面和任务编排。检查当前状态及控制发布者，组织起飞、保持、目标、坐标路线、返回、重复与降落；支持取消和异常回到保持。 |
| [src/ego_px4_static_bridge/scripts/capture_camera.py](D:/ego-planner/src/ego_px4_static_bridge/scripts/capture_camera.py) | 手动工具。读取 CameraInfo 和深度尺寸、格式、坐标，检查内参后生成 camera_intrinsics.yaml。没有重新标定或改变传感器。 |
| [src/ego_px4_static_bridge/tools/prepare_ego_sources.py](D:/ego-planner/src/ego_px4_static_bridge/tools/prepare_ego_sources.py) | 源码适配工具。按预期源码特征应用原 EGO 与桥接相关的修改并保存备份；不是每次运行时启动的节点。 |
| [src/ego_px4_static_bridge/tests/test_mission_panel.py](D:/ego-planner/src/ego_px4_static_bridge/tests/test_mission_panel.py) | 面板行为回归测试，覆盖任务状态、检查、取消和服务交互；不代替实际 PX4 飞行验证。 |
| [src/ego_px4_static_bridge/config/user.yaml](D:/ego-planner/src/ego_px4_static_bridge/config/user.yaml) | MAVROS/深度话题、map/body/optical 坐标、相机外参和图像配对容差。真值桥复用其中的相机外参/话题配置。 |
| [src/ego_px4_static_bridge/config/camera_intrinsics.yaml](D:/ego-planner/src/ego_px4_static_bridge/config/camera_intrinsics.yaml) | 实际相机投影内参及深度缩放；由内参采集工具生成。 |
| [src/ego_px4_static_bridge/config/planner.yaml](D:/ego-planner/src/ego_px4_static_bridge/config/planner.yaml) | 原 EGO 的地图分辨率、尺寸、膨胀、深度范围、状态机与优化参数；影子 launch 再覆盖部分限速等参数。 |
| [src/ego_px4_static_bridge/config/static_avoidance.rviz](D:/ego-planner/src/ego_px4_static_bridge/config/static_avoidance.rviz) | 原 map 控制链的 RViz 显示配置。 |
| [src/ego_px4_static_bridge/launch/static_avoidance.launch](D:/ego-planner/src/ego_px4_static_bridge/launch/static_avoidance.launch) | 原仿真、状态桥、规划器、控制桥和面板的组合入口；被新真值入口包含。 |
| [src/ego_px4_static_bridge/launch/sensors.launch](D:/ego-planner/src/ego_px4_static_bridge/launch/sensors.launch) | 加载 user.yaml 并启动 state_camera_bridge.py。 |
| [src/ego_px4_static_bridge/launch/planner.launch](D:/ego-planner/src/ego_px4_static_bridge/launch/planner.launch) | 启动原 EGO 与 traj_server，完成 /ego_bridge 和 /planning 话题映射。 |
| [src/ego_px4_static_bridge/launch/control.launch](D:/ego-planner/src/ego_px4_static_bridge/launch/control.launch) | 启动 offboard_bridge.py，设置高度、时效、跟踪误差和指令限速。 |

## 3 动态障碍包的在线节点

scripts 通常处理 ROS 参数、消息、回调和发布；src/dynamic_obstacle_sim 内的 Python 模块实现可独立测试的算法。两处相似名字分别是“节点包装”和“核心算法”，不是重复文件。

| 文件 | 具体职责 |
| --- | --- |
| [src/dynamic_obstacle_sim/src/gazebo_truth_state_plugin.cpp](D:/ego-planner/src/dynamic_obstacle_sim/src/gazebo_truth_state_plugin.cpp) | Gazebo 模型插件，编译成 libego_truth_state.so。约 100 Hz 同刻采集机体与深度传感器世界位姿，输出 GazeboTruthState，并标记会话。 |
| [src/dynamic_obstacle_sim/scripts/gazebo_truth_bridge.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/gazebo_truth_bridge.py) | 真值桥节点。验证相机内参/深度格式/指定 link，调用 TruthBuffer 进行图像时刻插值，输出 /ego_truth/odom、camera_pose、depth、status。 |
| [src/dynamic_obstacle_sim/scripts/dynamic_obstacle_generator.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/dynamic_obstacle_generator.py) | 障碍生成节点。MotionSpec 实现五类运动，加载 YAML 后生成方块、驱动 Gazebo，并发布真值和带噪声观测；实现每程 episode、往返、终点保持和 restart 服务。 |
| [src/dynamic_obstacle_sim/scripts/obstacle_frame_bridge.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/obstacle_frame_bridge.py) | 障碍坐标适配节点。变换位姿、速度、加速度及协方差，检查时效/顺序/固定变换；真值入口输出 sim_world，旧入口输出 map。 |
| [src/dynamic_obstacle_sim/scripts/obstacle_cv_predictor.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/obstacle_cv_predictor.py) | 预测 ROS 包装。将 DynamicObstacleArray 转成算法输入，定时调用 CVPredictor，发布 ObstaclePredictionArray 和预测 Marker。 |
| [src/dynamic_obstacle_sim/scripts/static_prior_map.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/static_prior_map.py) | 有限静态先验节点。读取运行中 Gazebo 碰撞几何，检查场景/动态排除清单，后台复核，融合原始快照后发布派生 VoxelMap 与状态。 |
| [src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py) | 候选总控节点。接收私有目标、实测状态、源样条、地图、预测；请求真实 EGO 源、缩放时间；调用 Refiner，检查发布时的输入有效性；发布候选、报告、求解细节和实时/历史 Marker。 |
| [src/dynamic_obstacle_sim/scripts/dynamic_collision_monitor.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/dynamic_collision_monitor.py) | 独立只读碰撞监测节点，接收轨迹与预测并输出 CollisionMonitorReport。当前组合入口不单独启动它，但其核心 collision_monitor.py 被精修器复用。 |
| [src/dynamic_obstacle_sim/scripts/obstacle_alignment_markers.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/obstacle_alignment_markers.py) | 对齐诊断节点。显示不同来源的障碍位置/边界并清理过期标记，辅助检查坐标关系；不参与候选求解。 |
| [src/dynamic_obstacle_sim/scripts/collision_monitor_fixture.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/collision_monitor_fixture.py) | 碰撞监测演示输入生成器。构造人工轨迹与预测，用于 clear/conflict/invalid 等行为检查。 |
| [src/dynamic_obstacle_sim/scripts/candidate_refiner_fixture.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/candidate_refiner_fixture.py) | 候选算法演示输入生成器。构造样条、预测和按演示需求提供的地图；不代表在线真实 EGO/深度结果。 |
| [src/dynamic_obstacle_sim/scripts/obstacle_logger.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/obstacle_logger.py) | 独立记录工具。订阅真值与观测，按障碍 ID 和 gt/obs 类型写 CSV，包含时间、回合、位置、速度、加速度、尺寸等。默认目录相对启动工作目录。 |
| [src/dynamic_obstacle_sim/scripts/plot_trajectories.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/plot_trajectories.py) | 离线绘图工具。读取上述 CSV，绘制 XY 轨迹、位置误差、速度误差；直接运行时用当前解释器的隔离模式重启，减少其他 Python 环境路径污染，不依赖 ROS。 |

## 4 动态障碍包的算法模块

| 文件 | 具体职责 |
| --- | --- |
| [src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/truth_input.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/truth_input.py) | TruthBuffer 保存真值位姿、检查外参，按图像时间插值光学相机位姿；TruthGuard 检查状态新鲜度、会话和地图采集时间。会话改变要求重新建立当前真值流程。 |
| [src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/cv_predictor.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/cv_predictor.py) | CVPredictor 按 ID 管理因果历史，平均观测速度并将位置统一到最新观测时刻，生成未来匀速中心；处理预热、缺失、乱序、过期和回合重置。不用真值或运动标签。 |
| [src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/collision_monitor.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/collision_monitor.py) | Spline 校验并用 de Boor 计算三次/受支持阶数样条；prediction_data 解析预测；assess 在绝对时间下检查覆盖、时效、间隙与采样间隔；Monitor 管理缓存和失效。 |
| [src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/shadow_source.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/shadow_source.py) | observed_goal/detour_goal 从已收缩自由网格选择局部子目标；prepare_source 独立检查实际 EGO 整曲线并按导数界缩放时间；SourceSession 管理请求编号与回合/地图/时钟失效。 |
| [src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/candidate_refiner.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/candidate_refiner.py) | B 样条基函数和导数矩阵、等价插节点、窗口截取、Bezier 段转换；Refiner 构造带静态走廊/动态分离/运动学/端点约束的 OSQP 问题；verify 重新独立检查候选。当前真值模式允许局部停车终点。 |
| [src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_free_space.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_free_space.py) | FreeGrid 校验完整 VoxelMap，收缩自由空间以容纳机体和余量；用前缀和快速判断自由盒，生成走廊并递归验证连续曲线；body_counts/body_diagnostics 解释机体周围阻挡。 |
| [src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_prior.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_prior.py) | 解析 Gazebo 模型信息、验证静态刚性 box、场景清单与位姿；保守栅格化碰撞几何，形成有限区域先验，融合深度占据，生成并验证地图来源指纹。 |
| [src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/geometry_check.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/geometry_check.py) | 旧 map 流程的几何检查数学。包含光学/Gazebo 坐标关系、标定目标可见面和深度几何比较等；其中坐标常量也被真值输入模块复用。 |
| [src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/__init__.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/__init__.py) | Python 包标记，支持上述模块导入；不是节点。 |

## 5 动态障碍包的人工检查工具

这些工具不会由主 launch 全部自动执行。当前真值主流程一般使用 check_step6_truth.py；其余工具用于旧流程、诊断或离线复查。

| 文件 | 具体职责 |
| --- | --- |
| [src/dynamic_obstacle_sim/tools/check_step6_truth.py](D:/ego-planner/src/dynamic_obstacle_sim/tools/check_step6_truth.py) | 真值影子检查入口。等待输入/地图/悬停，调用一次障碍 restart，发布私有目标；按真实 EGO 源编号匹配候选，收集报告、显示曲线、QP 细节和先验状态，输出 JSON 与验收分类。它会发送影子目标，不是纯被动监听。 |
| [src/dynamic_obstacle_sim/tools/frame_alignment_probe.py](D:/ego-planner/src/dynamic_obstacle_sim/tools/frame_alignment_probe.py) | 旧流程的 world/map 标定探测。比较 Gazebo 与 MAVROS 的位置姿态样本，输出 JSON 和候选静态 TF YAML；不把历史标定自动用于新会话。 |
| [src/dynamic_obstacle_sim/tools/check_step6_inputs.py](D:/ego-planner/src/dynamic_obstacle_sim/tools/check_step6_inputs.py) | 输入接线/时效检查。检查时钟、TF、原始/转换观测、预测、网格和里程计，按参数检查飞行状态；不独自证明地图几何或候选安全。 |
| [src/dynamic_obstacle_sim/tools/check_step6_geometry.py](D:/ego-planner/src/dynamic_obstacle_sim/tools/check_step6_geometry.py) | 旧地图几何在线验证。经明确参数启动后临时生成自有标定方块，采集深度与位姿并检查几何；输出 JSON/NPZ，通过时绑定当前原始 map_id 的确认参数，最后清理自有目标。 |
| [src/dynamic_obstacle_sim/tools/check_step6_free_space.py](D:/ego-planner/src/dynamic_obstacle_sim/tools/check_step6_free_space.py) | 自由空间诊断。读取指定地图与机体状态，统计机体包络周围自由/未知/占据体素，检查 requested goal 方向和局部子目标；不向飞控发送命令。 |
| [src/dynamic_obstacle_sim/tools/analyze_step6_geometry.py](D:/ego-planner/src/dynamic_obstacle_sim/tools/analyze_step6_geometry.py) | 离线读取已保存的几何采样，复查深度与几何关系、生成诊断结果；不操作在线飞机。 |

## 6 消息定义与数据边界

| 文件 | 具体职责 |
| --- | --- |
| [src/dynamic_obstacle_sim/msg/DynamicObstacle.msg](D:/ego-planner/src/dynamic_obstacle_sim/msg/DynamicObstacle.msg) | 单障碍：ID、模型名、运动标签、位姿、速度/加速度、尺寸、半径、位置/速度协方差。预测器不消费标签作为未来运动信息。 |
| [src/dynamic_obstacle_sim/msg/DynamicObstacleArray.msg](D:/ego-planner/src/dynamic_obstacle_sim/msg/DynamicObstacleArray.msg) | 一帧障碍集合：Header 加 episode、seed、sample_index、episode_time 和障碍数组。 |
| [src/dynamic_obstacle_sim/msg/PredictedObstacle.msg](D:/ego-planner/src/dynamic_obstacle_sim/msg/PredictedObstacle.msg) | 单障碍预测：最新观测时间、历史数量/跨度、滤波位置/速度、尺寸/半径及预测中心序列。 |
| [src/dynamic_obstacle_sim/msg/ObstaclePredictionArray.msg](D:/ego-planner/src/dynamic_obstacle_sim/msg/ObstaclePredictionArray.msg) | 一次查询的预测集合：查询 Header、回合信息、valid/status、未来偏移和障碍预测；无效输出不能当作空障碍。 |
| [src/dynamic_obstacle_sim/msg/CollisionMonitorReport.msg](D:/ego-planner/src/dynamic_obstacle_sim/msg/CollisionMonitorReport.msg) | 只读碰撞检查结果及覆盖/间隙等证据，供监测与日志使用。 |
| [src/dynamic_obstacle_sim/msg/CandidateReport.msg](D:/ego-planner/src/dynamic_obstacle_sim/msg/CandidateReport.msg) | 候选状态、原因、源/候选编号、生成/动态/静态/执行标记、地图版本、时刻、间隙界、运动学界、端点误差、耗时和 QP 状态。 |
| [src/dynamic_obstacle_sim/msg/GazeboTruthState.msg](D:/ego-planner/src/dynamic_obstacle_sim/msg/GazeboTruthState.msg) | 同次物理更新的机体/相机位姿、机体速度、link 名和 session_id。 |
| [src/planner/plan_env/msg/VoxelMap.msg](D:/ego-planner/src/planner/plan_env/msg/VoxelMap.msg) | 完整局部三态体素快照。包含采集/生成时刻、map_id/revision、有效性、来源原因、分辨率、原点、shape 和扁平 cells。索引为 (x*shape_y+y)*shape_z+z。 |
| [src/planner/plan_manage/msg/Bspline.msg](D:/ego-planner/src/planner/plan_manage/msg/Bspline.msg) | 连续轨迹表示：阶数、轨迹编号、开始时间、节点、位置控制点和航向控制点。 |
| [src/planner/plan_manage/msg/DataDisp.msg](D:/ego-planner/src/planner/plan_manage/msg/DataDisp.msg) | 原 EGO 的规划统计/显示消息，不是飞控指令。 |
| [src/uav_simulator/Utils/quadrotor_msgs/msg/PositionCommand.msg](D:/ego-planner/src/uav_simulator/Utils/quadrotor_msgs/msg/PositionCommand.msg) | 原 traj_server 到 offboard_bridge 的位置指令：位置、速度、加速度、航向、轨迹编号和状态等。 |

## 7 启动文件、场景与配置

| 文件 | 具体职责 |
| --- | --- |
| [src/dynamic_obstacle_sim/launch/step6_truth.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/step6_truth.launch) | 当前完整入口：加载含真值插件的飞机模型，启动原控制链、真值影子 session 和 RViz。 |
| [src/dynamic_obstacle_sim/launch/step6_truth_session.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/step6_truth_session.launch) | 真值 session：真值桥、恒等 world/sim_world TF、障碍生成、坐标桥及影子规划；把 planning_frame 设为 sim_world、geometry_source 设为 gazebo_truth，启用静态先验。 |
| [src/dynamic_obstacle_sim/launch/step6_session.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/step6_session.launch) | 旧 map 影子 session：显式加载当前 alignment_file，启动旧房间障碍入口、坐标桥与影子规划。 |
| [src/dynamic_obstacle_sim/launch/ego_static_candidate_shadow.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/ego_static_candidate_shadow.launch) | 通用影子 EGO 与候选组合。决定传感器话题、frame、是否用静态先验；将原 EGO 话题重映射为 /ego_shadow，并启用 shadow_single_plan。 |
| [src/dynamic_obstacle_sim/launch/candidate_refinement.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/candidate_refinement.launch) | 设置精修参数、选用源/地图/预测话题，按参数启动 CV 节点及候选节点。 |
| [src/dynamic_obstacle_sim/launch/obstacle_frame_bridge.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/obstacle_frame_bridge.launch) | 设置障碍源/目标坐标和输出话题，启动坐标桥。 |
| [src/dynamic_obstacle_sim/launch/dynamic_obstacles.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/dynamic_obstacles.launch) | 通用运动场景入口；加载 dynamic_obstacle_sim 下的场景配置并启动生成器。 |
| [src/dynamic_obstacle_sim/launch/alignment_check.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/alignment_check.launch) | 障碍对齐检查组合入口。 |
| [src/dynamic_obstacle_sim/launch/cv_prediction.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/cv_prediction.launch)<br>[src/dynamic_obstacle_sim/launch/cv_prediction_demo.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/cv_prediction_demo.launch) | CV 节点入口与配套演示组合。 |
| [src/dynamic_obstacle_sim/launch/collision_monitor.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/collision_monitor.launch)<br>[src/dynamic_obstacle_sim/launch/collision_monitor_demo.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/collision_monitor_demo.launch) | 只读碰撞监测入口与人工 fixture 演示。 |
| [src/dynamic_obstacle_sim/launch/candidate_refinement_demo.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/candidate_refinement_demo.launch)<br>[src/dynamic_obstacle_sim/launch/static_candidate_demo.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/static_candidate_demo.launch) | 候选精修/静态候选的人工输入演示入口，区别于真实 EGO 影子链。 |
| [src/dynamic_obstacle_sim/config/truth_crossing.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/truth_crossing.yaml) | 当前真值入口障碍配置：x=2，y=-2，z=0.8，vy=0.5；100 Hz 更新、20 Hz 观测、噪声、尺寸及半径。duration/loop 可被 launch 覆盖。 |
| [src/dynamic_obstacle_sim/config/cv_prediction.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/cv_prediction.yaml) | CV 默认历史窗口、最低样本数、间隔、时效和发布频率；文件内 horizon=2 s，Step6 launch 覆盖为 5 s。 |
| [src/dynamic_obstacle_sim/config/static_prior.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/static_prior.yaml) | 有限先验区域、几何额外余量、机体模型及被排除但必须有观测的动态模型清单。 |
| [src/dynamic_obstacle_sim/config/crossing.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/crossing.yaml)<br>[src/dynamic_obstacle_sim/config/head_on.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/head_on.yaml)<br>[src/dynamic_obstacle_sim/config/acceleration.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/acceleration.yaml)<br>[src/dynamic_obstacle_sim/config/sharp_turn.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/sharp_turn.yaml)<br>[src/dynamic_obstacle_sim/config/all_motions.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/all_motions.yaml) | 通用运动场景参数，各自定义障碍起点、速度/加速度/转弯等；不是当前真值入口同时加载的五份配置。 |
| [src/dynamic_obstacle_sim/config/alignment_check.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/alignment_check.yaml)<br>[src/dynamic_obstacle_sim/config/alignment_candidate_20261028.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/alignment_candidate_20261028.yaml)<br>[src/dynamic_obstacle_sim/config/cv_crossing_check.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/cv_crossing_check.yaml) | 分阶段对齐/预测验证场景与历史变换候选。历史候选不应自动视为当前会话标定。 |
| [src/dynamic_obstacle_sim/config/truth_shadow.rviz](D:/ego-planner/src/dynamic_obstacle_sim/config/truth_shadow.rviz) | 当前 sim_world 显示配置：深度、地图、实时源/候选和状态；历史通过结果默认与实时结果区分。 |
| [src/dynamic_obstacle_sim/models/iris_fusion_truth.sdf](D:/ego-planner/src/dynamic_obstacle_sim/models/iris_fusion_truth.sdf) | 组合机体、D435i 和真值插件，当前主入口选择它。 |
| [src/dynamic_obstacle_sim/models/iris_fusion_imu_bias_check.sdf](D:/ego-planner/src/dynamic_obstacle_sim/models/iris_fusion_imu_bias_check.sdf) | 较早的无注入偏置检查组合模型，不包含当前真值插件组合用途。 |
| [src/dynamic_obstacle_sim/models/iris2_imu_bias_check/model.sdf](D:/ego-planner/src/dynamic_obstacle_sim/models/iris2_imu_bias_check/model.sdf)<br>[src/dynamic_obstacle_sim/models/iris2_imu_bias_check/model.config](D:/ego-planner/src/dynamic_obstacle_sim/models/iris2_imu_bias_check/model.config) | 本地飞机动力学/传感器模型和 Gazebo 模型元信息，被真值组合模型引用。 |
| [src/dynamic_obstacle_sim/models/dynamic_box/model.sdf](D:/ego-planner/src/dynamic_obstacle_sim/models/dynamic_box/model.sdf) | 动态方块模板，生成器按场景调整模型名称与尺寸。 |
| [src/dynamic_obstacle_sim/requirements-candidate.txt](D:/ego-planner/src/dynamic_obstacle_sim/requirements-candidate.txt) | NumPy、SciPy、OSQP 版本约束，匹配既有 planenv/Noetic 运行方式。 |
| [src/dynamic_obstacle_sim/setup.py](D:/ego-planner/src/dynamic_obstacle_sim/setup.py) | 声明 dynamic_obstacle_sim 的 Python 包安装映射；供 catkin_python_setup 使用。 |

| 文件 | 具体职责 |
| --- | --- |
| [src/proposal_a_gazebo_env/launch/px4_room_fixed.launch](D:/ego-planner/src/proposal_a_gazebo_env/launch/px4_room_fixed.launch) | 转接到外部 PX4 自定义 launch，传入 world、飞机 SDF 和初始位置，设置仿真时间。 |
| [src/proposal_a_gazebo_env/launch/room.launch](D:/ego-planner/src/proposal_a_gazebo_env/launch/room.launch) | 房间环境的独立启动入口；不是当前完整组合入口的名称。 |
| [src/proposal_a_gazebo_env/launch/dynamic_obstacles.launch](D:/ego-planner/src/proposal_a_gazebo_env/launch/dynamic_obstacles.launch) | 房间版障碍场景入口。与 dynamic_obstacle_sim 下同名文件用途相近但加载的配置不同。 |
| [src/proposal_a_gazebo_env/launch/obstacles.launch](D:/ego-planner/src/proposal_a_gazebo_env/launch/obstacles.launch) | 早期房间混合障碍入口。mixed 场景直接在 launch 中定义五个障碍，其他场景加载房间 YAML；不是当前真值 session 的障碍入口。 |
| [src/proposal_a_gazebo_env/launch/offboard.launch](D:/ego-planner/src/proposal_a_gazebo_env/launch/offboard.launch) | 早期独立 offboard 示例入口。 |
| [src/proposal_a_gazebo_env/scripts/offb_node.py](D:/ego-planner/src/proposal_a_gazebo_env/scripts/offb_node.py) | 简单 MAVROS OFFBOARD 示例，直接发布 setpoint_position，处理解锁/模式切换；不是候选执行器。 |
| [src/proposal_a_gazebo_env/scripts/px4_keyboard_control.py](D:/ego-planner/src/proposal_a_gazebo_env/scripts/px4_keyboard_control.py) | 独立键盘遥控：起飞、位置增量、保持、航向及受限姿态脉冲等；没有规划避障，不属于当前默认控制链。 |
| [src/proposal_a_gazebo_env/config/crossing.yaml](D:/ego-planner/src/proposal_a_gazebo_env/config/crossing.yaml)<br>[src/proposal_a_gazebo_env/config/mixed.yaml](D:/ego-planner/src/proposal_a_gazebo_env/config/mixed.yaml)<br>[src/proposal_a_gazebo_env/config/static.yaml](D:/ego-planner/src/proposal_a_gazebo_env/config/static.yaml) | 房间版横穿、多运动混合、静态障碍参数。当前新真值入口使用另一份 truth_crossing.yaml。 |
| [src/proposal_a_gazebo_env/worlds/11_room_only.world](D:/ego-planner/src/proposal_a_gazebo_env/worlds/11_room_only.world) | 当前组合入口选用的房间 world；飞机由 PX4 仿真入口另行加载。 |
| [src/proposal_a_gazebo_env/worlds/11.world](D:/ego-planner/src/proposal_a_gazebo_env/worlds/11.world)<br>[src/proposal_a_gazebo_env/worlds/indoor_room.world](D:/ego-planner/src/proposal_a_gazebo_env/worlds/indoor_room.world) | 其他保留 world 场景，不会由当前默认入口同时加载。 |

| 文件 | 具体职责 |
| --- | --- |
| [src/planner/plan_manage/launch/simple_run.launch](D:/ego-planner/src/planner/plan_manage/launch/simple_run.launch)<br>[src/planner/plan_manage/launch/run_in_sim.launch](D:/ego-planner/src/planner/plan_manage/launch/run_in_sim.launch)<br>[src/planner/plan_manage/launch/simulator.xml](D:/ego-planner/src/planner/plan_manage/launch/simulator.xml) | 上游 SO3/点云仿真链入口与组合文件：mockamap、SO3 控制/动力学、模拟传感器、原 EGO 等，不走当前 PX4 真值链。 |
| [src/planner/plan_manage/launch/advanced_param.xml](D:/ego-planner/src/planner/plan_manage/launch/advanced_param.xml) | 上游演示的 EGO 参数模板；当前桥接流程主要加载 ego_px4_static_bridge/config/planner.yaml。 |
| [src/planner/plan_manage/launch/rviz.launch](D:/ego-planner/src/planner/plan_manage/launch/rviz.launch)<br>[src/planner/plan_manage/launch/default.rviz](D:/ego-planner/src/planner/plan_manage/launch/default.rviz) | 原 EGO 演示的可视化入口与显示配置。 |

每个包中的 CMakeLists.txt 决定编译哪些 .cpp、生成哪些消息、安装哪些脚本/配置；package.xml 声明 ROS 依赖。它们不是重复模板，可以包含不同依赖和目标。dynamic_obstacle_sim 的 CMake 还生成 Gazebo 插件，quadrotor_msgs 的 CMake 还编译消息编解码库。

## 8 测试文件分别检查什么

这些文件用于验证模块行为，不由在线 launch 执行。fixture/ROS 替身测试不能代替现场 Gazebo/PX4 联调。

| 文件 | 具体职责 |
| --- | --- |
| [src/dynamic_obstacle_sim/tests/test_dynamic_input.py](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_dynamic_input.py) | 生成器、运动/往返/保持、观测与输入适配相关边界。 |
| [src/dynamic_obstacle_sim/tests/test_alignment_markers.py](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_alignment_markers.py) | 对齐可视化消息、显示与过期清理行为。 |
| [src/dynamic_obstacle_sim/tests/test_frame_alignment_probe.py](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_frame_alignment_probe.py) | world/map 探测与标定数据处理。 |
| [src/dynamic_obstacle_sim/tests/test_cv_predictor.py](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_cv_predictor.py) | 历史窗口、因果预测、时间推进、预热、失效和回合重置。 |
| [src/dynamic_obstacle_sim/tests/test_collision_monitor.py](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_collision_monitor.py) | 样条/预测输入校验、名义间隙、连续窗口与无效状态。 |
| [src/dynamic_obstacle_sim/tests/test_candidate_refiner.py](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_candidate_refiner.py) | 窗口和曲线保持、优化约束、静态/动态候选、局部停车、发布/显示/记录等回归行为。 |
| [src/dynamic_obstacle_sim/tests/test_static_free_space.py](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_static_free_space.py) | 三态网格、机体余量、自由走廊、连续静态验证和诊断。 |
| [src/dynamic_obstacle_sim/tests/test_static_prior.py](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_static_prior.py) | 静态几何解析、范围栅格化、融合、来源标记与后台核查行为。 |
| [src/dynamic_obstacle_sim/tests/test_shadow_source.py](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_shadow_source.py) | 实测起点、局部子目标/绕行、源全曲线检查、时间缩放、请求会话。 |
| [src/dynamic_obstacle_sim/tests/test_geometry_check.py](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_geometry_check.py) | 标定几何、相机/深度关系及可见面等校验。 |
| [src/dynamic_obstacle_sim/tests/test_geometry_replay.py](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_geometry_replay.py) | 已保存几何数据的离线分析/回放行为。 |
| [src/dynamic_obstacle_sim/tests/test_step6_inputs.py](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_step6_inputs.py) | Step6 输入检查和有效性判断。 |
| [src/dynamic_obstacle_sim/tests/test_truth_input.py](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_truth_input.py) | 真值状态缓冲、图像时刻插值、外参/会话/时效门槛及真值检查相关行为。 |
| [src/dynamic_obstacle_sim/tests/test_voxel_snapshot_policy.cpp](D:/ego-planner/src/dynamic_obstacle_sim/tests/test_voxel_snapshot_policy.cpp) | 不依赖整套 ROS 运行的快照三态分类与深度有效性规则测试。 |

## 9 上游仿真与工具代码

这些代码大部分属于原 EGO 演示，当前 step6_truth.launch 未启动其节点。quadrotor_msgs 仍被当前控制链使用，不能将整个 uav_simulator 简单视为无关目录。

| 文件 | 具体职责 |
| --- | --- |
| [src/uav_simulator/map_generator/src/random_forest_sensing.cpp](D:/ego-planner/src/uav_simulator/map_generator/src/random_forest_sensing.cpp) | 随机障碍/森林点云地图生成与局部感知发布，供上游仿真场景使用。 |
| [src/uav_simulator/mockamap/src/mockamap.cpp](D:/ego-planner/src/uav_simulator/mockamap/src/mockamap.cpp) | mockamap ROS 节点入口，读取地图生成参数并发布模拟点云。 |
| [src/uav_simulator/mockamap/src/maps.cpp](D:/ego-planner/src/uav_simulator/mockamap/src/maps.cpp)<br>[src/uav_simulator/mockamap/include/maps.hpp](D:/ego-planner/src/uav_simulator/mockamap/include/maps.hpp) | 模拟地图构造接口和实现，生成不同类型的随机障碍地图。 |
| [src/uav_simulator/mockamap/src/perlinnoise.cpp](D:/ego-planner/src/uav_simulator/mockamap/src/perlinnoise.cpp)<br>[src/uav_simulator/mockamap/include/perlinnoise.hpp](D:/ego-planner/src/uav_simulator/mockamap/include/perlinnoise.hpp) | Perlin 噪声生成器，供 mockamap 构造随机空间结构。 |
| [src/uav_simulator/mockamap/src/ces_randommap.cpp](D:/ego-planner/src/uav_simulator/mockamap/src/ces_randommap.cpp) | mockamap 中的随机障碍/场景构造实现。 |
| [src/uav_simulator/local_sensing/src/pointcloud_render_node.cpp](D:/ego-planner/src/uav_simulator/local_sensing/src/pointcloud_render_node.cpp) | 当前 local_sensing 默认无 CUDA 分支：依据点云地图和机体位姿模拟局部可见点云，编译目标仍叫 pcl_render_node。 |
| [src/uav_simulator/local_sensing/src/pcl_render_node.cpp](D:/ego-planner/src/uav_simulator/local_sensing/src/pcl_render_node.cpp) | 可选 CUDA 分支的点云/深度渲染 ROS 包装；ENABLE_CUDA=true 时替换默认实现。 |
| [src/uav_simulator/local_sensing/src/depth_render.cu](D:/ego-planner/src/uav_simulator/local_sensing/src/depth_render.cu)<br>[src/uav_simulator/local_sensing/src/depth_render.cuh](D:/ego-planner/src/uav_simulator/local_sensing/src/depth_render.cuh) | GPU 深度渲染实现与接口，服务于可选 CUDA 分支。 |
| [src/uav_simulator/local_sensing/src/device_image.cuh](D:/ego-planner/src/uav_simulator/local_sensing/src/device_image.cuh) | CUDA 图像缓存/设备访问辅助。 |
| [src/uav_simulator/local_sensing/src/cuda_exception.cuh](D:/ego-planner/src/uav_simulator/local_sensing/src/cuda_exception.cuh) | CUDA 调用错误处理辅助。 |
| [src/uav_simulator/local_sensing/src/helper_math.h](D:/ego-planner/src/uav_simulator/local_sensing/src/helper_math.h) | CUDA 向量数学辅助。 |
| [src/uav_simulator/local_sensing/src/euroc.cpp](D:/ego-planner/src/uav_simulator/local_sensing/src/euroc.cpp) | 保留的 EuRoC 数据/位姿与渲染实验代码；当前 local_sensing 的 CMake 主目标未选择它。 |
| [src/uav_simulator/local_sensing/src/csv_convert.py](D:/ego-planner/src/uav_simulator/local_sensing/src/csv_convert.py) | 保留的 EuRoC CSV 转换脚本，含历史数据路径；不参与当前运行。 |
| [src/uav_simulator/local_sensing/src/AlignError.h](D:/ego-planner/src/uav_simulator/local_sensing/src/AlignError.h) | 相机/激光等坐标对齐的 Ceres 残差定义，属于保留实验辅助。 |
| [src/uav_simulator/local_sensing/src/ceres_extensions.h](D:/ego-planner/src/uav_simulator/local_sensing/src/ceres_extensions.h) | Ceres 四元数局部参数化等辅助。 |
| [src/uav_simulator/local_sensing/src/empty.cpp](D:/ego-planner/src/uav_simulator/local_sensing/src/empty.cpp)<br>[src/uav_simulator/local_sensing/src/empty.h](D:/ego-planner/src/uav_simulator/local_sensing/src/empty.h) | 保留的空占位实现/头文件，没有当前主链业务逻辑。 |
| [src/uav_simulator/so3_control/src/SO3Control.cpp](D:/ego-planner/src/uav_simulator/so3_control/src/SO3Control.cpp)<br>[src/uav_simulator/so3_control/include/so3_control/SO3Control.h](D:/ego-planner/src/uav_simulator/so3_control/include/so3_control/SO3Control.h) | 上游 SO3 位置/姿态控制算法，将期望状态与当前状态转换为控制量。 |
| [src/uav_simulator/so3_control/src/so3_control_nodelet.cpp](D:/ego-planner/src/uav_simulator/so3_control/src/so3_control_nodelet.cpp) | SO3 控制器的 ROS nodelet 接口，连接里程计、PositionCommand 与 SO3Command。 |
| [src/uav_simulator/so3_control/src/control_example.cpp](D:/ego-planner/src/uav_simulator/so3_control/src/control_example.cpp) | SO3 控制使用示例。 |
| [src/uav_simulator/so3_quadrotor_simulator/src/quadrotor_simulator_so3.cpp](D:/ego-planner/src/uav_simulator/so3_quadrotor_simulator/src/quadrotor_simulator_so3.cpp) | 上游四旋翼仿真节点，把 SO3 控制指令作用于动力学模型并发布模拟状态；当前由 PX4/Gazebo 替代其运行角色。 |
| [src/uav_simulator/so3_quadrotor_simulator/src/dynamics/Quadrotor.cpp](D:/ego-planner/src/uav_simulator/so3_quadrotor_simulator/src/dynamics/Quadrotor.cpp)<br>[src/uav_simulator/so3_quadrotor_simulator/include/quadrotor_simulator/Quadrotor.h](D:/ego-planner/src/uav_simulator/so3_quadrotor_simulator/include/quadrotor_simulator/Quadrotor.h) | 四旋翼刚体动力学状态与数值积分接口。 |
| [src/uav_simulator/so3_quadrotor_simulator/src/test_dynamics/test_dynamics.cpp](D:/ego-planner/src/uav_simulator/so3_quadrotor_simulator/src/test_dynamics/test_dynamics.cpp) | 动力学测试/实验程序，非当前主入口。 |
| [src/uav_simulator/Utils/waypoint_generator/src/waypoint_generator.cpp](D:/ego-planner/src/uav_simulator/Utils/waypoint_generator/src/waypoint_generator.cpp) | 上游目标/航点 ROS 节点；当前桥接链由 state_camera_bridge 或源管理器完成目标转换，不需要启动它来提供同名话题。 |
| [src/uav_simulator/Utils/waypoint_generator/src/sample_waypoints.h](D:/ego-planner/src/uav_simulator/Utils/waypoint_generator/src/sample_waypoints.h) | 上游演示的预置/示例航点数据与辅助。 |
| [src/uav_simulator/Utils/odom_visualization/src/odom_visualization.cpp](D:/ego-planner/src/uav_simulator/Utils/odom_visualization/src/odom_visualization.cpp) | 里程计、轨迹和机体模型等 RViz 可视化。 |
| [src/uav_simulator/Utils/pose_utils/src/pose_utils.cpp](D:/ego-planner/src/uav_simulator/Utils/pose_utils/src/pose_utils.cpp)<br>[src/uav_simulator/Utils/pose_utils/include/pose_utils.h](D:/ego-planner/src/uav_simulator/Utils/pose_utils/include/pose_utils.h) | 位姿、旋转和坐标转换数学工具库，服务上游仿真/显示工具。 |
| [src/uav_simulator/Utils/uav_utils/include/uav_utils/geometry_utils.h](D:/ego-planner/src/uav_simulator/Utils/uav_utils/include/uav_utils/geometry_utils.h) | 几何与旋转等通用数学辅助。 |
| [src/uav_simulator/Utils/uav_utils/include/uav_utils/converters.h](D:/ego-planner/src/uav_simulator/Utils/uav_utils/include/uav_utils/converters.h) | Eigen/ROS 等数据表示转换辅助。 |
| [src/uav_simulator/Utils/uav_utils/include/uav_utils/utils.h](D:/ego-planner/src/uav_simulator/Utils/uav_utils/include/uav_utils/utils.h) | 通用 UAV 辅助接口的汇总。 |
| [src/uav_simulator/Utils/uav_utils/src/uav_utils_test.cpp](D:/ego-planner/src/uav_simulator/Utils/uav_utils/src/uav_utils_test.cpp) | 上述工具库测试。 |
| [src/uav_simulator/Utils/uav_utils/scripts/odom_to_euler.py](D:/ego-planner/src/uav_simulator/Utils/uav_utils/scripts/odom_to_euler.py) | 将里程计姿态转换为欧拉角的诊断工具。 |
| [src/uav_simulator/Utils/uav_utils/scripts/send_odom.py](D:/ego-planner/src/uav_simulator/Utils/uav_utils/scripts/send_odom.py) | 发送测试里程计的工具。 |
| [src/uav_simulator/Utils/uav_utils/scripts/tf_assist.py](D:/ego-planner/src/uav_simulator/Utils/uav_utils/scripts/tf_assist.py) | 位姿/TF 发布与转换辅助工具。 |
| [src/uav_simulator/Utils/uav_utils/scripts/topic_statistics.py](D:/ego-planner/src/uav_simulator/Utils/uav_utils/scripts/topic_statistics.py) | ROS 话题统计辅助工具。 |
| [src/uav_simulator/Utils/quadrotor_msgs/src/encode_msgs.cpp](D:/ego-planner/src/uav_simulator/Utils/quadrotor_msgs/src/encode_msgs.cpp)<br>[src/uav_simulator/Utils/quadrotor_msgs/include/quadrotor_msgs/encode_msgs.h](D:/ego-planner/src/uav_simulator/Utils/quadrotor_msgs/include/quadrotor_msgs/encode_msgs.h) | 四旋翼通信消息编码库；当前 CMake 仍编译。 |
| [src/uav_simulator/Utils/quadrotor_msgs/src/decode_msgs.cpp](D:/ego-planner/src/uav_simulator/Utils/quadrotor_msgs/src/decode_msgs.cpp)<br>[src/uav_simulator/Utils/quadrotor_msgs/include/quadrotor_msgs/decode_msgs.h](D:/ego-planner/src/uav_simulator/Utils/quadrotor_msgs/include/quadrotor_msgs/decode_msgs.h) | 对应通信消息解码库。 |
| [src/uav_simulator/Utils/quadrotor_msgs/include/quadrotor_msgs/comm_types.h](D:/ego-planner/src/uav_simulator/Utils/quadrotor_msgs/include/quadrotor_msgs/comm_types.h) | 编码/解码共享的通信数据结构。 |
| [src/uav_simulator/Utils/quadrotor_msgs/src/quadrotor_msgs/__init__.py](D:/ego-planner/src/uav_simulator/Utils/quadrotor_msgs/src/quadrotor_msgs/__init__.py) | 保留的 Python 消息包入口。规范消息生成由 Catkin 从 msg 定义完成。 |
| [src/uav_simulator/Utils/multi_map_server/include/multi_map_server/Map2D.h](D:/ego-planner/src/uav_simulator/Utils/multi_map_server/include/multi_map_server/Map2D.h)<br>[src/uav_simulator/Utils/multi_map_server/include/multi_map_server/Map3D.h](D:/ego-planner/src/uav_simulator/Utils/multi_map_server/include/multi_map_server/Map3D.h) | 上游二维/三维分块地图数据结构。 |
| [src/uav_simulator/Utils/multi_map_server/src/multi_map_visualization.cc](D:/ego-planner/src/uav_simulator/Utils/multi_map_server/src/multi_map_visualization.cc) | 上游多地图消息的显示节点。 |
| [src/uav_simulator/Utils/multi_map_server/src/unused/multi_map_server.cc](D:/ego-planner/src/uav_simulator/Utils/multi_map_server/src/unused/multi_map_server.cc) | 明确放在 unused 目录的旧地图服务器实现，接收扫描/地图并组织多地图输出；当前 CMake 未启用它。 |
| [src/uav_simulator/Utils/multi_map_server/src/multi_map_server/__init__.py](D:/ego-planner/src/uav_simulator/Utils/multi_map_server/src/multi_map_server/__init__.py) | 保留的 Python 多地图消息包入口。 |
| [src/uav_simulator/Utils/rviz_plugins/src/goal_tool.cpp](D:/ego-planner/src/uav_simulator/Utils/rviz_plugins/src/goal_tool.cpp)<br>[src/uav_simulator/Utils/rviz_plugins/src/goal_tool.h](D:/ego-planner/src/uav_simulator/Utils/rviz_plugins/src/goal_tool.h) | 上游 RViz 目标交互工具。 |
| [src/uav_simulator/Utils/rviz_plugins/src/pose_tool.cpp](D:/ego-planner/src/uav_simulator/Utils/rviz_plugins/src/pose_tool.cpp)<br>[src/uav_simulator/Utils/rviz_plugins/src/pose_tool.h](D:/ego-planner/src/uav_simulator/Utils/rviz_plugins/src/pose_tool.h) | 上游 RViz 位姿交互工具基础。 |
| [src/uav_simulator/Utils/rviz_plugins/src/probmap_display.cpp](D:/ego-planner/src/uav_simulator/Utils/rviz_plugins/src/probmap_display.cpp)<br>[src/uav_simulator/Utils/rviz_plugins/src/probmap_display.h](D:/ego-planner/src/uav_simulator/Utils/rviz_plugins/src/probmap_display.h) | 上游概率地图显示插件。 |
| [src/uav_simulator/Utils/rviz_plugins/src/multi_probmap_display.cpp](D:/ego-planner/src/uav_simulator/Utils/rviz_plugins/src/multi_probmap_display.cpp)<br>[src/uav_simulator/Utils/rviz_plugins/src/multi_probmap_display.h](D:/ego-planner/src/uav_simulator/Utils/rviz_plugins/src/multi_probmap_display.h) | 上游多概率地图显示插件。 |
| [src/uav_simulator/Utils/rviz_plugins/src/aerialmap_display.cpp](D:/ego-planner/src/uav_simulator/Utils/rviz_plugins/src/aerialmap_display.cpp)<br>[src/uav_simulator/Utils/rviz_plugins/src/aerialmap_display.h](D:/ego-planner/src/uav_simulator/Utils/rviz_plugins/src/aerialmap_display.h) | 上游地图影像显示插件。 |
| [src/uav_simulator/Utils/rviz_plugins/src/gamelikeinput.cpp](D:/ego-planner/src/uav_simulator/Utils/rviz_plugins/src/gamelikeinput.cpp)<br>[src/uav_simulator/Utils/rviz_plugins/src/gamelikeinput.hpp](D:/ego-planner/src/uav_simulator/Utils/rviz_plugins/src/gamelikeinput.hpp) | 保留的游戏式 RViz 交互实验代码；当前插件 CMake 列出的 SOURCE_FILES 未包括该 cpp。 |

另外：

- [so3_quadrotor_simulator/include/ode](D:/ego-planner/src/uav_simulator/so3_quadrotor_simulator/include/ode) 是随仓库保留的第三方数值积分库，含自身示例、测试和性能脚本。它们不是 Step6 算法流程中的独立模块。
- [quadrotor_msgs 的 Python msg 目录](D:/ego-planner/src/uav_simulator/Utils/quadrotor_msgs/src/quadrotor_msgs/msg) 与 [multi_map_server 的 Python msg 目录](D:/ego-planner/src/uav_simulator/Utils/multi_map_server/src/multi_map_server/msg) 是消息序列化绑定，不包含规划决策逻辑；以对应 .msg 定义为数据含义来源。
- [cmake_utils](D:/ego-planner/src/uav_simulator/Utils/cmake_utils) 提供历史构建辅助，不是在线节点。
- 各包其他 .msg/.srv/.cfg、插件描述 XML、launch 和参数文件负责接口/配置。它们不能仅因没有 main() 就被判为无用。
- [artifacts](D:/ego-planner/artifacts) 中的 analyze、validate、replay 等脚本属于对应实验结果的分析过程；当前主入口不自动运行它们。它们与在线算法同名/相似，也不意味着应覆盖在线代码。

## 10 建议按什么顺序阅读源码

先读 [step6_truth.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/step6_truth.launch) 和 [step6_truth_session.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/step6_truth_session.launch)，确认真实启动关系；再读 gazebo_truth_bridge.py、grid_map.cpp、static_prior_map.py，弄清输入和地图。

随后读 dynamic_obstacle_generator.py、obstacle_frame_bridge.py、cv_predictor.py，弄清障碍数据；再沿 dynamic_candidate_refiner.py → shadow_source.py → ego_replan_fsm.cpp → planner_manager.cpp → bspline_optimizer.cpp 理解源轨迹。

最后读 candidate_refiner.py、static_free_space.py、collision_monitor.py 和 check_step6_truth.py，了解候选如何优化、何时拒绝、怎样统计结果。需要了解实际飞行时，再读 traj_server.cpp、offboard_bridge.py、mission_panel.py。

