# 系统架构与方案 A 的接口差距

以下为 2026-12-15 工作树。按 [当前基线](CURRENT_STATUS.md) 读源码。原 [代码索引](code_file_index_20261124.md)、[操作流程](current_workflow_20261124.md) 用于追溯早期步骤。方案 A 第 8 节列出的是目标接口。

## 当前 SITL 数据流

[Stage G 入口](../src/dynamic_obstacle_sim/launch/stage_G_tracking_sitl.launch) 包含 [全链路](../src/dynamic_obstacle_sim/launch/dynamic_candidate_sitl_full.launch) 和 [候选执行](../src/dynamic_obstacle_sim/launch/dynamic_candidate_sitl.launch)。区分 launch 默认的 controller_test 与各 run 的 conditions.json。T3 使用 governed，启动入口关闭自动生成器，随后 [任务脚本](../src/dynamic_obstacle_sim/tools/stage_G_mission.py) 单独配置动态物体。

| 环节 | 实际入口和数据 | 核查重点 |
| --- | --- | --- |
| 输入 | [影子规划 launch](../src/dynamic_obstacle_sim/launch/ego_static_candidate_shadow.launch) 按 visual_input 选择预测来源。[视觉跟踪](../src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/visual_tracking.py) 的 VisualTracker 更新状态与协方差，管理丢失和预测。[CVPredictor](../src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/cv_predictor.py) 依据历史位置、速度外推到查询时间加偏移 | 分开保存观测时刻、预测时刻、坐标系、对象 ID、有效状态和预测时域。仿真真值单独评价 |
| 地图 | [GridMap](../src/planner/plan_env/src/grid_map.cpp) 有对象归属、表面证据与快照发布。优化路径可独立运行 collision_map_node。Python [静态域](../src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_free_space.py) 读取快照并检查 Bézier 凸包 | 保留地图 ID、revision、采集时间与 scene 身份。策略 occupied_only_unknown_allowed 允许未知体素，不能据此证明未知区域实际自由。参见 [历史策略](unknown_space_and_dynamic_occupancy_20261127.md) |
| 源轨迹 | [FSM](../src/planner/plan_manage/src/ego_replan_fsm.cpp) 的 shadow_single_plan 与 [manager](../src/planner/plan_manage/src/planner_manager.cpp) 的 source_geometry_retime 生成源提案，后者限影子模式。输出 /ego_shadow/bspline | 源提案的时间缩放、节点和起始状态要与精修输入重新对齐。源轨迹通过自身检查不产生执行许可 |
| 候选 | [Refiner.refine / verify](../src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/candidate_refiner.py) 在参考通过时可直接返回。否则构造稀疏 QP、按种子求解、检查原单位残差并复验。参考可来自 [governed_reference](../src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/tracking_reference.py) | 核对节点、起点位置速度加速度、终端要求、导数控制点、静态域及完整预测窗口。分别统计参考分支和实际求解 |
| 提交与备用 | [节点](../src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py) 的 tick、await_prior_activation、submission_transaction 管理时隙、确认和最新输入复核。[BackupManager](../src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/candidate_fallback.py) 准备并在取用时检查备用 | 区分求解与提交时地图、预测版本，跟踪旧段、制动、撤销、超期及拒绝后的实际行为 |
| 输出 | [许可消息](../src/planner/plan_manage/msg/CandidateExecutionPermit.msg) 携带候选 ID、目标 epoch、有效区间、地图版本和预测戳。[traj_server](../src/planner/plan_manage/src/traj_server.cpp) 按 ROS 时间推进，另有 5 ms 墙钟轮询。[控制桥](../src/ego_px4_static_bridge/scripts/offboard_bridge.py) 校验许可和跟踪状态，向 MAVROS 输出 | 从 trajectory、execution_permit、cancel_before_id 对齐激活 ACK、/ego_dynamic/position_cmd、桥状态、实际设定点、里程计和 PX4 模式。排队、激活与实际执行分别计数 |

## 研究接口核对

1. **C1** 需要先锁定执行起点、时间网格与对象集合，完整重放冻结的宽度规则，再读取未来真值计算联合分数。当前预测与地图消息提供部分输入。未见 [第 8 节](PROPOSAL.md) 所列独立 dynamic_risk_planner 包、联合证书加载或预测管哈希核对链。
2. **C2** 现有求解器记录 dual_res，工作区复用会重置对偶初值。未见从动态约束行提取乘子、校正缩放、按对象及段汇总、有限次投影形成正管宽的路径。恢复代理与执行备用是两个不同问题。
3. **C3** 见 candidate_refiner.py 的 constraint_generation，逐控制点使用 centers@normal、AABB 支持量及固定余量，是相对 Bézier 几何。方案 A §4.4 要求同段共享预测中心支持上界、固定校准半径及实体与执行余量。两种表达未证明等价。现有实现也不足以认定完成了方案 B 对照。
4. [collision_monitor.assess](../src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/collision_monitor.py) 对模型断点分段，从相邻端点净距较小值扣除速度和尺寸变化界乘半间隔及数值量，得到名义连续下界。它约束给定预测模型下的净距。C1 还需真实残差变化界与测量误差，C3 还需全组合及实际执行条件。
5. 未来接入时按 [数据协议](DATA_PROTOCOL.md) 绑定场景、冻结规则、证书、轨迹与执行区间。对旧轨迹和回退按实际执行段重新检查。原稿拟用独立 C++ 包，现有 Python 节点如何迁移及验证等价性仍待明确，见 [决策](DECISIONS.md)。
