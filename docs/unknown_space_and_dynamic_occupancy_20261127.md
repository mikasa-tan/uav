# 未知空间放行与动态障碍占据残留核查

日期：2026-11-27。本轮按用户要求修改未知空间规则，并核查深度地图的动态占据记忆。没有进行新的 ROS/Gazebo 在线运行。

## 1. 已实施的静态检查规则

统一采用 `occupied_only_unknown_allowed`：在有效地图范围内，未知 `-1` 与自由 `0` 都可供规划；占据 `100` 仍需避让。机体尺寸、静态间距、地图边界、输入有效性和时效检查继续生效。

这一规则同时作用于起点、局部子目标/绕行搜索、完整源轨迹检查、候选静态走廊、候选连续复核以及发布前最新地图复核。只删除起点异常会在后续检查中再次遇到未知空间，因此修改统一放在共用的 `FreeGrid` 中。

地图的原始观测没有改写：未知格仍为 `-1`，诊断中的未知数量仍保留；运行入口仍只接收原始深度证据，不接 Gazebo 静态先验。这里统一的是未知空间处理原则，并非让 Python 检查与 C++ EGO 所有占据阈值和包络算法完全相同。

主要文件：

| 文件 | 改动 |
|---|---|
| [static_free_space.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/static_free_space.py) | 仅对占据格及地图外部施加包络阻挡；原始三态格子不变；成功/失败原因不再声称证明已知自由。 |
| [shadow_source.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/shadow_source.py) | 起点、绕行和整条源检查复用新规则；拒绝原因改为占据或边界冲突。仍保留原有局部子目标和悬停源适配。 |
| [dynamic_candidate_refiner.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py) | 求解明细、源状态标记静态策略；子目标记录改用 `planning_subgoal`。候选走廊和发布前复核通过共用网格采用新规则。 |
| [check_step6_free_space.py](D:/ego-planner/src/dynamic_obstacle_sim/tools/check_step6_free_space.py)、[check_step6_truth.py](D:/ego-planner/src/dynamic_obstacle_sim/tools/check_step6_truth.py) | 区分已知自由与无记录占据，记录策略，不把未知放行误写成观测证明。 |

新日志的解释：

- `static_policy=occupied_only_unknown_allowed`。
- `start_body_known_free`：仍按原始计数判断，未知不为零时为 false。这是观测覆盖诊断，不是放行门槛。
- `start_body_collision_free`：在现有地图中，机体包络没有占据冲突且没有越界。它允许未知，因此可能与上一字段同时呈现 true/false。
- 独立检查工具的成功原因改为 `OCCUPIED_CLEAR_CHANNEL_READY`。
- 静态复核成功原因改为 `continuous_occupied_clear_hulls_unknown_allowed`。
- 源状态和独立工具的 `observed_subgoal` 改名为 `planning_subgoal`，避免误称已经观察到的通道。
- `static_verified=true` 现在仅表示通过现有占据地图的检查，不表示已经观测到整条通道自由，也不证明未知区域内没有未观测障碍。

这解除的是 `start_body_not_observed_free` 这一类未知空间阻塞。真实占据、残留占据、地图边界、预测过期、QP 不可行等仍可导致没有候选。主流程继续为影子规划，未接通候选飞行执行。

## 2. 动态障碍是否会留下占据

代码结论：会存在残留的条件。当前没有动态物体分割/剔除，也没有按障碍身份清除历史占据的链路；不能把该地图称为已分离动态物体的纯静态地图。现有两个 JSON 只有诊断和汇总，不能据此定位现场残影的每个体素或测量残留时长。

### 当前帧点与累积地图不同

1. [gazebo_truth_bridge.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/gazebo_truth_bridge.py:103) 配对图像时间的相机位姿，然后原样转发深度图，没有去除动态物体像素。
2. [grid_map.cpp](D:/ego-planner/src/planner/plan_env/src/grid_map.cpp:228) 每次投影前重置当前有效投影点数量。这一帧的投影点不是不断追加的历史点集合。
3. 同文件的 `raycastProcess()` 将深度命中与射线穿过的区域融合进持久占据数组。动态物体表面与静态物体表面在此没有身份区别。
4. [publishMap()](D:/ego-planner/src/planner/plan_env/src/grid_map.cpp:903) 按累积占据阈值生成显示点云，`publishMapInflate()` 显示膨胀后的地图。因此 `/ego_shadow/occupancy` 与 `/ego_shadow/occupancy_inflate` 可能显示历史残留，并非当前帧原始点云。
5. 候选使用 `/ego_shadow/voxel_snapshot`，同样来自累积占据，但还带有下面说明的最近命中保护。

### 什么情况下会清掉

有效深度射线重新穿过旧位置，并在该位置没有新的命中时，地图逐次降低占据概率。若旧位置离开视野、被遮挡、没有被像素采样射线穿过，或背景深度无效，就不会因“时间过去了”自动得到这类更新。局部地图存在范围清理，但这不是动态物体专用清理，也不保证每个旧位置在固定时间后消失。

特别地，影子地图启用体素导出后，[深度过滤](D:/ego-planner/src/planner/plan_env/src/grid_map.cpp:295) 会跳过无效或超量程深度。若动态物体走开后该像素变为零值或超出有效量程，该像素不会提供穿过旧位置的清除射线。新策略允许未知格通行，但不将仍记录为占据的旧格子自动清掉。

按当前 `p_max=0.9`、`p_occ=0.8`、`p_miss=0.35`，单个已经饱和的占据体素，在每轮只有有效 miss 更新且没有命中干扰的简化条件下：

| 累计有效 miss 更新 | 占据快照分类 |
|---:|---|
| 0 | 占据 100 |
| 1 | 占据 100 |
| 2 | 未知 -1 |
| 3 | 未知 -1 |
| 4 | 自由 0 |

新策略在这个例子中的第 2 次更新后即可放行该单元，其他邻格及包络仍需检查。这里的“次”是该体素的有效融合更新，不是相机帧数，不能据此换算实际清除秒数。

上表使用实际配置和实际 C++ `classify()` 在单体素模型中验证，证据为 [occupancy_memory_probe.json](D:/ego-planner/artifacts/unknown_space_policy_20261127/occupancy_memory_probe.json)。它不是完整建图程序或现场相机回放。

### 额外发现：快照命中标记可以比占据概率保留更久

`snapshot_hit_` 在初始化时清零，只在某个体素再次参与射线融合时更新。它不是“每一帧结束就全部清零”的临时数组。[更新位置](D:/ego-planner/src/planner/plan_env/src/grid_map.cpp:500)。

此外，`clearAndInflateLocalMap()` 的范围清理将占据概率恢复为未知，但没有同步重置相应 `snapshot_hit_`。快照分类又将该标记为 true 的格子直接输出为 100。[清理位置](D:/ego-planner/src/planner/plan_env/src/grid_map.cpp:582)、[快照输出位置](D:/ego-planner/src/planner/plan_env/src/grid_map.cpp:1125)。因此存在“占据概率已被局部重置，快照仍保留旧命中占据”的状态。

这也意味着，显示占据点云与候选快照可能不完全一致：前者读取概率阈值，后者还读取命中标记。上述单体素模型复现了“概率已重置 + 旧命中标记仍为 true → 输出 100”。本轮按用户第二项要求进行检查和说明，没有修改地图记忆/动态剔除机制。

## 3. 对源轨迹和候选的影响

| 环节 | 残留占据的影响 |
|---|---|
| C++ EGO 源 | 仍超过占据阈值并被膨胀的残影会当成静态障碍，造成绕行或无路。 |
| 源请求与源验收 | 快照中的占据会阻挡局部子目标、起点或整条源；即使 EGO 已产生曲线，Python 验收仍可能拒绝。 |
| 动态候选 QP | 残影限制静态走廊，减少绕行动作空间，可能导致候选不可行。 |
| 最新地图复核 | 新快照中的残影/命中占据也可能否决刚求解出的候选。 |
| 动态预测 | 预测知道目标将离开旧位置，不会自动从深度占据地图删除旧位置。两条数据链目前没有这种清理联动。 |

同一个动态物体可能同时出现在“时间不变的占据地图”与“随时间移动的预测”中。即使没有长时间残影，这也会使规划比单独使用动态预测更保守。此次未知放行不会消除这一重复约束。

后续处理应先修复快照标记与地图清理的一致性，再设计动态/静态分离：对可靠识别的动态表面避免长期积累静态占据，用动态轨迹描述其运动；旧位置仍结合后续深度观测更新。不能直接按预测包围盒把整片区域清空，否则可能同时擦掉真实静态障碍。该部分属于后续建图修改，不包含在本轮运行代码变更中。

## 4. 验证及现场检查

- 164 项 Python 测试通过。覆盖全未知有效地图中的候选 QP、未知起点请求和源接收、未知侧向绕行、占据和边界拒绝、最新地图由自由变未知时允许发布、变占据时拒绝、无先验入口和报告语义。
- 原始输入 JSON 没有修改。新测试中也验证未知单元不会被改写为 0。
- 修改前备份、差异、测试日志和占据模型探针保存在 [证据目录](D:/ego-planner/artifacts/unknown_space_policy_20261127)。
- 本轮未进行 ROS/Gazebo 在线验收；不能据此声称现场一定已经生成源轨迹或候选。

同步并重启后，沿用现有检查工具。预期可出现 `start_body_known_free=false`、`start_body_collision_free=true`，这在新策略下是正常结果。若仍失败，应检查新的具体原因及 `occupied` 计数，而非继续等待所有未知变自由。

现场确认动态残影需要保存同步的深度、相机位姿、动态障碍观测和完整体素快照，跟踪“旧位置”而不是仅观察当前物体位置。原始两份汇总 JSON 不足以完成这个逐体素时间对照。
