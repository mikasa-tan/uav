# Step1 运行输出核查与规划参数更新

> 后续修改：已按用户要求允许地图内未知格参与规划，并核查动态占据残留，见 [未知空间规则与动态占据核查](D:/ego-planner/docs/unknown_space_and_dynamic_occupancy_20261127.md)。本文对旧日志的判断保留为历史结果；原“起点必须全部已知自由”的运行门槛已取消。速度和时域配置仍沿用本文数值。

日期：2026-11-27。本轮读取用户提供的两份 JSON，并按要求修改规划参数。输入 JSON 未修改。

## 1. Step1 的实际完成情况

结论：无先验深度地图链路已接通，未知空间拒绝及检查工具正常工作；本次没有生成 EGO 源或动态候选，尚未通过完整的候选双验证/动态避障在线验收。最新预测提交复核的接受与拒绝分支，在这次现场运行中没有被执行到，不能依据这两份日志判为现场通过或失败。

### 主检查结果

来源：[step1_depth_check.json](D:/同步文件/step1_depth_check.json)。

| 字段或统计 | 实际结果 | 含义 |
|---|---|---|
| `passed` / `status` | false / NO_VERIFIED_CANDIDATE | 完整检查未通过 |
| `depth_input_ready` | true | 原始深度与真值输入门槛已通过 |
| 地图话题/坐标 | `/ego_shadow/voxel_snapshot` / `sim_world` | 使用无先验深度地图 |
| 地图样本 | 303 条，全部有效且 `raw_depth_evidence` | 深度地图在持续更新 |
| 真值输入 | ready=true，truth_input_ready | 真值输入检查正常 |
| `start_body_known_free` | false | 起点机体包络没有完整自由证据 |
| 起点立方体包络 | 未知 971、占据 0、自由 360，未越界 | 阻塞来自未知空间，而非起点检测到占据 |
| EGO 原始源数量 | 0 | 还未进入实际源轨迹生成 |
| 候选报告 | 60 条，全部 REJECTED | 每次都在源请求阶段被阻止 |
| 主要原因 | `source_request_failed:start_body_not_observed_free`，60 次 | 起点包络自由证据不足 |
| 源状态 | 起点未知 61 次、等待预测 8 次 | 主要持续阻塞为起点未知 |
| 双验证/避障证据 | 0 / 0 | 无候选通过证据 |
| QP 总次数 | 0 | 优化器未实际求解 |

拒绝报告的 `processing_ms` 中位数约 0.0081 ms，`solver_processing_ms` 全为 0。这是输入已失败后的快速拒绝开销，不能解释成候选优化只需 0.0081 ms。

日志仍记录旧配置：候选速度 0.5 m/s、加速度 0.8 m/s²、时域 4 s；预测偏移覆盖 0–5 s。这些结果产生于本轮参数修改之前。

### 独立自由空间诊断

来源：[step1_free_space.json](D:/同步文件/step1_free_space.json)。该文件时间约为 4493.6 s；主检查约在 4605–4665 s，两者是同一地图会话中的不同采样时刻，因此未知数量不同。

- 机体半径加静态裕量：0.5 m；地图分辨率：0.1 m。
- 立方体包络：1066 个未知、0 个占据、265 个自由。
- 球体实际相交体素：604 个未知、0 个占据、189 个自由。
- 立方体角部额外未知：462 个。
- 球体未知方向统计中，前方 177、后方 427；方向统计会重叠，不能相加作为总体数量。
- 最近未知体素与当前位置距离为 0，表明未知证据已经触及当前位置附近。
- 结果为 `start_body_not_observed_free`。

这说明问题不只来自包络立方体的角部保守性。即便只看与球体相交的体素，仍存在大量未知。结合前视相机配置，观测覆盖不足是合理解释，但这两份 JSON 不包含原始深度图、完整体素和相机朝向历史，不能单独证明全部未知都由某一种盲区原因造成。

后续真正解除该阻塞，需要检查起点周围的实际观测覆盖、相机近裁剪与朝向、射线自由证据和局部地图保持方式。起飞保持高度本身不证明周围 0.5 m 包络已经观测自由。不能通过把未知写成自由、取消静态检查或缩小机体尺寸来把此结果改成通过。

## 2. 本轮已修改的参数

| 环节 | 最大速度 | 最大加速度 | 时域/步长 |
|---|---:|---:|---|
| 原 EGO | 1.0 m/s | 1.0 m/s² | 原有空间规划范围不变 |
| 影子 EGO 源 | 1.0 m/s | 1.0 m/s² | 共用主规划参数，不再由 launch 覆盖为 0.4/0.6 |
| 源轨迹时间适配 | 1.0 m/s | 1.0 m/s² | 移除 truth 模式的 0.8、0.75 折扣；保留数值裕量与起点验证 |
| 动态候选 | 1.0 m/s | 1.0 m/s² | 请求时域上限 3.0 s |
| 动态预测 | — | — | 预测 3.0 s，步长 0.1 s，含起点共 31 个时间点 |

具体改动：

- [planner.yaml](D:/ego-planner/src/ego_px4_static_bridge/config/planner.yaml)：manager、optimization、bspline 六个速度/加速度参数统一为 1.0。
- [ego_static_candidate_shadow.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/ego_static_candidate_shadow.launch)：两种时域改为 3.0，删除旧低速覆盖，复用 planner.yaml。
- [candidate_refinement.launch](D:/ego-planner/src/dynamic_obstacle_sim/launch/candidate_refinement.launch)：候选默认限值 1.0/1.0，两种时域 3.0。
- [dynamic_candidate_refiner.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py)：节点默认值同步，源适配采用相同限值。
- [candidate_refiner.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/candidate_refiner.py)：核心默认值同步。
- [cv_prediction.yaml](D:/ego-planner/src/dynamic_obstacle_sim/config/cv_prediction.yaml)、[obstacle_cv_predictor.py](D:/ego-planner/src/dynamic_obstacle_sim/scripts/obstacle_cv_predictor.py)、[cv_predictor.py](D:/ego-planner/src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/cv_predictor.py)：配置、节点和核心预测默认时域均为 3.0，步长保留 0.1。

原控制桥 `max_command_speed` 已是 1.0 m/s，无需调整。它使用位置、速度和偏航指令，当前忽略加速度前馈；此次 1.0 m/s² 是轨迹规划约束，未修改 PX4 固件参数。

重规划调度、预测发布频率 20 Hz、最大输入年龄 0.2 s、150 ms 候选处理预算和安全尺寸均未改变。0.1 s 是预测时间网格步长，连续碰撞验证仍使用原有更细步长及采样间保守界。

独立的 `candidate_refinement_demo.launch` / `static_candidate_demo.launch` 使用人为生成的固定几何数值回归输入，不接 PX4。其显式 3/5 速度与加速度和 5/4 s 时域保留为测试条件；后者补上显式时域，避免随主流程默认值变化破坏原测试场景。这些值不会被 truth 主入口加载。

## 3. 两个 3 s 与实际候选长度

两个配置时域均已设为 3 s。候选仍受到绝对时间覆盖约束：

```text
候选起点 = max(源轨迹起点, 当前评估时刻 + 启动提前量)
候选终点 = min(候选起点 + 3 s, 预测查询时刻 + 3 s, 源轨迹终点)
```

例如预测在 10.0 s 覆盖到 13.0 s，源在 10.3 s 开始，则可验证候选为 10.3–13.0 s，共 2.7 s。不会为了凑足 3 s 将预测外推到配置覆盖之外。

所以本轮修改的是请求时域上限，实际每条候选可能短于 3 s。若以后要求“从未来执行起点开始完整覆盖 3 s”，需要同步调整预测的起始时间契约或观测到预测终点的覆盖长度，不能只修改裁剪函数。

## 4. 验证与重新运行

163 项 Python 测试通过。新增/更新检查覆盖：主配置与节点默认值一致、truth 源不再隐式降额、预测 31 个点及 3.1 s 越界拒绝、采用新限值和真实 3 s 预测输入的 QP 求解、候选覆盖完整且不越过预测终点。旧低速/较长时域的数值回归用例改为显式传入原参数，保留原有断言。

修改前备份、输入哈希和分析摘要、测试日志保存在 [本轮证据目录](D:/ego-planner/artifacts/step1_result_params_20261127)。用户输入 JSON 未修改。

Ubuntu 工作空间更新这些源码并重启相关节点后，新参数才生效。原启动命令保持：

```bash
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$(python -c 'import sys; print(sys.executable)')" \
  loop:=true duration:=8.0
```

重新生成的 `solve_details.settings` 应显示 `max_speed=1`、`max_acc=1`、`horizon=3`；预测 `offsets` 应从 0 到 3，间隔 0.1。即便起点未知导致没有候选，这些配置仍可从拒绝记录的设置和预测输入核对。

本轮未进行新的 ROS/Gazebo 在线运行。调整速度和时域不会消除两份输出中已有的起点未知空间阻塞；原有日志不能当作新配置的在线验收或耗时数据。
