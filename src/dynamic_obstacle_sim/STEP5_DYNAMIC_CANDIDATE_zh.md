# 第五步：复用障碍跟踪/CV，生成动态避让候选轨迹

> 2026-10-30 接口更新：通用 `candidate_refinement.launch` 现在默认要求静态地图；真实接入请用
> `STEP6_STATIC_CANDIDATE_zh.md`。本文件的独立 `candidate_refinement_demo.launch` 仍显式关闭静态检查，
> 用于复现第五步历史验收；其中 `static_verified=False` 的描述仅适用于该动态演示。

2026-10-29。代码与本地离线检查已完成。
2026-10-30 更新：用户回传 Ubuntu crossing 演示的一条 `DYNAMIC_CANDIDATE` 成功报告，
4 s 候选的连续名义间隙下界约 +0.0921 m，核心计算耗时约 36.93 ms。
该条报告满足演示验收条件；它不代表完整运行成功率、最坏耗时或真实飞行验收。
随后收到两个拒绝报告：blocked 分支五次局部 QP 均不可行，未输出候选；
另一条因 `prediction_invalid:stale` 在求解前拒绝，QP 次数为 0。
用户随后确认第二条实际启动参数为 case:=stale，重复写 blocked 是文字笔误。
crossing、blocked、stale 三个预期分支均已有 Ubuntu 单条报告证据，本轮演示验收完成。
下一阶段为真实 EGO 输入与静态自由域约束；无需重新安装或重做 IMU 试验。
原始报告与字段核对保存在 `artifacts/candidate_refinement_acceptance_20261030/`。

## 1 本轮完成什么

已知 ID 的带噪观测 → 已有历史缓存/CV → 障碍未来中心 → EGO 样条精修 → 私有候选轨迹和报告。

继续复用 `cv_predictor.py` 和 `obstacle_cv_predictor.py`：保留历史长度、消息年龄、对象消失、回合/时钟重置处理。未新增检测网络或数据关联；障碍 ID、当前位置和速度仍来自仿真观测入口。

新增 `candidate_refiner.py`、ROS 节点、候选报告、独立演示和测试。真实入口订阅 `/planning/bspline` 与 `/dynamic_obstacles/predictions`，输出 `/dynamic_candidate_refiner/trajectory`、`/dynamic_candidate_refiner/report`、`/dynamic_candidate_refiner/markers`。这些输出不连接飞控或 EGO 轨迹执行器。

本轮完成的是**动态候选生成**。静态地图/走廊检查、实际执行前缀检查、轨迹替换与失败动作属于下一步；报告中的 `static_verified` 和 `execution_authorized` 始终为 false。候选可能进入墙体、地面或未知空间，因此不得转发到 `/planning/bspline` 或控制话题。

## 2 算法如何生成候选

1. 验证预测的坐标、时间、实体尺寸与 CV 一致性；真实输入需显式确认当前会话对齐。
2. 从 EGO 三次样条已有节点选取未来区间，严格保留原来的绝对时间和曲线，不整体平移 start_time。至少需要四个完整样条段，最多 64 个控制点。实际窗口由源轨迹和预测共同覆盖，不向覆盖区间外外推。
3. 固定首尾三个控制点，从而保留该区间两端的位置、速度和加速度。旧前缀和候选结束后的后缀不在本轮验收范围。
4. 将每个真实节点段转为四个 Bezier 控制点。对每个障碍，在同一段内选择分离方向，对“无人机曲线减去障碍 CV 曲线”的四个控制点施加半空间约束。相对曲线位于控制点凸包中，因此约束作用于整个时间段，不只约束离散时刻。
5. 使用 [OSQP 的二次规划接口](https://osqp.org/docs/interfaces/python.html)，在尽量靠近原控制点的同时满足动态分离、首尾衔接、控制点位移及速度/加速度约束。最多尝试原形状、两侧和上下五种分离方向种子；找到第一个验证通过的候选即返回。没有动态约束松弛变量，也不宣称全局最优或完备搜索。
6. 独立重算端点衔接和导数控制点范数，并用已有 de Boor 碰撞检查器在完整候选区间验证连续间隙下界。新增 `check_start` 只使核心支持检查未来区间，输入新鲜度仍以当前时刻判断；原只读监测默认行为不变。

速度与加速度采用保守的 L1 控制点界，保证欧氏范数界；它可能拒绝实际可行的曲线。只支持现有严格递增节点的三次 EGO 样条，不处理重复节点、时间伸缩或任意更换终点。

真实入口默认沿用当前 `ego_px4_static_bridge/config/planner.yaml` 的 0.5 m/s、0.8 m/s²；无人机半径 0.40 m，障碍半径由输入提供。附加裕量 0.10 m 为开发固定值，QP 另留 0.04 m 分离间隔供独立数值检查；它们都不是已校准的定位/跟踪/预测误差界。当前输出不能当作 proposal 的统计覆盖证书或完整 B2 实现。

## 3 Ubuntu 安装一次

将 Windows 的 `D:/ego-planner/dynamic_candidate_update_20261029.zip` 复制到 Ubuntu 的 `~/Downloads`。保留已经安装的动态障碍与 CV 包；本包更新其中必要文件。以下命令逐条执行，出现首个错误时停止后续步骤并保留输出。

```bash
cd ~/ego-planner
tar -czf "$HOME/dynamic_obstacle_sim_before_candidate_$(date +%Y%m%d_%H%M%S).tar.gz" -C src dynamic_obstacle_sim
unzip -o ~/Downloads/dynamic_candidate_update_20261029.zip -d .
source /opt/ros/noetic/setup.bash

python3 -m venv --system-site-packages .venv-dynamic-candidate
.venv-dynamic-candidate/bin/python -m pip install -r src/dynamic_obstacle_sim/requirements-candidate.txt
.venv-dynamic-candidate/bin/python -c "import rospy, numpy, scipy, osqp; print(numpy.__version__, scipy.__version__, osqp.__version__)"

chmod +x src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py src/dynamic_obstacle_sim/scripts/candidate_refiner_fixture.py
.venv-dynamic-candidate/bin/python -m unittest discover -s src/dynamic_obstacle_sim/tests -v
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
rosmsg show dynamic_obstacle_sim/CandidateReport
```

若创建环境提示缺少 venv，先安装 `sudo apt install python3-venv` 再重试该步。不激活虚拟环境，不更换系统 Python；通过 `python_exec` 只让候选节点使用隔离环境。OSQP 固定为 1.0.4，该版本[支持 Python 3.8](https://pypi.org/project/osqp/1.0.4/)，NumPy/SciPy 会选择兼容当前 Python 的版本。

## 4 现在先运行独立演示

此演示不依赖 Gazebo、PX4、D435i 或 world/map 标定；若当前 ROS 使用仿真时间，需让 `/clock` 继续前进。不要为演示修改正在运行系统的 `use_sim_time`。

终端一：

```bash
cd ~/ego-planner
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch dynamic_obstacle_sim candidate_refinement_demo.launch \
  python_exec:="$HOME/ego-planner/.venv-dynamic-candidate/bin/python" \
  case:=crossing rviz:=true
```

终端二加载同样的 ROS/工作空间环境后：

```bash
rostopic echo /candidate_demo/dynamic_candidate_refiner/report
```

正常运行中应能看到：

```text
status: "DYNAMIC_CANDIDATE"
candidate_generated: True
dynamic_verified: True
static_verified: False
execution_authorized: False
baseline_clearance: 一个负数
clearance_lower_bound: 一个正数
```

橙色为原轨迹，青色为动态候选，绿色为 CV 预测的障碍中心线，绿色点并不表示障碍完整尺寸。演示使用 0.40 m 无人机半径和 0.91 m 盒体半径；其人工轨迹允许 3 m/s、5 m/s²，仅用于数学/消息链路检查，与真实入口的 0.5 m/s、0.8 m/s² 区分。

初始历史不足、每 8 s 的演示回合重置、源轨迹更新时短暂 `REJECTED` 属于可解释状态；随着障碍远离，也可能显示 `UNCHANGED_CANDIDATE`。验收看连续输出，不以任意一条启动消息判断失败。

停止这次演示后，可将 `case:=crossing` 分别改成：

| case | 应看到的结果 |
|---|---|
| clear | `UNCHANGED_CANDIDATE`；原轨迹已满足动态检查，QP 次数为 0 |
| blocked | `REJECTED`；固定起点被障碍占据，不能输出通过候选 |
| stale | 观测发布约 1 s 后停止，随后持续 `REJECTED`，不能将旧预测当空场 |

先回传 crossing 的一条成功报告即可；若持续拒绝，保留 `reason` 和启动错误。当前不需要再次修改 IMU 参数或录制 IMU bag。

## 5 接已有观测和真实 EGO 样条的入口

独立演示验收后，接入当前会话已对齐的 `/dynamic_obstacles/map` 和实际 EGO 输出。默认不会假设对齐已完成，未确认时报告 `frame_alignment_unconfirmed`。

复用正在运行的 CV（原 2 s 预测可能限制可用窗口）：

```bash
roslaunch dynamic_obstacle_sim candidate_refinement.launch \
  python_exec:="$HOME/ego-planner/.venv-dynamic-candidate/bin/python"
```

若需要本模块默认 4 s 候选窗口，可用同一 CV 实现，在私有预测话题上配置 5 s 预测，避免与已有发布者冲突：

```bash
roslaunch dynamic_obstacle_sim candidate_refinement.launch \
  python_exec:="$HOME/ego-planner/.venv-dynamic-candidate/bin/python" \
  start_predictor:=true input_topic:=/dynamic_obstacles/map \
  prediction_topic:=/candidate_input/predictions
```

只有当前会话坐标已经核对时，才在上述真实入口命令追加 `alignment_confirmed:=true`。本轮提供的人工演示始终使用自身 map 定义，不构成真实会话坐标确认。

真实入口报告为 `/dynamic_candidate_refiner/report`。`need_four_complete_spans_in_prediction_window` 表示原样条剩余时间、节点数量或预测覆盖不足；`no_verified_candidate_in_fixed_search` 表示本次固定搜索未找到通过候选，不是环境必然无解。不要仅为消除拒绝而随意放宽实际飞行限制。若外部 EGO 参数已修改，需显式同步 `max_speed`、`max_acc`。

本版候选生成频率为 1 Hz，CV 仍为 20 Hz，单次核心计算默认预算 150 ms。超时、预测陈旧、开始时间错过或计算期间源轨迹被替换都会拒绝发布。报告是一次规划尝试的结果，不是持续有效的安全信号；旧候选消息不能在新拒绝后继续当作有效计划。时间衔接只验证候选两端与源样条一致，不证明旧前缀当前可执行。

延长 CV 时域只是扩大工程测试窗口，并没有提高预测可靠性。静态走廊、动态点残留清理、预测管校准、执行切换和失败制动在后续实现，当前不发布飞行命令。

## 6 本地验证证据

新增 19 项测试，加已有 61 项共 80 项，覆盖已知 ID 带噪观测到候选、非均匀节点精确裁剪、Bezier 段转换、未来绝对时间、完整动态区间、两端 C2 衔接、速度/加速度、多个障碍、无解/过期/错误坐标/超时、求解器错误、回合重置和发布前失效。

离线确定场景：原轨迹连续间隙下界约 −1.377 m，候选约 +0.0308 m（已扣除 0.40+0.91+0.10 m）；原冲突已被消除。使用当前真实入口动力学上限的另一解析场景，候选速度上界 0.5 m/s、加速度上界 0.8 m/s²、动态间隙下界约 +0.0366 m。

十组固定种子的带噪观测，经原 CV 和新精修器均生成通过动态检查的候选。噪声沿用已有生成器：位置标准差 [0.05, 0.05, 0.02] m，速度标准差 [0.08, 0.08, 0.03] m/s。本机单次约 50–60 ms；这是 Windows 本地数据，不是 Ubuntu ROS 实时性保证，也不是统计成功率实验。

分析、完整数字与轨迹图：`D:/ego-planner/artifacts/candidate_refinement_20261029/`。所有测试种子为解析/人工种子，没有把它们表述为已录制的 EGO 飞行轨迹。
