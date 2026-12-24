# 动态清理、固定终点与分阶段耗时验收

日期：2026-12-01。对应这次 RViz 截图及三项修改要求。修改的是影子规划链路，仍不向飞控发送动态候选。

## 截图与代码问题

截图当时的拒绝是 `invalid_or_stale_obstacle`，不能仅凭截图判定由地图残影导致。灰白点 `/ego_shadow/occupancy` 是规划占据；淡绿色点 `/ego_shadow/occupancy_inflate` 是其膨胀。橙色 `/visual_depth_tracker/observed_object_points` 是当前检测到的表面，绿色预测长方体是未来占据范围，这两层应继续显示。

旧代码有三个残留来源：

1. v2 暂时抑制动态贡献，目标退出跟踪时恢复历史命中，因此旧轨迹会重新进入静态地图。
2. stride=6 的检测标签通过最近邻转移给 skip=2 的建图像素，未匹配的边缘像素变成背景；关联失败的前景也被标成背景。
3. 单纯按 z 高度过滤地面，把动态箱体低处的竖直表面也过滤出检测分支，随后送入背景融合。

## 已修改的处理

- `visual_tracking.py`：在建图实际像素上直接分割；用低处表面法向区分地板与竖直表面。对象仍根据同帧深度和相机位姿估计，不读取生成器 ID 或真值。
- `visual_depth_tracker.py`：32SC1 标签中，0 为背景、正数为对象 ID、-1 为未能关联的前景。未关联前景不会回退成背景；预测暂时失效。
- `object_occupancy.h` / `grid_map.cpp`：确认动态后永久删除该对象既有贡献，后续动态端点不写静态背景或对象占据。独立墙面/其他对象贡献保留，膨胀重新计算。
- `DepthScene` 使用协议版本 3；旧的 v2 输入被拒绝。动态 ID 在同一会话中不得无声消失，防止地图已清理但预测遗漏对象。
- 漏检超过 0.5 s 后保留身份，预测失效；有效深度仍继续建图，不恢复残影。目标返回时重新关联并估计速度，确认前输出 `dynamic_track_reacquiring`。失踪目标不会直接变成合法空预测。

只有具备对象归属的贡献才能安全撤销。旧地图中无法归属的背景残留不能靠包围盒擦除，否则会误删墙面；这次升级必须重新启动地图和跟踪器。待判定对象仍作为临时阻挡，已确认动态对象不再进入静态占据。几何分割无法保证任意粘连、透明、反光或漏检场景都能正确识别，实际墙面保留和残影清理还需在线/回放验收。

## 固定目标和运动连续性

`shadow_source.py` 保留起点检查，把用户目标原样发送给 EGO，不再因直线受阻先改成约 1 m 的子目标。静态绕障由 EGO 完成，返回源曲线仍做整条静态验证和速度/加速度时间缩放。

`candidate_refiner.py` 删除局部停止选项和停止初值。源窗口的起末位置、速度、加速度均固定；独立检查每段二次速度多项式是否存在内部零速点或静止段。源轨迹在距用户目标超过 5 cm 时不允许以零速度结束。固定终点约束无解就拒绝，不移动终点或用停车替代成功。

速度/加速度仍为 1 m/s、1 m/s²，预测仍是 3 s / 0.1 s / 31 点。动态候选是源轨迹的最多 3 s 窗口，窗口末端保留源速度用于后续衔接；并不强制任何距离的目标都在 3 s 内到达，也没有验证 3 s 之外的未来障碍。当前仍是悬停状态下的影子验证，持续执行和滚动交接尚未接管飞控。

## 耗时字段

逐次 `/ego_shadow/dynamic_candidate_refiner/solve_details` 的 `timing_ms` 单位均为 ms，失败/超时尝试也记录：

| 字段 | 范围 |
|---|---|
| `corridor_build` | 静态走廊搜索与扩展 |
| `qp_build` | 目标/约束矩阵构建、稀疏转换、OSQP setup；多次尝试累计 |
| `osqp_solve` | OSQP solve 调用，包含其 polishing |
| `static_verify` | 求解阶段的源窗口/候选静态检查 |
| `dynamic_verify` | 输入门控、源窗口和候选的连续动态碰撞检查 |
| `trajectory_prepare` | 窗口裁剪、插结与端点准备 |
| `other_solver` | 其余工作，包括端点/动力学界和内部运动连续性检查 |
| `submission_recheck` | 求解结束到提交判定，含更新输入复核与等待提交锁 |

提交复核内的静态/动态子耗时另在 `publication_check.timing_ms`，它们已包含在 `submission_recheck` 中，不能重复相加。`solver_processing_ms` 是整个求解阶段；`processing_ms` 还包含提交阶段。预算仍是 150 ms，没有为了通过验收放宽。

检查器自动输出 `summary.timing_ms.all`、`summary.timing_ms.conflict` 的 mean/p50/p95/max，`dominant_conflict_stage` 按冲突尝试的平均耗时排序。

本机离线基准：20 次确定性深度射线输入、固定端点冲突求解，中位数为走廊 29.8 ms、QP 建立 4.6 ms、OSQP 4.7 ms、静态验证 2.6 ms、动态验证 21.5 ms。主要耗时为走廊构建及动态验证。640×480 合成深度分割中位数 15.6 ms。基准使用 2 s 宽松预算收集阶段数据，无 ROS 回调/提交复核，不是 Ubuntu 在线性能保证。

复现文件：`artifacts/visual_cleanup_20261201/benchmark_stages.py`；原始结果：`benchmark.json`。此前的 visual_check.json 没有这些阶段字段，不能从旧总耗时反推出各阶段真实耗时。

## Ubuntu 编译与启动

先同步整个修改后的工作区。结束原仿真 launch，避免新旧节点同时运行。每个新终端均执行环境准备：

```bash
cd ~/ego-planner
conda activate planenv
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
```

本次改了 C++ 地图逻辑，必须编译；只重启 Python 不够：

```bash
catkin_make -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE="$planenv_python"
source devel/setup.bash
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
bash src/dynamic_obstacle_sim/tools/run_visual_acceptance.sh \
  "$planenv_python" "$HOME/visual_cleanup_acceptance"
```

启动一个完整的新会话，按原面板操作起飞并稳定悬停在约 1.2 m。动态候选仍只显示和检查：

```bash
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$planenv_python" visual_input:=true \
  loop:=true duration:=10.0 gui:=true rviz:=true
```

另一个准备好环境的终端先运行采集：

```bash
"$planenv_python" src/dynamic_obstacle_sim/tools/check_visual_pipeline.py \
  --seconds 60 --out "$HOME/visual_cleanup_acceptance/visual_check.json"
```

第三个终端准备环境后发送影子目标：

```bash
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'sim_world'}, poses: [{pose: {position: {x: 3.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"
```

查看概要和耗时：

```bash
"$planenv_python" - <<'PY'
import json
from pathlib import Path
p=Path.home()/'visual_cleanup_acceptance/visual_check.json'
d=json.loads(p.read_text())
print(json.dumps(d['summary'],ensure_ascii=False,indent=2))
for r in d['candidates']:
    if r.get('published'):
        print({k:r.get(k) for k in ('candidate_id','status','baseline_status',
              'endpoint_policy','moving_without_internal_stop','timing_ms')})
PY
```

## 验收判据

1. 视觉 status 显示 `separation_version=3`。地图时间和 revision 持续增加；`restored_object_voxels=0`。不要仅以累计删除数判断残影是否消失。
2. RViz 暂时关闭 `Predicted obstacle boxes` 和 `LIVE observed objects`，单独看灰色规划占据及其膨胀。确认动态对象经过的位置在运动确认后不保留对象形状；邻近墙面保留。重新打开橙点与预测盒，它们继续显示属于正常行为。
3. 对象离开视野时允许预测拒绝，但地图仍应推进，旧占据不复活；返回后应重新关联并恢复有效预测。若永久离场或长期无法关联，当前会继续拒绝，不能把这个状态算作验收通过。
4. `source_report` 中 `requested_goal` 与 `planning_subgoal` 相同。源返回可以是 EGO 原生滚动段，但不得在用户目标之前停车。
5. 已发布候选 `endpoint_policy=fixed_source_c2`、`moving_without_internal_stop=true`；动态避障证据仍要求 `DYNAMIC_CANDIDATE`、`baseline_status=NOMINAL_CONFLICT`、静态/动态验证为 true、`full_window=true`。
6. 查看冲突组阶段耗时和最大值；`submission_recheck` 不能遗漏。若只有 UNCHANGED_CANDIDATE 或仍超时，不能宣称动态优化验收完成。

本机已完成 Python 数值/流程回归、C++ 独立对象占据与膨胀测试；完整 ROS C++ 工作区编译、真实相机标定、Ubuntu/Gazebo 在线数据和飞行闭环尚未在本机验证。
