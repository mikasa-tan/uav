# 2026-12-01：视觉链路失联卡死修复与 Ubuntu 复验

## 已上传结果的结论

接线正确，但本轮没有通过验收：

| 证据 | 结论 |
|---|---|
| `visual_node.txt` | 视觉节点订阅 `/ego_truth/depth` 和 `/ego_truth/camera_pose`，没有订阅生成器状态 |
| `prediction_topic.txt` | 预测发布者只有 `/visual_depth_tracker` |
| `ego_source_topic.txt` | `/ego_shadow/planner` 注册了源轨迹发布者；注册不等于实际发布过轨迹 |
| 真值状态 `ready=true` | 仿真相机几何输入就绪 |
| 1046 帧全部 `dynamic_track_lost`、`valid=false` | 持续阻塞来自跟踪生命周期，不能归因于 QP 求解慢 |
| 273 份地图均为 `visual_scene_invalid` | 地图 stamp 固定在 4262.831，sequence 固定在 1312，未继续融合 |
| 清理计数 127 | 只说明此前清理过对象贡献，不说明当前地图正常 |
| 55 次候选全部拒绝，求解耗时字段为 0 | 没有实际求解/发布动态候选；不能把报告处理耗时当作 QP 耗时 |
| 视觉处理 p50 49.41 ms、p95 85.50 ms、最大 130.75 ms | 本次主要故障不是处理耗时越过 0.2 s 图像门槛 |

代码原因：动态 ID 原来永久保留，任意一个失联超过 0.5 s 就让全部预测无效。无效场景不能融合，于是地图冻结。后续又出现新 ID 时，旧失联 ID 仍然阻止恢复。上传文件没有首个失联时刻的深度与跟踪历史，无法断言首次失联究竟来自离开视野、遮挡还是关联失败。

`source_session_changed_requires_new_request` 是候选缓存中的旧拒绝原因。原工具没有采集 `source_report` 或目标话题，无法凭它判断目标是否成功发送。本次补充这两项记录，并让未收到目标时明确报告 `waiting_for_private_goal`。

终端另外有两个独立问题：`planenv_python` 在该终端为空；改用 `python` 后加载了 NumPy 1.17.4 和用户目录 SciPy，发生依赖混用。不要安装终端提示的 mailutils 等包，那与项目无关。

## 修复后的行为与范围

1. 深度输入继续更新时，失联超过 0.5 s 或位置标准差超过 0.35 m 的动态轨迹退出活动跟踪。重新出现后用新 ID 重新确认运动；短暂漏检仍使用原观测时间传播。
2. 建图保存动态对象的实际深度命中记录，预测有效时抑制它们参与静态碰撞。对象退出后恢复其剩余记录，并重新计算膨胀层。独立墙面不会因为对象被清理而删除，已被后续自由射线清除的位置也不会被恢复。
3. 预测可先到达，但旧地图若仍清除了该 ID，源请求和候选联合检查继续拒绝；只有地图完成恢复事务后才允许使用无该 ID 的预测。
4. `DepthScene.separation_version=2`；`VoxelMap` 增加 `restored_object_voxels`。消息版本变化阻止新旧节点混接。完整重启后重建归属记录，不能复用旧进程内存。
5. 检查器新增地图版本、恢复计数、视觉有效帧、实际源消息、用户目标及源状态记录；地图预处理不再持有预测接收锁。

仍采用无先验地图、地图内未知可通行、1 m/s、1 m/s²、3 s / 0.1 s 和长方体动态约束。仍是影子验证，`execution_authorized=false`。

恢复的是历史观测到的占据，**不是失联对象当前和未来位置的保证**；它可能暂时使静态规划更保守，待新观测射线清除。视野外运动可达集和实机执行安全不属于这次修复的验证结论。

## 同步与编译

把本次修改同步到 Ubuntu 的 `~/ego-planner`。涉及：

- `src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/visual_tracking.py`
- `src/dynamic_obstacle_sim/scripts/visual_depth_tracker.py`
- `src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py`
- `src/dynamic_obstacle_sim/tools/check_visual_pipeline.py`
- `src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash`（新增）
- `src/dynamic_obstacle_sim/tests/test_visual_tracking.py`
- `src/dynamic_obstacle_sim/tests/test_shadow_source.py`
- `src/dynamic_obstacle_sim/tests/test_visual_acceptance.py`（新增）
- `src/planner/plan_env/src/grid_map.cpp`
- `src/planner/plan_env/include/plan_env/grid_map.h`
- `src/planner/plan_env/include/plan_env/object_occupancy.h`
- `src/planner/plan_env/msg/DepthScene.msg`
- `src/planner/plan_env/msg/VoxelMap.msg`
- `src/planner/plan_env/test/object_occupancy_test.cpp`

先在原启动终端 Ctrl+C，停止旧的整套 `step6_truth.launch`。然后在 Ubuntu 编译终端执行：

```bash
conda activate planenv
cd "$HOME/ego-planner"
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
```

必须出现 `PLANENV_READY` 才继续。脚本只配置当前终端并检查解释器、版本和包来源，不安装软件。若失败，先按 `src/dynamic_obstacle_sim/PLANENV_zh.md` 修复依赖；不要绕过检查换用裸 `python`。

```bash
catkin_make -j2 -DPYTHON_EXECUTABLE="$planenv_python"
```

只有编译成功后继续：

```bash
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
"$planenv_python" - <<'PY'
from cv_bridge import CvBridge
from plan_env.msg import DepthScene, VoxelMap
CvBridge()
assert hasattr(DepthScene(), 'separation_version'), 'DepthScene is old'
assert hasattr(VoxelMap(), 'restored_object_voxels'), 'VoxelMap is old'
print('VISUAL_RECOVERY_V2_IMPORTS_OK')
PY
```

可运行本次相关测试；子 shell 中添加测试路径，不影响随后 roslaunch 的消息导入路径：

```bash
(
  set -e
  export PYTHONPATH="$PWD/src/dynamic_obstacle_sim/tests:$PYTHONPATH"
  "$planenv_python" -m unittest -v \
    test_visual_tracking test_visual_acceptance test_shadow_source \
    test_static_free_space test_candidate_publication test_cv_predictor \
    test_collision_monitor test_candidate_refiner test_catkin_node_imports
  g++ -std=c++14 -Wall -Wextra -I src/planner/plan_env/include \
    src/planner/plan_env/test/object_occupancy_test.cpp \
    -o /tmp/ego_object_occupancy_recovery_test
  /tmp/ego_object_occupancy_recovery_test
)
```

## 终端 A：重新启动

```bash
conda activate planenv
cd "$HOME/ego-planner"
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
```

看到 `PLANENV_READY` 后：

```bash
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$planenv_python" visual_input:=true \
  loop:=true duration:=10.0 gui:=true rviz:=true
```

按原流程起飞并稳定悬停，保持速度小于 0.10 m/s；主控面板不要切入执行影子目标。真值 `ready=true` 且相机持续更新后开始采集。

## 终端 B：先采集 120 秒

```bash
conda activate planenv
cd "$HOME/ego-planner"
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
```

看到 `PLANENV_READY` 后执行：

```bash
mkdir -p "$HOME/visual_acceptance_20261201"
rostopic echo -n 1 /ego_truth/status
"$planenv_python" src/dynamic_obstacle_sim/tools/check_visual_pipeline.py \
  --seconds 120 \
  --out "$HOME/visual_acceptance_20261201/visual_check.json"
```

开始采集后，立即在终端 C 发目标。若曾在采集前发目标，也请在此次采集期间重发一次，使目标输入有记录。

## 终端 C：发目标并观察源状态

```bash
conda activate planenv
cd "$HOME/ego-planner"
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
```

看到 `PLANENV_READY` 后：

```bash
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'sim_world'}, poses: [{pose: {position: {x: 3.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"

timeout 15s rostopic echo /ego_shadow/dynamic_candidate_refiner/source_report \
  | tee "$HOME/visual_acceptance_20261201/source_report.txt"
```

## 判读结果

| 字段 | 应如何判读 |
|---|---|
| `valid_visual_frames` | 应持续产生有效帧，不能全部失效；少量过渡帧仍可能拒绝 |
| `map_versions` / `map_frozen` | 多个版本持续推进、`false`，不能一直重复旧时间戳 |
| `retired_dynamic_tracks` | 有长时漏检时增长；说明活动 ID 已退出，不证明地图已恢复 |
| `restored_object_voxels` | 有保留命中且发生退出时应增长；若命中早已被自由射线清除，可能为零 |
| `joint_map_samples` | 必须大于 0，证明采集到了满足地图与预测联合条件的样本 |
| `captured_goals` | 本流程应大于 0，否则检查是否采集期间发到正确私有目标话题 |
| `source_statuses` | 应有 `requested_from_measured_odometry`，随后出现 `SOURCE_READY`；若没有，检查具体阻塞原因 |
| `ego_source_messages` | 应大于 0，才说明 EGO 实际发布过源轨迹 |
| `published_box_candidates` | 大于 0 说明至少发布过同时通过动静态检查的长方体候选 |
| `avoidance_witnesses` | 大于 0 才有“原轨迹冲突、优化后解除冲突”的证据 |
| `status` | `VISUAL_SHADOW_WITNESS` 是影子链路见证；`NOT_YET_VERIFIED` 要结合上述字段定位，不等于所有环节都失败 |

只出现 `UNCHANGED_CANDIDATE` 说明本次候选窗口内原轨迹没有预测冲突，不能宣称动态优化避障已经验收。`map_prediction_scene_mismatch` 等过渡拒绝可以出现，但若持续占满采集，则仍不通过。

本地已通过 116 项 Python 回归测试，以及 C++ 对象占据/膨胀恢复测试；日志在 `artifacts/visual_recovery_20261201/`。当前工作环境是 Windows，本次没有执行 Ubuntu catkin 完整编译、ROS 消息互通测试或 Gazebo 在线复验。上传复验 JSON 与源状态后，才能判断在线链路是否恢复。
