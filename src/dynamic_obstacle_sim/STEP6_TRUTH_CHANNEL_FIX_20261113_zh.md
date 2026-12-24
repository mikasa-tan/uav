# Step6 真值链路：根据首轮报告修复自由通道请求

适用前提：已安装 `step6_truth_20261113.zip`，并已得到本轮 `step6_truth_check.json`。本补丁继续使用 planenv、sim_world 和 Gazebo 真值输入。

## 本轮结果

- 真值输入 ready，有限静态先验 ready；不需要回到旧 world/map 标定流程。
- 收到 8 条实际 EGO 样条，6 次源轨迹准备成功，4 条候选同时通过静态和动态检查。
- 这 4 条都是 `UNCHANGED_CANDIDATE`，原轨迹的预测净间隙均大于零，最小约 0.079 m。因此检查器返回 `DUAL_CHECK_PASSED_NO_AVOIDANCE_WITNESS`：已证明链路能生成双检查候选，尚未证明它修改了存在动态冲突的轨迹。
- 后续 14 次源轨迹请求因目标直线方向没有至少 0.5 m 自由通道而失败；候选报告中的 20 次等待新源轨迹是后续表现。
- 另有 2 条候选报告涉及原始地图过期。代码中快照原为每 0.5 秒一次，静态先验也要求数据年龄不超过 0.5 秒，处理和传输缺少时间余量。

本轮 JSON 没有阻挡体素的位置，不能确认它们来自实际墙体、移动障碍的当前占据、历史残留还是未知区域。不能据此直接清空占据或把未知区域设为自由。

## 本补丁做了什么

1. 直线自由段不足 0.5 m 时，在已按整机尺寸和裕量收缩的自由网格中进行有限范围搜索，选择可以从当前位置连续安全到达的绕行子目标。未知、占据、地图边界仍不可通行；实际 EGO 返回的完整曲线仍需独立检查及时间缩放。
2. 真值模式地图快照改为每 0.2 秒一次；保留原始采集时间与原有新鲜度要求。其他启动入口仍默认 0.5 秒。
3. 新源轨迹请求失败时保留直接原因；同一份检查 JSON 现在含完整 `source_reports`，包括子目标和直线方向上的体素计数。

搜索有计算量限制，不能保证所有绕行都能找到；它提供影子规划的局部子目标。该补丁没有改变候选通过条件，也没有接入飞控执行。

## 更新、编译和启动

将 `step6_truth_channel_fix_20261113.zip` 复制到 Ubuntu `~/Downloads`。先用原有面板落地，再 Ctrl+C 停止当前 `step6_truth.launch`。本次改到地图 C++ 代码，需要重新编译并启动该入口。

```bash
conda activate planenv
cd ~/ego-planner
tar -czf "$HOME/step6_before_channel_fix_$(date +%Y%m%d_%H%M%S).tgz" \
  src/dynamic_obstacle_sim src/planner/plan_env
unzip -o ~/Downloads/step6_truth_channel_fix_20261113.zip -d ~/ego-planner
source /opt/ros/noetic/setup.bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
chmod +x src/dynamic_obstacle_sim/scripts/*.py
catkin_make -j2 -DPYTHON_EXECUTABLE="$(python -c 'import sys; print(sys.executable)')"
```

编译成功后，在同一终端启动：

```bash
source devel/setup.bash
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$(python -c 'import sys; print(sys.executable)')"
```

继续用原有面板起飞并保持约 1.2 m。保持本轮无人机悬停，由移动障碍和影子规划产生候选；不要将候选当作已经接入执行的飞行轨迹。

## 只运行一次检查

另开 planenv 终端：

```bash
conda activate planenv
cd ~/ego-planner
source devel/setup.bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
python src/dynamic_obstacle_sim/tools/check_step6_truth.py \
  --goal 2.0 0.0 --output "$HOME/step6_truth_check_v2.json"
```

只需回传 `step6_truth_check_v2.json`，无需额外录 bag 或重新做方块标定。只有出现原轨迹存在冲突、精修候选静态和动态都通过，才会得到 `STEP6_SHADOW_PASSED`；如果本次始终无冲突，仍会如实标为未获得避让案例。

## 验证与边界

本地 143 项自动测试通过，包含近处障碍绕行、目标被占据时的安全局部子目标、未知区域拒绝、失败原因保留，以及既有预测和候选回归测试。Python 3.8 语法和启动文件结构已检查。本机没有 ROS/Gazebo 原生编译和运行环境，更新后的 Ubuntu 编译及在线结果仍以本轮执行为准。

当前属于真值位姿辅助、已知静态环境下的影子候选验证。轨迹接续、规划坐标到 PX4 的控制适配、跟踪误差及闭环避障仍是后续步骤。
