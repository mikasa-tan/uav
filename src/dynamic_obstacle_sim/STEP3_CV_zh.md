# 历史缓存与恒速预测：安装及在线检查

本轮已实现缓存、CV 预测、ROS 消息、RViz 展示，并用已有两份 bag 做离线回放。
本机 40 项离线测试通过；随后收到 25.617 s Ubuntu 在线 bag，511 次 ready、
2 次重启后的 warming_up，发布约 20 Hz。500 帧完整可复算输出与核心数值一致，
名义预测在线功能验收已完成。详见仓库 artifacts/cv_online_20261028/在线验收报告.md。
以下安装和运行步骤保留为复现说明，已完成者无需重复执行。
本模块不发布飞行目标或控制指令，也没有接入 EGO 的避障决策。

下一阶段的只读动态碰撞监测已实现并完成离线检查，见
[STEP4_COLLISION_MONITOR_zh.md](STEP4_COLLISION_MONITOR_zh.md)。真实接入前需要确认
无人机实体半径和重启后的坐标关系；可以先执行独立演示。

## 1 已实现的行为

- 输入默认 `/dynamic_obstacles/map`，完整障碍数组；同一帧没有出现的 ID 会被移除。该约定适用于当前生成器，不能直接用于只发布增量的检测器。
- 按 ID 保存最近 0.5 s 的位置、速度、观测时间，最多 50 个样本；20 Hz 稳定输入时通常是 11 个样本。
- 最少 3 个样本，时间跨度至少 0.1 s，才生成有效预测。
- `v_hat = mean(v_i)`；`p_hat(t_obs)=mean(p_i+v_hat*(t_obs-t_i))`。
- `p_hat(t_query+tau)=p_hat(t_obs)+v_hat*(t_query+tau-t_obs)`。
- 输出 0–2 s，每 0.1 s 一个中心，共 21 个点；20 Hz 查询和发布。所有时间使用 ROS/仿真时钟。
- 回合/seed 改变、递增时间下 sample_index 重置、观测间隔超过 0.2 s、时钟回退会清空旧历史。
- 输入陈旧、错误坐标系、重复/倒序时间、非法几何、NaN、重复 ID 会失效；不会保留旧预测假装有效。
- 小幅超前时间戳可以缓存，但查询时间尚未到达时报告 `future_input`。超过 10 ms 的未来输入拒绝。
- 实体更名或尺寸改变会重新积累对应 ID 的历史；刚出现的对象未准备好时整组预测暂不标记有效。

只使用已经收到的位置和速度观测；不读取 `ground_truth`、运动类型、运动脚本、结束时间或未来状态。seed/episode 仅用于识别回合和重置。输入协方差没有被冒充成预测覆盖保证；当前输出是名义中心和实体半径，没有统计安全管。

## 2 输出协议

`/dynamic_obstacles/predictions` 类型为 `dynamic_obstacle_sim/ObstaclePredictionArray`。

| 字段 | 含义 |
|---|---|
| header.stamp | 预测查询时间 `t_query` |
| header.frame_id | 默认 map |
| time_offsets | 相对查询时间的偏移 |
| obstacles[].observation_stamp | 该状态的最新观测时间 `t_obs` |
| position_at_observation / velocity | 在 `t_obs` 的滤波状态 |
| obstacles[].positions[k] | `header.stamp + time_offsets[k]` 的预测中心 |
| history_count / history_span | 实际使用的历史样本数与时间跨度 |
| size / radius | 实体尺寸和包围球半径，不含预测不确定性 |

| status | valid | 下游应如何理解 |
|---|---|---|
| ready | true | 当前完整快照中的对象都有有效名义预测 |
| empty | true | 收到明确的空障碍快照，不是输入丢失 |
| warming_up | false | 需要更多历史 |
| no_input / stale | false | 没有输入 / 输入超过 0.2 s |
| invalid_input / future_input / clock_reset | false | 当前不能使用预测 |

`valid=false` 时 obstacles 为空，**不能当成环境无障碍**。后续规划器必须检查 valid、status 和时间戳，并自行在消费时再次核对新鲜度。输出中没有动态避障安全保证。

`/dynamic_obstacles/prediction_markers` 的绿色线和小球显示未来中心，显示球径仅为 7 cm，不是实际实体或安全边界。每次刷新清除旧标记，失效时清屏。

## 3 两份 bag 的开发验证结果

| 数据及阶段 | 2 s 位置 RMSE：原始单帧 CV | 2 s 位置 RMSE：窗口 CV |
|---|---:|---:|
| 静止对齐 bag | 24.07 cm | 8.57 cm |
| 横穿 bag：全部有效评分时刻 | 27.05 cm | 15.17 cm |
| 横穿 bag：运动阶段的查询 | 41.87 cm | 41.27 cm |
| 横穿 bag：停止后前 0.5 s 的查询 | 19.38 cm | 39.99 cm |
| 横穿 bag：停止至少 0.5 s 后 | 24.79 cm | 8.59 cm |

窗口平均减小静止噪声，但突然停止时有滞后，本轮停止约 0.35 s 后估计速度模长首次低于 0.1 m/s。
运动阶段的一部分 2 s 查询跨越未来停止点；CV 不知道未来何时停止，因此不能用恒速段的解释覆盖启停误差。
保留这个基线，不根据这两条记录反复挑参数。它们是开发检查，不是独立校准或正式测试集。

静止 bag 共 946 次查询：2 次 warming_up、944 次 ready。横穿 bag 共 1268 次查询：2 次 warming_up、1265 次 ready、1 次 future_input（该条消息时间比 bag 接收时间超前约 1 ms，未强行改写时间）。两份数据断流后均按预期进入 stale。
2 s 评分仅保留 bag 中有未来实际状态的时刻，分别 903、1225 个；并非每次 ready 都有足够未来真值。
横穿 bag 仅在自身 world 坐标下验证算法，未借用另一个会话的 TF。

Windows 完整结果位于 `D:/ego-planner/artifacts/cv_prediction_20261028/`。
回放只将当前/过去观测送入与在线相同的核心，实际 `/gazebo/model_states` 用于事后位置评分，按接收时间插值；不是严格采集时间或实际 ROS 调度性能测试。

## 4 在 Ubuntu 安装

把 `dynamic_obstacle_cv_update_20261028.zip` 复制到 Ubuntu 的 `~/Downloads`。
该增量包依赖前一轮已安装的 dynamic_obstacle_sim 对齐验证包。
无人机保持落地静止；如已有本轮预测节点，先退出该节点。

逐条执行，出现错误就保留首个错误，不继续运行后面的步骤：

```bash
cd ~/ego-planner
tar -czf "$HOME/dynamic_obstacle_sim_before_cv_$(date +%Y%m%d_%H%M%S).tar.gz" -C src dynamic_obstacle_sim
unzip -o ~/Downloads/dynamic_obstacle_cv_update_20261028.zip -d .
source /opt/ros/noetic/setup.bash
chmod +x src/dynamic_obstacle_sim/scripts/obstacle_cv_predictor.py
python3 -m unittest discover -s src/dynamic_obstacle_sim/tests -v
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
python3 -c "from dynamic_obstacle_sim.cv_predictor import CVPredictor; from dynamic_obstacle_sim.msg import ObstaclePredictionArray; print('CV imports OK')"
```

预期为 40 个测试通过，编译成功，最后输出 `CV imports OK`。不需要在 Ubuntu 安装 rosbags 或 matplotlib；在线模块只使用已有 NumPy 和 ROS 依赖。

## 5 先连接当前静止场景

若当前对齐验证 launch 仍在运行并持续输出 `/dynamic_obstacles/map`，保持它运行，在新终端执行：

```bash
cd ~/ego-planner
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch dynamic_obstacle_sim cv_prediction.launch rviz:=true
```

另一个已 source 的终端检查：

```bash
rostopic echo -n 1 /dynamic_obstacles/predictions/status
rostopic echo -n 1 /dynamic_obstacles/predictions/valid
rostopic hz /dynamic_obstacles/predictions
```

正常输入约 0.1 s 后应为 ready / True，发布约 20 Hz。频率观察 5 秒后 Ctrl+C 结束。
绿色预测点应在静止盒体附近随噪声小幅变化；不要求所有点完全不动。
如果是 no_input 或 stale，检查 `/dynamic_obstacles/map` 是否持续发布，不修改 TF 来修复输入中断。

## 6 再做无人机静止、障碍物运动的展示

先用 Ctrl+C 退出第 5 节预测 launch，以及此前的 alignment_check.launch。
不要让两份同名生成器、转换节点或候选 TF 同时运行。保留现有 Gazebo/PX4/MAVROS。

此入口沿用本会话候选变换；若 Gazebo/PX4 或定位已重置，不直接使用旧候选。此前创建的 alignment_check_box 若仍存在，可删除这个专用测试盒：

```bash
rosservice call /gazebo/delete_model "{model_name: 'alignment_check_box'}"
```

没有该模型时返回失败只表示不需要删除。静态地图可能暂时保留旧占据；本轮预测展示不消费该地图，也不执行飞行。

启动已经核对过的短横穿路径（world `(0,-2.4,0.8)` → `(0,-1.2,0.8)`，0.4 m/s，持续 3 s）：

```bash
roslaunch dynamic_obstacle_sim cv_prediction_demo.launch
```

入口包含生成器、当前候选 TF、坐标转换、预测节点和 RViz。黄色是公式参考盒，青色是带噪观测，绿色是名义预测中心。room_obstacle_0 是前一轮同尺寸横穿测试使用的模型；若已有同名模型被你替换为其它尺寸，先恢复本试验模型。

录制并重启一次运动，确保启动、运动、停止阶段都在 bag 内：

```bash
rosbag record -o "$HOME/cv_prediction_check" /clock /tf_static /dynamic_obstacles /dynamic_obstacles/map /dynamic_obstacles/ground_truth /dynamic_obstacles/predictions /gazebo/model_states
```

再开一个已 source 的终端：

```bash
rosservice call /dynamic_obstacles/restart "{}"
```

记录约 15 s 后 Ctrl+C 正常结束录包。应能看到运动时预测沿行进方向展开，停止后预测速度逐渐回到零附近；这段约半秒的过渡正是本轮已量化的滤波滞后。

先回传第 4 节编译/导入结果，以及第 5 节 status、valid 和发布频率。第 6 节运行后可提供新 bag 的 Windows 路径，以便验收真实 ROS 调度、重启和在线输出。

## 7 实现位置与范围

- `src/dynamic_obstacle_sim/cv_predictor.py`：独立缓存和预测核心。
- `scripts/obstacle_cv_predictor.py`：ROS 订阅、周期查询、消息和显示。
- `msg/PredictedObstacle.msg`、`msg/ObstaclePredictionArray.msg`：明确观测时间和查询时间。
- `tests/test_cv_predictor.py`：新增 16 项检查；加原有 24 项，共 40 项。

模块导出采用 [catkin 官方 Python 安装方式](https://raw.githubusercontent.com/ros/catkin/noetic-devel/doc/howto/format2/installing_python.rst)；定时器使用 [rospy Noetic 的时钟回退重置接口](https://raw.githubusercontent.com/ros/ros_comm/noetic-devel/clients/rospy/src/rospy/timer.py)。时钟回退时核心也清空历史；这不表示上游生成器、TF 或定位已经自动恢复，整条系统仍需按此前流程重启并核对。

尚未完成：在线断流/时钟回退等故障注入、动态地图残影清理、动态碰撞检查、重规划与闭环飞行。当前名义预测及 0.91 m 实体半径不能代替安全裕量或连续碰撞验证。
