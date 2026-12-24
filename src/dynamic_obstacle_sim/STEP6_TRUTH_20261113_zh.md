# Step6 真值模式：一次启动、一次影子检查

本更新实现①真值位姿与深度建图接线、②实际 EGO 源轨迹与静态/动态候选链路。保留 planenv，使用当前无 IMU 注入偏置模型。输出始终 execution_authorized=false，不把候选送入飞控。

## 一次性更新与编译

将 `step6_truth_20261113.zip` 放到 Ubuntu 的 `~/Downloads`。先让当前飞机落地，然后停止旧 `static_avoidance.launch`、旧 Step6、独立障碍生成器和旧 map/world 对齐发布者。本次加入 Gazebo 插件，需要完整重启一次仿真。

在 planenv 终端执行：

```bash
conda activate planenv
cd ~/ego-planner
tar -czf "$HOME/step6_before_truth_$(date +%Y%m%d_%H%M%S).tgz" \
  src/dynamic_obstacle_sim src/planner/plan_manage src/planner/traj_utils
unzip -o ~/Downloads/step6_truth_20261113.zip -d ~/ego-planner
source /opt/ros/noetic/setup.bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
chmod +x src/dynamic_obstacle_sim/scripts/*.py
catkin_make -j2 -DPYTHON_EXECUTABLE="$(python -c 'import sys; print(sys.executable)')"
source devel/setup.bash
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
```

必须等编译成功后启动。此次新增消息和 `libego_truth_state.so`，只复制 Python 文件不够。本机 Windows 没有可用的 ROS/Gazebo 编译环境，实际编译需要在 Ubuntu 完成。

## 启动：一个命令

使用此前已配置好的 PX4/Gazebo 环境，在上面终端运行：

```bash
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$(python -c 'import sys; print(sys.executable)')"
```

它已经包含 Gazebo、PX4、MAVROS、原起飞/保持控制桥、新真值桥、障碍生成器、坐标桥、CV、影子 EGO、有限静态先验和候选精修。不要同时再启动 static_avoidance.launch 或旧 step6_session.launch。

继续用原有操作面板起飞并保持约 1.2 m。此处的起飞控制仍使用 MAVROS；新规划链路使用 Gazebo 真值。不要在原面板输入前进目标或切换跟随；本轮无人机保持悬停。

程序自动检查：

- Gazebo 同时刻机体/深度传感器位姿、有限值、固定相机安装关系。
- 相机内参与规划器配置一致，640×480 深度数据格式正确。
- 图像时间有足够接近的前后位姿，输出相机位姿与深度图同时间戳。
- 当前真值会话和地图新鲜；时钟或真值会话重置后不沿用旧地图/轨迹。
- 静态几何、未知区域和候选连续碰撞检查。

无需运行 frame_alignment_probe.py、旧 check_step6_geometry.py，也无需设置 alignment_confirmed。这里用真值输入的结构与时间检查替代旧 MAVROS/world 标定门槛，并不声称已独立验证 PX4 定位。

## 检查：另一个 planenv 终端执行一次

```bash
conda activate planenv
cd ~/ego-planner
source devel/setup.bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
python src/dynamic_obstacle_sim/tools/check_step6_truth.py \
  --goal 2.0 0.0 --output "$HOME/step6_truth_check.json"
```

命令会等待输入、静态先验和稳定悬停，重启一次障碍回合，然后只向 `/ego_shadow/waypoints` 发送影子目标。目标高度取当前 Gazebo 真值悬停高度，不把旧 map 的 z=1.2 当成 world 的同一高度。

默认收集25秒墙钟时间，结果只需回传 `~/step6_truth_check.json`。如果仿真运行明显慢于实时，可加 `--seconds 60`，不需要重复做一套标定。

| 结果 | 含义 |
| --- | --- |
| `STEP6_SHADOW_PASSED` | 收到实际 EGO 源轨迹，并至少有一次原轨迹动态冲突、修改后候选静态和动态双通过 |
| `DUAL_CHECK_PASSED_NO_AVOIDANCE_WITNESS` | 链路已生成双检查候选，但这次未证明动态避让修改，不算完整避让案例 |
| `NO_VERIFIED_CANDIDATE` | 看 JSON 中 source_reasons 和 reasons；可能为通道、端点或动力学不可行 |
| `CHECK_STOPPED` / `INPUT_INVALID_AT_END` | 输入或会话检查未完成；JSON 保留具体原因 |

检查器从真实 `/ego_shadow/bspline` 收集轨迹编号，仅统计与其匹配的候选。它不把 artificial_fixture 演示结果作为本轮成功。

默认障碍为 x=1.4、y=-2→2、z=0.8 m 的横穿，速度1.0 m/s，运动4秒，尺寸0.6×0.6×1.6 m，观测噪声保留；属于工程测试配置。实际飞行位置、当前深度占据、剩余预测窗口和固定端点可能让部分请求无解，程序不会强行通过。

真值影子模式每0.5秒请求一次新源轨迹，避免错过短横穿时段。源轨迹实际导数界控制在0.4 m/s、0.6 m/s²，候选上限仍为0.5 m/s、0.8 m/s²。粗节点源样条先做保持原曲线的等价细分，再精修，给避让留出控制点自由度与动力学余量。

## 后续回合检查

首次取得避让候选后，如需一次检查回合更新，可在下次启动加 `loop:=true`，检查命令加 `--seconds 45`。源轨迹管理继续在回合切换后作废旧样条并重新请求；JSON 中 episodes、source_reasons 和 reports 可检查恢复情况。此项不是首次接通输入的前置步骤。

## 实现边界

新插件在 Gazebo WorldUpdateEnd 采样，真值桥按图像时刻插值。自动检查确认时间/坐标结构、安装关系和内参，不以“真值”二字替代对运动中渲染时序的实测。运动时的渲染同步留到后续③无障碍低速执行时一并检查，本轮不额外要求飞行或重复方块标定。

静态先验仍只在有限范围内补充自由证据，区域外保持未知，深度占据优先。没有删除动态障碍深度残影或放松机体半径、静态/动态间隙。

此次范围是①②的代码接入。悬停源轨迹限制保留；运动中接续、候选飞控执行和后备动作属于后续③④。这里的成功状态不表示已完成闭环动态飞行避障。
