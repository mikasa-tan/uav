# EGO 轨迹与动态预测的只读碰撞监测

本轮已实现监测核心、ROS 诊断消息、独立演示和测试；总计 61 项离线测试通过。
2026-10-29 更新：用户已回传四种 Ubuntu 演示报告，状态和关键字段均符合预期。
提供的 iris2 与 D435i 六个 collision 几何最大覆盖半径为 0.384385 m，可由 0.40 m 覆盖；
当前加载的六个碰撞体清单现已核对一致。静止姿态对照的平均倾斜依次为约
3.69°（原组合）、1.29°（关闭模型偏置）、0.049°（再清零加速度计补偿并关闭自动标定）。
最新 30 s 记录的水平比力残差均值模为约 0.00283 m/s²；十项恢复文件与完整备份一致，
用户录制后已恢复旧参数。因此零补偿记录不代表当前在线状态，也不替代当前会话的坐标验收。
静止偏置诊断在此收束，下一步推进动态候选轨迹生成、独立验证和执行衔接；
无需重做四种演示、CV 频率检查或追加专门的静止 IMU 记录。
详见 [最新结论与推进路线](../../artifacts/imu_accel_zero_20261029/结论与推进路线.md)。
真实入口在当前会话坐标未确认时仍保持 UNKNOWN；这不阻塞同坐标系的离线算法开发。
2026-10-29 后续：已补齐复用 CV 的动态候选精修模块和独立演示，见
[第五步：动态候选生成](STEP5_DYNAMIC_CANDIDATE_zh.md)。它只发布候选，不连接飞行执行器。
本轮结果和下一步联合记录见 [确认结果与下一步](../../artifacts/collision_monitor_acceptance_20261029/确认结果与下一步.md)。
不需要为此起飞，也不需要重新调试已验收的 CV 发布频率。

## 1 实现步骤和计算范围

### 第一步：还原 EGO 的位置样条

订阅 `/planning/bspline`，读取 order、knots、pos_pts、start_time、traj_id。
按当前源码的含义，order 是次数 p，N 个控制点对应 N+p+1 个节点。
实际节点域是 `[knots[p], knots[N]]`，绝对时间 t 映射到：

`u = (t - start_time) + knots[p]`

使用与 EGO 一致的 de Boor 求值；不假定节点间隔固定为 0.1 s，也不把控制点直接当轨迹点。
本轮支持当前 EGO 使用的严格递增节点、次数 1–5、最多 512 个控制点。
重复节点或非法输入报告 UNKNOWN，不能静默换成其它轨迹。轨迹区间外不做端点外推。

Bspline 消息没有 frame_id；本入口明确依赖当前 planner.launch 的 map 规划约定。
它监测的是**最新收到的计划轨迹**，不证明该轨迹已被飞控接受或无人机实际跟踪。

### 第二步：按同一绝对时间查询障碍

订阅 `/dynamic_obstacles/predictions`，要求 map、valid=true、状态 ready/明确 empty。
数组查询时间和各对象观测时间都要新鲜（默认不超过 0.2 s）。
检查输出的所有中心是否符合其 CV 状态；不能把其它预测模型误当成恒速连续曲线。

`p_obstacle(t) = position_at_observation + velocity * (t - observation_stamp)`

默认检查从监测时刻开始的 1 s。只使用样条与障碍预测共同有效的时间区间，
短于请求区间时设置 full_window=false，不以部分结果宣称整个请求窗口可分离。
未来才开始的样条、已结束样条、陈旧输入、错误坐标系、时钟回退均报告 UNKNOWN。

### 第三步：比较实体球并约束采样间漏检

定义名义间隙：

`g(t) = ||p_uav(t) - p_obstacle(t)|| - (robot_radius + obstacle_radius + margin)`

robot_radius 必须覆盖以 base_link 为中心的无人机实体，包含旋翼与相机。
obstacle_radius 来自预测消息，当前盒体为 0.91 m。margin 为显式附加裕量，默认 0，
不冒充已校准的预测误差、定位误差或跟踪误差。当前算法只评估名义几何。

默认时间间隔不超过 0.02 s。利用样条导数控制点的最大范数得到无人机速度上界，
再加障碍物 CV 速度范数，得到相对速度上界 L。
每个采样间隔 `[t_i,t_(i+1)]` 的名义间隙下界取：

`min(g_i, g_(i+1)) - L * (t_(i+1)-t_i)/2 - 1e-8`

任意时刻距离某个端点不超过半个间隔，因此该下界约束采样间可能发生的距离下降。
最后一项是数值容差；这不是经过形式化浮点验证的安全证书。
若采样端点均分离但下界不为正，返回 UNKNOWN / between_samples_unresolved。
这是“还不能排除采样间冲突”，不能被下游当作 CLEAR。

每次最多 2000 个时间点、32 个障碍物，超限报告 UNKNOWN；记录实际墙钟计算耗时。
当前没有硬实时截止保证，Ubuntu 的实际计算开销需要在线记录验证。

### 第四步：只发布诊断

每 0.1 s 发布 `/dynamic_collision_monitor/report`，类型为 CollisionMonitorReport。

| status | 含义 |
|---|---|
| NOMINAL_CLEAR | 整个请求时间窗口具备有效数据，且所有对象的连续名义间隙下界为正；或收到明确空对象快照 |
| NOMINAL_CONFLICT | 检查区间内至少一个采样时刻出现名义球体重叠，是候选冲突证据 |
| UNKNOWN | 输入/几何/坐标未确认、时间覆盖不足、采样间无法排除接触或资源上限等原因 |

NOMINAL_CLEAR 不等于真实飞行安全；NOMINAL_CONFLICT 也不等于真实实体必然碰撞，
因为包围球可能保守且 CV 有预测误差。三个状态都不会直接改变飞行控制。

主要字段：

- checked_start/end：本次实际检查的绝对时间区间；full_window 表示是否完整覆盖请求窗口。
- has_distance：是否有有效间距统计；false 时数值字段为 NaN，不能读取为零。
- clearance_lower_bound：检查区间内全部对象的最小名义间隙下界。
- clearance_sampled_min：所有采样中的最小名义间隙，是连续最小值的采样上界，未声称精确求到极小值。
- closest_obstacle_id / closest_sample_time / center_distance_at_closest_sample：采样名义间隙最小处的对象、时刻和中心距离。
- has_candidate_interval / candidate_start/end：最早无法排除接触的采样间隔，可能早于实际接触。
- has_conflict_witness / witness_time / witness_obstacle_id：最早采样到的重叠证据，不是精确连续首次接触时刻。
- processing_ms：本次计算的单调墙钟耗时。

## 2 已完成的验证

新增 21 项测试，加原有 40 项，共 61 项：

- EGO 时间原点、解析直线、独立均匀三次基函数对照、非均匀曲线与密集参考核对。
- 名义分离、重叠、相切、多对象、额外裕量。
- 在两个采样点之间穿过障碍：粗采样报告 UNKNOWN，细分后找到 NOMINAL_CONFLICT。
- 消息年龄、错误坐标、陈旧对象、显式空数组、非法 CV 输出。
- 未开始/已结束/部分时间覆盖、轨迹替换、乱序、时钟回退、未确认半径及标定。
- ROS 诊断字段和时间序列化适配检查。

另将本次实际 bag 的 513 条预测输入与**人工静止样条**组合验证：
511 条有效输入的远离场景均得到 NOMINAL_CLEAR，511 条重叠场景均得到 NOMINAL_CONFLICT，
两条历史不足输入在两种场景下都得到 UNKNOWN。共 1026 次检查通过。
人工无人机半径为 0.1 m，仅属数学测试；不是对 iris 尺寸的估计。
当前 bag 没有真实 EGO 样条，这项检查不能替代真实轨迹在线验收。

详细结果在 Windows：`D:/ego-planner/artifacts/collision_monitor_20261028/`。

## 3 Ubuntu 安装

将 `dynamic_collision_monitor_update_20261028.zip` 复制到 Ubuntu 的 `~/Downloads`。
它依赖前一轮已安装的 CV 更新包。逐条执行；遇到错误保留首个错误，不继续后面的步骤：

```bash
cd ~/ego-planner
tar -czf "$HOME/dynamic_obstacle_sim_before_monitor_$(date +%Y%m%d_%H%M%S).tar.gz" -C src dynamic_obstacle_sim
unzip -o ~/Downloads/dynamic_collision_monitor_update_20261028.zip -d .
source /opt/ros/noetic/setup.bash
chmod +x src/dynamic_obstacle_sim/scripts/dynamic_collision_monitor.py src/dynamic_obstacle_sim/scripts/collision_monitor_fixture.py
python3 -m unittest discover -s src/dynamic_obstacle_sim/tests -v
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
python3 -c "from dynamic_obstacle_sim.msg import CollisionMonitorReport; from dynamic_obstacle_sim.collision_monitor import Spline; print('Monitor imports OK')"
```

预期 61 个测试通过、编译成功，最后输出 `Monitor imports OK`。
不需要添加 SciPy 等新数值依赖。

## 4 先验收独立演示，不发送飞行目标

Gazebo 可以继续运行，无人机保持静止。若启用了仿真时间，保持仿真时钟前进。
结束已有同名 dynamic_collision_monitor 节点，避免重复实例。

```bash
roslaunch dynamic_obstacle_sim collision_monitor_demo.launch case:=conflict
```

该入口只在 `/collision_monitor_test/trajectory` 和 `/collision_monitor_test/predictions`
发布人工输入。**不向 `/planning/bspline`、`/planning/pos_cmd` 或 MAVROS 发布。**
独立数学场景不存在物理标定问题，因此演示显式设置其半径为 0.1 m、坐标关系已知；
这些配置不会写入真实轨迹入口。

在另一个已 source 的终端等待约 2 秒，再执行：

```bash
rostopic echo -n 1 /dynamic_collision_monitor/report
```

应看到 NOMINAL_CONFLICT、has_conflict_witness=true、clearance_sampled_min 为负。
Ctrl+C 退出演示，再分别启动并查询下面三种情况；每次只运行一个演示：

```bash
roslaunch dynamic_obstacle_sim collision_monitor_demo.launch case:=clear
```

预期 NOMINAL_CLEAR、full_window=true、clearance_lower_bound>0。

```bash
roslaunch dynamic_obstacle_sim collision_monitor_demo.launch case:=future
```

预期 UNKNOWN，reason 为 trajectory_not_started。

```bash
roslaunch dynamic_obstacle_sim collision_monitor_demo.launch case:=stale
```

预期 UNKNOWN，reason 为 prediction_stale。

若要录制演示结果：

```bash
rosbag record -o "$HOME/collision_monitor_demo_check" /clock /collision_monitor_test/trajectory /collision_monitor_test/predictions /dynamic_collision_monitor/report
```

先回传编译/导入结果以及四种情况的 report。这一步不需要无人机起飞。

## 5 真实输入前的两项核对（2026-10-29 已有新回传）

以下请求保留为上一轮验收说明。用户现已提供模型文件、确认 iris2 来源目录，并完成
新的 frame_alignment_iavj5r0f.json 采样；不要再次要求同样文件或重复执行 probe。
当前碰撞体清单和定位/IMU 联合记录也已收到并完成分析，操作见本页顶部的最新链接。

用户本轮已明确回复“半径未确定；重启过”。这两项不能靠默认数字替代。

**实体几何：**提供当前实际使用的无人机模型 SDF 及其引用的机体、旋翼、D435i 模型文件。
本地启动配置指向 `$(rospack find mavlink_sitl_gazebo)/models/iris_fusion/iris_fusion.sdf`，
但本机没有该模型源文件。若 collision 几何引用 mesh，还需要对应 mesh 才能核对边界。
之后按各 link 相对 base_link 的位姿，求覆盖全部相关几何的球半径；不要将静态地图
0.5 m 膨胀、控制桥跟踪误差上限或障碍物 0.91 m 半径拿来当无人机实体半径。

**重启后的坐标关系：**保持当前 Gazebo/PX4/MAVROS 运行、无人机静止，重新运行已有只读脚本一次：

```bash
cd ~/ego-planner
python3 src/dynamic_obstacle_sim/tools/frame_alignment_probe.py
```

回传新报告后再确定本会话的候选关系及需要的场景核对。该脚本不发送 TF 或飞行指令。
不沿用早上已经失去会话适用依据的固定候选，也不需要重装飞控。

当前直接启动真实入口是允许的，但会明确显示 UNKNOWN / robot_radius_unconfirmed：

```bash
roslaunch dynamic_obstacle_sim collision_monitor.launch
```

只有半径与当前坐标关系确实核对后，才给该 launch 设置对应 robot_radius 和
alignment_confirmed 参数。现在不要仅为了消除 UNKNOWN 改成任意数值或 true。
即使配置完成，无规划轨迹时 no_trajectory 仍是正常状态。

## 6 后续真实轨迹验收与尚未处理的问题

几何与坐标准备好后，读取已有 `/planning/bspline` 与 `/dynamic_obstacles/predictions`，
记录 `/dynamic_collision_monitor/report`；再加入 `/ego_bridge/odom`、`/planning/pos_cmd`
核对执行关联。不能把最后一份收到的计划自动当作已确认执行的轨迹。

当前 traj_server.cpp 收到未来 start_time 的新样条后会立即替换缓存；在开始前的
负相对时间分支中仍可能发布初始化的零位置。本轮监测器对此返回 UNKNOWN，
没有修改控制代码。之后加入未来执行起点或自动重规划前必须修复该切换问题。

本轮没有连接重规划触发、修改 EGO 优化器、清理动态占据残影或验证实飞。
下一阶段先核对只读监测的真实时间和几何，再实现动态地图处理与重规划触发。
