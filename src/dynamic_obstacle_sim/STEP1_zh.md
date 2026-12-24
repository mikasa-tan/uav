# 动态障碍输入第一轮验收

更新至 2026-10-28。本轮完成输入模块修复、离线检查及一次三秒横穿输入验收，尚未连接动态规划器。
最初 Ubuntu 的 TF 列表没有 world；现已加入本会话的诊断候选并完成静止场景核对。
静态相机、EGO、控制桥、操作面板和用户参数保持原样。

当前状态：持续发布和三维包围球半径已通过本次运行验收；坐标转换节点已
通过 946 对消息的数值核对，静止盒面粗检通过。实际障碍轨迹已完成本场景的离散核对：
按 bag 接收时间对齐，运动段最大位置残差为 0.8 mm；这不是精确采样时间下的误差上界。
参考/观测各 1268 帧，记录区间内无缺号，停止后持续发布 57.5 s。
详见仓库 artifacts/input_acceptance_20261028/验收报告.md。
历史观测缓存与 CV 预测已实现，完成两份 bag 离线开发验证及一次 25.617 s Ubuntu
在线功能验收。见 [STEP3_CV_zh.md](STEP3_CV_zh.md)，已完成的操作无需重复。
第 3 节保留为本次试验的复现步骤，无需因本次结果而重复录制。

当前会话的 frame_alignment_njtg_r0n.json 已回传并用于生成诊断候选。
已按 [STEP2_ALIGNMENT_zh.md](STEP2_ALIGNMENT_zh.md) 完成固定测试盒与深度地图的
叠加检查，无需重复当前这轮静止采集，除非定位会话已发生重置。

对齐 bag 共 47.283 s，盒面所选区域最大体素法向偏差约 7.33 cm；定位与候选的
高度平均残差约 6.66 cm、偏航约 −1°，不能将粗检结果解释为飞行精度或安全保证。
详见仓库 artifacts/alignment_bag_20261028/验收报告.md；不需再录相同静止 bag。

## 1 在 Ubuntu 安装增量更新

先结束飞行、落地上锁，再停止正在运行的动态障碍生成器。
旧的 dynamic_obstacle_step1_update.zip 中核心修复与当前代码一致；如果已安装，
不必重复覆盖。此次完整验收包另外包含位姿采集脚本、它的离线测试和新版说明。
首次部署时，将 dynamic_obstacle_step1_acceptance_update_20261027.zip 放入 ~/Downloads。
在已能运行 PX4 的终端执行：

```bash
cd ~/ego-planner
tar -czf "$HOME/dynamic_obstacle_sim_before_step1_$(date +%Y%m%d_%H%M%S).tar.gz" -C src dynamic_obstacle_sim
unzip -o ~/Downloads/dynamic_obstacle_step1_acceptance_update_20261027.zip -d .
source /opt/ros/noetic/setup.bash
chmod +x src/dynamic_obstacle_sim/scripts/dynamic_obstacle_generator.py src/dynamic_obstacle_sim/scripts/obstacle_frame_bridge.py
python3 -m unittest discover -s src/dynamic_obstacle_sim/tests -v
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

每条命令成功后再继续。更新包只覆盖所列动态障碍包文件；不包含原有
user.yaml、planner.yaml、相机参数、PX4 文件和静态规划源码。新声明的
NumPy、tf、tf2_ros 也是现有静态相机桥使用的依赖。若编译失败，保留首个
错误和 rospack find dynamic_obstacle_sim 的结果，不先重装环境。
完整验收包包含 19 项离线测试，旧修复包为 14 项。离线测试使用 ROS 替身，
通过不等于 Gazebo 实测已通过。

## 2 核对两个坐标系

沿用已经能启动的 Gazebo、PX4、MAVROS 流程。保持无人机静止，不发送目标。

```bash
rostopic echo -n 1 /gazebo/model_states/name
rostopic echo -n 1 /mavros/local_position/pose
```

已确认本次实际模型名为 iris。后续无需重复手工交替读取单帧：将独立脚本
tools/frame_alignment_probe.py 保存到 Ubuntu 的 ~/Downloads/frame_alignment_probe.py，
在已启动 Gazebo、MAVROS 的环境执行（不需要重新编译）：

```bash
cd ~/ego-planner
source /opt/ros/noetic/setup.bash
source devel/setup.bash
python3 ~/Downloads/frame_alignment_probe.py
```

保持仿真运行、无人机停放静止。脚本自动从 /gazebo/link_states 选择 iris 的唯一
base_link 完整名称，读取机体与模型位姿，并匹配时间接近的 MAVROS 位姿。
通常约 10 秒采集 40 组；有效样本不足时继续尝试至约 30 秒，服务本身卡住时
可用 Ctrl+C 结束。它只订阅状态、调用查询服务，在当前目录保存一个唯一命名
的 frame_alignment_*.json，不发布 TF、目标、解锁或运动指令。

回传终端中 FRAME ALIGNMENT REPORT 后的内容，包括 rejected 和 summary。
检查样本数量、仿真时间跨度、时间差、平移/偏航波动、相对倾斜以及模型到机体
的偏移。候选 yaw-only 变换只是诊断量，假设两个参考系重力对齐，且 Gazebo
base_link 与 MAVROS 代表同一机体原点和方向；单次静止测量不能验证这些假设，
也不能证明运动中的定位误差。不要把报告数值直接写入 static_transform_publisher。

模型原点不一定是 MAVROS 位姿代表的机体原点。
同一物理机体 B 的对应位姿满足：

T_map_world = T_map_B × inverse(T_world_B)

需要在静止时取多组对应观测并检查稳定性；单帧值只用于排查。Gazebo 的
model_states 以及 GetLinkState 响应没有 Header，调用前后的 ROS 时钟也不等于
精确采样时刻。脚本记录这些时间信息，只用于静止诊断。若使用模型位姿，
必须先计入模型到 B 的固定外参。不得直接把出生位置当成转换平移量，也不
自动加入全零变换。变换的数值与发布方式在取得这些证据后确定。

本次实测记录（frame_alignment_97l6u47k.json，2026-10-23）：

- 实际机体为 iris::iris::base_link，与模型原点、方向在数值精度内重合。
- 40 组样本覆盖约 7.968 秒，最大调用时钟与位姿时间差约 35.5 ms；没有被拒绝的样本。
- Gazebo 机体位置各轴变化小于 1.2e-7 m；MAVROS 高度峰峰值为 0.09405 m，
  标准差约 0.02914 m。原始高度首尾为 0.06584 m、-0.02502 m，存在时间趋势。
- 候选平移约 (0.00414, -0.00191, -0.02240) m、偏航 -1.75336 度，
  是这个短窗口内的拟合结果，尚未作为固定 TF 使用。

固定坐标转换不能消除定位估计的时变误差，也不应通过跟随每帧估计值修改 TF
来隐藏它。当前结果尚不足以判定 PX4 定位故障，后续也不要求定位完全无噪声。
版本与估计状态已回传：flight_sw_version=17629696 对应 PX4 1.13.2 开发构建；
该帧姿态、速度和位置有效，没有报告 GPS 跳变或加速度异常。无需重复这两项查询。
定位状态标志不能单独证明误差范围可接受；下一阶段通过场景叠加与误差记录
验证候选转换。若已重启 PX4、重置定位或改变出生位姿，不沿用旧采样窗口的数值。
当前静态建图、控制和相机参数无需因本报告而修改。

只有经过对齐验证并存在固定 TF 后，才运行：

```bash
roslaunch dynamic_obstacle_sim obstacle_frame_bridge.launch
```

此时 /dynamic_obstacles/map 应保留输入时间戳、frame_id 为 map；位置和速度
随实际旋转/平移变换。没有 TF 时节点会提示原因并拒绝输出，这是预期行为。

## 3 已完成的独立输入验收：复现步骤

本步骤只测试障碍运动和输入，无人机仍停放在此前的 world 原点附近。
保持现有 Gazebo、PX4、MAVROS 运行，不发送飞行目标。停止旧的动态障碍生成器，
同一时刻只运行一份。下面每个终端均先 source /opt/ros/noetic/setup.bash
和 ~/ego-planner/devel/setup.bash。

终端 A 先开始录制。mktemp 创建新的目录，避免覆盖已有记录：

```bash
CHECK_DIR=$(mktemp -d "$HOME/dynamic_input_check.XXXXXX")
rosbag record -O "$CHECK_DIR/input.bag" /clock /dynamic_obstacles /dynamic_obstacles/ground_truth /gazebo/model_states
```

终端 B 启动短程验收。运动持续 3 秒，从 (0,-2.4,0.8) 到 (0,-1.2,0.8)，
避免原 12 秒横穿路径经过停放在原点的无人机。本次只覆盖 launch 的时长参数，
不会改写 crossing.yaml。飞行试验时另行恢复完整场景。

```bash
roslaunch proposal_a_gazebo_env dynamic_obstacles.launch scenario:=crossing duration:=3.0 loop:=false start_delay:=3.0
```

终端 C 观察消息频率，障碍停止后再观察至少 5 秒，Ctrl+C 退出频率统计：

```bash
rostopic hz /dynamic_obstacles
```

随后在终端 C 执行：

```bash
rostopic echo -n 1 /dynamic_obstacles/ground_truth
rosservice call /gazebo/get_model_state "{model_name: 'room_obstacle_0', relative_entity_name: 'world'}"
rostopic echo -n 1 /dynamic_obstacles
```

预期：等待、运动、结束后都继续发布，正常调度下频率接近 20 Hz；终点参考
中心为 world (0,-1.2,0.8)，参考线速度为零，radius 为 0.91，episode_time
大于 3。观测仍含位置/速度噪声，不能要求其每个数值等于参考真值。
实际模型查询必须 success=true，终点位置应接近参考值。保留生成器的启动
信息；若同名模型已存在，需要核对原实体尺寸，不能只凭消息认定创建成功。

完成后在终端 A 按 Ctrl+C，等待 rosbag 正常关闭；再停止终端 B 的生成器。
回传终端 B 的启动信息、终端 C 的输出和录制的 input.bag。终点查询只是粗检，
整段记录用于比较实际轨迹与公式参考，检查等待/运动/停止三个阶段的时间间隔。
model_states 没有测量时间戳，bag 接收时间不能当作精确采样时刻；比较时需要
说明对齐误差，不能仅凭单帧接近就宣称运动延迟或连续碰撞评价通过。

## 4 本轮验收与下一步

本次 input.bag 已分析，不重复请求第 3 节的数据。它未录制 MAVROS 位姿或 TF，
因此当前会话的 world/map 关系仍需用现有采集脚本获取，并通过场景叠加验证；
定位重启后的变换不能直接使用旧窗口数值。之后接入障碍历史缓存与 CV 预测。
动态点过滤、动态 QP、未来轨迹切换和动态飞行仍属于后续步骤。

数据版本变化：0.2 的采样编号包含启动等待，漏掉的采样不补发，停止后仍记录。
因此相同 seed 与旧版的噪声序列不按旧索引直接对齐。新采集应单独标记版本；
既有 CSV 和 rosbag 保留原样，校准不混用版本。
