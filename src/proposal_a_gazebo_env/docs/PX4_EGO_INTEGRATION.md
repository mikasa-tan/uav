# 从房间推进到感知、规划与飞行

## 目标架构与当前边界

推荐最终接入：Gazebo Classic 房间与动态模型 → 机载深度相机 → 点云/占据地图 → EGO 轨迹 → 轨迹指令适配 → MAVROS → PX4 SITL → Gazebo 无人机。SITL 指飞控固件在电脑中运行的软件在环仿真。

动态信息还需要单独一条支路：障碍物观测 → 历史缓存与预测 → 随时间变化的障碍物约束 → 局部轨迹优化。占据地图和动态目标预测承担不同职责。

当前上传脚本能生成模型、驱动障碍物、发布解析真值及加噪声观测；它不生成房间、无人机、相机、控制器、动态跟踪器，也不会让 EGO 自动处理自定义障碍物消息。本包仅落实房间和场景配置，下面描述需要继续接入的模块。

## 第一步：确认软件组合

下面示例面向 Ubuntu 20.04 / ROS Noetic / Gazebo Classic 11，以及 PX4 v1.14 的目录结构。它是可复现的版本示例，不是要求替换已有可用 PX4。

先读取当前环境：

```bash
lsb_release -ds
rosversion -d
gazebo --version
rospack find ego_planner
rospack find dynamic_obstacle_sim
rospack find px4
rospack find mavros
```

未安装 PX4 时，按 PX4 官方版本文档配置单独目录；不要在当前 EGO 工程中混装 ROS 2 或新版 Gazebo。官方 ROS 指南的部分安装段落仍举 Melodic/Gazebo 9 示例，不要机械执行覆盖现有 Noetic 的步骤。

参考：
- PX4 v1.14 Gazebo Classic：https://docs.px4.io/v1.14/en/sim_gazebo_classic/
- PX4 ROS/Gazebo 接入：https://docs.px4.io/v1.14/en/simulation/ros_interface
- 开发环境：https://docs.px4.io/v1.14/en/dev_setup/dev_env_linux_ubuntu

对一个已下载并装好依赖的 PX4 v1.14 checkout，示例构建与环境设置如下（替换为实际路径）：

```bash
source /opt/ros/noetic/setup.bash
source ~/ego-planner/devel/setup.bash
cd ~/PX4-Autopilot
DONT_RUN=1 make px4_sitl_default gazebo-classic
source Tools/simulation/gazebo-classic/setup_gazebo.bash "$PWD" "$PWD/build/px4_sitl_default"
export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$PWD:$PWD/Tools/simulation/gazebo-classic/sitl_gazebo-classic"
rospack find px4
rospack find mavlink_sitl_gazebo
```

PX4 的前视深度相机模型是 `iris_depth_camera`。官方单独运行目标为 `make px4_sitl gazebo-classic_iris_depth_camera`；ROS 联调使用带 ROS 包装的 launch，以便 `/gazebo/spawn_sdf_model` 和相机 ROS 插件正常工作。单独的模型演示目标和本包的室内 launch 是不同启动方式，不要一起执行。

## 第二步：先让飞行器悬停

先停止房间和障碍物 launch。保留一个 Gazebo 实例；不要同时运行 EGO 原先的 SO3 仿真无人机。

检查本地模板依赖与 PX4 launch 参数：

```bash
ls "$(rospack find mavlink_sitl_gazebo)/models/iris_depth_camera/iris_depth_camera.sdf"
sed -n '1,180p' "$(rospack find px4)/launch/mavros_posix_sitl.launch"
```

确认其中有 `vehicle`、`sdf`、`world`、`x/y/z`、`gui` 参数。本包 `px4_room.launch` 使用这些参数；本地版本若不同，按实际文件调整。该模板用 `vehicle:=iris` 保留 Iris 飞控机型，另用 `sdf` 选择带前视相机的机体。

```bash
roslaunch proposal_a_gazebo_env px4_room.launch
```

PX4 未安装或接口不匹配时，此命令不会工作；本包不含 PX4 安装器。启动后检查：

```bash
rostopic echo -n 1 /mavros/state
rostopic echo -n 1 /mavros/local_position/odom
rostopic list | grep -E 'camera|depth|points|clock|gazebo'
```

通过条件：`connected: true`，位姿有效且连续，有 ROS 仿真时钟和 Gazebo 服务。

再按官方 Offboard Python 示例创建独立悬停节点，先将局部悬停目标高度设为约 1.2 m，并根据实际地面/局部原点偏置核对世界高度。不要直接照抄示例的 2 m 高度到所有房间。

官方代码：https://docs.px4.io/v1.14/en/ros/mavros_offboard_python

Offboard 是飞控接收外部目标指令的模式。必须先发送一段持续目标流，再请求模式切换和解锁；联调建议 30–50 Hz 持续发布，不能只发一次目标。通过条件：在房间内稳定悬停一段时间，目标和反馈高度一致，无明显漂移。没有稳定悬停时先不启动 EGO。

默认 PX4 仿真定位可用于先验收工程链路。真实室内无 GPS 的研究验证，后续应切换为与实机一致的 VIO/LIO 等定位来源，并在实验中明确说明定位条件。

## 第三步：打通相机、坐标和时间

相机的实际话题以 `rostopic list` 为准，不假定模型一定叫 `/camera/depth/points`。要有深度图或 PointCloud2；仅有 RGB 图像不足以直接输入 EGO 三维占据地图。

官方相机插件教程：https://classic.gazebosim.org/tutorials?cat=connect_ros&tut=ros_depth_camera

建议起步时选择“世界坐标点云”路线，明确保留一个点云输入；也可以用深度图+同步相机位姿路线，但需额外正确配置内参、深度单位、相机外参。不要同时输入两路未经核对的重复几何。

关键坐标关系：

- `world`：房间及障碍物生成器的世界系；
- 飞控局部系：MAVROS local_position 的实际 header.frame_id；
- `base_link`：机体系；
- 相机 optical frame：相机光学系。

无人机在世界 x=-4 处出生时，MAVROS 的局部 x 仍可能接近 0。必须标定/确认 world 到飞控局部系的旋转与平移：`p_world = R_world_local * p_local + t_world_local`。不要仅更改 header.frame_id 或发布未经核对的单位变换。规划目标、无人机状态、点云和障碍物轨迹要统一在同一坐标系；向 MAVROS 发控制目标时进行逆变换。

点云转换必须使用图像/点云采集时刻的 TF，而不是任意最新机体姿态。光学系与机体系方向不同；速度也要旋转，协方差需要时用 R*Sigma*R^T，yaw 亦需对齐。MAVROS 的常用本地 ROS 接口使用 ENU 约定，由插件处理 PX4 内部 NED，不要重复变换一次。

新接口的建议命名（尚不存在，需实现）：

| 接口 | 类型 | 要求 |
| --- | --- | --- |
| `/uav/odom_world` | `nav_msgs/Odometry` | world 系的飞机位置、姿态、速度，保留测量时刻 |
| `/uav/cloud_world` | `sensor_msgs/PointCloud2` | 用正确外参与时刻变换后的世界点云 |
| 相机原始话题 | `sensor_msgs/Image`/`PointCloud2` | 仿真传感器实际输出 |

在 RViz 中叠加静态房间、世界点云和无人机姿态，绕 yaw 转动无人机：墙面应保持世界位置不变。通过条件：墙面不跟着飞机旋转、无明显重影或轴向翻转，盒体也能出现在点云中。进一步量化静止墙面的配准误差，而不只凭截图判断。

## 第四步：EGO 静态避障

复制本地 `run_in_sim.launch`，另建 Gazebo 专用 launch，保留原工程基线。根据你此前核对的链路，原来的 `/visual_slam/odom` 来自 SO3 仿真，`/pcl_render_node/cloud` 来自 EGO 自身点云渲染器；它们不会因 Gazebo 打开了房间就自动换成 Gazebo 数据。

在新 launch 中：

1. 保留规划节点、waypoint_generator 和 traj_server；
2. 移除/禁用随机地图生成、原点云渲染器、SO3 无人机仿真及其控制链；
3. 把规划器里程计接到 `/uav/odom_world`，地图输入接到 `/uav/cloud_world`；
4. 检查本地 `grid_map.cpp` 的 `cloudCallback` 是否做坐标变换，避免漏变换或重复变换；
5. 设置覆盖完整房间的地图范围、地面/顶棚高度、飞机外形膨胀半径；
6. 初始调试速度约 0.5 m/s、加速度约 1 m/s²，可按跟踪结果调整；保持对照实验各方法参数一致。

原有话题需实际查证：

```bash
rostopic type /planning/pos_cmd
rostopic info /planning/pos_cmd
rostopic info /planning/bspline
rosnode list
```

使用 `rosnode info <实际规划节点名>` 核对订阅；不要只检查参数文件是否写了新话题。

控制适配器必须将 EGO 的 position command 转为 MAVROS 接受的消息。常见契约是：

`/planning/pos_cmd (通常 quadrotor_msgs/PositionCommand，先实查)` → 坐标与有效性检查 → `/mavros/setpoint_raw/local (mavros_msgs/PositionTarget)` → PX4。

该适配器需要实现：持续定时发送、位置/速度/yaw 字段转换、正确的 type_mask、启动阶段悬停、规划输出过期/无解后的悬停或制动、模式与解锁状态检查。先验证位置指令，之后再启用已验证的速度前馈；加速度前馈需单独核对本地 PX4/MAVROS 支持。不能简单 remap 两种不相同的消息类型。

悬停节点和轨迹适配器必须共用明确的模式切换/指令仲裁，只允许一个最终 setpoint 发布者。规划空闲期也要保持有效 setpoint，避免 Offboard 失联。

先启动静态障碍物配置，在 world 坐标 (-4,0,1.2) 至 (4,0,1.2) 的任务中验证绕行、跟踪、地图及碰撞。world x=4 的目标在局部起点 x=-4 且轴对齐时可能对应 MAVROS local x=8；数值只是示例，使用实际变换。

通过条件：规划地图含盒体；轨迹绕过盒体且不穿墙/地板/顶棚；Gazebo 机体实际执行；终点误差、最大跟踪误差、最小距离和重规划耗时可记录。只看到 Bspline 或 RViz 动画不算通过。

## 第五步：一只动态障碍物

重新启动场景时，PX4 launch 是唯一 Gazebo 启动者。另开终端启动本包 `obstacles.launch scenario:=crossing`。等飞行器、地图、规划器、控制器、记录器就绪后，调用 `/dynamic_obstacles/restart` 对齐试验起点，再按明确的时间偏置发目标。

横穿时刻是回合局部时间 6 s；无人机什么时候到交叉点，取决于实际启动延迟与速度。要测量并调节相遇时间，不能以“画面中有移动障碍”为动态避障实验成立的证据。

第一轮可仅让 EGO 使用相机看到的移动占据，观察基础重规划能力。这是动态场景中的基线，不能据此声称已实现带未来运动约束的规划。还要检查占据地图是否清除了障碍物的旧位置，避免拖影影响对比。

你的生成器 `/dynamic_obstacles` 不会自动进入 EGO，需要新增订阅、预测和约束接入代码。

## 第六步：选择动态观测来源

建议先实现可控观测，再实现传感器检测：

| 模式 | 动态信息来源 | 用途与限制 |
| --- | --- | --- |
| 可控观测 | 上传脚本的 `/dynamic_obstacles` | 算法调试、可控噪声对照；目前全局可见、已知 ID/尺寸，无遮挡、无漏检，不能称为相机感知 |
| 传感器观测 | 深度/点云 → 聚类/检测 → 关联/跟踪 → 状态估计 | 验证视野、遮挡、漏检、速度估计和延迟的影响 |

可控模式也可以先加视野/距离/遮挡和延迟模拟，但要报告设置。真正传感器模式中，生成器可继续为评估输出真值；规划器只使用跟踪器输出。建议使用不同话题，例如 `/perception/dynamic_tracks`，通过显式参数选择唯一规划输入，禁止两套发布者混用。

最初的预测器可以用过去观测估计速度，再以常速度模型得到未来位置。使用原脚本直接发布的带噪速度也可以作为单独的理想化基线，但它与“从点云估计速度”是不同实验条件。预测器不能读取 motion_type、真实加速度、未来轨迹或场景脚本参数。seed、episode、sample_index、model_name 是记录信息，不应作为预测运动的提示特征。

proposal 方法接入时，先以 EGO 初始样条 Q0 与动态历史为输入，完成预测/不确定性、动态约束、修正样条及安全检查，再让 traj_server 执行最终样条。若原 EGO 仍直接把未经修正的样条发给 traj_server，需拆开“候选样条”和“最终可执行样条”话题，保证只有审核通过的轨迹进入执行链。

## 第七步：数据有效性与代码中已确认的边界

1. **默认半径仅是平面包围半径。** 上传脚本为 0.6×0.6×1.6 m 盒体默认取 0.5*sqrt(0.6²+0.6²)≈0.424 m，不能当三维外接球。本包显式取 0.91 m（理论值约 0.906 m）。正式实验可使用正确朝向的长方体/竖直柱体，避免球体过度保守；无人机半径和安全裕量还要另计。
2. **解析真值与 Gazebo 实际状态不同。** `/dynamic_obstacles/ground_truth` 来自公式，不是读取 Gazebo；`set_model_state` 只给出目标状态。需按相同仿真时刻比较实际位置与公式位置，并用实际几何判碰撞。`/gazebo/model_states` 无 header，记录器需补 ROS 接收时间并说明对齐误差。
3. **seed/episode 不随机化真实路线。** 当前它们只改变噪声序列。采集多样化轨迹需要额外场景采样器，改变初始位置、速度、转弯时刻等，同时验证整段盒体不出房间或穿货架。不能把相同真实轨迹的多个噪声副本都当作独立场景覆盖证据。
4. **补发历史帧可能导致陈旧观测。** `_update` 会一次补发漏过的名义采样。在线模块须检查 ROS 当前时刻与 header.stamp 之差，并控制队列/延迟策略，不能把补发帧都当成当前新测量。
5. **结束与重置需要协议。** loop=true 会跳回起点；loop=false 终点保持但消息停止。重置时清空跟踪器、预测历史、规划轨迹和评估状态。避免飞行期间调用 `/gazebo/reset_simulation` 造成时钟回退；优先用本生成器 restart 配合自己的试验重置流程。
6. **回调并发需后续处理。** restart 服务与 rospy.Timer 都会修改共享状态；批量实验前应增加同步或在受控暂停状态重置，防止少量跨回合混帧，并在日志中检查 episode/sample_index 一致性。
7. **频率与连续时间性质不能混淆。** 本包模型更新100 Hz，ground_truth仍20 Hz；若研究需要高频真值，应将驱动、观测和真值采样解耦，或直接评估可查询的解析轨迹。20 Hz 离散最大值不能直接写成连续时间 supremum。
8. **急转弯不是有限加速度轨迹。** sharp_turn 的位置连续、速度突变；注释中“位置硬切换”不准确。零加速度字段并不意味着转弯瞬间有限加速度为零。若方法假设有界加速度，改为光滑转弯或将其明确作为假设外压力测试。

## 第八步：记录与验收

先开记录器，再 restart，再发送任务。可记录的已知话题：

```bash
mkdir -p ~/proposal_a_runs
rosbag record -O ~/proposal_a_runs/room_ep000.bag \
  /clock /gazebo/model_states \
  /dynamic_obstacles/ground_truth /dynamic_obstacles \
  /mavros/state /mavros/local_position/odom \
  /uav/odom_world /planning/bspline /planning/pos_cmd /tf /tf_static
```

`/uav/odom_world` 等话题仅在相应适配模块完成后才有数据。按实际相机和跟踪器名称另加原始传感器或跟踪输出；记录包大小与系统负载要可控。若拆分候选/最终样条，两路都记录。加存场景 YAML、代码版本、目标位置和实际启动偏置。

| 阶段 | 最小通过证据 |
| --- | --- |
| 房间 | 正确几何、/clock、Gazebo 服务 |
| 障碍物 | 模型真实移动，实际状态与解析轨迹对齐误差可量化 |
| 悬停 | 连接正常、稳定高度、跟踪误差曲线 |
| 相机 | 深度/点云可见房间与盒体，世界地图不随 yaw 旋转 |
| 静态规划 | 实际绕开静止盒体，控制指令与反馈一致 |
| 动态基线 | 确实发生相遇，碰撞/间距/延迟可记录 |
| 研究方法 | 预测与约束实际作用于最终执行样条，可做模块消融 |

按 episode/场景来源分组划分训练、校准、测试；同次运行的相邻重规划样本不能跨集合。严格重复的真实轨迹及其噪声变体应成组处理，除非明确研究的就是固定轨迹条件下的噪声泛化。

建议交回的下一批材料：房间截图、启动日志、上述版本检查结果、动态消息各一帧、原包的 model.sdf 和 msg 定义，以及当前 EGO 的 run_in_sim.launch、advanced_param.xml、simulator.xml。它们能确定下一步适配器和 Gazebo 专用 launch 的实际写法。
