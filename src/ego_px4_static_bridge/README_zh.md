# PX4＋仿真 D435i＋EGO-Planner 静态避障接入指南

适用范围：ROS 1 Noetic、Gazebo Classic、PX4 SITL、MAVROS、原版 ROS 1 EGO-Planner。沿用已经能飞的仿真，不新增 VIO/SLAM。主路线使用 MAVROS 已有本地定位；障碍物只能来自仿真深度相机实时观测。

**已经跑通手动流程：请使用 [一条命令启动与坐标输入](QUICKSTART_zh.md)。** `static_avoidance.launch` 统一启动仿真、规划、控制、RViz 和面板。起飞后填写起点、终点 X/Y（默认 Z=1.2 m），点击“执行起点→终点”，无人机依次飞到起点和终点并悬停；支持返回、重复和降落。下面保留分步骤接入与排障说明。

本包为参考实现。已核对官方源码，完成 Python/XML/YAML 静态检查、几何与控制分支离线检查；当前环境没有 ROS/PX4/Gazebo，未完成 catkin 编译和仿真飞行验证。下面每个验收点需要在你的电脑上通过后再往下走。

## 0. 数据链路与本包的作用

| 内容 | 本包中的实际接口 |
|---|---|
| MAVROS 定位输入 | `/mavros/local_position/pose`，`geometry_msgs/PoseStamped` |
| MAVROS 本地 ENU 速度 | `/mavros/local_position/velocity_local`，`geometry_msgs/TwistStamped` |
| EGO 状态输入 | `/ego_bridge/odom`，`nav_msgs/Odometry` |
| 原始深度图 | 在 `config/user.yaml` 填实际话题 |
| 与深度图同一时刻的相机光学位姿 | `/ego_bridge/camera_pose`，`geometry_msgs/PoseStamped` |
| 通过时间与格式检查的深度图 | `/ego_bridge/depth`，`sensor_msgs/Image` |
| 局部地图 | `/grid_map/occupancy`、`/grid_map/occupancy_inflate` |
| RViz 目标 | `/move_base_simple/goal` → `/waypoint_generator/waypoints` |
| B 样条轨迹 | `/planning/bspline`，`ego_planner/Bspline` |
| 采样后的轨迹指令 | `/planning/pos_cmd`，`quadrotor_msgs/PositionCommand` |
| 发给 MAVROS 的控制目标 | `/mavros/setpoint_raw/local`，`mavros_msgs/PositionTarget` |

包内文件：`state_camera_bridge.py` 负责状态、图像时间对齐和目标转换；`offboard_bridge.py` 负责唯一的 PX4 目标发布；`capture_camera.py` 读取真实 CameraInfo；三个 launch 分别启动感知适配、规划器、控制适配。

本包没有使用 Gazebo 障碍物真值建图，也不启动 EGO 自带的 SO3 仿真器、mockamap、pcl_render_node 或 waypoint_generator。目标转换已由本包完成。

## 1. 先确认当前环境与话题

在每个新终端中使用同一套 ROS 环境，退出 Conda 后执行：

```bash
source /opt/ros/noetic/setup.bash
source "$HOME/ego-planner/devel/setup.bash"
rospack find ego_planner
rospack find px4
rospack find proposal_a_gazebo_env
rosversion -d
```

继续使用你已经成功的 Gazebo＋PX4＋相机启动命令。先不启动 `run_in_sim.launch`。

```bash
rostopic list
rostopic echo -n 1 /mavros/state
rostopic echo -n 1 /mavros/local_position/pose
rostopic echo -n 1 /mavros/local_position/velocity_local
rostopic hz /mavros/local_position/pose
rosparam get /use_sim_time
rostopic hz /clock
```

频率命令看几秒后 Ctrl+C。位姿应连续且数值有限；飞控应 connected=true。OFFBOARD 和 armed 只在实际起飞后检查。`use_sim_time=true`，Gazebo 暂停时 ROS 时间和控制定时器也会暂停。

在话题列表中找到深度图及其对应 CameraInfo，记录 Image 的 `width/height/encoding/header`，以及 CameraInfo 的 `K`。以下相机名称仅为示例，以实际输出为准：

```bash
rostopic type /camera/depth/image_raw
rostopic echo -n 1 /camera/depth/image_raw/header
rostopic echo -n 1 /camera/depth/image_raw/encoding
rostopic echo -n 1 /camera/depth/image_raw/width
rostopic echo -n 1 /camera/depth/image_raw/height
rostopic echo -n 1 /camera/depth/camera_info
rostopic hz /camera/depth/image_raw
rosrun rqt_image_view rqt_image_view
```

验收：深度图能够显示前方墙面/障碍物，距离量级合理。参考包限制 640×480：所核对上游源码的投影缓冲区按该尺寸分配，不应直接输入 848×480 等更大尺寸。先改 Gazebo 相机传感器分辨率，再重新读取 CameraInfo。不要只修改 CameraInfo 数字。

你此前保存的 `px4_room_fixed.launch` 默认 `model=iris`，因此不能仅凭启动文件名认定相机已加载；以你当前成功的 SDF、启动参数和实际深度话题为准。

## 2. 安装参考包并适配本地 EGO

将压缩包解压后，使 `package.xml` 位于 `~/ego-planner/src/ego_px4_static_bridge/package.xml`。例如下载文件在 Downloads：

```bash
unzip "$HOME/Downloads/ego_px4_static_bridge_v1.zip" -d "$HOME/ego-planner/src"
chmod +x "$HOME/ego-planner/src/ego_px4_static_bridge/scripts/"*.py
```

如果同名目录已存在，先另外解压并比较，不直接覆盖自己的版本。

本包需要对官方 EGO 做三处文件适配：

1. `traj_server.cpp`：输出 frame 改为 MAVROS 本地规划坐标系，默认 `map`。
2. `planning_visualization.cpp`：可视化 frame 同步改为该坐标系。
3. `ego_replan_fsm.cpp`：手动目标使用消息内的 z；加入空目标数组检查。上游原本写死 z=1.0。

这里的前提是：规划器输入、深度建图和目标数值已经全部位于 MAVROS 本地 `map`。这些改动让标签匹配数值，绝不用于替代 Gazebo world 到 map 的数值变换。

先查看差异，再应用。脚本若发现本地源码与已核对的关键语句不匹配，会拒绝修改：

```bash
python3 "$HOME/ego-planner/src/ego_px4_static_bridge/tools/prepare_ego_sources.py" \
  --ego-package "$(rospack find ego_planner)" --frame map

python3 "$HOME/ego-planner/src/ego_px4_static_bridge/tools/prepare_ego_sources.py" \
  --ego-package "$(rospack find ego_planner)" --frame map --apply

cd "$HOME/ego-planner"
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
rospack find ego_px4_static_bridge
```

原文件保存在相邻的 `*.ego_px4_bridge.bak`。代码实际接口不一致时应检查差异，不要删除保护后强行应用。编译缺依赖时，按报错在 ROS Noetic 环境安装对应依赖；不要先重装 PX4 或 Gazebo。

## 3. 填写相机接口与实际外参

编辑 `config/user.yaml`：

- `planning_frame` 必须与 MAVROS pose 的 frame 一致；默认 map。若不是 map，补丁 `--frame`、planner.launch `frame:=`、control.launch `frame:=`、RViz Fixed Frame 都要一致。
- `pose_topic`、`velocity_topic` 默认针对无命名空间的单机 MAVROS。控制桥的 MAVROS话题也是无命名空间；多机或 `/uav0/mavros` 环境需要对 control.launch 增加对应 remap。
- `depth_topic`、`camera_info_topic` 填实测名称。CameraInfo 必须对应同一深度流，不能用 RGB 内参替代。
- `body_frame` 对应 MAVROS pose 所描述的机体 FLU 坐标系。
- `camera_optical_frame` 可留空使用 Image.header.frame_id；该 frame 的真实含义必须是光学坐标：x向右、y向下、z向前。
- `goal_z=1.2` 是在本地规划坐标系中的目标高度；它需要与起飞设定一致，并根据实际地面高度检查净空。

相机位姿需要满足：

`T_map_camera(t) = T_map_body(t) × T_body_camera`

其中后一个变换包含安装平移、旋转及光学轴变换。不能将机体 PoseStamped 原样当作相机位姿。

优先使用模型已有 TF：将下面的相机 frame 替换为图像实际 frame。

```bash
rosrun tf tf_echo base_link camera_depth_optical_frame
```

如果该 TF 存在并与 SDF 安装一致，保留 `use_tf_extrinsics: true`。本包按图像时刻读取它，并在前后两帧 MAVROS pose 之间做位置线性插值、姿态球面插值，不拿“最新位姿”假装拍摄时刻位姿。

如果 Gazebo 插件没有发布机体至光学系的 TF：从实际加载的 SDF/URDF 逐级组合机体、相机 link、sensor 与 optical frame 的变换，填写 `camera_translation`、`camera_quaternion`，再设 `use_tf_extrinsics: false` 和 `extrinsic_confirmed: true`。

`camera_translation` 是相机光学原点在机体中的位置，单位米；四元数顺序是 x,y,z,w，表示 optical 到 body 的旋转。文件中的零平移和 `[-0.5,0.5,-0.5,0.5]` 仅是“无偏移、水平前向相机”的轴向示例，不能当作你的 D435i 安装参数。若未获得实际外参，此阶段应先完成模型检查；否则后续避障实验没有意义。

读取实际内参，生成供规划器加载的 YAML：

```bash
rosrun ego_px4_static_bridge capture_camera.py \
  --config "$(rospack find ego_px4_static_bridge)/config/user.yaml" \
  --output "$(rospack find ego_px4_static_bridge)/config/camera_intrinsics.yaml"
```

要求理想/已校正针孔深度流、畸变为零、CameraInfo 与深度图 frame 相同。Gazebo 常见 32FC1 单位是米；16UC1 常用毫米，但仍需核对实际插件。所核对 EGO 会先将 32FC1 乘以 `k_depth_scaling_factor` 转成 uint16，再投影时除回去，因此标准米/毫米输入均可保留 1000，不应仅因输入 32FC1 就改成 1。

## 4. 先验收建图和规划，再接管飞控

可以在你原有控制器维持悬停时完成本阶段。先确认该悬停位置安全。不要同时启动本包 control.launch。

终端一保留已成功的 Gazebo＋PX4＋深度相机。终端二：

```bash
roslaunch ego_px4_static_bridge sensors.launch
```

终端三：

```bash
roslaunch ego_px4_static_bridge planner.launch \
  camera_params:="$(rospack find ego_px4_static_bridge)/config/camera_intrinsics.yaml"
```

终端四运行 `rviz`，设 Fixed Frame=map，添加：

| Display 类型 | 话题 |
|---|---|
| Odometry | `/ego_bridge/odom`（仅用于观察机体位置/姿态） |
| PointCloud2 | `/grid_map/occupancy` |
| PointCloud2 | `/grid_map/occupancy_inflate` |
| Marker | `/ego_planner_node/optimal_list` |
| Marker | `/ego_planner_node/goal_point` |

先验证相机朝向、平移和地图尺度：让原有控制器小幅平移/转动无人机时，墙面应留在同一规划坐标位置，不能跟着机体移动、旋转或产生明显重影。启动后要给地图数帧融合时间。

```bash
rostopic hz /ego_bridge/odom
rostopic hz /ego_bridge/depth
rostopic echo -n 1 /ego_bridge/camera_pose
rosparam get /ego_planner_node/grid_map/pose_type
rosnode info /ego_planner_node
```

`pose_type` 必须是 1。此时用“深度图＋光学相机 PoseStamped”，绕开上游 `pose_type=2` 中写死的 cam2body。`/ego_bridge/unused_cloud` 应没有发布者；不要同时给同一个 GridMap 喂深度图和另一份点云。

随后在 RViz 点一个位于已观察空闲区域的短距离目标：

```bash
rostopic hz /planning/pos_cmd
rostopic echo -n 1 /planning/pos_cmd
rostopic echo -n 1 /planning/bspline
```

第一次目标前没有 pos_cmd 是正常的。上游 traj_server 在收到轨迹后以 100 Hz 定时采样；本包再按 50 Hz 向 MAVROS 发布。用 RViz 2D Nav Goal 时 z 默认接近0，本包明确将目标 z 设置为 user.yaml 中的 goal_z。

本阶段合格标准：机体位置、地图、目标与轨迹处于同一坐标系；规划曲线绕开膨胀后的占据区域；pos_cmd 的目标高度正确。无人机此时不跟随 EGO 是预期行为。

## 5. 从地面重新启动，让本包成为唯一控制源

结束上一步后先用已有方式降落并关闭旧控制程序，再重新启动仿真进行控制集成，避免在空中停掉旧程序后长时间没有目标流。

你保存过的 `offb_node.py` 持续发布 `(0,0,2)`，并反复请求 OFFBOARD。它与本包控制桥不能同时运行。其它键盘、位置、速度、姿态控制程序也必须停止发布。

从地面重启 Gazebo、sensors.launch、planner.launch 后启动：

```bash
roslaunch ego_px4_static_bridge control.launch takeoff_z:=1.2
```

本包默认持续发布当前位置悬停目标，不自动解锁、不自动切模式、不跟踪旧轨迹。确认这些 MAVROS 控制入口没有其它指令源：

```bash
rostopic info /mavros/setpoint_raw/local
rostopic info /mavros/setpoint_position/local
rostopic info /mavros/setpoint_velocity/cmd_vel
rostopic hz /mavros/setpoint_raw/local
```

核对也没有其它 raw attitude/setpoint attitude 指令源。raw/local 应只有本包作为发布者；另一个位置入口仍有发布者同样会形成冲突。

选中起飞目标，等待已连续收到至少2秒正常 setpoint 后再切模式、解锁：

```bash
rosservice call /ego_offboard_bridge/takeoff "{}"
rosservice call /mavros/set_mode "{base_mode: 0, custom_mode: 'OFFBOARD'}"
rosservice call /mavros/cmd/arming "{value: true}"
rostopic echo -n 1 /mavros/state
```

如果切模式/解锁被拒绝，检查 PX4 控制台及定位状态；不要通过禁用预检来绕过问题。以实际 `mode=OFFBOARD`、`armed=true` 和无人机行为为准，服务返回并不证明飞行已稳定。

起飞高度是 map 中的绝对 z=1.2，保持当前 x/y、yaw=0（本地 +X）。先观察约10秒，位置稳定后才继续。使用 `takeoff_z` 其它值时，同时修改 user.yaml 的 `goal_z` 并重启 sensors.launch。

正常跟踪发布位置＋速度前馈＋yaw，忽略加速度和 yaw_rate；忽略掩码使用 MAVROS 消息常量组合。`coordinate_frame=FRAME_LOCAL_NED` 时，ROS 侧仍传入本地 ENU 数值，MAVROS负责转换。不要额外交换 x/y、取反 z。若想先验证位置指令，control.launch 可加 `use_velocity:=false`，并进一步降低规划速度。

先清空/停掉所有旧目标后，启用跟踪：

```bash
rosservice call /ego_offboard_bridge/follow "{data: true}"
```

返回成功后再发送一个新目标。跟踪开关只接受启用之后新生成的轨迹，避免直接追赶上一步只规划时留下的旧轨迹。

停止跟踪：

```bash
rosservice call /ego_offboard_bridge/hold "{}"
```

该操作锁定当时的实际位置作为悬停目标，继续发布 setpoint。深度/轨迹超时、模式变化或跟踪误差超过阈值同样会退出跟踪且不自动恢复。位姿丢失时停止发布，由你当前 PX4 的 OFFBOARD 丢失配置处理；它不是一套经过认证的避碰或失效安全控制器。

## 6. 三个递进实验

**实验A：空旷区短距离飞行。** 在无人机前方已观察到的空闲空间给约1–2米目标，初始速度0.5m/s、加速度0.8m/s²。不要首次就穿过整个房间。观察高度、yaw方向、位置误差以及到达后能否稳定悬停。

**实验B：一块静态障碍。** 用你现有 world 的副本，在直线路径中放置同时含 visual 与 collision 的箱体/柱体，给左右留足空间。障碍要确实挡住起终点直线，且在起飞后的相机视野内。为验证侧向绕行，可以用高柱阻挡当前飞行高度，而不要使用很矮、容易被上方飞越的箱体。验证地图中确实出现它后再发目标。

**实验C：同一目标至少重复5次，再换几个目标。** 每次记录成功、是否碰撞、终点误差、最大跟踪误差、最小几何间距、PX4模式。成功是这架 Gazebo 飞机绕过障碍到达目标，不能只看 RViz 曲线。

建议本阶段工程验收：无碰撞；到达后3秒内持续处于目标0.3米范围；途中不意外掉出OFFBOARD；重复运行结果一致。0.3米是你可调整的工程阈值，并非论文标准或 EGO 保证。

`config/planner.yaml` 中的起始设置：分辨率0.1米、膨胀0.5米、地图24×20×4米、虚拟上界2.4米、速度0.5m/s。它们需要按无人机外形、跟踪误差、实际地面与房间尺度检查；膨胀0.5米并不自动涵盖任意跟踪误差。EGO局部规划是三维的，固定起终点高度不代表途中严格定高。

前向深度相机只看见部分空间，EGO也不提供任意未知环境中的全局可达性保证。本阶段在视野内、低速、简单障碍条件下验收，不使用房间全局真值点云补足地图。

## 7. 记录与定位故障

```bash
mkdir -p "$HOME/ego_static_bags"
cd "$HOME/ego_static_bags"
rosbag record -O static_test_01.bag \
  /clock /mavros/state /mavros/local_position/pose \
  /mavros/local_position/velocity_local /ego_bridge/odom \
  /ego_bridge/camera_pose /planning/bspline /planning/pos_cmd \
  /mavros/setpoint_raw/local /move_base_simple/goal \
  /grid_map/occupancy_inflate /gazebo/model_states
```

再添加实际深度图与CameraInfo话题、`/tf`和`/tf_static`可以支持感知回放，但 bag 会更大。Gazebo model_states可以用于离线评价碰撞间距和真值位置，不作为规划障碍输入。碰撞判定优先用模型接触信息；只比较中心点距离不足以证明没有碰撞。

| 现象 | 优先检查 |
|---|---|
| 有相机外观、无深度话题 | 实际加载SDF和Gazebo相机插件；launch默认iris不意味着包含D435i |
| 原始深度有数据，`/ego_bridge/depth`没有 | 640×480/编码、图像时间戳、pose时间跨度、body→optical TF或手填外参 |
| 地图随飞机旋转/平移、墙面重影 | 相机光学位姿是否正确、安装外参、时间同步 |
| 规划启动但地图空 | pose_type=1、内参、相机位置是否在地图范围、depth与pose同步、地图坐标系 |
| 目标高度还是1米 | 补丁是否应用到当前rospack定位的源码，是否重编译和source |
| 地图/规划正常但飞机不动 | follow是否成功、是否发送了启用后的新目标、MAVROS state及raw/local发布者 |
| 飞机反向/高度下降 | 是否错误地重复做ENU/NED转换、map与Gazebo world是否混用 |
| 转向后速度异常 | 是否直接把MAVROS odom的机体系速度交给EGO |
| 固定点与轨迹之间抖动 | offb_node或键盘程序等其它控制源是否仍在发布 |
| 掉出OFFBOARD | 连续setpoint是否中断、定位是否超时、CPU负载和Gazebo实时倍率 |
| 到障碍旁才停车/撞击 | 实际感知距离、膨胀尺寸、跟踪误差、视野、规划速度；不能只看规划曲线 |

如果改用 Gazebo 真值位姿，需额外实现带仿真时间戳的状态输入，并将它与 MAVROS 控制坐标系对齐；模型原点也未必等于飞控机体原点。本包优先使用 MAVROS 本地位姿，使感知建图、轨迹、控制都共享同一数值坐标系，减少这项额外适配。

## 8. 已核对的源码依据

- EGO官方仓库：<https://github.com/ZJU-FAST-Lab/ego-planner>，本次核对提交 `bfda51284c8c1b476043255a8145ef925a3778a5`。
- `src/planner/plan_env/src/grid_map.cpp`：pose_type、硬编码cam2body、640×480缓冲、32FC1转换、点云回调不自动执行TF坐标变换。
- `src/planner/plan_manage/src/ego_replan_fsm.cpp`：手动目标高度、直接读取线速度。
- `src/planner/plan_manage/src/traj_server.cpp`：PositionCommand、100Hz采样、结束后保持终点。
- `src/planner/plan_manage/launch/run_in_sim.launch`：包含simulator.xml。
- MAVROS ROS 1参考版本1.20.1：<https://github.com/mavlink/mavros/tree/1.20.1/mavros/src/plugins>，local_position.cpp与setpoint_raw.cpp。
- PX4官方OFFBOARD例程：<https://docs.px4.io/main/en/ros/mavros_offboard_python>。进入模式前持续发布目标；运行时目标频率需高于2Hz。本包采用50Hz。

MAVROS 1.20.1的velocity_local数值是本地ENU速度，即使消息header沿用了机体系名称；不能仅凭该header把数值再旋转一次。请保留本包对原生velocity_local的接口约定。若使用不同实现/分支，应核对对应发布源码。

GPL-3.0：planner.yaml改编自官方advanced_param.xml，许可证随包附带。其它代码为本次接入任务编写的参考实现。
