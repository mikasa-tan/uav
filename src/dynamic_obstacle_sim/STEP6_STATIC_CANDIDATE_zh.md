# 第六步：真实 EGO 样条 + 已知自由域 + 动态候选

**2026-11-06 当前入口：**请优先使用 [几何检查、自由通道与回合重规划](STEP6_SOURCE_RECOVERY_20261106_zh.md)。影子 EGO 已改为每次从实际里程计规划；旧的手动确认及直接目标输入流程不再适用于更新后的 shadow 入口。以下保留历史验证说明。

2026-10-30。代码和离线验证已完成。
本步骤输出私有候选，不替换当前执行轨迹。`execution_authorized` 始终为 false。

**2026-11-05 优先执行更新：**新 bag 中 TF 再次缺失、预测全部 no_input，且机体已落地；本次已提供统一启动、录制前检查及真实样条裁剪修复。
请优先使用 [恢复与完成 Step6 的执行顺序](STEP6_RECOVERY_20261105_zh.md)，避免重复下面历史上分散的启动方式。
完整数据分析及与 proposal 的差距见 `artifacts/input_geometry_20261105/分析与完成路线.md`。

2026-11-03 回传验收更新：两条 `artificial_fixture` wall 演示报告满足双 True 字段条件。
真实 30 s bag 已包含 4 条 EGO 样条、60 帧有效深度地图，机体在约 1.2 m 悬停。
但 30 条真实报告全部因 `frame_alignment_unconfirmed` 拒绝，600 条预测全部为 `no_input`，没有生成真实候选。
尚未回传 unknown/shelf/outside/stale 的 Ubuntu 拒绝报告；真实自由空间覆盖、样条时间窗口和端点动力学兼容也需继续处理。
详细证据见 `artifacts/static_candidate_acceptance_20261103/验收结论.md`；不能把人工双 True 当作真实房间闭环避障验收。

2026-11-04：生成器已恢复约 20 Hz 发布，Gazebo 实体到达短行程终点；新的 40 对静止对齐样本已回传。
当前会话的诊断 TF 与转换启动命令见 [接通输入](../../artifacts/frame_alignment_20261104/接通输入.md)。
随后已回传转换后的 map 观测和 CV ready / True，观测到预测的输入链路已接通。
此进展不代表已通过独立场景对齐或真实候选验收；下一次联合记录见上述说明。

本地验证：93 项 Python 测试通过，C++ 体素分类/无效深度检查通过；两种新消息完成 ROS1 序列化往返，launch XML 和 Python 3.8 语法检查通过。
固定墙体场景中，名义动态间隙下界由约 -1.377 m 变为 +0.030 m，整段候选同时通过静态检查。
带噪 CV 联合试验也有通过候选及计算预算拒绝，未把“拒绝”统计为成功。完整记录在更新包的 `artifacts/static_candidate_20261030/`。

## 1 本次实现

```
实际 D435i 深度 + ego_bridge/camera_pose → EGO 原有深度融合 → VoxelMap
实际 EGO 三次样条 ───────────────────────────────┐
已有已知 ID 观测 → 历史缓存/CV ───────────────────┼→ 约束 QP → 独立连续检查 → 候选报告
VoxelMap → 机体尺寸膨胀 → 已知自由走廊 ────────────┘
```

- EGO 新增可选 `/grid_map/voxel_snapshot`，消息为 `plan_env/VoxelMap`。0 为已观测自由，100 为占据，-1 为未知或概率不确定；范围外也视作未知。它来自原始栅格，不把占据点云中“没有点”的位置当作空闲。
- 对最新射线命中的体素立即禁行，避免首次命中的累计概率尚低时被误放行。开启导出时，零深度、无效深度和超测距数据不产生自由射线。虚拟天花板及其以上均禁行。
- `header.stamp` 保留最新完成融合那组深度/位姿中较早的采集时间；`generated_at` 只是发布时间。2 Hz 重发不会使旧数据变新。地图有独立 `map_id` 和 `revision`；时钟回退后要求重新启动建图节点。
- 用无人机球半径 0.40 m 加静态裕量 0.10 m，对占据、未知和边界一起做保守膨胀；实现使用包住球体的立方体，按分辨率向上取整。原 EGO 的 0.5 m 占据膨胀不重复计入。
- 每个样条段转换成 Bezier 控制点，在其已知自由区域内构建凸的轴对齐走廊，把四个控制点约束在走廊中。必要时细分曲线段后建走廊。移动障碍的时空分离、速度、加速度和两端 C2 衔接约束同时保留。2026-11-05 更新按实际未来时间精确插入简单节点并裁剪，必要时增加节点取得至少四段，不改变原曲线和绝对时钟。
- 求解后再独立递归检查整段 Bezier 凸包所覆盖的体素，任何不能证明自由的段都拒绝。该检查覆盖连续曲线，不只检查几个轨迹采样点。发布前再次检查源轨迹、地图版本、地图/预测年龄和候选起始时间。

地图导出仅支持本项目现有 640×480、16UC1 毫米或 32FC1 米深度、`pose_type=1` 光学位姿输入；沿用已有 CameraInfo 参数，不猜内参。原静态入口默认 `export_voxels:=false`，保持原配置；深度循环中原有“读取下一个像素判断当前像素是否为零”的错误也已修正。

## 2 更新与编译

把 `static_candidate_update_20261030.zip` 复制到 Ubuntu 的 `~/Downloads`。先停止旧的候选演示和将要替换的 EGO 进程；此次新增地图消息并扩展报告消息，编译后必须重启相应节点。
逐条执行，遇到第一个错误就保留输出，停止后续步骤。

```bash
cd ~/ego-planner
tar -czf "$HOME/ego_before_static_candidate_$(date +%Y%m%d_%H%M%S).tar.gz" \
  src/planner/plan_env src/dynamic_obstacle_sim src/ego_px4_static_bridge
unzip -o ~/Downloads/static_candidate_update_20261030.zip -d .
source /opt/ros/noetic/setup.bash

chmod +x src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py \
  src/dynamic_obstacle_sim/scripts/candidate_refiner_fixture.py
.venv-dynamic-candidate/bin/python -m unittest discover -s src/dynamic_obstacle_sim/tests
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
rosmsg show plan_env/VoxelMap
rosmsg show dynamic_obstacle_sim/CandidateReport
```

继续使用第五步已经建立的 `.venv-dynamic-candidate`；本次没有增加 Python 依赖，不必重装 OSQP 或改飞控参数。
本包是增量更新，依赖此前已安装的生成器、CV、碰撞检查和静态桥接包；不包含 PX4、ROS 或工作空间构建产物。

## 3 先验收静态约束演示

沿用现有 ROS master；如果 `/use_sim_time=true`，Gazebo 的时钟应继续推进。不修改正在运行系统的时钟参数。
这一演示仅在私有话题发布人工数据，不接飞控。

终端一：

```bash
cd ~/ego-planner
source /opt/ros/noetic/setup.bash
source devel/setup.bash
roslaunch dynamic_obstacle_sim static_candidate_demo.launch \
  python_exec:="$HOME/ego-planner/.venv-dynamic-candidate/bin/python" scene:=wall
```

终端二也加载 ROS 与工作空间环境，然后观察多条报告：

```bash
rostopic echo /candidate_demo/dynamic_candidate_refiner/report
```

应出现同时满足以下条件的候选；刚启动、回合重置或输入在求解过程中更新时，允许出现有明确原因的拒绝：

```text
status: "DYNAMIC_CANDIDATE"
reason: "continuous_static_and_nominal_dynamic_checks_passed"
candidate_generated: True
dynamic_verified: True
static_verified: True
execution_authorized: False
map_id: "artificial_fixture:..."
map_revision: 大于零
baseline_clearance: 负数
clearance_lower_bound: 正数
```

人工墙体占据 y<-1.2 m，地板和天花板限制上下绕行；候选须向另一侧绕开移动盒体。演示的 3 m/s、5 m/s² 仅适用于人工种子，真实入口仍为 0.5 m/s、0.8 m/s²。

停止演示，再分别改变 `scene`：

| scene | 应看到的结果 |
|---|---|
| wall | 能找到同时通过静态和动态检查的候选；不要求所有时刻都成功 |
| unknown | `REJECTED / static_seed_not_known_free`：种子穿过未知区域 |
| shelf | `REJECTED / static_seed_not_known_free`：上方货架侵入机体范围，中心线没碰到也不能放行 |
| outside | `REJECTED / static_outside_map`：轨迹越出地图范围 |
| stale | `REJECTED / map_stale`：虽然持续收到消息，原始融合时间已过期 |

若 wall 始终拒绝，回传完整报告中的 reason、processing_ms、qp_status；不要为了出现 True 关闭静态检查或扩大动力学上限。

## 4 接真实 EGO，先用独立的候选观察入口

2026-11-03 补充：当前用户的 PX4 在 `~/PX4_Firmware`，仿真包在 `Tools/sitl_gazebo`。
若新终端报 `Resource not found: mavlink_sitl_gazebo`，且 ROS path 只有 Noetic 和 ego-planner，
先加载下面的环境；仅 source ego-planner 不保证能找到独立目录内的 PX4 包。
这一步不需要重编译，也不要把旧版目录替换成新版 gazebo-classic 目录。

```bash
source /opt/ros/noetic/setup.bash
source ~/ego-planner/devel/setup.bash
source "$HOME/PX4_Firmware/Tools/setup_gazebo.bash" \
  "$HOME/PX4_Firmware" "$HOME/PX4_Firmware/build/px4_sitl_default"
export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:$HOME/PX4_Firmware:$HOME/PX4_Firmware/Tools/sitl_gazebo"
export GAZEBO_MODEL_PATH="$(rospack find dynamic_obstacle_sim)/models:${GAZEBO_MODEL_PATH:-}"
rospack profile
rospack find px4
rospack find mavlink_sitl_gazebo
```

两次 find 应分别指向 `~/PX4_Firmware` 和 `~/PX4_Firmware/Tools/sitl_gazebo`。
若 source 报文件不存在，或 find 仍报错，先保留输出，不继续启动。
按照此前已成功使用的对照模型启动完整静态系统：

```bash
roslaunch ego_px4_static_bridge static_avoidance.launch \
  sdf:="$(rospack find dynamic_obstacle_sim)/models/iris_fusion_imu_bias_check.sdf"
```

该完整入口包含 Gazebo、PX4、MAVROS 和 state_camera_bridge，不再另启 sensors.launch。
若它们已经运行，则跳过启动命令。不要在补好 PX4 路径之后再次 source 其他工作空间而丢掉路径；
用于启动 PX4 的新终端需要同样加载环境。
环境设置依据：[PX4 v1.13 ROS/Gazebo 指南](https://docs.px4.io/v1.13/en/simulation/ros_interface)。

停止上述演示，保持现有 Gazebo、PX4、MAVROS 和 `state_camera_bridge` 运行。
确认这三个实际传感话题有数据：

```bash
rostopic hz /ego_bridge/odom
rostopic hz /ego_bridge/depth
rostopic echo -n 1 /ego_bridge/camera_pose/header
```

先在地面检查地图输入，暂不发送 `/ego_shadow/waypoints` 目标。
启动真实 EGO 的独立计算实例。它读取实际传感输入，但目标和输出都放在 `/ego_shadow` 下，没有轨迹执行器或飞控发布器。
若终端处于 Conda（如提示 `(planenv)`），先退出该环境，再 source ROS 和工作空间；候选节点显式使用第五步验证过的解释器：

```bash
roslaunch dynamic_obstacle_sim ego_static_candidate_shadow.launch \
  python_exec:="$HOME/ego-planner/.venv-dynamic-candidate/bin/python"
```

先检查地图导出：

```bash
rostopic echo -n 1 /ego_shadow/voxel_snapshot/valid
rostopic echo -n 1 /ego_shadow/voxel_snapshot/reason
rostopic echo -n 1 /ego_shadow/voxel_snapshot/header
```

预期 valid=True，reason=raw_depth_evidence，frame_id=map，时间戳持续前进。
地图有效只说明消息与融合条件成立，**不表示所有单元都已观测，也不表示无人机附近已经有足够自由空间**。

### 从地面输入检查转入空中轨迹检查

2026-11-03 用户日志确认：从约 z=0.017 m 的落地起点直接发送 (2,0,1.2) 目标，EGO 报
`First 3 control points in obstacles`、`final_plan_success=0`，没有产生样条。
因此不能把上面的“地面输入检查”直接当作真实空中轨迹正向验收。目标的 z=1.2 不会改变 EGO 从实际里程计读取的起点。

1. 如果影子 EGO 已因地面目标反复报错，Ctrl+C 退出 **ego_static_candidate_shadow.launch 这个终端**，保留原 static_avoidance.launch 及仿真运行。
2. 使用已有静态系统面板的“起飞并保存起点”，等待其提示起飞完成并稳定在 map z≈1.2 m。不要点击“执行起点→终点”或给原控制入口发送水平目标；本轮只需要现有控制器维持悬停。若面板起飞失败，停在这一步并检查面板提示。
3. 核对实际里程计位置、速度和飞控状态：

```bash
rostopic echo -n 1 /ego_bridge/odom/pose/pose/position
rostopic echo -n 1 /ego_bridge/odom/twist/twist/linear
rostopic echo -n 1 /mavros/state
```

期望高度约 1.2 m、速度接近零，飞控 connected=True、armed=True、mode=OFFBOARD。
这些读数应在面板已报告稳定后检查，单条读数不替代持续悬停判断。

4. 用上面的明确 python_exec 的命令重新启动 shadow 实例，重新检查其地图 valid/reason；这也避免复用落地阶段的 shadow 地图。

此流程适用于已经运行完整 static_avoidance.launch 的 Gazebo SITL。仅启动 px4_room_fixed.launch 和 sensors.launch 时没有控制面板，先按静态系统既有流程建立悬停，不能通过重复启动整套仿真或伪造里程计高度解决。

原有 `/dynamic_obstacles/map` 应继续来自当前会话的 world→map 转换。Gazebo/PX4 或定位重置后不能使用旧的对齐数值。
**shadow 入口只启动 EGO、CV 和候选模块，不会启动障碍生成器、world/map TF 或障碍坐标转换节点。**
若 `/dynamic_obstacles` 不存在、`/dynamic_obstacles/map` 的 Publishers 为 None，按下面顺序补齐；不必重新编译或重启完整仿真。

每个新终端先加载环境：

```bash
source /opt/ros/noetic/setup.bash
source ~/ego-planner/devel/setup.bash
```

终端 A 启动生成器，并保持运行。对于上次记录的原点附近悬停，先用 1 s 短行程恢复输入：盒体中心在 world `(0,-2.4,0.8)` 等待 3 s，随后沿 +Y 移动 0.4 m，到 `(0,-2.0,0.8)` 后停住并继续发布。该命令会实际移动 Gazebo 中的盒体；不是完整横穿避障试验。

```bash
roslaunch proposal_a_gazebo_env dynamic_obstacles.launch \
  scenario:=crossing duration:=1.0 loop:=false start_delay:=3.0
```

另一个终端检查持续发布和 Gazebo 实体：

```bash
rostopic info /dynamic_obstacles
timeout 6s rostopic hz /dynamic_obstacles
rosservice call /gazebo/get_model_state "{model_name: 'room_obstacle_0', relative_entity_name: 'world'}"
```

预期发布者为 `/dynamic_obstacle_generator`，频率约 20 Hz；短行程结束后模型在上述终点静止。
若出现生成失败，保留生成器日志，不能仅凭观测话题存在认定 Gazebo 实体正常。

当前 `tf_echo map world` 缺失时，先保持无人机稳定，采集本会话候选关系并回传报告：

```bash
cd ~/ego-planner
python3 src/dynamic_obstacle_sim/tools/frame_alignment_probe.py
```

该工具只采集，不发布 TF。根据新报告确定 `p_map = R_map_world * p_world + t_map_world`，再用本会话参数发布父帧 map、子帧 world 的固定 TF，并与实际深度场景核对。
不要直接运行默认 `alignment_check.launch`：它默认加载 `alignment_candidate_20261028.yaml`，是旧会话的诊断值。

TF 就绪后，另开终端启动坐标转换：

```bash
roslaunch dynamic_obstacle_sim obstacle_frame_bridge.launch
```

如提前启动，此节点会等待可用 TF，期间不会发布转换后的观测。已有 shadow CV 会自动接收新输入，无需再启动第二个预测器。
链路验收查看当前 shadow 命名空间：

```bash
timeout 5s rosrun tf tf_echo map world
timeout 5s rostopic echo -n 1 /dynamic_obstacles/map/header
timeout 5s rostopic echo -n 1 /ego_shadow/predictions/status
timeout 5s rostopic echo -n 1 /ego_shadow/predictions/valid
```

预期 TF 可查、观测 frame_id=map 且时间戳前进，预测预热后 status=ready、valid=True。
这只验收观测与预测输入；静止终点的有效预测也不能代替运动避障验收。

当前会话已核对时，重新启动上面的观察入口并追加 `alignment_confirmed:=true`。
这一开关仅声明当前坐标前提成立，不会计算或修正 TF。未确认时出现 `frame_alignment_unconfirmed` 是预期结果；无需再开展独立 IMU 标定试验。

在实际悬停和地图输入成立后，向私有目标话题发送一个目标，驱动的仍是实际 EGO 求解器。
**先在一个终端启动样条订阅，再在另一个终端发布目标**，避免 `rostopic pub -1` 等待结束后才订阅，错过已经发布的样条。
终端一（已 source ROS/工作空间）：

```bash
rostopic echo -n 1 /ego_shadow/bspline
```

终端二：以下 (2,0,1.2) 是观察用示例，可替换成当前地图中空闲、已观测的目标；不会给飞控发送该目标：

```bash
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'map'}, poses: [{pose: {position: {x: 2.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"
```

终端三观察报告：

```bash
rostopic echo /ego_shadow/dynamic_candidate_refiner/report
```

不要把上述私有目标改发到 `/waypoint_generator/waypoints` 来完成这个观察试验。
若 `/ego_shadow/bspline` 没有消息，首先看 EGO 是否真正输出 `final_plan_success=1`。
在用户这次日志中，报告时间从 3631 s 递增到 3632 s，不能把 rostopic 的通用 `/clock` 提示判定为仿真时钟停止。
`Ran out of pool, index=... -1` 对应 A* 搜索栅格索引越界，不等于系统内存不足；本次应先解决已确认的起点占据问题。
已有样条后仍可能因机体范围含未知体素而得到 `static_seed_not_known_free`；不能直接标空未知区域来取得通过结果。

`map_preprocessing` 表示报告采样时地图预处理正在进行，两条报告不足以判断卡死。
若使用指定解释器、停止地面反复规划后仍连续约 10 s 只有该原因，保留候选节点终端的异常/Traceback，并记录：

```bash
timeout 8s rostopic echo -n 1 /ego_shadow/voxel_snapshot/valid
timeout 8s rostopic echo -n 1 /ego_shadow/voxel_snapshot/reason
timeout 8s rostopic echo -n 1 /ego_shadow/voxel_snapshot/shape
timeout 12s rostopic echo /ego_shadow/dynamic_candidate_refiner/report/reason
```

上述排查不放宽地图过期、未知区域或坐标对齐检查。结束观察后，通过原静态面板降落，落地上锁后再关闭完整仿真。

## 5 已有 EGO 实例的直接接法（二选一）

如果要读取原来正在使用的 `/planning/bspline`，而不是上节独立实例，在下一次按原有参数启动静态系统时，给 `static_avoidance.launch` 追加 `export_voxels:=true`。
保留实际使用的 world/sdf 等参数，避免回到旧模型。此选项会让该实例采用上文更严格的无效深度处理，先观察地图和报告。
不要同时启动两个同名的静态系统。

在当前会话对齐已确认后，启动只读输入、私有输出的候选节点：

```bash
roslaunch dynamic_obstacle_sim candidate_refinement.launch \
  python_exec:="$HOME/ego-planner/.venv-dynamic-candidate/bin/python" \
  trajectory_topic:=/planning/bspline map_topic:=/grid_map/voxel_snapshot \
  start_predictor:=true input_topic:=/dynamic_obstacles/map \
  prediction_topic:=/candidate_input/predictions alignment_confirmed:=true
```

报告在 `/dynamic_candidate_refiner/report`。不需要把候选轨迹接回 `/planning/bspline`。
若实际 EGO 改了速度/加速度参数，同步本入口的 `max_speed`、`max_acc`；独立入口使用本项目默认低速配置。

## 6 真实输入验收记录

采用第 4 节入口时，记录约 30 秒，包含至少一次私有目标与候选报告：

```bash
rosbag record --duration=30 -o "$HOME/ego_static_candidate_check" \
  /clock /ego_shadow/bspline /ego_shadow/voxel_snapshot /ego_shadow/predictions \
  /ego_shadow/dynamic_candidate_refiner/report /ego_shadow/dynamic_candidate_refiner/trajectory \
  /ego_bridge/odom /ego_bridge/camera_pose /mavros/state \
  /dynamic_obstacles/map /gazebo/model_states /tf /tf_static /rosout
```

优先回传 wall 演示的一条双 True 报告，以及真实入口的地图 valid/reason 和一条候选报告。
记录包包含原始 EGO 样条、所用地图和预测，可复核同一绝对时间、同一地图版本下的判定。候选核心耗时不包含独立地图预处理、ROS 传输和调度；发布时还会做年龄与截止时间复查。

常见拒绝原因：

| reason | 含义与处理 |
|---|---|
| no_static_map | EGO 未开启导出、消息未编译或话题接错 |
| map_invalid:depth_fusion_stale | 检查深度、光学位姿时间戳和 Gazebo 是否暂停 |
| map_invalid:map_epoch_or_input_invalid_restart_required | 建图时钟回退或输入帧/图像类型不符；修正后重启该建图实例 |
| static_seed_not_known_free | 原轨迹或机体范围碰到占据/未知；先检查地图和源轨迹，不关闭未知保护 |
| static_outside_map | 增加有实际观测的覆盖或选择覆盖内目标；不能仅扩空地图 |
| map_changed_during_solve / source_changed_during_solve | 求解期间地图或源轨迹换版，本次结果作废 |
| candidate_window_too_short | 原轨迹和预测共同覆盖的未来窗口不足 0.5 s；不向时域外推断 |
| fixed_endpoint_speed_exceeds_limit / fixed_endpoint_acceleration_exceeds_limit | 必须保持的端点速度或加速度超限；需要源轨迹重新生成，不能用 QP 改变固定边界 |
| no_verified_candidate_in_fixed_search | 有限方向和当前自由走廊内无通过候选，不是全局无解的证明 |
| compute_budget_exceeded / candidate_stale_at_publication | 求解/调度未满足预算或预测年龄限制，旧解不会发布 |

## 7 结果边界

`static_verified=True` 证明候选区间完全处于该地图快照定义的已知自由中心空间；`dynamic_verified=True` 对应当前 CV 名义预测。两者均以现有位姿、相机外参和坐标对齐成立为前提；0.10 m 裕量不是经过统计标定的误差上界。
历史自由体素沿用 EGO 的静态地图假设；深度观测到的移动物体可能在静态地图中留下残影，当前不会用预测位置抹去占据证据。残影造成保守拒绝时，应检查实际观测清除过程。
本轮不保证候选开始前的旧前缀、结束后的旧后缀，也不实现全局绕路搜索、执行替换/制动或 D435i 检测关联。下一步执行闭环必须处理这些衔接与失败动作。

实现参考：[SciPy minimum_filter 的常数边界语义](https://docs.scipy.org/doc/scipy/reference/generated/scipy.ndimage.minimum_filter.html)。边界填零表示“不可证明自由”，没有采用反射填充。
