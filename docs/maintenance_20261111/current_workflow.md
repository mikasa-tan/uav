# 当前工作完整流程与数据流

核查日期：2026-11-11；源码位置：`D:/ego-planner`。以下运行命令在 Ubuntu 的 `~/ego-planner` 执行，本轮没有执行这些仿真命令。

## 1. 当前完成的是哪一条链路

项目包含两条运行链：

1. **基础静态规划与飞行控制链**：Gazebo/PX4/MAVROS → 状态/相机桥 → EGO 静态规划 → 轨迹采样 → 控制桥 → MAVROS。面板负责起飞、悬停、路线操作、返回和降落。
2. **Step6 影子动态候选链**：实际里程计和深度图 + 模拟动态障碍观测 → 坐标转换和 CV 预测 → shadow EGO 源轨迹 → 静态/动态联合约束下的候选精修 → 私有候选及报告。该链当前不向飞控发送候选，`execution_authorized=false`。

2026-11-11 已增加可选的有限静态先验。`use_static_prior` 默认仍为 `false`，最新实验说明要求显式设为 `true`。不能把最新模式描述成完全依靠深度图的未知环境避障。

```mermaid
flowchart TD
  A[Gazebo / PX4 / MAVROS] --> B[state_camera_bridge]
  B --> C[实际里程计与同步深度/相机位姿]
  C --> D[shadow EGO 与原始深度体素地图]
  E[动态障碍生成器] --> F[world 到 map 转换]
  F --> G[历史缓存与 CV 预测]
  A --> H[可选：运行时静态碰撞几何核对]
  D --> I[选用原始深度地图或有限先验地图]
  H --> I
  J[私有目标] --> K[源轨迹管理：实际起点与自由子目标]
  C --> K
  I --> K
  K --> D
  D --> L[源样条检查与时间调整]
  I --> L
  L --> M[QP 候选精修]
  G --> M
  I --> M
  M --> N[独立静态/动态复核与时效复查]
  N --> O[私有候选与验收报告]
```

图中的循环是请求/返回关系；原始 EGO 样条、处理后的源样条、最终候选是三种不同数据。

## 2. 保留哪些包才能运行主线

| 目录/包 | 作用 |
|---|---|
| `src/planner/plan_manage` / ego_planner | EGO 状态机、规划管理、Bspline 消息、traj_server |
| `src/planner/plan_env` | 深度占据地图及 VoxelMap 快照 |
| `src/planner/path_searching` | EGO 所需路径搜索 |
| `src/planner/bspline_opt` | B 样条优化及求值 |
| `src/planner/traj_utils` | 多项式轨迹及规划可视化 |
| `src/uav_simulator/Utils/quadrotor_msgs` | PositionCommand 等消息与编码解码库；属于当前控制链依赖 |
| `src/ego_px4_static_bridge` | 状态/相机适配、飞控桥、面板和基础系统入口 |
| `src/proposal_a_gazebo_env` | 当前房间 world、PX4/Gazebo 启动适配、房间障碍配置 |
| `src/dynamic_obstacle_sim` | 生成器、预测、碰撞检查、候选、静态先验、工具、模型和测试 |

这些包的 `CMakeLists.txt`、`package.xml`、消息定义、`setup.py`、许可证应保留。`uav_simulator` 不是可以整目录删除的“旧仿真”。

外部依赖包括 ROS Noetic、Gazebo Classic、MAVROS、用户的 `~/PX4_Firmware`、其中的自定义 `mavros_posix_sitl_D435i.launch`、实际相机模型/插件，以及 Ubuntu 的 `planenv`。本目录并不包含这些系统的完整可移植副本。

## 3. 环境与编译

当前约定使用已有 `planenv`。旧文档里的 `.venv-dynamic-candidate/bin/python` 已由 [PLANENV_zh.md](../../src/dynamic_obstacle_sim/PLANENV_zh.md) 替代。其记录的目标版本为 Python 3.8、NumPy 1.24.4、SciPy 1.10.1、OSQP 1.0.4；依赖修复只在需要时按该文档执行，不必每次启动都安装。

在已激活 planenv 的终端准备环境：

```bash
cd ~/ego-planner
source /opt/ros/noetic/setup.bash
source "$HOME/PX4_Firmware/Tools/setup_gazebo.bash" \
  "$HOME/PX4_Firmware" "$HOME/PX4_Firmware/build/px4_sitl_default"
export ROS_PACKAGE_PATH="${ROS_PACKAGE_PATH}:$HOME/PX4_Firmware:$HOME/PX4_Firmware/Tools/sitl_gazebo"
export GAZEBO_MODEL_PATH="$HOME/ego-planner/src/dynamic_obstacle_sim/models:${GAZEBO_MODEL_PATH:-}"
```

这是本项目已有 PX4 目录约定；若 Ubuntu 实际路径不同，应使用已验证的实际路径。Windows 副本的 `build` 保存着 `/home/hanning/ego-planner` 路径，不能直接拿来替代另一个位置的构建。

首次复制源码、删除构建产物后，或修改 C++/消息定义后，执行：

```bash
cd ~/ego-planner
if [ ! -e src/CMakeLists.txt ]; then
  (cd src && catkin_init_workspace)
fi
catkin_make -j2
```

本次核查的 Windows 副本确实没有 `src/CMakeLists.txt`，所以全新 Ubuntu 重建前需要检查此标准 catkin 入口。本轮未修改它，也未证明当前全部包可在 Ubuntu 全新构建。

每个运行终端在环境就绪后执行：

```bash
source ~/ego-planner/devel/setup.bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
python -c "import sys, rospy, numpy, scipy, osqp; from plan_env.msg import VoxelMap; from ego_planner.msg import Bspline; print(sys.executable)"
```

清理 `devel` 后必须先重新编译，自动生成的 ROS 消息才能被导入。只修改本轮 Python 先验实现不要求重新编译 C++，但此前 shadow 状态机改动必须已编译部署。

## 4. 启动基础系统，建立实际悬停

如果基础系统已经运行，沿用该会话。全新启动时，当前文档中的对照模型入口为：

```bash
roslaunch ego_px4_static_bridge static_avoidance.launch \
  sdf:="$(rospack find dynamic_obstacle_sim)/models/iris_fusion_imu_bias_check.sdf"
```

使用其他已核对模型时沿用其实际 `sdf` 参数，不因整理目录更换相机外参或模型。该入口默认使用 `proposal_a_gazebo_env/worlds/11_room_only.world`，它依次包含：

| 入口/程序 | 完成的事情 |
|---|---|
| `proposal_a_gazebo_env/launch/px4_room_fixed.launch` | 通过用户 PX4 自定义 launch 启动 Gazebo、PX4 和 MAVROS |
| `ego_px4_static_bridge/launch/sensors.launch` → `state_camera_bridge.py` | 同步 MAVROS 位姿/速度与深度，计算相机光学位姿 |
| `ego_px4_static_bridge/launch/planner.launch` → `ego_planner_node`、`traj_server` | 基础 EGO 建图/规划，采样基础轨迹为 PositionCommand |
| `ego_px4_static_bridge/launch/control.launch` → `offboard_bridge.py` | 发布唯一的 MAVROS 控制目标流，实施跟踪/时效保护 |
| `mission_panel.py` | 用户操作起飞、悬停、保存起点/终点、路线和降落 |

通过原面板“起飞并保存起点”建立约 map z=1.2 m 的稳定悬停。本阶段 Step6 只借用实际状态和地图；不在原面板执行水平路线。基础系统已包含 sensors，不再重复启动一份。

`state_camera_bridge.py` 的数据处理是：

- 位姿来自 `/mavros/local_position/pose`，速度来自 `/mavros/local_position/velocity_local`，输出 `/ego_bridge/odom`。
- 深度来自当前 `user.yaml` 的 `/camera/depth/image_raw`，内参来自对应 CameraInfo 配置。
- 在深度时间戳处插值机体位置/姿态，再组合 `T_map_body × T_body_camera` 得到 `/ego_bridge/camera_pose`；通过格式、尺寸、时间检查的图像发布到 `/ego_bridge/depth`。
- 当前工程要求对应的 640×480 深度输入，支持标准 16UC1 毫米/32FC1 米处理。相机内外参来自当前已核对配置，不能用单位变换或改 frame 标签替代。

## 5. 当前会话坐标关系与 Step6 入口

world 是 Gazebo 参考系，map 是规划/定位参考系。定位会话重置后，不能按文件名随意复用历史 TF。

在飞机稳定静止时运行：

```bash
cd ~/ego-planner
python src/dynamic_obstacle_sim/tools/frame_alignment_probe.py
```

该工具采集 Gazebo 与 MAVROS 配对数据，生成诊断 JSON 和候选 TF YAML，不发布 TF，也不发飞行命令。记录输出中的 `Diagnostic TF config` 路径。

在准备启动 Step6 的终端填入实际路径并启动最新有限先验模式：

```bash
read -r -p "粘贴本次 Diagnostic TF config 的 YAML 绝对路径: " alignment_yaml
test -f "$alignment_yaml"
roslaunch dynamic_obstacle_sim step6_session.launch \
  python_exec:="$(python -c 'import sys; print(sys.executable)')" \
  alignment_file:="$alignment_yaml" \
  use_static_prior:=true alignment_confirmed:=false \
  start_generator:=true scenario:=crossing duration:=8.0 loop:=true
```

只有文件检查成功且属于当前定位会话时才执行 launch。已有 Step6 时先退出它的终端，保留基础控制系统；避免重复生成器、转换桥和 map/world TF。

`step6_session.launch` 实际启动的内容：

| 启动文件/节点 | 读入 | 输出/作用 |
|---|---|---|
| `tf2_ros/static_transform_publisher` | `alignment_file` | map ← world 固定 TF |
| `proposal_a_gazebo_env/launch/dynamic_obstacles.launch` | `proposal_a_gazebo_env/config/crossing.yaml` 与 CLI 覆盖 | 启动动态障碍生成器 |
| `obstacle_frame_bridge.launch` | 原始动态观测、TF | `/dynamic_obstacles/map` |
| `ego_static_candidate_shadow.launch` | 实际里程计、同步深度/相机位姿 | 独立 EGO 源轨迹和原始体素地图 |
| `obstacle_cv_predictor.py` | map 障碍观测 | `/ego_shadow/predictions` |
| `static_prior_map.py`（可选） | 原始深度图、当前 Gazebo 碰撞几何、TF、动态观测 | `/ego_shadow/prior_voxel_snapshot` |
| `dynamic_candidate_refiner.py` | 私有目标、源轨迹、选用地图、预测 | 源轨迹管理、候选、报告 |

**同名配置的关键区别**：Step6 不读 `dynamic_obstacle_sim/config/crossing.yaml`。它读 `proposal_a_gazebo_env/config/crossing.yaml`，当前障碍为 `room_obstacle_0`，world 起点 `(3,-2,0.8)`、速度 `(0,0.5,0)`。CLI 将单程覆盖为 8 秒，因此终点是 `(3,2,0.8)`；`loop=true` 时往返一趟 16 秒。YAML 中的 duration=12、loop=false 被这条 launch 命令覆盖。

房间 launch 中仍有“循环时瞬移回起点”的旧注释，实际 Python 实现已是沿原轨迹返回；清理时可同步修正文档/注释，但本轮未改业务文件。

## 6. 障碍观测与预测怎样处理

1. `dynamic_obstacle_generator.py` 按配置计算位置、速度、加速度，通过 `/gazebo/set_model_state` 驱动实体。当前房间 crossing 配置更新 100 Hz，消息发布 20 Hz。
2. `/dynamic_obstacles/ground_truth` 保存公式参考状态，供记录与评价；并非 Gazebo 物理状态反馈。`/dynamic_obstacles` 叠加设定噪声，将 motion_type 置 unknown、观测加速度置零。
3. `obstacle_frame_bridge.py` 按 `p_map=R*p_world+t` 转位置，旋转速度/加速度及姿态，协方差按 `RΣRᵀ` 转换；保持采样时间和身份信息。
4. `cv_predictor.py` 按 ID 保存最近 0.5 秒历史，至少 3 个样本、跨度至少 0.1 秒后有效；对历史速度取均值，并将历史位置推到最新观测时刻再平均。
5. 预测按绝对时间计算：`p(t_query+τ)=p(t_obs)+v*(t_query+τ-t_obs)`。Step6 预测未来 5 秒，步长 0.1 秒，共 51 个点。
6. 超过 0.2 秒的新鲜度门限、错误坐标系、回合/seed 变化、样本回退、时钟变化会触发失效或重新预热。当前 loop 每单程递增 episode，源管理器会相应重新请求 EGO，用户无需每 8 秒重新发送目标。

动态目标位置目前仍由仿真生成器产生；这里没有从深度图检测、分割和关联动态目标的感知模块。

## 7. 两种静态地图模式与几何确认

| 模式 | 候选读哪个地图 | 自由空间的依据 |
|---|---|---|
| `use_static_prior:=false` | `/ego_shadow/voxel_snapshot` | 深度融合形成的已知自由体素；未知保留为阻挡 |
| `use_static_prior:=true` | `/ego_shadow/prior_voxel_snapshot` | 有限区域内运行时静态 collision 几何，加原始深度占据证据 |

原始 shadow EGO 始终使用深度建图；先验节点发布的是另一个 VoxelMap，供源轨迹检查和候选优化使用，**没有把先验写回原 EGO 的深度地图**。

有限静态先验的处理：

- 查询 Gazebo 当前服务器的模型、link、collision、姿态、尺寸及静态属性；不能只相信 world 文件的初始 pose。
- 当前仅支持无关节/嵌套的单刚性 link 静态盒体，其他类型拒绝。旋转盒体转换成保守外包盒。
- 默认 world 区域为 x=[-1,4]、y=[-2.5,2.5]、z=[0.15,2.3] m，额外几何余量 0.05 m。
- 仅完整落入区域的体素有机会标为自由；深度占据或先验占据任一成立就阻挡。输出区域外为未知，原始深度图另行保留。
- 明确排除无人机 iris 和受动态观测覆盖的 room_obstacle_0，后者仍由动态预测/碰撞检查处理。新增未跟踪运动模型不会被静默忽略。
- 每 30 秒重新核对完整几何，核对期间输出无效地图；模型列表、位姿、TF、时钟和输入时效不满足时拒绝。地图 ID 包含几何/边界/TF 哈希。

新 shadow 地图启动后，在另一终端执行：

```bash
python src/dynamic_obstacle_sim/tools/check_step6_geometry.py \
  --spawn-target --output "$HOME/step6_prior_geometry.json"
```

工具会在实际场景生成自己的临时倾斜标定方块，用可见表面深度与实际相机几何做核对，完成后删除自己生成的方块；这是会改变仿真场景的检查，不是单纯读取日志。通过时为当前原始地图 map_id 设置几何确认，失败时保持未确认。无需手动把 `alignment_confirmed` 改为 true。

随后检查基础输入、先验状态和自由通道：

```bash
python src/dynamic_obstacle_sim/tools/check_step6_inputs.py --require-flight
rostopic echo -n 1 /ego_shadow/static_prior/status
python src/dynamic_obstacle_sim/tools/check_step6_free_space.py \
  --map-topic /ego_shadow/prior_voxel_snapshot \
  --goal 2.0 0.0 1.2 --output "$HOME/step6_prior_free_space.json"
```

纯深度模式省略 static_prior/status，且把 `--map-topic` 改为 `/ego_shadow/voxel_snapshot`。输入检查工具检查的是基础原始地图、观测、预测、TF、里程计和飞行状态；它本身不替代先验有效性或通道检查。

期望几何报告 passed=true，先验状态 ready=true/reason=bounded_prior_ready，自由通道报告 OBSERVED_CHANNEL_READY。此状态名在先验模式表示“先验+深度支持”，具体依据看 evidence_reason 和 map_id。

## 8. 从目标到候选的具体计算

在录包/报告订阅已经开启后，单独终端发送一次：

```bash
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'map'}, poses: [{pose: {position: {x: 2.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"
```

这里 `(2,0,1.2)` 是 map 绝对目标坐标。该目标仅进入影子候选链，是否有足够自由通道由前述检查决定。

当前实现按以下顺序执行：

1. **目标接收**：`dynamic_candidate_refiner.py` 校验目标 frame 和数值，并使旧请求失效。
2. **实际起点检查**：里程计新鲜、机体速度≤0.10 m/s、地图和预测有效、几何确认绑定当前地图后，才请求源轨迹。
3. **选取子目标**：`shadow_source.py/observed_goal` 沿目标方向检查整机自由通道，最长 3 m；不能取得至少 0.5 m 的通道就拒绝。此处没有跨货架的全局绕路搜索。
4. **请求 EGO**：向 `/ego_shadow/planner_waypoints` 发布子目标。shadow EGO 设置 `fsm/shadow_single_plan=true`，从实际里程计求解一次；返回 `/ego_shadow/bspline`。同一目标通常每 2 秒请求更新，回合/地图/时钟变化会使旧请求失效，迟到样条需匹配当前请求 ID。
5. **源轨迹准备**：检查真实源样条起点离实际位置≤0.05 m，整个源曲线通过静态检查；按速度/加速度上界放慢时间，空间路径不变，独立复查。当前 shadow EGO 先按 0.4 m/s、0.6 m/s² 规划，候选约束仍为 0.5 m/s、0.8 m/s²。准备后的源样条发布到 `~source_trajectory`，状态为 SOURCE_READY。
6. **截取未来窗口**：最多 4 秒，受源轨迹和 5 秒预测覆盖限制；插入节点保证裁剪不改变曲线，优化期间不外推未知时域。
7. **建立静态走廊**：机体半径0.40 m加静态裕量0.10 m，用保守包围立方体约束中心空间；占据、未知、地图外都不能进入。B样条段转换为 Bézier 控制点，限制在已知自由凸走廊内。
8. **动态精修 QP**：优化控制点位移及位移二阶差分，尝试原方向、左右和上下共最多五种方向；约束动态障碍分离、速度、加速度、调整幅度与候选两端位置/速度/加速度衔接。OSQP 求解采用有限预算，默认总预算0.15秒。
9. **独立复核**：重新核对连续静态曲线包络、整个窗口的名义动态间距、动力学和端点误差。发布前还检查地图/源轨迹是否换版、预测是否过期、候选起始时间是否错过。
10. **私有输出**：符合条件才发布 `/ego_shadow/dynamic_candidate_refiner/trajectory`。`UNCHANGED_CANDIDATE` 表示参考区间已通过；`DYNAMIC_CANDIDATE` 表示调整后通过；`REJECTED` 带明确拒绝原因，不发布可用候选。

动态障碍约束使用 CV 名义预测。地图净空和预测间距都不等于包含全部定位、感知和跟踪误差的飞行保证。端点对参考轨迹的连续性也不等于从当前悬停直接切换执行已获得证明。

## 9. 输出、记录和判读

| 话题 | 内容及用途 |
|---|---|
| `/ego_shadow/bspline` | shadow EGO 原始样条 |
| `/ego_shadow/dynamic_candidate_refiner/source_report` | 请求、实际起点、子目标、源轨迹验证状态与原因 |
| `/ego_shadow/dynamic_candidate_refiner/source_trajectory` | 已通过源检查和时间调整的样条 |
| `/ego_shadow/dynamic_candidate_refiner/report` | 候选状态、拒绝原因、地图身份、动力学和间距检查结果 |
| `/ego_shadow/dynamic_candidate_refiner/trajectory` | 通过检查的候选区间 |
| `/ego_shadow/static_prior/status` | 有限先验几何核对状态及失效原因 |

先启动记录，再从另一个终端发送私有目标：

```bash
rosparam dump "$HOME/step6_prior_params.yaml" /ego_shadow
rosbag record --duration=50 -o "$HOME/step6_static_prior_check" \
  /clock /gazebo/model_states /ego_bridge/odom /ego_bridge/camera_pose \
  /mavros/state /dynamic_obstacles /dynamic_obstacles/ground_truth /dynamic_obstacles/map \
  /ego_shadow/predictions /ego_shadow/voxel_snapshot /ego_shadow/prior_voxel_snapshot \
  /ego_shadow/static_prior/status /ego_shadow/waypoints /ego_shadow/planner_waypoints \
  /ego_shadow/bspline /ego_shadow/dynamic_candidate_refiner/source_report \
  /ego_shadow/dynamic_candidate_refiner/source_trajectory \
  /ego_shadow/dynamic_candidate_refiner/report /ego_shadow/dynamic_candidate_refiner/trajectory \
  /tf /tf_static /rosout
```

判读顺序：SOURCE_READY → candidate_generated=true → static_verified=true 与 dynamic_verified=true → 核对 map_id 与输入来源，同时 execution_authorized 必须仍为 false。

UNCHANGED_CANDIDATE 可证明一次基线检查通过。要证明动态精修起作用，还需检查原轨迹的实际冲突证据、候选位移和正的连续名义间距下界。仅 baseline_clearance<0 是下界非正，不能单独证明实体真实发生碰撞。

保存本轮 bag、参数 YAML、几何 JSON/NPZ、自由通道 JSON、先验节点写出的 `~/step6_static_prior_audit.json`。这些不是运行必需源码，却是证明结果及复算所需资料，不能当缓存删除。

## 10. 当前证据与尚未验收的部分

- 本次 126 项动态模块测试、30 项控制面板测试通过，运行环境为本地 Windows Python；不是 Ubuntu ROS 的在线集成验收。
- 11月6日已有真实悬停、往返障碍、坐标转换、有效预测、深度地图和 EGO 样条记录；当时真实候选没有通过。这是旧版本记录，不能用于断言后续改动的在线结果。
- 后续源码已增加源轨迹管理、实际起点检查、时间调整与自动回合请求；11月10日保存的几何样本回放已有通过记录，其证据范围限于相应会话/样本。
- 11月11日有限静态先验交付记录注明 `online_ros_gazebo=not_run_locally`。当前本地未见该新分支完成真实候选运行验收的证据，不能把单元测试当在线通过。
- 候选到飞控的执行切换、旧轨迹前后缀衔接、失败制动/回退尚未完成；动态深度目标检测跟踪、地图动态残影处理和全局绕路也未完成。

本文件不授权删除任何文件、重置仿真、切换飞控或发布目标。它是源码和已有记录核对后的操作说明；实际当前参数、模型和已加载二进制仍需在 Ubuntu 核实。
