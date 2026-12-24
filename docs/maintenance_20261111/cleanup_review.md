# 精简候选清单（待核对，未执行）

核查日期：2026-11-11。根目录：`D:\ego-planner`。本轮只新增本目录报告，没有删除、移动或改写原项目文件。

保留目标：PX4/Gazebo 基础控制、静态 EGO、Step6 影子动态候选、纯深度/有限静态先验两种模式、诊断工具与测试。原生 SO3 演示是否保留单独选择。

现有普通文件 22,326 个，共 976.39 MiB（含 .git，不含本轮报告；逻辑长度，不是磁盘分配空间）。没有跟随符号链接。

## 1. 候选组与体积

| 编号 | 内容 | 文件数 | MiB | 建议 |
|---|---|---:|---:|---|
| A1 | Python 缓存 | 3039 | 69.238 | 待批准后删除 |
| A2 | build 构建中间产物 | 2228 | 242.912 | 确认 Ubuntu 可重建后删除本地副本 |
| A3 | devel 编译与消息生成产物 | 340 | 132.085 | 确认 Ubuntu 可重建后删除本地副本 |
| A4 | 废弃虚拟环境残留 | 1 | 0.000 | 待批准后删除本地残留 |
| A5 | 空 bag 目录 | 0 | 0.000 | 待批准后删除空目录 |
| B1 | Windows 离线分析依赖 | 5962 | 292.816 | 建议保留，或整体归档后移出工作目录 |
| B2 | 验收历史与分析产物 | 137 | 10.639 | 建议整体归档，不直接删除 |
| B3 | 四个旧源码备份 | 4 | 0.069 | 归档并核对后才可删除源目录副本 |
| B4 | Step6 增量部署压缩包 | 4 | 0.130 | 归档历史版本；最新部署包暂保留 |
| B5 | 根目录坐标诊断文件 | 11 | 0.378 | 按会话归档，当前实际加载文件保留 |
| C1 | 原生 SO3 仿真与配套工具 | 472 | 8.294 | 仅放弃原生演示时，成组移除 |
| C2 | 原生 EGO 演示入口 | 6 | 0.030 | 仅与 C1 一起移除 |
| C3 | 原项目宣传图与硬件示例包 | 7 | 14.198 | 可选归档，并同步修正文档链接 |

A 组总计 444.23 MiB。B 组是归档建议，不等于无用数据。各组文件互斥，无重复计算；执行时新增文件不自动进入批准范围。

## 2. 每组操作条件

### A1 — Python 缓存

仅有对应源码的缓存；不含 .git/build/devel，其他组不再重复计数

### A2 — build 构建中间产物

不删除正在运行工作空间中的构建目录；现有缓存绑定 /home/hanning/ego-planner

### A3 — devel 编译与消息生成产物

删除后必须 catkin_make 并重新 source；绝不可按本表同步删除 Ubuntu 活跃副本

### A4 — 废弃虚拟环境残留

本地仅 pyvenv.cfg 70 字节和空目录；当前 Ubuntu 约定为 planenv

### A5 — 空 bag 目录

dynamic_obstacle_bags 当前为空；执行时必须再次确认

### B1 — Windows 离线分析依赖

15 处历史分析脚本引用两套 runtime；不是完全重复，也不是无用依赖；先排除已计入 A1 的缓存

### B2 — 验收历史与分析产物

保留报告、原始统计、脚本和相对目录；与 B1 的回放关系须一起保留

### B3 — 四个旧源码备份

不是当前源码的逐字重复；保留回退证据，不能用 git reset 代替

### B4 — Step6 增量部署压缩包

压缩包部分内容与当前源码不同；最新包也有 manifest 差异，不能宣称整包重复

### B5 — 根目录坐标诊断文件

不能凭日期或随机文件名确定失效；需先确认 alignment_file 的 Ubuntu 实际值

### C1 — 原生 SO3 仿真与配套工具

仅保留 PX4/Gazebo 主线时适用；同时处理 C2；quadrotor_msgs 必须保留

### C2 — 原生 EGO 演示入口

simple_run/run_in_sim 以及配套参数、RViz 文件；需同步改根 README 的使用说明

### C3 — 原项目宣传图与硬件示例包

README 引用了这些文件；modified_realsense2_camera.zip 的源码尚未解包，不能当重复包删除

## 3. C1 的具体目录（同时保留 quadrotor_msgs）

- `src/uav_simulator/local_sensing/`
- `src/uav_simulator/map_generator/`
- `src/uav_simulator/mockamap/`
- `src/uav_simulator/so3_control/`
- `src/uav_simulator/so3_quadrotor_simulator/`
- `src/uav_simulator/Utils/cmake_utils/`
- `src/uav_simulator/Utils/multi_map_server/`
- `src/uav_simulator/Utils/odom_visualization/`
- `src/uav_simulator/Utils/pose_utils/`
- `src/uav_simulator/Utils/rviz_plugins/`
- `src/uav_simulator/Utils/uav_utils/`
- `src/uav_simulator/Utils/waypoint_generator/`

C1 与 C2 是可选功能裁剪，不是缓存清理。若仍使用 `roslaunch ego_planner simple_run.launch` 或 `run_in_sim.launch`，不批准 C1/C2。删除原生仿真只节省约几 MiB 源码，但可减少无关包的编译；不能省略一次 Ubuntu 全新编译验收。

## 4. 明确保留

- `src/planner/{plan_manage,plan_env,path_searching,bspline_opt,traj_utils}` 的源代码、消息、构建声明；只有 C2 的旧演示入口单列可选。
- `src/uav_simulator/Utils/quadrotor_msgs/` 整包：当前 traj_server 和 offboard_bridge 用到 PositionCommand；构建也使用其中编码解码库，不只保留一个 .msg。
- `src/ego_px4_static_bridge/`、`src/dynamic_obstacle_sim/`、`src/proposal_a_gazebo_env/`，保留其运行脚本、Python 核心、配置、模型、工具、测试、许可证、CMakeLists.txt、package.xml、setup.py。
- `.git/`、`.gitignore`、`.catkin_workspace`、根 `LICENSE`、根 `README.md`、`.vscode/` 暂保留。Git 中有大量已有修改，未据此回退或去重。
- 当前实际使用的 TF YAML、相机内外参、当前 world/SDF、运行参数与验收记录。清理不是重新标定，不能把同名文件当同义配置。

## 5. 不能按重复文件处理的项目

- 内容哈希相同的源码文件仅发现下列三组；它们属于不同 ROS 包或机型的约定路径，不建议单独去重。
- `src/uav_simulator/so3_control/config/corrections_hummingbird.yaml`；`src/uav_simulator/so3_control/config/corrections_pelican.yaml`
- `src/uav_simulator/so3_control/config/gains.yaml`；`src/uav_simulator/so3_control/config/gains_pelican.yaml`
- `src/uav_simulator/Utils/multi_map_server/Makefile`；`src/uav_simulator/Utils/odom_visualization/Makefile`；`src/uav_simulator/Utils/pose_utils/Makefile`

- `dynamic_obstacle_sim/config/crossing.yaml` 和 `proposal_a_gazebo_env/config/crossing.yaml` 不同；Step6 使用后者。两个 `dynamic_obstacles.launch` 的参数覆盖、模型场景和启动能力不同。
- 三个 world 文件不属于已核实的逐字重复文件。当前主入口默认 `11_room_only.world`，其他入口仍属于独立场景，不在首轮删除范围。
- `CollisionMonitor` 核心被候选优化器直接导入，独立监测节点暂不运行不意味着整个碰撞检查模块可删。
- `tests/`、人工演示和文档保留。多个脚本/文档列入 CMake 安装清单，删文件而不改声明会破坏安装；tests 对未知空间、过期预测和错误执行授权有回归覆盖。

## 6. 压缩包核对

| 文件 | 与当前文件一致 | 不同 | 尚未解包 |
|---|---:|---:|---:|
| modified_realsense2_camera.zip | 0 | 0 | 20 |
| step6_free_space_diagnostics_20261110.zip | 4 | 3 | 0 |
| step6_geometry_fix_20261110.zip | 3 | 5 | 0 |
| step6_source_recovery_20261106.zip | 9 | 13 | 0 |
| step6_static_prior_20261111.zip | 16 | 1 | 0 |

因此四个 Step6 包是历史部署快照，不是完整重复副本。最新静态先验包建议等 Ubuntu 部署确认后再归档。RealSense 包含未解包硬件示例，不参与当前 Gazebo 摄像头输入，但不应以“已存在同份源码”为理由删除。

## 7. 运行完整性与后续验收

- 本地没有 `src/CMakeLists.txt`；这通常是未随复制保留的 catkin 顶层入口，本轮未修补。Ubuntu 全新构建前应在 src 下用 catkin_init_workspace 建立标准入口，再回根目录 catkin_make。
- 当前 build/CMakeCache.txt 明确保存 `/home/hanning/ego-planner` 的绝对路径。本地 Windows 构建产物不是可移植发布包，也不证明 Ubuntu 当前源码已重新编译。
- PX4、自定义 `mavros_posix_sitl_D435i.launch`、Gazebo 相机模型/插件、ROS Noetic、planenv 都是外部依赖；清理后的目录仍不可能脱离它们独立运行。
- 本轮运行：动态模块 126 项测试通过、控制面板 30 项测试通过。未重新进行 ROS/C++ 全量构建或仿真。
- 批准后执行顺序：复查路径/文件变化 → 归档约定的数据 → 清理选定组 → 检查引用和安装清单 → Python 测试 → Ubuntu 全新 catkin 编译/导入 → 基础悬停与 Step6 输入、几何、自由通道、候选报告检查。
- 删除 devel 后自动生成消息也消失，必须先重建再运行依赖 ROS 消息的工具。不要对正在运行的 Ubuntu 工作空间同步套用本地删除清单。

## 8. 待用户选择

建议先批准 A1、A4、A5；A2/A3 以重建条件为前提。B1/B2 建议保留，或确认归档位置后一起搬出；B3/B4/B5 逐组选择。C1/C2 仅在确定不再使用原生 SO3 演示时批准。C3 可最后处理。没有批准的组保持原样。

逐文件绝对路径、字节数、修改时间，以及 B3/B4/B5/C 组的 SHA256 在 [cleanup_manifest.json](cleanup_manifest.json)。此文件是清单，不是删除程序。

## 9. 小型候选组逐文件列表

### A4

- `.venv-dynamic-candidate/pyvenv.cfg` — 70 bytes

### B3

- `src/dynamic_obstacle_sim/scripts/dynamic_obstacle_generator.py.bak.p2_hold_20260922_160055_259633` — 41,175 bytes
- `src/planner/plan_manage/src/ego_replan_fsm.cpp.ego_px4_bridge.bak` — 16,293 bytes
- `src/planner/plan_manage/src/traj_server.cpp.ego_px4_bridge.bak` — 6,577 bytes
- `src/planner/traj_utils/src/planning_visualization.cpp.ego_px4_bridge.bak` — 8,098 bytes

### B4

- `step6_free_space_diagnostics_20261110.zip` — 19,017 bytes
- `step6_geometry_fix_20261110.zip` — 21,429 bytes
- `step6_source_recovery_20261106.zip` — 55,044 bytes
- `step6_static_prior_20261111.zip` — 40,526 bytes

### B5

- `frame_alignment_5oivuvg6.json` — 55,724 bytes
- `frame_alignment_5oivuvg6.yaml` — 395 bytes
- `frame_alignment_97l6u47k.json` — 56,661 bytes
- `frame_alignment_i0knvskh.json` — 56,500 bytes
- `frame_alignment_iavj5r0f.json` — 56,515 bytes
- `frame_alignment_q3144_8a.json` — 56,252 bytes
- `frame_alignment_q3144_8a.yaml` — 395 bytes
- `frame_alignment_ti_wk31i.json` — 56,649 bytes
- `frame_alignment_ti_wk31i.yaml` — 395 bytes
- `frame_alignment_uhjg1dro.json` — 56,457 bytes
- `frame_alignment_uhjg1dro.yaml` — 394 bytes

### C2

- `src/planner/plan_manage/launch/advanced_param.xml` — 6,245 bytes
- `src/planner/plan_manage/launch/default.rviz` — 10,487 bytes
- `src/planner/plan_manage/launch/run_in_sim.launch` — 3,706 bytes
- `src/planner/plan_manage/launch/rviz.launch` — 131 bytes
- `src/planner/plan_manage/launch/simple_run.launch` — 3,766 bytes
- `src/planner/plan_manage/launch/simulator.xml` — 6,625 bytes

### C3

- `modified_realsense2_camera.zip` — 48,931 bytes
- `pictures/comp.jpg` — 278,003 bytes
- `pictures/indoor.gif` — 3,389,811 bytes
- `pictures/outdoor.gif` — 1,674,782 bytes
- `pictures/realsense.PNG` — 515,630 bytes
- `pictures/sim_demo.gif` — 6,749,333 bytes
- `pictures/title.gif` — 2,231,448 bytes

