# 视觉动静态分离：实现、运行和分阶段验收

更新：2026-12-01。当前为分离协议 v3：永久撤销动态占据、不恢复旧轨迹、固定候选窗口端点并记录分阶段耗时。新的启动和验收步骤见 [动态清理、固定终点与耗时验收](visual_cleanup_timing_20261201.md)。本机数值与对象占据回归已通过；Ubuntu 整链路仍需重新编译并完整重启后验收。

## 1. 本次实现到哪里

默认 `step6_truth.launch` / `step6_truth_session.launch` 现在走 `visual_input:=true`。障碍物可以仍由 Gazebo 生成，但感知节点只订阅深度图和图像时刻的相机位姿，不读取生成器提供的 ID、尺寸、速度、运动类别或未来真值。

仿真入口的相机位姿仍来自原有 `/ego_truth/camera_pose`。这是仿真的定位输入，不是视觉 SLAM，也不代表已完成实体相机标定。直接接真实设备时使用 `visual_depth_shadow.launch`，输入必须是标定后的深度、世界系光学相机位姿和同一世界系里程计。

核心变化：

1. 修复局部重置中占据概率与 `snapshot_hit_` 不同步的问题；同时重置计数、射线标记和对象归属。
2. 深度几何检测生成对象身份，世界系 CV Kalman 跟踪估计速度，连续运动证据决定分类。
3. 待确认对象保留阻挡；确认运动后只撤销该对象自己的历史占据贡献。独立背景证据和其他对象贡献保留。
4. 影子 EGO 使用分离后的静态地图；候选必须同时通过静态地图和动态预测检查。
5. 预测、优化和碰撞复核使用世界坐标轴对齐的长方体 AABB，不使用障碍物半径 0.91 m 的球。

无先验地图与“地图内未知不自动视为障碍”继续生效。原直接执行的静态 EGO 保留其原始传感器输入；分离地图只进入影子规划链路。候选继续标记 `execution_authorized=false`，没有接管飞控。

## 2. 文件和数据流

```mermaid
flowchart TD
    D[深度图 + 图像时刻的光学相机位姿] --> V[visual_depth_tracker.py]
    V --> T[visual_tracking.py: 几何检测、关联、Kalman、运动判定]
    T --> F[DepthScene: 原深度、位姿、像素对象 ID、动态 ID、会话版本]
    F --> M[grid_map.cpp: 对象归属 + 静态背景融合]
    M --> I[重建膨胀地图]
    I --> E[影子 C++ EGO 源轨迹]
    M --> S[depth_static_separated 体素快照]
    T --> P[3 s CV 预测 + 长方体尺寸]
    E --> Q[candidate_refiner.py: OSQP 候选]
    P --> Q
    S --> Q
    Q --> C[最新地图、预测、时间和对象集合共同复核]
    C --> O[影子候选、RViz 和 solve_details]
```

| 文件 | 本次职责 |
|---|---|
| `src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/visual_tracking.py` | 从当前深度检测几何点簇；世界系关联、状态估计、运动迟滞、失视保留和预测。 |
| `src/dynamic_obstacle_sim/scripts/visual_depth_tracker.py` | 深度与位姿同步、ROS 编解码、事务与预测发布、运行状态与耗时。 |
| `src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/prediction_ros.py` | 两个预测节点共用的消息与长方体标记生成；通过 Python 包导入，避免误导入 catkin 节点包装脚本。 |
| `src/planner/plan_env/msg/DepthScene.msg` | 一帧数据的统一输入，不依赖上层 `dynamic_obstacle_sim` 消息，避免包循环依赖。 |
| `src/planner/plan_env/include/plan_env/object_occupancy.h` | 对象 ID ↔ 实际命中体素的稀疏双向记录，支持重叠对象和独立撤销。 |
| `src/planner/plan_env/include/plan_env/occupancy_inflation.h` | 根据剩余占据完整重建膨胀，避免旧膨胀残留或误删邻近障碍的膨胀。 |
| `src/planner/plan_env/src/grid_map.cpp` | 分离对象端点与背景端点；有效射线在真实表面终止；统一重置与快照输出。 |
| `src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/box_geometry.py` | 点到长方体的有符号距离、支撑距离和分离平面法向。 |
| `collision_monitor.py` / `candidate_refiner.py` | 连续时间长方体碰撞复核 / B 样条 QP 约束；支持真实观测时刻和传播状态时刻。 |
| `static_free_space.py` / `scripts/dynamic_candidate_refiner.py` | 接收明确标记的深度分离地图，检查会话、版本和被移除对象覆盖，提交前复核。 |
| `tools/check_visual_pipeline.py` | 只读采集地图、视觉状态和候选报告，输出在线链路检查 JSON。 |

## 3. 如何检测和区分动静态

本轮采用有组织深度的四邻域几何连通分组，而不是新增 DBSCAN/YOLO 依赖。点簇来自当前帧，避免把累积地图残影当成检测输入。所有检测点按同帧光学位姿变换到世界系，再比较跨帧变化。

大平面、过大点簇和几何宽度不足的点簇留作静态背景输入。检测分支过滤地面不会删除建图分支的地面。默认检测参数适合当前约 0.6×0.6×1.6 m 的场景；小于约 0.15 m 的窄目标或粘连目标可能无法单独跟踪，它们仍进入普通占据地图。

关联使用预测位置、相邻实际观测的尺寸一致性和全局分配，不再拿保守预测盒的历史尺寸匹配当前可见表面。已有合理候选但存在歧义时，不反复创建新 ID；这些前景像素标为 -1，不进入背景占据，同时预测失效。动态进入要求约 0.3 s 以上历史、约 0.1 m 以上世界位移、速度扣除估计不确定度后大于 0.2 m/s，并检查尺寸稳定性。已确认运动的对象暂停后仍保留身份，不重新写入长期背景。

同步回调现在只保留最新一对图像和位姿，独立工作线程运行聚类；深度订阅缓冲为 8 MB。处理繁忙时允许丢弃被更新帧替代的旧图像，不要求处理每一帧。0.2 s 图像年龄门槛、640×480 格式要求和 ±0.03 s 位姿同步门槛均保留。输入失败会在 `/visual_depth_tracker/status` 中给出具体字段和数值。

失视行为：整条图像流超过 0.2 s 未更新时预测失效；某个动态对象漏检时，最多传播 0.5 s。之后保留动态 ID，输出 dynamic_track_lost，但有效深度仍继续更新静态地图。旧占据不再恢复。重新观测时以最后实测位置及尺寸做有歧义拒绝的重新关联，重新估计速度并经过约 0.3 s 确认；期间输出 dynamic_track_reacquiring。仍无法重新关联时保持拒绝，不把失踪目标当作空场景。最多 32 个身份，未实现永久离场对象的安全遗忘。

## 4. 如何清理地图

在建图实际使用的 margin=1、skip=2 像素上直接做深度连通分割，去掉稀疏点到融合像素的最近邻转移，避免边缘漏标。低处表面结合局部法向区分水平地板与竖直物体底部，不再单凭高度把物体底部送入背景。

- 背景端点（0）：原有概率融合。
- 待确认/静止对象端点（正 ID）：独立对象贡献，暂时阻挡。
- 已确认动态端点：不写入背景概率，也不积累对象静态占据。
- 运动确认：永久删除该对象先前的贡献，保留独立背景及其他对象；不按整个包围盒挖空地图。
- 未关联前景（-1）：不写背景，预测拒绝；有效深度仍可融合。
- 失去目标：不恢复旧占据；预测拒绝，静态地图继续推进。
- 自由射线仍在实际表面终止；删除后完整重建膨胀，保留其他障碍的膨胀。

撤销之后，没有背景证据的位置恢复为未知；仍有背景墙或其他对象的格子继续占据。保留未知可通行策略并不降低对象清理的归属要求。

输出 `/ego_shadow/voxel_snapshot` 使用 `reason=depth_static_separated`，携带 `scene_session`、`scene_sequence`、`removed_object_ids`、累计删除贡献计数 `cleaned_object_voxels`；兼容字段 `restored_object_voxels` 在 v3 中恒为 0。计数不是当前残影数，也不保证独立体素不重复。原始深度时间仍是快照年龄依据。预测必须同会话、版本不早于地图，并覆盖所有已清理的动态 ID。源请求、求解前和发布复核均检查这一关系。

首次使用必须重新启动地图及影子源节点；旧地图没有对象归属记录，不能自动判断历史点该删哪一部分。跟踪器独立重启、会话变化或时钟回跳也要求重新启动整个影子会话。

## 5. 长方体尺寸、预测和优化

尺寸是世界系 `size.x × size.y × size.z`，无需把高 1.6 m 的物体在水平方向也扩展成直径 1.82 m。世界轴对齐框会包住旋转后的目标；传统仿真观测入口也已根据姿态转换尺寸。

真实深度只能直接测到可见表面，因此这里不能声称恢复了精确完整物体尺寸。检测框由可见端点范围、最低厚度及沿视线后方 0.4 m 的隐藏厚度假设构成，再加测量和预测余量。后方厚度、地面高度、连通阈值和预测余量必须通过真实回放校准。初版使用覆盖整个 3 s 窗口的统一扩展框，失视时进一步扩展；不是任意加速度下的可达集证明。

优化使用长方体沿分离平面法向的支撑距离；独立复核使用点到长方体的有符号距离，再扣除无人机保护半径和安全余量。连续时间检查继续采用速度界补偿离散采样间隙。无人机自身的 0.4 m 保护半径继续保留，这与障碍物不再使用 0.91 m 球是两件事。预测消息的旧 `radius` 字段为兼容保留，预测端设为 0，规划不读取它。

保持速度 1 m/s、加速度 1 m/s²、CV 预测 3 s / 0.1 s / 31 点、候选请求上限 3 s。候选受未来起始时间、源长度和预测绝对结束时刻裁剪，实际长度可能短于 3 s。源请求转发用户原目标，不再先截短直线。所有候选固定源窗口两端的位置、速度和加速度，删除局部停止分支，并检查窗口内部没有零速点/静止段；源轨迹不允许在用户目标之前以零速结束。本轮没有实现“每次 3 s 内直接到达任意远目标”或飞行闭环。

## 6. 按当前代码运行与验收

### 6.1 选择入口与重启范围

以下命令在你原有的 Ubuntu/ROS Noetic 工作区执行，按项目已有环境使用 `planenv`，假定路径为 `~/ego-planner`。Windows 的 `D:/ego-planner` 是这里核查的文件副本，须确保 Ubuntu 工作区已同步当前版本。

| 当前状态 | 操作 |
|---|---|
| 已编译过 `DepthScene`、新版 `VoxelMap`、预测消息、GridMap 和真值插件；这次仅修改 Python/RViz | 停止旧会话，重新 source 环境并启动；无需为这些 Python 修改再次编译。 |
| 第一次部署，或修改过 `.msg`、C++、CMake，或生成消息缺字段 | 先重新 `catkin_make`，成功后再启动。 |
| 旧跟踪器已累计丢失 ID、地图停在旧 revision，或重置过仿真时间 | 重新启动整套 `step6_truth.launch`，同时建立新的跟踪、地图和源轨迹会话。仅重启视觉节点会与旧地图会话冲突。 |

若飞机仍在仿真中飞行，先用原操作面板落地，再在旧 launch 终端按 Ctrl+C。不要同时启动旧 `static_avoidance.launch`、`step6_session.launch`、独立候选预测器或第二个 `visual_depth_shadow.launch`。

正常全流程使用 `step6_truth.launch`：它已经启动 Gazebo/PX4/MAVROS、原静态规划与起飞控制、真值桥、障碍生成器、视觉跟踪、影子 EGO、候选和 RViz。`step6_truth_session.launch` 仅适合已有配套仿真/真值插件时启动会话；它不负责启动完整仿真。

### 6.2 每个终端先准备环境

启动、检查、目标发布、录包所在的新终端均先执行：

```bash
conda activate planenv
cd "$HOME/ego-planner"
source /opt/ros/noetic/setup.bash
if [ -f devel/setup.bash ]; then source devel/setup.bash; fi
planenv_python="$(python -c 'import sys; print(sys.executable)')"
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
if [ -r /usr/lib/x86_64-linux-gnu/libffi.so.7 ]; then
  export LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libffi.so.7${LD_PRELOAD:+:$LD_PRELOAD}"
fi
```

这里的 libffi 处理来自当前项目 [PLANENV_zh.md](../src/dynamic_obstacle_sim/PLANENV_zh.md) 中已记录的 Ubuntu/Conda 冲突，仅作用于当前终端及子进程，不修改 Conda 库文件。其他机器未必需要此设置；若该路径不存在且下方 `CvBridge()` 仍报 `LIBFFI_BASE_7.0`，先排查本机依赖，不把其他版本库强制改名链接成 libffi 7。

**需要重新构建时**，在上述终端执行；已经构建完成且只更新 Python/RViz 可跳过本段：

```bash
catkin_make -j2 -DPYTHON_EXECUTABLE="$planenv_python"
```

只有编译成功后才继续：

```bash
source devel/setup.bash
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
```

启动前检查当前解释器、共享模块、生成消息及 CvBridge。此检查不启动 ROS 节点：

```bash
"$planenv_python" - <<'PY'
import sys
import numpy, scipy, osqp, rospy
from cv_bridge import CvBridge
from plan_env.msg import DepthScene, VoxelMap
from dynamic_obstacle_sim.msg import PredictedObstacle, ObstaclePredictionArray
from dynamic_obstacle_sim import prediction_ros, visual_tracking
print('Python:', sys.executable)
for module in (numpy, scipy, osqp):
    print(module.__name__, module.__version__, module.__file__)
print('prediction_ros:', prediction_ros.__file__)
print('visual_tracking:', visual_tracking.__file__)
CvBridge()
for instance, fields in (
    (DepthScene(), ('separation_version', 'session', 'sequence', 'labels', 'dynamic_ids')),
    (VoxelMap(), ('scene_session', 'scene_sequence', 'removed_object_ids', 'cleaned_object_voxels', 'restored_object_voxels')),
    (PredictedObstacle(), ('state_stamp',)),
    (ObstaclePredictionArray(), ('scene_session', 'scene_sequence'))):
    assert all(hasattr(instance, name) for name in fields), (type(instance), fields)
print('VISUAL_IMPORTS_OK')
PY
```

应加载当前工作区的两个 Python 模块，并打印 `VISUAL_IMPORTS_OK`。若缺字段，应检查工作区是否 source 正确、是否需要重新编译，而不是继续启动旧生成消息。

### 6.3 终端 A：启动完整仿真视觉链路

```bash
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$planenv_python" \
  visual_input:=true loop:=true duration:=8.0 gui:=true rviz:=true
```

这些参数都由当前顶层 launch 接受。`start_generator`、`obstacle_config`、`camera_params` 没有由这个顶层入口暴露，不能直接追加给它使用。

当前默认场景参数来自 `config/truth_crossing.yaml`：障碍中心 x=2 m、z=0.8 m，y 从 −2 m 以 0.5 m/s 到 +2 m，单程 8 s，随后往返；尺寸 0.6×0.6×1.6 m，开始延迟 3 s。配置里仍有 `radius: 0.91` 这一生成器观测元数据，但视觉节点不读取该观测，候选使用长方体。

本入口的规划系是 `sim_world`；对象感知用 `/ego_truth/depth` 和 `/ego_truth/camera_pose`，定位仍由仿真真值桥提供。无需再运行旧几何标定脚本或手动设置 `alignment_confirmed`，候选节点会检查 `/ego_truth/status` 和当前地图时间。**这是使用仿真相机图像的视觉感知验收，不是实体相机或视觉 SLAM 验收。**

### 6.4 终端 B：先验收输入与静态地图

先完成 6.2 的终端环境，然后依次检查：

```bash
rosnode info /visual_depth_tracker
rosnode info /ego_shadow/planner
rostopic info /ego_shadow/predictions
rostopic echo -n 1 /ego_truth/status
rostopic echo -n 5 /visual_depth_tracker/status
```

应满足：

- 视觉节点订阅深度和相机位姿，不订阅 `/dynamic_obstacles` 或 `/dynamic_obstacles/sim_world` 作为对象输入。
- `/ego_shadow/predictions` 只有视觉节点这一个发布者；视觉模式下不应同时运行旧 `/ego_shadow/candidate_cv_predictor`。
- `/ego_shadow/planner` 使用 `/ego_shadow/depth_scene` 建图。
- 真值桥 `ready=true`；视觉 `sequence` 持续增加，正常样本 `valid=true`、`geometry=world_aabb`。`status=empty` 表示尚无确认动态目标，不等于不存在静态或待确认障碍。
- 对象明显运动并完成初始化后，应看到稳定的动态 ID 和 `status=ready`。同一物体正常穿越不应使 `tracks` / `dynamic_ids` 持续累积到 32。

用下面的简短采样同时检查地图更新、对象覆盖和预测几何，避免直接打印整幅体素数组：

```bash
"$planenv_python" - <<'PY'
import rospy
from plan_env.msg import VoxelMap
from dynamic_obstacle_sim.msg import ObstaclePredictionArray
rospy.init_node('visual_input_snapshot', anonymous=True)
for _ in range(5):
    m = rospy.wait_for_message('/ego_shadow/voxel_snapshot', VoxelMap, timeout=10)
    p = rospy.wait_for_message('/ego_shadow/predictions', ObstaclePredictionArray, timeout=10)
    now = rospy.Time.now().to_sec()
    removed, predicted = set(m.removed_object_ids), {o.id for o in p.obstacles}
    print('MAP', m.valid, m.reason, 'revision=', m.revision,
          'age=', round(now-m.header.stamp.to_sec(), 3),
          'scene=', (m.scene_session, m.scene_sequence),
          'removed=', sorted(removed), 'cleaned=', m.cleaned_object_voxels)
    print('PRED', p.valid, p.status, 'age=', round(now-p.header.stamp.to_sec(), 3),
          'scene=', (p.scene_session, p.scene_sequence), 'points=', len(p.time_offsets),
          'same_session=', m.scene_session == p.scene_session,
          'covers_removed_ids=', removed <= predicted,
          'version_covers_map=', p.scene_sequence >= m.scene_sequence)
    for o in p.obstacles:
        print('BOX', o.id, (o.size.x, o.size.y, o.size.z),
              'legacy_radius=', o.radius,
              'observation_age=', round(now-o.observation_stamp.to_sec(), 3),
              'state_age=', round(now-o.state_stamp.to_sec(), 3))
PY
```

验收重点：地图 `valid=true`、`reason=depth_static_separated`，`revision` 和采集时间持续推进；同会话下预测版本不早于地图，覆盖所有 `removed_object_ids`。地图导出超过 0.5 s 会失效；预测及传播状态须保持 0.2 s 内新鲜，单个已确认动态对象短时失视最长 0.5 s。上述脚本顺序取样，偶发版本/年龄不满足时应结合连续检查报告判断，不能把不同时间的两条消息当作原子事务。

在 RViz 中分别看：

| 当前显示名称 | 含义与验收方法 |
|---|---|
| `LIVE observed objects - orange depth points` | `/visual_depth_tracker/observed_object_points`，当前检测前景的实际深度端点。应随物体移动；含待确认对象，不代表所有点均已确认动态。该点云按订阅需要生成。 |
| `Static planning occupancy - grey points` | 静态背景和未转入动态层的对象占据。确认动态后，其可归属历史贡献应减少，墙仍保留。固定相机下灰点形状不变可以正常，必须结合地图 revision 判断是否冻结。 |
| `Inflated occupancy - transparent green` | 静态规划地图的膨胀结果，不能保留已撤销对象的独立旧膨胀残影。 |
| `Predicted obstacle boxes - next 3 seconds` | 绿色长方体是未来 3 s 的预测范围，连续多个框不是历史残影。尺寸含遮挡厚度假设与不确定性余量，不要求等于真实箱体精确尺寸。 |
| `LIVE full source + candidate + status` | 当前源、候选和状态。历史验证轨迹显示默认关闭，避免把旧成功结果看成当前结果。 |

`cleaned_object_voxels` 是本会话累计撤销的对象体素贡献数，不是当前残影体素数，也不要求每帧上升。若对象确认前没有在地图中留下可撤销贡献，计数为 0 不能单独判定失败。应在有历史命中的穿越场景中对照旧位置的体素变化和墙面保留。

### 6.5 起飞后保持悬停，再发送影子目标

用原操作面板“起飞”，保持约 1.2 m 悬停。不要在面板输入前进目标或切换跟随；那会走原静态执行链路。当前动态候选仅输出到影子主题，不会驱动飞机飞到目标。

```bash
rostopic echo -n 1 /ego_truth/odom/pose/pose/position
rostopic echo -n 1 /ego_truth/odom/twist/twist/linear
```

源管理要求里程计为 `sim_world`、年龄不超过 0.2 s、三轴速度合成值不大于 0.10 m/s。目标高度也使用 `sim_world`，若实测悬停高度与示例 1.2 m 不同，应按实验意图使用实测坐标；不要混用 MAVROS 的 `map` 高度。

**先在终端 C 开始 6.6 的采集，再在终端 D 发目标**，以免漏掉早期拒绝原因和第一条候选。终端 D 也先执行 6.2，然后：

```bash
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'sim_world'}, poses: [{pose: {position: {x: 3.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"
```

保留你当前说明中的 x=3.0 m 示例；实际目标仍需处于当前场景合理范围。`/ego_shadow/planner_waypoints` 是管理器给 C++ EGO 的内部子目标接口，不应绕过管理器直接发送。

随后可单独查看：

```bash
rostopic echo /ego_shadow/dynamic_candidate_refiner/source_report
```

正常流程应出现 `requested_from_measured_odometry`、`SOURCE_READY`。`waiting_for_private_goal` 仅表示还未收到目标，它发生在输入完整检查之前，不能独立证明地图和预测均有效。`shadow_source_requires_finite_hover_below_0.10mps` 表示仍不满足悬停条件。

### 6.6 终端 C：采集联合检查结果

先执行 6.2，再运行：

```bash
mkdir -p "$HOME/visual_acceptance_20261130"
"$planenv_python" src/dynamic_obstacle_sim/tools/check_visual_pipeline.py \
  --seconds 60 --out "$HOME/visual_acceptance_20261130/visual_check.json"
```

这里显式使用 planenv 解释器。`rosrun dynamic_obstacle_sim check_visual_pipeline.py` 在构建解释器一致时也是已安装入口；显式 Python 命令更容易确认当前使用的环境。`--seconds` 为墙钟秒，允许 0～600 秒之间的正值；仿真慢于实时需要延长采集，不等于放宽输入时效。

检查器只读，不发目标、不重启障碍、不控制飞行。旧 `check_step6_truth.py` 带障碍重启和目标发布动作，本轮不用它替代视觉检查；突然重置障碍位置会扰动视觉身份连续性。

读取汇总：

```bash
"$planenv_python" - <<'PY'
import json
from pathlib import Path
p = Path.home()/'visual_acceptance_20261130/visual_check.json'
print(json.dumps(json.loads(p.read_text())['summary'], ensure_ascii=False, indent=2))
PY
```

| 项目 | 当前代码的解释 |
|---|---|
| `visual_frames` | 收到的视觉状态记录数，包含失败记录；大于 0 不等于全部成功。 |
| `joint_map_samples` | 通过地图/预测会话、版本、对象覆盖和所检查时效条件的地图样本数。 |
| `published_box_candidates` | 已发布、静态与动态均通过、使用长方体几何的候选数。 |
| `avoidance_witnesses` | 源有动态冲突、经过优化后候选通过的记录数。 |
| `visual_ms` | 视觉状态中报告耗时的分位数，包含失败处理；不是单独的聚类耗时或 QP 耗时。 |
| `map_errors` / `candidate_statuses` | 对应阶段失败/状态原因的计数，用于定位停在哪一层。 |
| `VISUAL_SHADOW_WITNESS` | 至少记录到有效联合输入和动态避让候选证据；不是全时段、所有场景或飞控执行验收通过。 |
| `NOT_YET_VERIFIED` | 本次未取得上述证据。应区分没有目标、没有碰撞、源被阻塞、预测失效和求解失败。 |

候选逐条验收还应看 `candidates` 内的 `published=true`、`static_verified=true`、`dynamic_verified=true`、`obstacle_geometry=world_aabb`、`dynamic_report.status=NOMINAL_CLEAR`、`dynamic_report.full_window=true`，以及 `publication_check` 中最终地图和预测身份。

`UNCHANGED_CANDIDATE` 表示源窗口已经通过检查，是合法结果，但不算“优化完成了动态绕行”的证据。不要仅凭 RViz 出现一条线判定成功。`VISUAL_SHADOW_WITNESS` 也不证明报告末尾仍然有效，需查看后续 `maps`、`visual` 和 `candidates` 的失败记录。

速度/加速度维持 1 m/s、1 m/s²；预测 3 s / 0.1 s / 31 点，候选请求上限 3 s。`solver_processing_ms` 和 `processing_ms` 在逐条 `solve_details` 中，检查器现已汇总各阶段耗时分位数；默认发布预算为 0.15 s，严格超时允许拒绝。逐条 timing_ms 和汇总 summary.timing_ms 记录走廊构建、QP 建立、OSQP 求解、静态验证、动态验证及提交复核；提交复核内的静态/动态子计时另见 publication_check.timing_ms。预测发布计时器名义 20 Hz、地图快照名义 5 Hz、源管理 tick 名义 10 Hz，不等于成功检测、重规划或候选发布频率。

### 6.7 必测场景与留存证据

| 场景 | 应观察到的结果 |
|---|---|
| 静态墙、相机静止 | 墙稳定保留，无持续增加的虚假动态 ID；地图时间与 revision 更新。 |
| 一个物体往返穿越 | 橙点随物体移动、身份基本连续；确认动态后旧对象贡献撤销；灰色背景不跟着被擦除。 |
| 物体暂停再移动 | 动态身份保留；停止期间仍有零速或接近零速预测，不能变成有效空场景。 |
| 贴墙、遮挡墙后离开 | 保留独立墙面证据；看不到的物体后方不得被当作自由射线清空。 |
| 暂时漏检、超过失视上限 | 短时传播保留原观测时间；超过上限应失效并停止发布有效候选，而非悄悄删除 ID。 |
| 两物体交叉/检测歧义 | 不反复生成重复 ID；歧义像素保留阻挡，不能误删另一个目标或墙。 |
| 跟踪节点重启/仿真时钟回跳 | 旧会话不继续使用；应重启整套会话后重新建立证据。 |

默认配置只有一个往返箱体，不能凭这一场景声称贴墙、暂停和双对象交叉都已验收。当前顶层 launch 没有暂停单个物体或在线切换场景参数；这些应另备场景配置/回放。不要用暂停整个 Gazebo 时钟代替“物体暂停、相机继续观测”的实验。

建议首次跑默认场景时留存 `visual_check.json`；需要核查误清和图像归属时，在另一终端先执行 6.2，再于发目标前录包：

```bash
mkdir -p "$HOME/visual_acceptance_20261130"
rosbag record -O "$HOME/visual_acceptance_20261130/crossing.bag" \
  /clock /rosout /ego_truth/status /ego_truth/depth /ego_truth/camera_pose /ego_truth/odom \
  /visual_depth_tracker/status /visual_depth_tracker/observed_object_points \
  /ego_shadow/voxel_snapshot /ego_shadow/predictions /ego_shadow/waypoints /ego_shadow/bspline \
  /ego_shadow/dynamic_candidate_refiner/source_report \
  /ego_shadow/dynamic_candidate_refiner/report \
  /ego_shadow/dynamic_candidate_refiner/solve_details \
  /ego_shadow/dynamic_candidate_refiner/cancel_before_id
```

采集结束在录包终端 Ctrl+C，保留 JSON 和 bag。深度与体素录包会增加负载；若开启录包后出现超时，须记录这一条件，不能把丢失输入当成感知算法失败。重复实验换文件名，避免覆盖前一轮结果。

### 6.8 常见阻塞的定位顺序

| 症状/原因 | 处理 |
|---|---|
| `ImportError: cannot import name prediction_message` | 确认当前两节点导入的是包内 `prediction_ros`，Ubuntu 已同步该新文件；检查 source 路径并重启旧 Python 进程。 |
| `LIBFFI_BASE_7.0` / CvBridge 初始化失败 | 先做 6.2 的库加载与实例化检查；不是地图参数问题。 |
| `visual_image_pose_contract: depth_age=...` | 查看接收/处理完成年龄及负载，确认运行的是最新线程队列版本；不能为通过测试把 0.2 s 门槛随意放宽。 |
| `pose_frame`、`image_size`、`encoding`、`pose_skew` | 按 status 提示修正实际输入；默认要求 sim_world、640×480、16UC1/32FC1、同步差不超过 0.03 s。 |
| `dynamic_track_lost` / `visual_track_limit` | 失联时预测拒绝、地图继续更新且不恢复旧占据；新图像重新关联并确认速度后恢复。检查 v3 程序是否已编译并完整重启。长期无法关联或身份达到 32 个需检查分割和关联，不能强制当作空场景。 |
| 灰点停住，`visual_scene_invalid` / revision 不再前进 | 静态图形看起来不变本身不足以判断；结合时间和 revision，优先排查视觉事务有效性。橙点在移动也不能证明地图有效。 |
| `map_prediction_scene_mismatch` / `removed_object_missing_prediction` | 检查同一发布源、同一会话、版本和 ID 覆盖；不要绕过联合复核。 |
| `waiting_for_private_goal` | 向 `/ego_shadow/waypoints` 发送正确坐标系的目标。 |
| `start_body_intersects_occupied_or_boundary` / 静态走廊失败 | 查看实际占据、地图边界及无人机保护范围；当前并没有重新要求未知格都必须观测为自由。 |
| `candidate_start_missed` / `publication_budget_exceeded` | 查看处理耗时和负载、源时间及窗口长度；不属于“检测到目标就一定可解”。 |

### 6.9 独立实体视觉入口的边界

当实体传感器/定位适配器已经提供合格深度、光学位姿和里程计时，可单独启动以下影子入口；不要同时运行仿真影子链路：

```bash
roslaunch dynamic_obstacle_sim visual_depth_shadow.launch \
  python_exec:="$planenv_python" \
  planning_frame:=map geometry_source:=mavros \
  depth_topic:=/ego_bridge/depth \
  camera_pose_topic:=/ego_bridge/camera_pose \
  odom_topic:=/ego_bridge/odom \
  alignment_confirmed:=false
```

它不启动实体相机驱动、定位或飞控，也不自动完成标定。`geometry_ready()` 对此入口同时要求 `alignment_confirmed=true` 和 `alignment_map_id` 等于当前地图的对齐身份；仅设置布尔值仍不能通过。只有独立验证当前相机内参、光学外参和世界系配准后，才应绑定该地图身份。旧 `check_step6_geometry.py` 使用 Gazebo 几何，不能作为实体硬件标定脚本直接照搬。

因此该命令是实体数据的接入入口，默认只能观察感知/地图，不能宣称可以立即产生已确认候选。实体执行闭环、标定流程、其他分辨率、RGB 语义与视觉 SLAM 仍不在当前实现内。

## 7. 当前版本的离线核查与验收范围

本次重新核查了 launch 参数传递、节点订阅/发布、输入门槛、源管理、检查器统计以及 RViz 主题；只更新本说明，没有改运行代码。

在 Windows 当前代码上重新运行 `test_visual_tracking` 与 `test_cv_predictor`，共 **31 项通过**。其中包括当前保存的 262 帧检测序列回放：同一动态对象保持 ID 1，最多两个同时存在的 track，累计生成两个 ID；回放初始化之后预测保持 ready。该回放输入是提取后的检测结果，不是本次重新处理原始图像，也不能替代地图/C++/ROS 联合测试。

本次日志在 `artifacts/visual_runbook_review_20261130/tests.txt`。原 `artifacts/visual_separation_20261130/` 中 175 项全套测试与检测耗时是前一版记录，不作为本轮修改后全套通过的证明。项目 `PLANENV_zh.md` 记载的节点短测和回放结果也属于已有验证记录；最新修复后的在线地图与候选必须重新采集。

2026-12-01 补充：离线验收必须加载当前工作空间的生成消息，并让 catkin 包目录先于源码目录。直接把 `src/dynamic_obstacle_sim/src` 放在 `PYTHONPATH` 最前面会遮蔽 catkin 包，导致 `dynamic_obstacle_sim.msg` 无法导入；缺少 devel Python 路径时，`plan_env.msg` 也无法导入。消息已生成时无需重新编译。

推荐使用统一入口（保留 planenv 解释器，自动加载 devel 环境并设置路径优先级）：

```bash
bash src/dynamic_obstacle_sim/tools/run_visual_acceptance.sh \
  /home/hanning/anaconda3/envs/planenv/bin/python
```

也可用第二个参数指定日志目录。默认保存到工作空间的 `artifacts/visual_acceptance_<时间戳>/`。脚本先验证真实 ROS 消息导入，再运行视觉跟踪、CV 预测、候选发布和 catkin 节点四组共 36 项 Python 测试，最后编译并执行 C++ object occupancy 测试；任一步失败都会返回非零状态。2026-12-01 已在本机 planenv 验证全部通过，记录见 `artifacts/visual_acceptance_20261201_import_fix/`。这仅证明离线测试通过，不代替在线联合验收。

以下手动命令要求已正确设置环境；不要再次把源码路径置于 catkin 生成包之前。

Ubuntu 构建并准备好 6.2 的环境后，可重跑：

```bash
"$planenv_python" -m unittest discover -s src/dynamic_obstacle_sim/tests -p 'test_visual_tracking.py'
"$planenv_python" -m unittest discover -s src/dynamic_obstacle_sim/tests -p 'test_cv_predictor.py'
"$planenv_python" -m unittest discover -s src/dynamic_obstacle_sim/tests -p 'test_catkin_node_imports.py'
```

当前分别为 15、16、3 项。第三组依赖 Linux `/tmp`、ROS Python 模块和 catkin 入口，不能把 Windows 跳过/未运行视为通过。需要全量回归和 C++ 清理核查时：

```bash
"$planenv_python" -m unittest discover -s src/dynamic_obstacle_sim/tests -p 'test_*.py'
g++ -std=c++14 -I src/planner/plan_env/include \
  src/planner/plan_env/test/object_occupancy_test.cpp -o /tmp/object_occupancy_test
/tmp/object_occupancy_test
```

完整验收需要分别证明：输入与跟踪持续有效、静态背景未误清、EGO 源正确生成、动态候选完成联合复核。飞控执行始终是另一阶段；当前输出应保持 `execution_authorized=false`。
