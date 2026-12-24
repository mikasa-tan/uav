# V5 远背景清理与跟踪修复的执行和验收

日期：2026-12-02。对应 `perception_v4_return_review_20261201.md` 的四步修复。代码和本机可执行的回归已完成；完整 ROS 编译、实际地图清理和动态候选在线结果由本文件的 Ubuntu 验收确认。

无先验地图；最大速度/加速度仍为 1 m/s、1 m/s²；预测和候选时域 3 s，预测步长 0.1 s。继续使用长方体、固定源窗口末端及最新输入提交复核，仍是影子规划，不发送动态候选给飞控。

## 1. 本次具体改动

| 顺序 | 文件与行为 |
|---|---|
| 自由射线 | `src/onboard_detector/include/onboard_detector/depth_clusters.h`：新增 -3 标签，表示可信远处测量，只提供局部自由射线；0/NaN/Inf/饱和值保持 -2。`depth_detector_node.cpp` 将可靠量程随消息传递 |
| 地图融合 | `src/planner/plan_env/src/grid_map.cpp`：不再把所有超过 5 m 的深度直接跳过；保留原始观测方向，沿欧氏射线长度截断到现行 4.5 m。远端不进入静态或待判定命中，也不在截断位置制造障碍；独立墙面和前景端点保护保持 |
| 表面与身份 | C++ 对真实接触表面的合并迭代到稳定，不扩大接触阈值、不以膨胀框重叠吞并对象。`visual_tracking.py`：部分可见面在已有对象范围内可以续接；近期正常跟踪优先于陈旧身份；运动确认扣除可见尺寸变化造成的位移，并保留 1 s 历史；关联距离、尺寸比、门限和最终选择写入状态 |
| 失联恢复 | 重新观察为空时允许使用可靠远背景，仍检查整个可能中心区域。真正失联风险不超时删除，不虚构新观测时间 |
| 源校验 | `shadow_source.py`、`dynamic_candidate_refiner.py`：10 ms 内的小幅超前进入等待队列，最多等待 0.2 s 墙钟，时钟追上后重新检查原始消息；大幅超前、过期和回退继续拒绝。里程计错误拆分为坐标系、未来时间和过期 |
| 拒绝诊断 | `static_free_space.py`：记录第一个失败细分曲线段的时间区间、包络、占据体素、来源层、地图版本和 padding。源报告保留原始曲线控制点、节点向量、请求/曲线 ID、时间差、`source_static_verify_ms` |
| 验收证据 | VoxelMap 增加膨胀碰撞掩码、地图融合耗时及最多 512 个待判定格的稀疏证据（owner、表面命中/清除时刻）。导出工具保存这些信息；ROI 验收检查真实规划合并层，同时报告各层，避免只验灰图而漏掉黄图 |

消息分离版本升为 **5**。`DepthDetections`、`DepthScene`、`VoxelMap` 均有字段变化，必须重新编译并重启所有节点，不能只替换 Python。

### 深度量程的具体约定

检测范围仍为 5 m，局部射线长度仍为 4.5 m。`visual_depth_shadow.launch` 的 `sensor_depth_max` 是可信测量的排他上界：当前 Gazebo 光学位姿路由默认 10 m，其他路由默认 5 m；检测器和跟踪器使用同一参数。等于上界的饱和值不用于清除。上次回传的有效远背景约为 8–9 m，因此属于本仿真配置的可信输入。

使用真实相机时必须按驱动的有效量程和饱和值约定设置该参数，不能照搬仿真量程。扩大检测范围或地图范围不是本次清理修复的前提。

### 身份处理的边界

本版先在建轨前合并有真实表面接触证据的分裂观测，并修复部分表面被误当作新身份、旧失联身份抢占新观测的路径。**不会仅凭两个历史 ID 位置接近就把它们合并，也没有将身份合并伪装成 observed-empty 事件。** 对没有唯一证据的两个已确认动态身份，保留风险。

因此本次必须启动新的地图/跟踪会话，不能继续沿用旧会话的 ID 1/10。完整视野进出的合成回归已通过；实际连续深度是否仍产生重复身份，需要在线数据确认。若仍出现，回传关联诊断及完整 bag，不能将失联框强行缩小或丢弃。

## 2. 已实际执行的本机验证

- 155 项 Python 回归通过，包括部分表面、独立双物体、小幅未来时间队列、具体碰撞体素诊断、原有候选和提交检查。
- 两组 C++ 核心测试通过；新增可信远背景、无效/饱和深度标签检查。
- 9 m 背景、y=-3～3 m、640×480 深度的 201 帧检测输出，往返重放 20 次，共 8040 次跟踪更新，保持一个动态 ID。
- 上次回传的 26 帧真实深度经过新 C++ 核心：528,475 个可信远距离采样点全部成为 -3，自身无效值仍为 -2。

墙面绕行的离线几何测试单独将 OSQP 限时设为 1 s，避免机器速度影响几何约束的判断；运行代码仍保留单次求解最多 40 ms、总预算 150 ms，并有超预算拒绝测试。原限时失败日志保留为 `python_tests_osqp_timeout.log`，不将离线通过视为在线实时性通过。

以上真实深度检查验证的是检测标签，不是完整地图清空证明；8040 次更新是合成输入下的模块回归，不是 Ubuntu 在线成功率。本机为 Windows，不能运行完整 ROS Noetic/Gazebo。日志、基线和更新文件清单在 `artifacts/perception_v5_20261202/`。

## 3. 同步与编译

先关闭旧 Step6/Gazebo/规划节点。同步本轮改动或更新包中的三个包：`src/onboard_detector`、`src/planner/plan_env`、`src/dynamic_obstacle_sim`。保留 Ubuntu 尚未同步的个人改动。

每个终端先准备环境：

```bash
cd ~/ego-planner
conda activate planenv
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
export RUN_DIR="$HOME/perception_v5_acceptance"
```

编译和组件验收：

```bash
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh build "$RUN_DIR"
source devel/setup.bash
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
```

检查 `imports.log` 有 `PERCEPTION_V5_MESSAGES: OK`，Python 日志末尾为 `OK`，两组 C++ 日志通过；`wide_sequence.json` 应为 20 次往返、8040 次更新、`dynamic_ids=[1]`。Ubuntu 还执行 ROS 节点导入和序列化测试，其总数比本机测试更多。编译失败就回传日志，不启动旧二进制。

## 4. 在线验收 从启动前开始采集

为捕获重复身份的首次形成，本次先启动 ROS master 和采集，再启动仿真。

终端 A（旧会话全部退出后）：

```bash
roscore
```

终端 B（完成环境准备）：

```bash
rosparam set /use_sim_time true
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh capture "$RUN_DIR" 240
```

该脚本用墙钟计时。开始后尽快在终端 C 启动；如果机器启动较慢，可把 240 改为 360，仍不要覆盖旧目录。录包在话题出现前订阅；结束后会重新保存实际参数和节点清单。

终端 C（完成环境准备）：

```bash
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$planenv_python" visual_input:=true \
  loop:=true duration:=10.0 gui:=true rviz:=true \
  2>&1 | tee "$RUN_DIR/launch.log"
```

按原面板流程起飞并稳定悬停在约 1.2 m。终端 D（完成环境准备）发送影子目标：

```bash
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'sim_world'}, poses: [{pose: {position: {x: 3.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"
```

采集期间不要重启地图或跟踪器。这里没有自动解锁、起飞或候选接管飞控的操作。

## 5. 查看结果与通过条件

采集结束后：

```bash
"$planenv_python" - "$RUN_DIR" <<'PY'
from pathlib import Path
import json,sys
p=Path(sys.argv[1]);d=json.loads((p/'visual_check.json').read_text())
print(json.dumps(d['summary'],ensure_ascii=False,indent=2))
for r in d['source_reports']:
    if r.get('static_conflict') or r.get('reason') in ('SOURCE_READY','source_from_future','odometry_from_future'):
        print(json.dumps(r,ensure_ascii=False))
print(json.dumps(json.loads((p/'replay_report.json').read_text()),ensure_ascii=False,indent=2))
PY
```

| 检查 | 通过要求 |
|---|---|
| 版本 | 地图/视觉为 separation_version=5，无 sensor_range_contract_mismatch |
| 有效远射线 | 远背景可见时 `far_free_ray_pixels` 增加，未知或无效像素不能变成清理射线 |
| 清理 | 箱体移开且原位置重新可见后，黄点及其膨胀应消失；灰色独立墙面保留 |
| 身份 | 单箱运动维持一个活动身份；不能持续一条 observed、另一条巨大 unresolved；真正遮挡时可保留风险 |
| 源轨迹 | `usable_sources>0`，实际有 `SOURCE_READY`；不能仅看 ego_source_messages |
| 候选 | published_box_candidates>0，至少一次真实 `NOMINAL_CONFLICT → DYNAMIC_CANDIDATE`，静态、动态及提交复核通过 |
| 终点与运动 | 已发布曲线为 fixed_source_c2、moving_without_internal_stop=true；配置字符串不能代替曲线证据 |
| 耗时 | 分阶段实际执行样本有效，另查 source_static_verify_ms、每张地图 fusion_ms；n=0/null 不代表耗时为零 |

RViz 先关闭当前对象点和未来预测盒，只保留灰色静态、黄色待判定、绿色膨胀，保存 `map_layers.png`；再打开当前框、ID 和预测，保存 `tracks.png`。截图放入 RUN_DIR。绿色区域要分清是膨胀占据还是预测风险框。

`replay_report.json` 未提供 ROI 标注时继续显示 `NOT_MEASURED_NO_COMPLETE_ROI_ANNOTATIONS`，不会用清理计数自动宣称通过。ROI 格式沿用 V4 文档，但现在自由判据使用**规划合并层**，并分别输出 static/pending/planning/inflated 统计。请根据物体实际离开且背景可见的时间区间标注，不能把有当前物体或无效深度的区域标成应清空。

`frame_index.json` 每帧增加 `pending_evidence`：crop 相对体素索引、owner ID 列表、无归属表面的 last_hit/last_miss/misses。最多保存前 512 个待判定体素，超出时仍需原始 bag。`review_frames.npz` 增加 inflated 碰撞掩码；它不代表传感器观测自由证据。

## 6. 重放上次失败数据

如果 Ubuntu 保留上次目录，可先运行同一个离线检测检查：

```bash
"$planenv_python" src/dynamic_obstacle_sim/tools/check_recorded_depth.py \
  --directory "$HOME/perception_v4_acceptance" \
  --probe "$RUN_DIR/depth_recording_probe" \
  --out "$RUN_DIR/recorded_depth_check.json"
```

此工具专门使用该回传数据的 640×480 / fx=fy=319.93484497 / cx=320 / cy=240 标定，不适用于其他相机配置。

完整 ROS 重放需要上次的 `scene_0.bag`、`scene_1.bag`。关闭在线 launch，重新启动：

```bash
roslaunch dynamic_obstacle_sim perception_replay.launch \
  python_exec:="$planenv_python" rviz:=true
```

另一个准备好环境的终端播放原始输入：

```bash
old_dir="$HOME/perception_v4_acceptance"
bags=("$old_dir"/scene*.bag)
rosbag play --clock "${bags[@]}" --topics \
  /ego_truth/depth /ego_truth/camera_pose /ego_truth/odom /ego_truth/status \
  /ego_shadow/waypoints /tf /tf_static
```

不要回放旧 depth_scene、地图、预测或候选输出。需要记录新结果时，先在另一个新目录启动 capture，再开始播放。每次重播都重启回放 launch，避免时间倒退混合会话。

进一步分别验证纯静态场景（`start_generator:=false`）、贴墙、暂停再动和双物体交叉，使用独立目录保存。不得为单箱测试强制限制最大对象数为 1。

## 7. 打包与回传清单

```bash
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh pack "$RUN_DIR"
```

优先回传 `review_bundle.zip`，包含：

- 编译/导入/Python/C++ 日志，`versions.json`、`source_manifest.json`；
- `wide_sequence.csv/.json/.log`、原 detector_sequence 及可选 recorded_depth_check；
- `launch.log`、`record.log`、`capture.log`、实际参数与节点连接；
- `visual_check.json`：关联诊断、源失败完整曲线、时间差、候选验证和耗时；
- `frame_index.json`、`review_frames.npz`、`replay_report.json`，可选 regions.json；
- 两张截图和 `return_manifest.json`。

同时保留全部 `scene*.bag` 分片，条件允许时一并回传。NPZ 每约 4 秒抽样，无法代替连续身份关联、首次建轨和源曲线重放。出现 `.bag.active` 时先保留并回传 record.log，不删除原始文件。

若编译或测试失败，直接 pack 已有日志即可。本次本机通过的是已列出的模块检查；静态清理、独立墙面保留及动态候选发布是否在线通过，仍以新回传为准。
