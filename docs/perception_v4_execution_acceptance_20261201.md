# 视觉分离 V4：改动、执行与验收

日期：2026-12-01。对应已确认的 `perception_mapping_redesign_plan_20261201.md`，按“证据 → 检测 → 跟踪 → 地图 → RViz → 规划”落实。

**状态：代码已改造并完成本机可运行的测试；Ubuntu 的 catkin 编译和实际深度在线验收需要按本文件执行。不能仅凭本机测试宣称真实场景残影已经消失。**

本版仍是影子规划，不向飞控提交动态候选。无先验地图；速度 1 m/s，加速度 1 m/s²；动态预测 3 s、0.1 s、31 个时刻；动态几何使用长方体。固定源窗口末端，不以修改末端或提前停车冒充求解成功。

## 一、具体改动

| 顺序 | 代码 | 结果 |
|---|---|---|
| ① 验收证据 | `tools/check_visual_pipeline.py`、`perception_acceptance.sh`、`analyze_perception_bag.py`、`package_perception_results.py` | 录制完整输入和输出；导出同一场景版本的深度、标签、三层体素；未执行的求解阶段显示 n=0/null；按原因区分失败 |
| ② 深度检测 | 新包 `src/onboard_detector/` | C++ 的 U-depth 支持度、空间索引密度聚类、结构平面分离；保留实际像素索引；拒绝的表面留待判定，不能直接成为背景 |
| ③ 跟踪 | `visual_depth_tracker.py`、`visual_tracking.py` | 单一 Python 跟踪器维护稳定 ID 和世界坐标运动状态；关联歧义保留实测阻挡；失联成为显式风险，历史清理 ID 与活动风险分开 |
| ④ 地图 | `DepthScene.msg`、`VoxelMap.msg`、`surface_evidence.h`、`object_occupancy.h`、`grid_map.cpp/.h` | 协议升到 v4；分开静态结构和待判定占据；动态端点不增加静态命中；确认运动后永久撤销其自身贡献；保留独立墙面并重建膨胀 |
| ⑤ RViz | `config/truth_shadow.rviz`、跟踪器 Marker 输出 | 静态灰点、待判定黄点、当前红框、失联橙色风险框、未来绿色盒分层；当前点云不跨帧累积 |
| ⑥ 规划 | `static_free_space.py`、`collision_monitor.py`、`prediction_ros.py`、`dynamic_candidate_refiner.py` | 静态 EGO 参考不再等待动态预测；候选求解及提交仍检查当前风险覆盖、版本、时效和碰撞；保留固定源末端 |

上游参考为 Intent-MPC 的 `onboard_detector`，固定提交 `f9d050c981a3b7b0ef8dc34f83fc4ede194c0fd0`。这是本项目的算法适配，不是上游检测器原样运行：用空间索引替代逐点全表邻域扫描，保留本项目 Python 跟踪接口，没有复制上游整盒擦图、人体尺寸筛选、固定 dt、YOLO、fakeDetector、MPC 控制器。许可证及差异见 `src/onboard_detector/LICENSE` 和 `UPSTREAM.md`。

C++ 检测器和 Python 跟踪器使用同帧深度、相机光学位姿；不二次套用机体到相机外参。当前内参仍来自 `src/ego_px4_static_bridge/config/camera_intrinsics.yaml`。3–5 ms 以内、尚未到达的深度时间在 C++ 节点等待 `/clock` 追上，不改写原始时间；更大的超前或过期帧明确拒绝。

### 需要理解的三个处理边界

1. **静态图干净不等于所有障碍被忽略。** 待判定点显示为黄色，并继续进入 EGO 和候选的静态碰撞查询。结构平面需要连续观测约 1 s、至少 5 个不同采集时刻才晋升静态；未关联小区域不自动晋升。
2. **失联不等于空场景。** 短时续跟之后输出 `unresolved` 保守风险。默认障碍速度上界为 1.5 m/s，用于扩大失联对象的可达范围；观测速度超过该上界会拒绝预测。不能把这个参数当作放行开关。只有全部可能中心位置被有效深度射线证明为空时，才撤销该风险。遮挡、出视野、无回波均不能提供这种证据。若风险仍覆盖目标路径，候选仍可能无解，这是应保留的拒绝。
3. **清理只撤销可归属的证据。** 动态对象自己的历史贡献、同体素尚未确认的无归属贡献可以撤销；已有独立墙面贡献保留。无法归属的待判定残留需后续真实自由射线清除，三次不同帧的自由观测才删除表面记录。不会用预测盒把周围区域整体标成自由。

与方案文字的一项细化：失联清除检查的是“可能的对象中心集合”，而不是把膨胀后的整个机体盒都要求观测为空；后者会把贴地目标的地面也纳入，造成无法解除。完整动态碰撞检查仍使用包含对象尺寸的风险长方体。

可见表面不足、两个物体接触、无效深度、定位错误或任意未知加速度仍不能由此获得普遍安全保证。当前 3 s 预测仍是 CV 名义预测；失联阶段另用保守可达区域。该版没有把候选接入真实飞行闭环。

## 二、同步与编译

先结束旧的 Step6/Gazebo/规划 launch，避免旧节点同时发布。此次涉及新 C++ 包和 ROS 消息，**必须同步 `src/onboard_detector`、受影响的 `src/planner/plan_env` 和 `src/dynamic_obstacle_sim` 并重新编译**；只复制 Python 文件不能工作。测试依赖目录 `artifacts/.../test_deps` 是 Windows 本机测试资料，不要加入 Ubuntu 的 PYTHONPATH。

本轮文件清单和哈希在 `artifacts/perception_implementation_20261201/changed_files.json`，对应差异为 `implementation.patch`。同目录的 `perception_v4_update.zip` 按项目根目录结构打包本轮改动，适用于已经同步到本次改造前版本的 Ubuntu 工作区；它不包含整个项目或依赖。同步前保留 Ubuntu 自己尚未同步的修改，避免覆盖。

每个新终端先执行：

```bash
cd ~/ego-planner
conda activate planenv
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
export RUN_DIR="$HOME/perception_v4_acceptance"
```

第一次用新的 `RUN_DIR`；再次采集使用不同目录。脚本不会覆盖已有 rosbag。

编译与组件验收：

```bash
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh build "$RUN_DIR"
source devel/setup.bash
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
```

此步骤自动执行 catkin 编译、生成消息导入检查、Python 回归、C++ 占据测试、C++ 深度测试，以及 C++ 检测输出 → Python 跟踪的 20 次往返合成回放。输出应包含：

- `catkin_build.log` 无编译错误；
- `imports.log` 中 `PERCEPTION_V4_MESSAGES: OK`；
- `python_tests.log` 末尾 `OK`；
- `cpp_tests.log` 和 `detector_tests.log` 通过；
- `detector_sequence.json` 中 `round_trips=20`，`dynamic_ids=[1]`。

如果这一步失败，先回传上述日志，不继续用旧二进制启动。无需修改系统 Python，也无需安装 YOLO。

## 三、在线启动与采集

### 终端 A：启动新会话

```bash
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$planenv_python" visual_input:=true \
  loop:=true duration:=10.0 gui:=true rviz:=true \
  2>&1 | tee "$RUN_DIR/launch.log"
```

沿用原面板起飞并稳定悬停在约 1.2 m。本文件不自动发送起飞、解锁或飞控接管指令。第一秒地图中有较多黄色待判定点属于正常启动阶段，随后稳定墙面应逐步成为灰点。

### 终端 B：连续采集 120 秒

完成环境准备后执行：

```bash
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh capture "$RUN_DIR" 120
```

该命令自动保存参数、节点连接、原始深度与位姿、检测标签、地图、预测、源轨迹及候选记录；rosbag 每 60 秒分片并压缩。结束后导出便于 Windows 核查的 NPZ/JSON 文件。采集期间不要关闭终端，也不要重启地图或跟踪器。

### 终端 C：采集开始后约 5–10 秒发送影子目标

```bash
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'sim_world'}, poses: [{pose: {position: {x: 3.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"
```

这个目标仍只用于影子规划。提前发送可以避免上一轮大部分采集时间都花在等待目标上。

### 快速查看结果

```bash
"$planenv_python" - "$RUN_DIR" <<'PY'
import json,sys
from pathlib import Path
p=Path(sys.argv[1])
d=json.loads((p/'visual_check.json').read_text())
print(json.dumps(d['summary'],ensure_ascii=False,indent=2))
for r in d['candidates']:
    if r.get('published'):
        print({k:r.get(k) for k in ('candidate_id','status','baseline_status',
            'endpoint_policy','moving_without_internal_stop','timing_ms','timing_executed')})
print(json.dumps(json.loads((p/'replay_report.json').read_text()),ensure_ascii=False,indent=2))
PY
```

若采集后自动导出失败，原始 bag 仍保留。修复错误后可单独执行：

```bash
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh analyze "$RUN_DIR"
```

## 四、RViz 中逐层验收

| 名称 | 话题 | 应看到的内容 |
|---|---|---|
| Confirmed static voxels - grey | `/ego_shadow/static_occupancy` | 稳定墙面、地面和确认静止对象 |
| Pending measured obstacles - yellow | `/ego_shadow/pending_occupancy` | 有实测表面，但暂未确认类别的阻挡 |
| Combined planning occupancy | `/ego_shadow/occupancy` | 静态 + 待判定；默认关闭显示，查询仍使用 |
| Inflated occupancy | `/ego_shadow/occupancy_inflate` | 上述规划占据的安全膨胀 |
| Current dynamic boxes and track IDs | `/ego_shadow/tracked_obstacle_boxes` | 当前红色动态框、ID、速度、观测年龄；失联橙色风险框 |
| LIVE observed objects | `/visual_depth_tracker/observed_object_points` | 当前帧检测到的真实表面点，不是静态地图 |
| Predicted obstacle boxes | `/ego_shadow/candidate_prediction_markers` | 未来 3 s 的长方体预测或保守失联风险 |

分别保存两张截图到 `RUN_DIR`：

1. `static_only.png`：关闭当前对象点、当前框、预测框，保留灰点、黄点，检查物体原位置；
2. `tracks_and_map.png`：重新打开当前框和 ID，观察框是否贴合目标、ID 是否频繁变化。

要区分“灰色永久残影”和“黄色仍未解决的阻挡”。若黄点长期残留，也需要回传排查，不能仅隐藏黄色图层后称为成功。

## 五、通过标准与失败定位

### 感知和地图

- 视觉状态为 v4；两个新节点均正常：`/depth_detector`、`/visual_depth_tracker`。
- 地图版本和采集时间持续推进；不能持续出现 `map_frozen`。
- 可见动态对象应产生稳定 ID，`valid_visual_frames` 不应继续为 0；报告会显示 `observed/coasting/unresolved`。
- 历史删除 ID 数量与当前活动 ID 数量可以不同；这不再自动造成预测失效。
- `replay_report.json` 中应有匹配到的图像/地图帧，`matched_frames` 应接近 `exported_frames`；缺帧需检查带宽或录包丢包。
- 移动确认后不再把动态端点写入静态图，静态图没有持续保留箱体轮廓；邻近墙面不出现被盒子挖空的洞。
- `restored_object_voxels` 应为 0，但不能单独用该值或累计删除数判断清理成功。

### 轨迹和耗时

- 发送目标后应出现 EGO 源消息及 `SOURCE_READY`。此状态是静态参考完成，`dynamic_certified=false` 正常。
- 候选发布必须有静态和动态验证；`endpoint_policy=fixed_source_c2`、`moving_without_internal_stop=true`。
- 只有 `DYNAMIC_CANDIDATE` 且 `baseline_status=NOMINAL_CONFLICT` 才证明发生了实际动态冲突优化。只有 `UNCHANGED_CANDIDATE` 不算动态避障验收通过。
- 走廊、QP 建立、OSQP、静态验证、动态验证、提交复核分别统计；`n=0`、`mean=null` 表示未执行，不是 0 ms。早期拒绝的提交记账时间不计入真实提交复核样本。
- 150 ms 总预算不变；有超时就记录失败，不放宽预算让结果变绿。

| 错误/现象 | 解释与回传重点 |
|---|---|
| `depth_detector:...` | 深度输入、位姿、尺寸或时间错误；查看 launch.log、参数与图像 |
| `observed_speed_exceeds_reachability_bound` | 速度估计超过失联可达范围假设；检查跳 ID、姿态误差或真实运动速度，不能盲目放宽 |
| `prediction_invalid:visual_input_stale` | 没有新鲜处理帧；查看 detector_ms、端到端观测年龄和录包 |
| `prediction_scene_older_than_map` | 预测版本落后于完成融合的地图；看队列延迟、CPU 和消息时间 |
| `active_risk_missing_prediction` | 地图当前动态风险未被最新预测或明确消解事件覆盖；禁止发布是正确行为 |
| `unresolved` 框扩大并阻挡候选 | 仍不能排除失联对象；需要新观测，不把超时当作消失 |
| 灰图干净但黄图长期有残留 | 无归属端点未被重新观测清除，仍影响规划；回传标签与地图帧 |
| 有源轨迹、无候选 | 查看实际冲突、固定端点可行性、地图/风险覆盖及求解耗时，不再归结为“没有请求 EGO” |

## 六、静态场景与纯录包回放

先完成上述单箱场景，再做纯静态场景。关闭旧 launch 后重新启动一个新会话：

```bash
export RUN_DIR="$HOME/perception_v4_static"
mkdir -p "$RUN_DIR"
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$planenv_python" visual_input:=true start_generator:=false \
  gui:=true rviz:=true 2>&1 | tee "$RUN_DIR/launch.log"
```

在其他终端使用同一个新目录采集；可发送同样的影子目标。此时合法空动态预测和 `UNCHANGED_CANDIDATE` 是预期结果，用于检查静态结构有没有被误判成动态。可通过顶层 `obstacle_config:=/完整路径/场景.yaml` 使用其他现有生成器配置；场景尺寸、速度应同时记录在参数文件中。

进一步的贴墙移动、暂停再动、初始静止后启动、双物体交叉及遮挡，应分别保存独立录包。不要把合成单元测试等同于这些真实在线场景已经通过。

需要在不启动 Gazebo 的情况下重跑录包时，先结束在线会话，在新终端执行：

```bash
roslaunch dynamic_obstacle_sim perception_replay.launch \
  python_exec:="$planenv_python" rviz:=true
```

另一个准备好环境的终端播放原始输入：

```bash
export RUN_DIR="$HOME/perception_v4_acceptance"
bags=("$RUN_DIR"/scene*.bag)
rosbag play --clock "${bags[@]}" --topics \
  /ego_truth/depth /ego_truth/camera_pose /ego_truth/odom /ego_truth/status \
  /ego_shadow/waypoints /tf /tf_static
```

此回放入口针对本项目 `ego_truth` 相机/无人机位姿桥录包。`/ego_truth/status` 只是相机和无人机几何有效性，不含障碍物真值。**不要回放旧的 depth_scene、地图、预测和候选话题**，否则会混入旧输出，不能测试新代码。不要同时回放录制的 `/clock`；`--clock` 已提供播放时钟。每次重播重新启动回放 launch，避免时间倒退混用会话。

如需采集回放产生的新输出，在第三个终端对另一个新目录运行 `capture`，然后开始播放。

## 七、定量清理检查

默认 `replay_report.json` 的 `cleanup_verdict` 是 `NOT_MEASURED_NO_COMPLETE_ROI_ANNOTATIONS`，这是有意保留的状态。工具不能仅凭总占据数判断哪个体素应该是墙、哪个应该为空。

回传后可以结合图像和场景标注 `regions.json`，再次 `analyze`。格式如下；坐标必须换成这次实际要检查的区域，不能直接使用示例数值作为验收结论：

```json
{
  "regions": [
    {"name": "old_path_without_wall", "min": [1.8, -0.4, 0.4], "max": [2.2, -0.1, 1.4],
     "from_s": 20, "to_s": 25, "expect": "free", "max_occupied_fraction": 0.01, "max_unknown_fraction": 0.05},
    {"name": "independent_wall", "min": [3.95, -0.5, 0.4], "max": [4.05, 0.5, 1.5],
     "from_s": 0, "to_s": 120, "expect": "occupied", "min_occupied_fraction": 0.9}
  ]
}
```

时间相对本次录包中第一张有效地图；采样默认每 4 秒一次，时间区间应包含实际导出的采样时刻。自由区域必须排除当前物体、墙和地面，并重新可见；未知比例过高或区域超出地图裁剪范围不能通过。墙面区最好按体素厚度标注，避免把周围本来就自由的空间算成墙洞。

## 八、打包及需要回传的文件

采集完成后执行：

```bash
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh pack "$RUN_DIR"
```

**优先回传 `review_bundle.zip`。** 它包括目录中的日志、JSON、参数、CSV、NPZ 和截图，不包含体积较大的 bag 或测试二进制。

| 文件 | 核查用途 |
|---|---|
| `catkin_build.log`、`imports.log`、`python_tests.log`、`cpp_tests.log`、`detector_tests.log` | 确认编译、消息版本和组件测试 |
| `versions.json`、`source_manifest.json` | 对照 Ubuntu 依赖与实际运行源码是否同步 |
| `detector_sequence.csv/.json/.log` | 新 C++ 检测核心到 Python 跟踪的基准，不冒充在线结果 |
| `launch.log`、`record.log`、`capture.log` | 节点错误、时间错误、录包丢帧和流程失败 |
| `parameters.yaml`、`nodes.txt`、`topics.txt`、`node_connections.txt` | 标定、配置和真实连接关系 |
| `visual_check.json` | 视觉、地图、源、候选、提交与耗时的完整记录 |
| `replay_report.json`、`frame_index.json` | 分层统计、场景版本对应关系与可选 ROI 结果 |
| `review_frames.npz` | 同版本的原始深度、像素标签、静态/待判定/规划体素；本机无需 ROS 即可读取 |
| `static_only.png`、`tracks_and_map.png` | 对照用户实际看到的显示层 |
| `return_manifest.json` | 回传包文件大小、哈希和 bag 分片清单 |

**保留全部 `scene*.bag` 分片。** NPZ 只是每 4 秒左右的抽样；要分析短时漏检、ID 切换或遮挡恢复，仍需完整 bag。若能传输，和 ZIP 一并回传；体积较大时先传 ZIP，随后按核查需要提供完整分片。出现 `.bag.active` 说明录包未正常结束，先保留文件并回传 `record.log`，不要删除。

如果编译或组件测试失败，直接打包现有日志即可，不要求必须先生成 visual_check.json。

## 九、本机验证与尚待验证内容

本机为 Windows，没有可运行的 ROS Noetic/Gazebo 工作区。Python 回归、独立 C++ 深度/对象占据测试、完整分辨率合成深度 → C++ 检测 → Python 跟踪已实际执行；详细记录和代码前后差异保存在 `artifacts/perception_implementation_20261201/`。

本次本机 Python 回归为 **147 项通过**；另有两组 C++ 核心测试通过，以及 Python、XML/launch、Bash 语法检查。`test_catkin_node_imports` 中的实际 ROS 消息序列化测试需要 Ubuntu 重新编译消息后执行，不计入这 147 项。

使用当前相机内参的 81 帧合成深度，往返重放 20 次，共 3240 次跟踪更新，保持单一动态 ID。一次本机测量中 C++ 检测 p50 约 41.9 ms、p95 约 49.3 ms；不包含 ROS 传输、地图融合和优化，也不是 Ubuntu 在线性能保证。

ROS 消息生成、完整 catkin 链接、实际深度检测效果、静态残影/墙面保留和在线候选成功率，必须以本文件生成的 Ubuntu 回传材料为准。最终测试数量和结果见本机 `validation.json`；在线状态不得提前标记为通过。
