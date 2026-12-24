# V6 审查修复交付（V7）：执行与验收

日期：2026-12-08。对应 `perception_v6_return_review_20261204.md` 中确认的方案。

**文件生成顺序：** 第2节生成构建证据；第3/4节的 `capture` 结束后自动生成离线报告；第5节生成静态诊断目录；第7节还需要人工标注ROI、保存两张视图，再执行 `pack` 才会生成 `review_bundle.zip`。仅完成第2～5节时，缺少ROI、截图和总回传包不代表采集程序失败。具体补齐操作见第8节。

本次交付修改了运行代码、消息契约和检查工具。Windows 本地数值/节点模拟测试、桥接测试及无 ROS 的 C++ 组件检查已执行；Ubuntu 完整 catkin 构建、真实录包回放、100 ms 整机性能和 PX4 SITL 闭环尚待下文验收。**没有把这些待验收项目写成已经通过。** PX4 固件源码不在本工作区，本次不能修改或验证其内部控制器。

本地结果：动态包186项测试通过；桥接49项中47项通过、2项GUI测试因环境跳过；C++对象占据清理测试及47项轨迹调度检查通过；79个Python文件、27个launch、9个XML解析检查和两个验收脚本的Bash语法检查通过。日志及检查记录位于 `artifacts/perception_v7_20261208/`。这些检查覆盖固定观测锚点、等米数尺寸封顶、3秒退役、范围相关性、地图确认后的历史回收、旧预测缓存、提交复核、执行确认和验收工具坐标系。

## 1. 具体改动

| 环节 | 主要文件 | 本次行为 |
|---|---|---|
| 人工天花板 | `plan_env/src/grid_map.cpp`、`grid_map.h`、`planner.yaml`、`advanced_param.xml`、`mission_panel.py` | 删除人工高度占据注入及参数，真实深度占据仍保留；目标检查采用地图有效范围，不再使用虚拟天花板限高 |
| 地图耗时 | `grid_map.cpp`、`VoxelMap.msg` | 单调墙钟记录投影、射线/证据融合、端点融合子项、清理/膨胀、快照构造、显示发布；另记录快照发布入队耗时和采集年龄 |
| 失联补偿 | `visual_tracking.py`、`risk_lifecycle.py` | 保留最后一次真实观测状态，中心继续外推；x/y 每侧增加相同米数余量，完整边长最多原始尺寸3倍，z尺寸不变；到3秒退出活动风险 |
| 范围退役 | `visual_depth_tracker.py`、`visual_depth_shadow.launch` | 使用当前定位与有效局部地图的交集；扫掠框计入整个未来3秒、物体尺寸及无人机保护范围。向内运动或边缘仍可能相交时不提前删除。输入陈旧时不使用范围退役 |
| 消息链 | `DepthScene.msg`、`VoxelMap.msg`、`PredictedObstacle.msg`、`ObstaclePredictionArray.msg`、`prediction_ros.py`、`collision_monitor.py`、`static_free_space.py` | 分离版本升级为6、视觉预测格式升级为3；增加尺寸封顶和退役ID/时间/原因/序号；地图与预测都识别合法退役，不能只删预测对象 |
| 历史清理 | `object_occupancy.h`、`grid_map.cpp` | 退役不恢复旧占据；近期退役/解除记录保留10秒供延迟地图匹配，地图确认其退出后再回收无贡献历史。场景增加当前全部 `live_track_ids`，采样像素的正ID必须属于该列表，旧身份不能通过延迟像素复活 |
| 预测缓存 | `collision_monitor.py`、`dynamic_candidate_refiner.py` | 旧预测到达直接忽略；接受新预测后移除落后的暂存预测；同身份矛盾内容仍拒绝；记录接收、暂存、丢弃、接受和求解锁定事件 |
| 提交复核 | `prediction_geometry.py`、`dynamic_candidate_refiner.py` | 保留净空快速判据；变化超过快速阈值时，预算允许就对最新预测做完整连续复核。无法解释的对象丢失、过期、会话变化及真实冲突仍拒绝 |
| 规划性能 | `candidate_refiner.py`、`static_free_space.py` | 缓存固定QP结构及约束矩阵；每轮预计算障碍区间几何，向量化装配；用候选控制点可达包围范围剔除不相关区间；走廊、区间及种子循环检查剩余预算 |
| 静态参考受阻 | `candidate_refiner.py`、`dynamic_candidate_refiner.py`、`diagnose_static_reference.py` | 静态种子失败时提前退出QP，保存首个冲突详情并请求EGO从当前状态重算；不反复优化同一条已知穿障参考。保留用户最终目标和滚动末端策略 |
| 计时/调度 | `wall_timer.py`、`analyze_rolling_planner.py` | 单工作线程每100ms墙钟释放一次，错过时跳过旧释放点，不累计追赶；计算时间、实际周期、释放延迟分别记录。仿真暂停时不重复规划。生命周期仍使用传感器/ROS时间 |
| 执行交接 | `traj_server.cpp`、`trajectory_schedule.h`、`dynamic_candidate_refiner.py` | 执行器持续回传活动ID、许可截止、时间与服务会话；只有匹配已发布曲线且仍有效的执行确认可提供连续边界，未激活候选只作初值。执行器重启撤销旧授权 |
| 备用动作 | `dynamic_candidate_refiner.py` | 执行模式求解前优先在15ms预算内准备经检查的续段/制动；主求解和备用共享总预算，提交仍核对最新输入。无法得到合法备用时停止授权，不能保证任意场景必有备用动作 |
| 检查与回传 | `analyze_v7_pipeline.py`、`perception_acceptance.sh`、`package_perception_results.py` | 新增地图阶段统计、风险生命周期记录和V7协议报告；实际执行的交接脚本正文随回传包保存 |

### 1.1 尺寸和生命周期规则

记最后真实观测时间为 `t0`，状态为 `p0,v0`，未加入失联膨胀的尺寸为 `D=(Dx,Dy,Dz)`，当前失联时间为 `a=now-t0`：

```text
center(a,tau) = p0 + v0*(a+tau)
rho_max = min(Dx,Dy)
rho0 = min(rho_max, 2*max(最后真实观测的x/y位置标准差))
rho(a,tau) = rho0 + (rho_max-rho0)*min((a+tau)/3,1)
size(a,tau) = D + [2*rho,2*rho,0]
```

非正方形物体的长宽增加相同米数，较短边先达到3倍；不要求两边同时达到3倍。预测仍输出31个0.1秒时刻；连续几何检查额外包含精确封顶时刻，防止在两个采样时刻之间低估框。执行起点延迟补偿也使用封顶模型。z位置随最后速度外推，z尺寸不膨胀。

`a>=3s` 时，健康视觉流中的失联对象以 `expired_3s` 退出；全局相机/定位过期仍产生无效输入，不能靠超时变成空场景。范围退役记为 `out_of_local_range`。这两个原因与自由观测解除 `resolved_risk_ids` 分开。3秒与3倍是已确认的运行策略，不代表遮挡中的实体已经消失。

### 1.2 耗时口径

`fusion_ms` 包含投影、射线/融合和清理/膨胀。`endpoint_fusion_ms` 是 `ray_fusion_ms` 的子项，禁止重复相加。`inflation_ms` 包含进入膨胀前的局部清理；`snapshot_build_ms` 是消息构造时间；`/grid_map/processing_timing.publish_enqueue_ms` 是 ROS publish 调用耗时，不代表订阅者已经收到。端到端延迟仍通过采集和接收时间计算。

删除天花板之后先比较相同输入下这些指标，再判断还需优化哪个热点。未修改分辨率、机体保护尺寸、射线规则来换取表面上的耗时改善。

## 2. 同步与构建

本次同步包：仓库根目录 `perception_v7_update_20261208.zip`；包内 `v7_change_manifest.json` 给出路径和SHA-256。适用于当前V6工作区。先保存Ubuntu上尚未同步的个人修改，停止旧节点，再解压。消息已变更，旧二进制不能混用。

```bash
cd ~/ego-planner
unzip -l ~/Downloads/perception_v7_update_20261208.zip
unzip -o ~/Downloads/perception_v7_update_20261208.zip
conda activate planenv
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
export RUN_DIR="$HOME/perception_v7_acceptance/shadow_01"
mkdir -p "$RUN_DIR"
[ -e src/CMakeLists.txt ] || catkin_init_workspace src
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh build "$RUN_DIR"
source devel/setup.bash
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
```

通过条件：`catkin_build.log` 构建成功，`imports.log` 包含 `PERCEPTION_V7_MESSAGES: OK`，Python、桥接及C++检查成功。构建脚本还保存 `source_manifest.json`、`versions.json` 和 `runtime_tools/check_candidate_handover.py`。若构建失败，回传日志，不继续启动旧程序。

## 3. 影子链路验收

各终端均在 `~/ego-planner` 下激活 `planenv`、加载 `devel/setup.bash` 和 `visual_acceptance_env.bash`，并设置相同 `RUN_DIR`；无需每个终端重新构建。

终端A启动master：

```bash
roscore
```

终端B先开始采集，正式性能记录建议660秒；功能试跑可先240秒：

```bash
rosparam set /use_sim_time true
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh capture "$RUN_DIR" 660
```

终端C启动：

```bash
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$planenv_python" visual_input:=true loop:=true duration:=10.0 \
  gui:=true rviz:=true 2>&1 | tee "$RUN_DIR/launch.log"
```

按原面板流程起飞到约1.2m并稳定；终端D发送最终目标。该影子入口使用 `sim_world`：

```bash
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'sim_world'}, poses: [{pose: {position: {x: 3.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"
```

查看运行协议和阶段计时：

```bash
rostopic echo -n 1 /ego_shadow/predictions/separation_version
rostopic echo -n 1 /ego_shadow/predictions/prediction_version
rostopic echo -n 1 /ego_shadow/voxel_snapshot/fusion_ms
rostopic echo -n 1 /grid_map/processing_timing
```

前两项应分别为6和3。影子模式没有飞控执行许可是正常的；必须有源轨迹和正常候选才说明规划恢复。备用制动单独计数。RViz中的瞬时深度点云仍会显示当前动态物体，应检查的是静态、待判定和膨胀层是否留下旧轨迹。

至少分别录制：持续可见横穿、出入视野少于3秒、超过3秒、贴墙、双物体、暂停再动、相机停流。检查框的中心继续运动、水平等米数增大、z尺寸不变、退役后当前/未来框均被删除、墙面不被误清。每个场景使用新目录，记录实际操作和目标。

## 4. 用旧失败bag回放

使用独立master，旧bag只提供传感器/位姿/目标；不要同时回放旧地图、跟踪结果和候选。不同终端均设置：

```bash
export ROS_MASTER_URI=http://127.0.0.1:11322
```

各终端另设 `export RUN_DIR="$HOME/perception_v7_acceptance/v6_replay_01"` 并 `mkdir -p "$RUN_DIR"`，然后分别运行：

```bash
roscore -p 11322
```

```bash
roslaunch dynamic_obstacle_sim perception_replay.launch python_exec:="$planenv_python" \
  2>&1 | tee "$RUN_DIR/replay_launch.log"
```

```bash
export RUN_DIR="$HOME/perception_v7_acceptance/v6_replay_01"
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh capture "$RUN_DIR" 300
```

```bash
export OLD_BAGS="$HOME/perception_v6_return"
rosbag play --clock --rate 1.0 "$OLD_BAGS"/scene_*.bag \
  --topics /ego_truth/depth /ego_truth/camera_pose /ego_truth/odom /ego_truth/status /ego_shadow/waypoints
```

建图对照须保持地图尺寸、像素采样、发布负载相同，分别用旧代码和新代码的全新进程运行。比较融合P50/P95/P99、端到端年龄、过期比例，不能把Windows孤立函数时间当作Ubuntu整机结果。

## 5. 静态参考受阻的六步诊断

从 `solve_details` 的 `evaluation_time` 或 `source_report` 的 `check_time` 选择准确失败时刻。工具冻结该次使用的地图版本，依次对照两条曲线、首个体素、像素归属、后续射线和C++/Python查询。

```bash
g++ -std=c++14 -O2 src/dynamic_obstacle_sim/tools/static_grid_query_probe.cpp \
  -o "$RUN_DIR/static_grid_query_probe"
"$planenv_python" src/dynamic_obstacle_sim/tools/diagnose_static_reference.py \
  --directory "$RUN_DIR" --out "$RUN_DIR/static_diag_249850" \
  --evaluation-time 249.850 --history-seconds 3 --follow-seconds 3 \
  --cpp-probe "$RUN_DIR/static_grid_query_probe"
```

替换示例时刻；输出目录必须为空。第④步现在同时给出失败帧及前3秒内最近一次记录到的端点命中。没有命中记录时输出缺失证据，不能据此断言该体素没有真实来源。几何相交射线不能直接证明DDA实际写入miss；C++ probe查询的是已导出的膨胀掩码。若原始EGO生成地图版本没有记录，工具不会假装还原该版本。回传整个 `static_diag_*` 目录。

## 6. 执行交接与SITL

先用独立master测试执行器。三个终端均设置 `ROS_MASTER_URI=http://127.0.0.1:11321`，分别执行：

```bash
roscore -p 11321
```

```bash
roslaunch dynamic_obstacle_sim candidate_handover_test.launch require_execution_permit:=true \
  2>&1 | tee "$RUN_DIR/handover_launch.log"
```

```bash
"$planenv_python" src/dynamic_obstacle_sim/tools/check_candidate_handover.py \
  --permits --output "$RUN_DIR/candidate_handover_check.json" \
  2>&1 | tee "$RUN_DIR/handover_check.log"
```

要求 `passed=true` 且用例列表非空。新增周期状态回传解决一次性ready消息被后续状态覆盖的问题。无许可不激活、许可到期停止、C2跳变拒绝等原有检查仍必须通过。

通过后关闭影子/隔离会话。各终端 `unset ROS_MASTER_URI`，另开一个终端执行 `roscore`，恢复默认master，并用新目录启动SITL：

```bash
unset ROS_MASTER_URI
export RUN_DIR="$HOME/perception_v7_acceptance/sitl_01"
mkdir -p "$RUN_DIR"
# 一个终端运行采集，另一个终端运行launch：
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh capture "$RUN_DIR" 660
```

```bash
roslaunch dynamic_obstacle_sim dynamic_candidate_sitl_full.launch \
  python_exec:="$planenv_python" gui:=true rviz:=true \
  2>&1 | tee "$RUN_DIR/launch.log"
```

该入口依赖Ubuntu现有PX4；不要同时运行旧控制桥。读取固件和指令发布者信息：

```bash
"$planenv_python" src/dynamic_obstacle_sim/tools/collect_runtime_context.py --out "$RUN_DIR"
rostopic info /mavros/setpoint_raw/local | tee "$RUN_DIR/setpoint_publishers.txt"
```

指令发布者应仅有 `/ego_offboard_bridge`。随后在SITL中请求起飞目标，保持指令流至少2秒，再切换模式和解锁：

```bash
rosservice call /ego_offboard_bridge/takeoff "{}"
sleep 2
rosservice call /mavros/set_mode "{base_mode: 0, custom_mode: 'OFFBOARD'}"
rosservice call /mavros/cmd/arming "{value: true}"
```

稳定悬停后校准。该工具会创建并移除独立校准方块：

```bash
"$planenv_python" src/dynamic_obstacle_sim/tools/check_step6_geometry.py \
  --spawn-target --output "$RUN_DIR/geometry_check.json"
```

要求 `passed=true`；校准方块移除后其区域应被自由射线清除。再启用跟随并发送map系最终目标：

```bash
rosservice call /ego_offboard_bridge/follow "{data: true}"
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'map'}, poses: [{pose: {position: {x: 3.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"
```

跟随因故障退出时保留原因，稳定后再显式启用；不通过重启掩盖问题。回传固件来源、运行参数和ULog。参考链的逐轴1m/s、1m/s²不能代替PX4内部限幅与实际响应验证。本节为仿真验收，不是实机飞行流程。

## 7. 分析、验收门槛与回传

采集结束后脚本自动分析。在 `RUN_DIR/regions.json` 标注旧动态占据区域与真实墙面区域，下面坐标和时间仅示意，须按对应场景修改。时间相对本次第一张有效地图：

```json
{"regions":[
  {"name":"old_object_region","min":[1.9,-0.2,0.3],"max":[2.0,0.0,0.5],"expect":"free","from_s":20,"to_s":40,"max_occupied_fraction":0.01,"max_unknown_fraction":0.05},
  {"name":"wall_region","min":[3.0,-0.2,0.3],"max":[3.1,0.0,0.5],"expect":"occupied","from_s":20,"to_s":40,"min_occupied_fraction":0.9}
]}
```

保存 `static_map.png`：只显示静态/膨胀层，关闭瞬时深度点云；保存 `dynamic_boxes.png`：显示当前/未来包围盒和ID。补齐标注后重新分析：

```bash
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh analyze "$RUN_DIR"
"$planenv_python" src/dynamic_obstacle_sim/tools/analyze_rolling_planner.py \
  --directory "$RUN_DIR" --warmup 10 --expect-feasible
"$planenv_python" - "$RUN_DIR" <<'PY'
import json,sys
from pathlib import Path
root=Path(sys.argv[1])
for name in ('v7_report.json','rolling_report.json','replay_report.json'):
    d=json.loads((root/name).read_text())
    print(name, json.dumps(d.get('timing',d),ensure_ascii=False,indent=2))
PY
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh pack "$RUN_DIR"
```

仅对预先声明的可行基准使用 `--expect-feasible`。性能统计从首次收到目标之后、固定预热10秒开始；后续失败和停顿全部保留。要求正式窗口至少600秒，每个可行基准独立重复3次；周期P99为95～105ms、新计划提交P99≤90ms且最大≤100ms、验证短段覆盖≥99%，并有真实冲突优化成功。候选覆盖率现在按实际候选短段时间区间的并集计算，保留单独的成功周期比例；不能用周期数量比例掩盖时间空档。影子记录证明的是候选覆盖，SITL还须核对实际许可和位置指令。

| 回传材料 | 用途 |
|---|---|
| `review_bundle.zip`、全部 `scene_*.bag` | 包含完整话题、清单、哈希、参数和原始证据；bag独立上传 |
| 构建、Python、桥接、C++及导入日志 | 证明新消息及新代码确实在Ubuntu运行 |
| `v7_report.json`、`map_stage_timing.json`、`risk_lifecycle.json` | 核查地图热点、失联尺寸、退役和协议错误 |
| `rolling_report.json`、`cycle_timing.csv`、`submission_events.jsonl` | 核查求解、提交、缓存、预算和实际周期 |
| `regions.json`、`static_map.png`、`dynamic_boxes.png`、回放报告 | 标注旧动态区域与真实墙面；没有完整ROI不能宣称清理/墙面保护通过 |
| `candidate_handover_check.json`、启动/测试日志、`runtime_tools/check_candidate_handover.py` | 核实执行交接及实际运行脚本 |
| `static_diag_*`（出现静态受阻时） | 六步定位阻挡体素和检查差异 |
| `tracking_and_commands.csv`、`activation_events.csv`、`switch_continuity.csv` | 区分发布、执行器激活、许可覆盖与连续输出 |
| SITL固件资料、参数、ULog、场景/目标说明 | 验证实际控制响应、逐轴指标和最终到达 |

`v7_report` 的 `RECORDED_PROTOCOL_PASS` 只代表所录新协议数据通过检查；整条链仍必须同时通过ROI、性能、许可、连续执行和到达目标验收。打包脚本列出的缺失文件必须补齐或逐项解释用途不适用，不能只回传汇总截图。

多个场景使用独立目录时，将本轮相同代码构建产生的日志、`source_manifest.json`、`versions.json` 和 `runtime_tools/` 复制到各目录，或在回传说明中明确它们共用哪一份构建证据。不要用旧版本的构建日志填补清单。

## 8. 只完成第2～5节时，补齐回传材料

### 8.1 哪些文件自动生成，哪些需要操作

| 文件 | 生成方式 | 第2～5节后应如何理解 |
|---|---|---|
| `replay_report.json`、`review_frames.npz`、`frame_index.json` | `capture`结束后的离线分析，或单独执行`analyze` | 应已有；报告存在不代表ROI已验证 |
| `v7_report.json`、`map_stage_timing.json`、`risk_lifecycle.json` | V7离线分析 | 应已有，需进一步读取内容 |
| `rolling_report.json`和轨迹/周期CSV | 滚动规划离线分析 | 应已有；空CSV或只有表头不能证明执行成功 |
| `static_diag_*/diagnosis.json`等 | 第5节诊断命令 | 运行成功后生成 |
| `regions.json` | 人工指定真实场景的区域与时段 | 不会自动生成，不能填空数组冒充完成 |
| `static_map.png`、`dynamic_boxes.png` | 从本次运行或同一bag回放保存视图 | 不会自动截图 |
| `review_bundle.zip`、`return_manifest.json` | 第7节`pack`命令 | 不会在`capture`或第5节结束时自动生成 |
| `candidate_handover_check.json`、SITL固件/ULog | 第6节 | 未执行第6节时不作为第2～5节的异常缺项 |

### 8.2 先把现有材料打包，不必为了缺图重新飞行

本次补充仅修改打包脚本、其回归测试和本说明；不用重新catkin构建。更新包 `perception_v7_return_tools_20261208.zip` 可以覆盖到当前Ubuntu工作区。它补上静态诊断二进制 `cpp_mask.bin` 的打包，原脚本只按文本/图片等后缀筛选，会漏掉该文件。

```bash
cd ~/ego-planner
unzip -o ~/Downloads/perception_v7_return_tools_20261208.zip
conda activate planenv
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
export RUN_DIR="$HOME/perception_v7_acceptance/shadow_01"
cp return_tools_change_manifest.json "$RUN_DIR/"
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh pack "$RUN_DIR"
```

替换实际目录。保留原始`source_manifest.json`，不要改写它来冒充录制时已使用补丁；复制的补丁清单说明后来改动的是打包工具。即使ROI或截图缺失，脚本仍会生成`review_bundle.zip`和`return_manifest.json`，随后返回退出码2并列出缺项。这表示“材料不完整，保留包供排查”，不是压缩包生成失败。不会伪造ROI或填补截图。可以先回传这个包以及对应全部`scene_*.bag`开展问题核查；正式清理验收仍需补足ROI等证据。

```bash
"$planenv_python" - "$RUN_DIR" <<'PY'
import json,sys
from pathlib import Path
root=Path(sys.argv[1])
print('回传包存在：', (root/'review_bundle.zip').is_file())
manifest=json.loads((root/'return_manifest.json').read_text())
print('缺少的材料：', manifest['missing_review_files'])
print('尚未结束的bag：', manifest['unfinished_bags'])
p=root/'replay_report.json'
if p.exists():
    r=json.loads(p.read_text())
    print('清理验收状态：',r.get('cleanup_verdict'))
    print('已导出地图帧：',r.get('exported_frames'))
    print('成功匹配深度帧：',r.get('matched_frames'))
PY
```

如果`cleanup_verdict`为`NOT_MEASURED_NO_COMPLETE_ROI_ANNOTATIONS`，含义是缺少完整区域标注或没有覆盖标注时段，不是已经证明清理失败。若`runtime_tools/check_candidate_handover.py`缺失，应找回本次build保存的脚本；后来复制的脚本不能冒充当时实际执行的版本。

### 8.3 补ROI：先建立模板，再按真实场景填写

ROI指要专门核查的一小块三维区域。至少选两类：①障碍物曾占据、离开后又被相机看到的区域，期望恢复自由；②真实静止墙面区域，期望保持占据。尽量避开墙边缘和其他物体，以免把混合区域当成单一目标。区域边界使用`frame_index.json`记录的地图坐标系，时段相对其中第一帧的`stamp`。不要使用电脑时间。

下面只创建模板，不创建可被误当成已完成的`regions.json`，也不覆盖已有文件：

```bash
"$planenv_python" - "$RUN_DIR" <<'PY'
import json,sys
from pathlib import Path
root=Path(sys.argv[1]);p=root/'regions.template.json'
template={'regions':[
  dict(name='old_object_region',min=[None]*3,max=[None]*3,expect='free',
       from_s=None,to_s=None,max_occupied_fraction=.01,max_unknown_fraction=.05),
  dict(name='wall_region',min=[None]*3,max=[None]*3,expect='occupied',
       from_s=None,to_s=None,min_occupied_fraction=.9)]}
if not p.exists():p.write_text(json.dumps(template,indent=2),encoding='utf-8')
frames=json.loads((root/'frame_index.json').read_text())
if frames:
    print('坐标系：',frames[0]['frame'],'第一帧ROS时间：',frames[0]['stamp'])
    print('已导出帧的相对时间范围：',frames[0]['elapsed'],frames[-1]['elapsed'])
print('模板：',p)
print('按真实场景替换全部null，再另存为regions.json；不确定时先回传原始数据。')
PY
```

`min/max`分别为三轴坐标下界/上界，单位米；`from_s/to_s`是要检查的相对时间段，单位秒。在物体已经离开且有后续自由观测的时段检查旧动态区域；墙面在对应时段仍应存在。不能根据文件列表截图确定这些数值，也不能照抄第7节示意坐标。真实墙面很薄时按实际被测表面选ROI，避免把大量墙前自由空间算入“应占据”区域。

### 8.4 补两张图：可以重放已有bag，无需重跑规划

若本次RViz仍在运行，可直接保存视图。若已经关闭，可用独立master重放原bag中记录的地图和包围盒。不要启动感知、地图或规划节点重新计算这些显示话题。

三个终端都加载第8.2节环境，设置相同`RUN_DIR`，并执行：

```bash
export ROS_MASTER_URI=http://127.0.0.1:11323
```

终端A：

```bash
roscore -p 11323
```

终端B：

```bash
rosparam set /use_sim_time true
rosbag play --clock --pause "$RUN_DIR"/scene_*.bag --topics \
  /tf /tf_static /ego_shadow/static_occupancy /ego_shadow/pending_occupancy \
  /ego_shadow/occupancy /ego_shadow/occupancy_inflate \
  /ego_shadow/tracked_obstacle_boxes /ego_shadow/candidate_prediction_markers
```

终端C：

```bash
rosrun rviz rviz
```

RViz的Fixed Frame设为第8.3节打印的坐标系（本影子入口通常为`sim_world`）。用Add添加PointCloud2显示 `/ego_shadow/static_occupancy`；需要查看膨胀时再添加 `/ego_shadow/occupancy_inflate`。设置PointCloud2的Decay Time为0，避免显示器跨帧累积。

回到终端B按空格播放，再按空格暂停在要检查的时刻。隐藏原始瞬时深度点云和动态框，使用Ubuntu截图功能将RViz视图保存为 `$RUN_DIR/static_map.png`。这应是实际图像文件，不能把文本文件改成png后缀。

再用Add添加MarkerArray显示 `/ego_shadow/tracked_obstacle_boxes` 和 `/ego_shadow/candidate_prediction_markers`，选择有目标框的时刻，保存为 `$RUN_DIR/dynamic_boxes.png`。若话题没有数据或所有帧都没有框，应记录这个事实并回传bag，不能用其他运行的图替代。

两个视图最好选择同一时刻，并在`capture_notes.txt`记下对应ROS时间、Fixed Frame、显示话题以及运行场景/目标。截图证明显示内容；动态区域是否在多个时刻正确清理仍需ROI与bag分析。

### 8.5 重新分析，再更新回传包

```bash
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh analyze "$RUN_DIR"
bash src/dynamic_obstacle_sim/tools/perception_acceptance.sh pack "$RUN_DIR"
```

重新分析会更新离线报告；不会重新飞行，也不会改写bag。若此前已生成带`--expect-feasible`的正式性能报告，按第7节相同参数重新执行`analyze_rolling_planner.py`后再打包。

最终回传`review_bundle.zip`和对应全部`scene_*.bag`。更新后的包包含完整静态诊断文件及`cpp_mask.bin`，无需另传重复的静态诊断压缩包。第3节在线场景和第4节重放试验应使用各自目录；不要在`shadow_01`中覆盖参数和日志后混用另一轮bag。只凭两个launch日志同时存在不能确定已经混录，需要结合bag和参数检查。
