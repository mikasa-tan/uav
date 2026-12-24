# Step6 恢复与完成顺序（2026-11-05）

本轮只输出私有候选，execution_authorized=false。代码更新包不包含飞行执行切换，也不关闭未知区域保护。

## 1 安装本轮修复

将 step6_recovery_update_20261105.zip 放到 Ubuntu ~/Downloads。
停止独立的 shadow、障碍生成器、obstacle_frame_bridge、手动 static_transform_publisher 这几个终端；保留当前完整 Gazebo/PX4/MAVROS/传感与控制系统。
不要停整个 static_avoidance.launch。此轮没有修改 ROS 消息或 C++，不用 catkin_make。

```bash
cd ~/ego-planner
tar -czf "$HOME/step6_before_20261105_$(date +%Y%m%d_%H%M%S).tar.gz" src/dynamic_obstacle_sim
unzip -o ~/Downloads/step6_recovery_update_20261105.zip -d .
source /opt/ros/noetic/setup.bash
source devel/setup.bash
.venv-dynamic-candidate/bin/python -m unittest discover -s src/dynamic_obstacle_sim/tests
```

## 2 一次启动完整的候选输入系统

新入口一起启动 TF、生成器、转换桥、真实 shadow EGO、CV 和候选模块。所有关键节点退出都会结束此入口；无需再单独开 TF 终端。它不启动第二份 Gazebo，也不发送飞控目标。

如果仍是这次 bag 对应的定位会话，使用从该 bag 得到的诊断候选：

```bash
roslaunch dynamic_obstacle_sim step6_session.launch \
  alignment_file:="$HOME/ego-planner/artifacts/input_geometry_20261105/alignment_candidate_from_bag.yaml" \
  python_exec:="$HOME/ego-planner/.venv-dynamic-candidate/bin/python"
```

若 Gazebo/PX4/定位已重置，先运行 `python3 src/dynamic_obstacle_sim/tools/frame_alignment_probe.py`。
新版会同时保存同名 `.json` 报告和 `.yaml` 诊断变换；将上面 alignment_file 换为它打印的 YAML 绝对路径即可，不用手抄四元数或再次等待转换命令。
每次定位会话都要选择对应文件；统一入口不会自动证明文件与当前会话匹配。alignment_confirmed 默认 false。

已有同名 Gazebo 障碍会留在场景内。生成器会复用该实体位置控制；若出现同名模型警告，核对其仍为原先 0.6×0.6×1.6 m 盒体，不把不同尺寸实体当作本场景。

## 3 先检查输入，失败时不要录制验收 bag

另一终端 source ROS/工作空间后执行：

```bash
cd ~/ego-planner
python3 src/dynamic_obstacle_sim/tools/check_step6_inputs.py
```

只有时钟推进、TF 存在、原始/map 观测、有效预测、地图和里程计连续 2 秒新鲜，才输出 PASS。
FAIL 会列出 missing_map_world_tf、missing_map、invalid_prediction:no_input 等具体原因。
PASS 仅证明输入条件，不证明场景几何、轨迹或飞行安全。

## 4 恢复稳定悬停，再准备真实路线的自由空间

本次 bag 全程落地、未解锁、AUTO.LAND，rosout 还保留一次录制前的 OFFBOARD 确认超时；无法由该 bag 确定飞控拒绝原因。
通过原面板“起飞并保存起点”建立约 1.2 m 稳定悬停，随后执行：

```bash
python3 src/dynamic_obstacle_sim/tools/check_step6_inputs.py --require-flight
```

若面板再次超时，保留 PX4 终端拒绝原因；在操作前用下列记录收集服务之外的状态，不能通过反复强制解锁处理：

```bash
rosbag record --duration=30 -o "$HOME/step6_takeoff_status" \
  /clock /mavros/state /mavros/extended_state /mavros/statustext/recv \
  /mavros/setpoint_raw/local /mavros/local_position/pose /ego_bridge/odom /rosout
```

悬停成功后，当前前视深度图必须覆盖准备经过的通道；仅有 map valid=True 不够。
用 RViz 查看 /ego_shadow/occupancy 和 /ego_shadow/unknown。起点机体后方、下方及相机近距离盲区需要通过已有受控扫描/预建图获得观测，不能标空未知体素。
当前代码只在原始种子已知自由区域内精修，不会主动探索未知区，也没有全局绕路搜索。
需要实际覆盖后重新检查候选；若不能提供覆盖，Step6 的“严格未知禁行”正向试验在该局部视野下就不具备条件。

## 5 一次收集几何与候选验收所需数据

将 Ubuntu 实际加载的 `~/ego-planner/src/proposal_a_gazebo_env/worlds/11_room_only.world` 一并复制回传。
当前 bag 的墙/货架位姿已与文件初始值不同；bag 能读出实际位姿，却不能确认 GUI 缩放或尺寸修改。
在当前会话的场景几何核对通过之前，保留 alignment_confirmed=false。核对通过后仅重启 step6_session 并显式追加 alignment_confirmed:=true；保持原飞控会话。
新入口重启也会重置 shadow 地图，需要重新确认真实自由域覆盖，不能复用已清空的扫描证据。

先订阅样条，再另开终端发布位于当前已观测自由通道内的私有目标（以下只示例，不保证其机体范围自由）：

```bash
rostopic echo -n 1 /ego_shadow/bspline
```

```bash
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'map'}, poses: [{pose: {position: {x: 2.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"
```

记录前运行输入检查；满足条件后录制 30 秒（在另一个终端发布目标，使 bag 捕获新样条）：

```bash
python3 src/dynamic_obstacle_sim/tools/check_step6_inputs.py --require-flight && \
rosbag record --duration=30 -o "$HOME/step6_complete_check" \
  /clock /tf /tf_static /gazebo/model_states \
  /mavros/state /mavros/local_position/pose /ego_bridge/odom /ego_bridge/camera_pose \
  /dynamic_obstacles /dynamic_obstacles/ground_truth /dynamic_obstacles/map \
  /ego_shadow/predictions /ego_shadow/voxel_snapshot /ego_shadow/occupancy \
  /ego_shadow/bspline /ego_shadow/dynamic_candidate_refiner/report \
  /ego_shadow/dynamic_candidate_refiner/trajectory /rosout
```

短行程默认会停在侧方，主要用于恢复输入。动态正向验收需在已核对的自由通道中设置横穿位置与时序，让原轨迹确有冲突、候选绕开；不要直接把 duration 延长让盒体横穿悬停机体。

## 完成判据

1. 当前会话对齐、观测、预测、地图有效；真实源轨迹与已知自由机体通道成立。
2. 静止/无冲突输入可产生 UNCHANGED_CANDIDATE 或其他通过候选；这只能验收基线，不算动态绕行。
3. 移动障碍与原路径冲突时，真实候选同时 dynamic_verified/static_verified=True；map_id 来自真实 EGO，不能是 artificial_fixture。
4. unknown、shelf、outside、stale 分支在 Ubuntu 正确拒绝，并以同一连续检查器复核 bag 内候选。
5. execution_authorized 仍为 false；轨迹执行切换、已验证前缀/后缀、回退/制动属于 Step6 之后的闭环阶段。
