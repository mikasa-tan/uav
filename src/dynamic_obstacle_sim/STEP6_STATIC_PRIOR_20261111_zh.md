# Step6：经运行时核对的有限静态先验

本轮按用户选择推进已知静态环境中的真实 EGO 动态候选验证。继续使用现有 planenv。输出仍为影子候选，execution_authorized=false。

2026-11-11 更新：根据 `step6_prior_geometry_analysis.json`，三个保存帧中只替换相机姿态即可通过，只替换位置仍不通过。平均旋转残差约为 roll=0.180°、pitch=0.850°、yaw=-1.530°。本次优先重新采集当前悬停状态下的偏航和平移候选，再独立检验剩余倾斜误差。不能把这三个角度取负直接作为 TF，也不能把旧 TF 的保存操作当成重新对齐。以下步骤替代本文件此前第1、2节的旧 TF 复用流程。

## 实现与证据来源

- 原 `/ego_shadow/voxel_snapshot` 深度图不变。新增 `/ego_shadow/prior_voxel_snapshot`，候选节点在 `use_static_prior:=true` 时订阅它。
- 使用 Gazebo Classic `gz model --info` 从服务器查询实际模型、link、collision 的位置、姿态和盒体尺寸，再与 ROS 的模型列表、静态标志、碰撞体数量、模型与 link 世界位姿核对。读取的是 collision，不是 visual，不依赖世界文件初始 pose。
- 当前仅支持刚性单 link、无关节/嵌套的盒状静态模型；其他形状或未跟踪运动实体直接拒绝。旋转盒体使用保守外包 AABB，可能比实际盒体更宽，不会把盒体内部作为自由空间。
- 默认先验区域固定在 Gazebo world：x=[-1,4]、y=[-2.5,2.5]、z=[0.15,2.3] m。仅完整落在该区域内、且不与静态碰撞体外包络相交的体素可由先验补成自由。新地图的区域外为未知；原深度地图仍完整保留。
- 深度占据或先验占据任一个成立就阻挡。额外几何余量 0.05 m；原机体半径0.40 m、静态裕量0.10 m继续由 FreeGrid 应用一次。不会把旧占据残影强制清空。
- 仅排除无人机 `iris` 和配置中明确指定的 `room_obstacle_0`。后者存在时必须有同名、新鲜的 map 障碍观测；后续 CV 有效性和动态连续碰撞检查仍由现有候选模块负责。
- 模型增删、静态模型移动、TF 改变、时钟回退、深度或 Gazebo 状态过期会阻止发布有效先验。每30秒重新查询完整碰撞几何，查询期间主动输出无效地图，可能短暂出现候选拒绝。
- 新 map_id 带 `|gazebo_static_prior:<hash>`，hash绑定几何、区域、TF和余量；变更后原源轨迹失效。几何对齐仍绑定原始深度地图会话，不能手动打开确认。
- 修正了先验查询把 Gazebo 世界名称固定为 `default` 的问题。本项目世界文件名称实际为 `proposal_a_room`；默认留空，按 Gazebo CLI 选择正在运行的第一个世界，并继续与 ROS 实体及位姿交叉核对。多世界环境必须在 `config/static_prior.yaml` 中明确填写目标世界名。

运行时几何查询方式依据：[Gazebo Classic CLI](https://github.com/gazebosim/gazebo-classic/blob/gazebo11/tools/gz.cc)、[Model 消息填充](https://github.com/gazebosim/gazebo-classic/blob/gazebo11/gazebo/physics/Model.cc)、[Collision 消息填充](https://github.com/gazebosim/gazebo-classic/blob/gazebo11/gazebo/physics/Collision.cc)。

## 1 安装补丁，只停止旧 Step6

在启动旧 `step6_session.launch` 的终端按 Ctrl+C。若此前另外开了独立障碍生成器、坐标桥或同一 map/world 的 TF 发布者，也只停止这些重复启动的终端。保留 Gazebo、PX4、MAVROS、state_camera_bridge 和原控制系统，保持已有约1.2 m稳定悬停。不要关闭整个 `static_avoidance.launch`。

将最新 `step6_prior_alignment_refresh_20261111.zip` 复制到 Ubuntu `~/Downloads`。在已激活 planenv 的终端执行：

```bash
cd ~/ego-planner
tar -czf "$HOME/step6_before_alignment_refresh_$(date +%Y%m%d_%H%M%S).tgz" \
  src/dynamic_obstacle_sim
unzip -o ~/Downloads/step6_prior_alignment_refresh_20261111.zip -d ~/ego-planner
chmod +x src/dynamic_obstacle_sim/scripts/static_prior_map.py
source devel/setup.bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
python -c "import sys,numpy; print(sys.executable); print(numpy.__version__,numpy.__file__)"
```

应看到 planenv 的解释器与 NumPy 1.24.4 路径。本次不更改依赖或 ROS 消息字段，也无需 C++ 重编译。

## 2 采集新对齐候选并立即启动

在上面同一终端执行整段。每次使用新文件名，采集失败时 `&&` 会阻止启动；成功后使用的 YAML 正是本次生成的文件，不会挑选旧文件。

```bash
alignment_out="$HOME/step6_prior_alignment_$(date +%Y%m%d_%H%M%S).json"
python src/dynamic_obstacle_sim/tools/frame_alignment_probe.py --output "$alignment_out" && \
roslaunch dynamic_obstacle_sim step6_session.launch \
  python_exec:="$(python -c 'import sys; print(sys.executable)')" \
  alignment_file:="${alignment_out%.json}.yaml" \
  use_static_prior:=true alignment_confirmed:=false \
  start_generator:=true scenario:=crossing duration:=8.0 loop:=true
```

新候选只估计偏航和平移，保持两个坐标系的重力方向一致。它不会补偿俯仰/横滚偏差，也不会直接允许候选通过。40对采样需约8秒，采样阶段不发布 TF 或飞行命令；后续 launch 才加载候选 TF。若采样不足或 `aircraft_moving` 拒绝过多，保持稳定悬停后重试，不放宽采样门限。

首次出现 `waiting_for_current_raw_map_geometry_confirmation` 是预期状态。影子建图已重启，map_id改变，需要为这个新会话做一次原有几何检查；无需重做 IMU。

## 3 确认几何，再检查有限通道

在另一个已加载 ROS 的 planenv 终端执行：

```bash
cd ~/ego-planner
source devel/setup.bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
python src/dynamic_obstacle_sim/tools/check_step6_geometry.py \
  --spawn-target --output "$HOME/step6_prior_geometry_refreshed.json"
```

必须出现 `passed: true`，检查器才会自动确认当前 map_id。这里使用新采样、新标定方块和原8 cm门限，独立检验重新对齐后的剩余误差。

若仍失败，停止在本节，保留新的 JSON/NPZ 与第2节生成的对齐 JSON/YAML。特别是偏航已接近零但倾斜仍使深度不通过时，继续改偏航没有作用；需要修复姿态估计一致性，或另行设计统一真值定位的影子链路。不要手动设 `alignment_confirmed=true`，不要把单姿态下的倾斜差塞进固定 TF。本次三帧回放不能保证新一轮30帧必然通过。

通过后，等待先验节点完成静态模型查询。临时标定方块删除会触发一次模型列表重查。先看连续状态，看到 `ready=true`、`reason=bounded_prior_ready` 后 Ctrl+C 停止查看，再执行通道检查：

```bash
rostopic echo /ego_shadow/static_prior/status
```

```bash
python src/dynamic_obstacle_sim/tools/check_step6_free_space.py \
  --map-topic /ego_shadow/prior_voxel_snapshot \
  --goal 2.0 0.0 1.2 --output "$HOME/step6_prior_free_space.json"
```

自由空间报告需为 `OBSERVED_CHANNEL_READY`，起点 `unknown=0`、`occupied=0`、`outside=false`。这个沿用的状态名在本模式下表示“由静态先验和深度联合确认的通道”，不是纯深度已观测通道；看 evidence_reason / map_id区分证据。`observed_subgoal` 可能短于最终目标，但必须有至少50 cm的连续自由段。

若仍有占据，不要自动清除：可能是标定方块残影、移动障碍深度占据或实际静态几何。若出现 `require_single_rigid_link` / `unsupported_collision_geometry`，回传完整状态和 `gz model -m 报错模型名 -i`；程序不会忽略那个模型。

若正好遇到每30秒的 `checking_live_static_geometry`，等状态恢复 ready 后重新运行通道检查即可。若查询超时，先执行只读命令 `timeout 8s gz model -m floor -i`，保留输出；新版本不会再固定请求名为 default 的世界。

## 4 录制并发一次影子目标

先在一个终端录制：

```bash
rosparam dump "$HOME/step6_prior_params.yaml" /ego_shadow
rosbag record --duration=50 -o "$HOME/step6_static_prior_check" \
  /clock /gazebo/model_states /ego_bridge/odom /ego_bridge/camera_pose \
  /mavros/state /mavros/local_position/pose \
  /dynamic_obstacles /dynamic_obstacles/ground_truth /dynamic_obstacles/map \
  /ego_shadow/predictions /ego_shadow/predictions/status /ego_shadow/predictions/valid \
  /ego_shadow/voxel_snapshot /ego_shadow/prior_voxel_snapshot /ego_shadow/static_prior/status \
  /ego_shadow/waypoints /ego_shadow/planner_waypoints /ego_shadow/bspline \
  /ego_shadow/dynamic_candidate_refiner/source_report \
  /ego_shadow/dynamic_candidate_refiner/source_trajectory \
  /ego_shadow/dynamic_candidate_refiner/report \
  /ego_shadow/dynamic_candidate_refiner/trajectory /tf /tf_static /rosout
```

在另一个终端只发送一次目标：

```bash
rostopic pub -1 /ego_shadow/waypoints nav_msgs/Path \
  "{header: {frame_id: 'map'}, poses: [{pose: {position: {x: 2.0, y: 0.0, z: 1.2}, orientation: {w: 1.0}}}]}"
rostopic echo /ego_shadow/dynamic_candidate_refiner/report
```

另一个终端可用 `rostopic echo /ego_shadow/dynamic_candidate_refiner/source_report` 查看源轨迹状态。验收顺序：

1. `SOURCE_READY`，源轨迹 `speed_bound<=0.5 m/s`、`acceleration_bound<=0.8 m/s²`，`static_verified=true`。EGO 按0.4 m/s、0.6 m/s²规划，随后对实际样条检查并在需要时延长时间。
2. 候选报告 `static_verified=true`、`dynamic_verified=true`，带 `|gazebo_static_prior:` 的 map_id，且 `execution_authorized=false`。
3. 录制期间至少跨过两次 episode 切换，每次随后有新的请求和 `SOURCE_READY`，轨迹编号与当前请求对应；不必每8秒手动发目标。切换瞬间或先验审计期间的短暂拒绝正常，持续无法恢复则不算通过。

基线无动态冲突时 UNCHANGED_CANDIDATE 也可以双检查通过；证明“避让精修确实生效”还需要 baseline_clearance<0 且新候选间隙下界>0 的 DYNAMIC_CANDIDATE。固定端点或通道不足造成拒绝仍可能发生，不能承诺每个回合都有解。

请回传新对齐 JSON/YAML、`step6_prior_geometry_refreshed.json`/`.npz`、`step6_static_prior_audit.json`、`step6_prior_free_space.json`、参数 YAML 和本轮 bag。首次启动报错时先回传状态，不必重复录包。

完成上述验收意味着：实际 EGO 源样条与静态先验、深度占据、CV 动态预测一起生成了双检查通过的影子候选。它还没有把候选送入飞控。闭环仍需要候选切换时的状态连续性、最新地图/预测复核、执行入口和拒绝后的保守响应，属于下一阶段。

## 边界与恢复

这是已知静态环境的影子验证，不是纯视觉未知环境结果，也没有接管飞控。测试期间不要编辑、缩放静态模型；位姿/模型列表变动会检查，尺寸或静态属性变更最迟由下一次30秒完整审计发现，审计间隙不是执行安全保证。Gazebo model_states 无采集时间戳，当前使用接收新鲜度。

若恢复纯深度模式，停止此 Step6 启动，改用 `use_static_prior:=false` 重启，再确认新地图几何。原始深度地图从未被先验写入，不需要“清除先验污染”。
