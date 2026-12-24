# world/map 场景叠加验证（2026-10-28）

**2026-10-29 更新：**以下是旧会话的复现记录。用户此后已重启 Gazebo/PX4，
新采样偏航约 −5.99°、相对倾斜最大约 4.19°，旧候选不可继续用于当前会话验收。
新的处理步骤见 [确认结果与下一步](../../artifacts/collision_monitor_acceptance_20261029/确认结果与下一步.md)。
此时不要直接重跑下面使用旧候选的 launch。

本步骤使用 frame_alignment_njtg_r0n.json 的本次候选关系，只用于停放状态下的
场景检查。它尚未成为经过验证的飞行标定，不自动加入 static_avoidance.launch。

当前回传进度：已完成 47.283 s 对齐 bag 分析。946 对 world/map 观测逐项转换
正确，时间戳保留、记录区间内无缺号；静止盒体正面所选区域的体素法向距离
最大约 7.33 cm，支持通过本轮几何粗检。该值不是完整三维误差界或安全裕量。
定位与固定候选仍存在残差：高度平均约 +6.66 cm、偏航平均约 −1°。
占据点云 header.stamp 全为零，且含历史占据，本次只能做静止几何核对。
无需重复安装、采样或录制同类静止 bag；历史缓存与 CV 预测现已实现并完成离线回放，
随后已完成一次真实 ROS 输出核对，见 [STEP3_CV_zh.md](STEP3_CV_zh.md)；
下一模块是预测与 EGO 轨迹的只读动态碰撞监测。
完整报告位于仓库 artifacts/alignment_bag_20261028/验收报告.md。
以下操作保留为复现步骤，不代表需要重新执行。

## 1 本次候选值与用途

- 平移 xyz：`[0.0199005888, 0.0290945255, -0.1207454592]` m。
- 偏航：`-0.8280667798` 度；发布的是对应的单位四元数，不把角度当弧度使用。
- 关系：`p_map = R_map_world * p_world + t_map_world`。
- TF 中 map 是父帧、world 是子帧；这表示 world 原点及轴在 map 中的位姿。
- 采样覆盖 ROS 时间约 3804.63–3812.59 s；最大位置偏离均值约 3.33 cm，
  偏航标准差约 0.0188 度。相对倾斜最大约 1.90 度，本轮保留重力对齐的 yaw-only
  假设，通过实际深度场景检查其影响，不把估计姿态的全部倾斜直接写进固定变换。

若此后已重启 Gazebo/PX4、重置定位或改变出生位姿，先回传新的采集报告；不要
直接使用这个候选文件。也不要同时启动另一份 world/map TF 发布器。

新增静止盒体 `alignment_check_box`，中心 world `(2,0,0.8)` m，尺寸
`(0.6,0.6,1.6)` m。它位于此前停放朝向的前方，便于前视 D435i 观察。
其无噪声中心转换到 map 后约为 `(2.019692,0.000191,0.679255)` m。
这不是起飞或控制目标。观测仍保留原有噪声，观测中心会在附近波动。

## 2 安装本轮增量包

无人机保持落地上锁。停止旧动态障碍生成器，以及之前单独启动的
obstacle_frame_bridge 节点；保留当前 Gazebo、PX4、MAVROS 和静态建图流程。
将 dynamic_obstacle_alignment_check_20261028.zip 放到 Ubuntu 的 ~/Downloads：

```bash
cd ~/ego-planner
tar -czf "$HOME/dynamic_obstacle_sim_before_alignment_$(date +%Y%m%d_%H%M%S).tar.gz" -C src dynamic_obstacle_sim
unzip -o ~/Downloads/dynamic_obstacle_alignment_check_20261028.zip -d .
source /opt/ros/noetic/setup.bash
chmod +x src/dynamic_obstacle_sim/scripts/obstacle_alignment_markers.py
python3 -m unittest discover -s src/dynamic_obstacle_sim/tests -v
catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
```

预期离线测试为 24 项通过。每条命令成功后再继续；编译失败时保留首个错误。
该包只更新 dynamic_obstacle_sim，没有改动相机外参、静态规划参数或控制节点。

## 3 打开验证场景

```bash
roslaunch dynamic_obstacle_sim alignment_check.launch
```

该入口启动固定测试盒、候选 TF、已有坐标转换适配器、线框显示和一个单独的 RViz。
它不会启动另一份 Gazebo、飞控或控制桥，不发送飞行目标。测试盒始终保持静止。
确认日志出现 `Spawned Gazebo model alignment_check_box`。若它已存在，先回传日志，
不能只凭参考消息认定这个同名实体符合预期尺寸。

新 RViz 的 Fixed Frame 为 map：

- **黄色线框**：公式参考盒体，经 RViz 使用候选 TF 转到 map。
- **青色线框**：已由适配器转换到 map 的带噪观测盒体。
- **灰色点云**：现有 `/grid_map/occupancy`，即未膨胀的深度占据地图。
- 深度图窗口用于确认前方盒体确实在相机视野中。

主要比较黄色盒子的**可见表面**与灰色点云。点云通常只有朝向相机的一面，
不要求填满盒体或落在其中心。不要用 0.91 m 包围球边界或膨胀 0.5 m 后的
`occupancy_inflate` 来要求表面重合。青色框会因测量噪声抖动；黄色与青色接近
只能检查转换/显示的一致性，不能代替与独立深度场景的比较。

第一轮以地图 0.1 m 分辨率作为观察尺度，检查是否有持续明显的整体偏移，尤其
是高度差、左右镜像、坐标轴交换及错误旋转。该尺度不是避障安全裕量或误差保证。
单个停放位置的叠加是粗检，不能独立证明所有距离、姿态下的外参和定位误差均正确。

若没有灰色点云或深度图，不要据此修改 TF。先回传这两条的输出：

```bash
rostopic info /grid_map/occupancy
rostopic info /ego_bridge/depth
```

## 4 记录与回传

在另一个已 source 工作空间的终端录制约 20 秒：

```bash
rosbag record -o "$HOME/ego_alignment_check" /clock /tf /tf_static /mavros/local_position/pose /ego_bridge/camera_pose /grid_map/occupancy /dynamic_obstacles /dynamic_obstacles/ground_truth /dynamic_obstacles/map /gazebo/model_states
```

按 Ctrl+C 正常结束录制；输出文件路径显示在该终端。此次只记录位姿、占据点云
等数据，不录制体积更大的原始深度图。

保持验证入口运行时，再执行：

```bash
rosservice call /gazebo/get_model_state "{model_name: 'alignment_check_box', relative_entity_name: 'world'}"
rostopic echo -n 1 /dynamic_obstacles/map
```

实际模型应在 `(2,0,0.8)` 附近且静止；转换后的消息 frame_id 应为 map，中心
在上述候选 map 中心附近，时间戳保留原观测时间戳。

回传：RViz 中盒面和点云叠加的截图、上述两条命令输出、生成的
ego_alignment_check_*.bag。根据记录检查对齐是否持续成立，不反复凭单帧调整均值。
本轮通过后再接历史观测缓存和 CV 预测。

## 5 结束本次诊断

先正常结束录制，再用 Ctrl+C 退出验证 launch。诊断盒仍会留在 Gazebo；需要
恢复此前场景时，可仅删除本入口创建的盒体：

```bash
rosservice call /gazebo/delete_model "{model_name: 'alignment_check_box'}"
```

已有占据地图可能保留测试盒的历史体素，删除实体不保证它们立即消失。
退出 TF 发布器也不会立即清空其它已运行节点的静态 TF 缓存。后续更换候选时
需重启验证入口和对应 RViz；新定位会话需重新核对标定，并按原流程重建需要的地图。
