# 静止 IMU 偏差：分析结果和可恢复的模型对照

## 已经确认

2026-10-29 的 frame_imu_check bag 覆盖 101.834 秒。无人机始终未解锁，Gazebo 中的
位置跨度小于 0.2 微米；MAVROS 位姿约 30 Hz、两路 IMU 各约 50 Hz，时钟没有回退。

| 指标 | 结果 |
|---|---:|
| MAVROS 相对 Gazebo 的平均 roll / pitch / yaw | −2.876° / +2.305° / −5.070° |
| 相对倾斜平均值 / 最大值 | 3.688° / 3.880° |
| MAVROS 高度范围 | −0.1543 至 +0.1037 m，跨度 0.2579 m |
| 原始 IMU 加速度均值 | [−0.3757, −0.4948, 9.7843] m/s² |
| 按 Gazebo 姿态计算的静止比力 | 约 [0.02086, 0, 9.80998] m/s² |
| 比力残差的水平均值范数 | 0.6341 m/s² |
| 测得比力与 Gazebo 重力方向的平均夹角 | 3.717° |
| 测得比力与 MAVROS 姿态所预期方向的平均夹角 | 0.278° |

“加速度”话题中静止时接近 +g 的分量是比力，不是无人机正在向上加速。
这里按所提供 SDF 中 IMU 与 base_link 同轴、仓库 world 中重力 9.81 m/s² 分析。
bag 本身不包含 Gazebo 运行时物理参数；小的重力幅值差不会解释上述水平残差。

这支持：姿态估计与有水平偏差的惯性观测一致，问题出现在地图投影和碰撞监测之前。
尚不能只凭 MAVROS 输出区分 Gazebo 注入偏置、PX4 已保存标定偏置或其他估计链原因。
两路 IMU 的同时间戳加速度完全相同，不能当成两份独立证据；data_raw 没有有效姿态。
MAVROS 的实现会复用接收到的加速度观测，参见
[官方 IMU 插件](https://raw.githubusercontent.com/mavlink/mavros/1.13.0/mavros/src/plugins/imu.cpp)。
这份源码用于解释接口；尚未取得用户实际 MAVROS 构建版本。

bag 中仍有 `/alignment_candidate_tf` 发布旧 map/world 候选，偏航 −0.828°、
平移 [0.01990, 0.02909, −0.12075] m。它与当前会话不匹配。
不能将当前姿态差全部写入固定 TF：静止数据无法独立辨别航向估计误差与坐标轴差，
且位置/姿态残差在随时间变化。当前保持 alignment_confirmed=false。

当前 get_model_properties 的六个碰撞体与之前计算一致：
base_link_inertia_collision、rotor_0..3_collision、D435i collision。
由模型几何得到的 robot_radius=0.40 m 可用于本仿真；没有额外 GPS collision。
这个半径不是定位或预测误差裕量。

## 本次提供的模型对照

更新包新增两个模型文件和一个 model.config。原始 iris2、iris_fusion、D435i 文件均不覆盖。
其中仅把飞控使用的 libgazebo_imu_plugin.so 下四个参数置零：

| 参数 | 原值 | 对照值 |
|---|---:|---:|
| gyroscopeTurnOnBiasSigma | 0.0087 | 0 |
| gyroscopeRandomWalk | 3.8785e-05 | 0 |
| accelerometerTurnOnBiasSigma | 0.196 | 0 |
| accelerometerRandomWalk | 0.006 | 0 |

陀螺仪/加速度计白噪声密度仍为 0.00018665 / 0.00186；相关时间仍为 1000 / 300 秒。
机身、旋翼、相机、质量、控制接口、磁力计、GPS 和气压计配置保持原样。
保留相关时间为正，避免插件分母/断言问题。
这四项是对模型内偏置过程的诊断开关，依据
[PX4 Gazebo IMU 插件源码](https://raw.githubusercontent.com/PX4/PX4-SITL_gazebo-classic/main/src/gazebo_imu_plugin.cpp)。
用户实际插件二进制版本尚未核验，因此必须用下一次数据验证是否生效。

这是定位问题的对照模型，不是完成了真实传感器标定，也不是最终噪声实验设置。
重启 PX4 会重新初始化估计器，因此前后改善只能支持排查，不能单独作为偏置因果证明。
它也不承诺消除 GPS/气压计导致的位置变化或磁航向误差。

## Ubuntu 操作

首次安装使用 imu_bias_check_update_20261029_v2.zip。若已安装旧包，无需重新下载，
直接补做下面将对照模型复制到 PX4 模型目录的步骤即可。

1. 在无人机落地未解锁时，正常退出当前整套仿真及 alignment/CV 演示的 roslaunch。
   旧 alignment_candidate_tf、Gazebo、PX4 和 MAVROS 实例都应随所属 launch 停止。
   本次要重新载入 SDF，单独重启监测器不能改变 IMU 模型。不要只按 Gazebo Reset。
2. 首次安装时解压新增文件；已安装旧包可以跳过 unzip：

```bash
cd ~/ego-planner
unzip -n ~/Downloads/imu_bias_check_update_20261029_v2.zip -d .
source /opt/ros/noetic/setup.bash
source devel/setup.bash
```

将新对照模型放到当前 PX4 已使用的模型目录，与原 iris2 并列：

```bash
cp -a ~/ego-planner/src/dynamic_obstacle_sim/models/iris2_imu_bias_check \
  ~/PX4_Firmware/Tools/sitl_gazebo/models/
```

这会新增或更新 iris2_imu_bias_check 目录，其中包含 model.sdf 和 model.config，
不会覆盖原 iris2。用户回传的日志已确认该 PX4 models 目录被 Gazebo 搜索。
原入口依赖额外导出的 GAZEBO_MODEL_PATH，未确保服务器能看到新增模型，
导致机体未载入而相机部分仍生成；本步骤补齐实际模型目录中的文件。
这里只有 SDF 和文档，没有新增 ROS 消息或代码，不需要 catkin_make。

3. 用现有静态避障入口加载对照模型：

```bash
roslaunch ego_px4_static_bridge static_avoidance.launch \
  sdf:="$(rospack find dynamic_obstacle_sim)/models/iris_fusion_imu_bias_check.sdf"
```

此命令启动已有完整仿真流程；本次保持落地，不点击起飞或输入目标。
当前仓库入口不会自动解锁。不要启动旧的 alignment_check.launch 或 cv_prediction_demo.launch，
因为它们默认加载旧候选 TF。

启动后不应再出现 Unable to find uri[model://iris2_imu_bias_check] 或
Couldn't Find Parent Link[iris::base_link]。SpawnModel 的成功提示不能证明嵌套机体完整。
运行下面的只读查询确认 body_names 同时包含 iris::base_link、四个 rotor 和 D435i：

```bash
rosservice call /gazebo/get_model_properties "{model_name: 'iris'}"
```

若仍有上述错误，保留第一处错误，不录制不完整模型的数据。

4. 等仿真和 MAVROS 正常运行约 30 秒后，在另一个已 source 的终端录制 30 秒：

```bash
cd ~/ego-planner
source devel/setup.bash
rosbag record --duration=30 -o "$HOME/imu_bias_check" \
  /clock /gazebo/model_states \
  /mavros/local_position/pose /mavros/imu/data /mavros/imu/data_raw \
  /mavros/estimator_status /mavros/state \
  /ego_bridge/camera_pose /tf /tf_static /rosout
```

仿真时钟前进时，到达录制时长后自动结束；等待 bag 正常关闭。
回传启动时的错误（如果有），以及复制到 Windows 的新 bag 完整路径。
本次无需重复四种碰撞演示或再次运行 frame_alignment_probe。

## 如何判断及恢复

下一轮比较相对倾斜、水平比力均值残差、位置变化和消息时间。
若倾斜和比力残差明显降低，继续核对本会话的坐标和场景；若未降低，
优先检查实际模型是否加载以及 PX4 的加速度计/水平标定参数，不继续手调固定 TF。
即使倾斜降低，也不能据此声称高度漂移、航向误差或真实轨迹验收已解决。

恢复原模型：退出本次整套 launch，再按原命令启动，不传 sdf 覆盖参数即可。
原模型和 PX4 参数没有被本更新包修改；新增的对照模型目录不会自动替换 iris2。
任何一次重启后，都不能直接沿用此前固定候选进行真实轨迹验收。

本地已经核对 XML、四处参数差异、几何与接口不变、压缩包内容。
Windows 无法运行本 Ubuntu Gazebo/PX4，模型加载和效果尚待此次对照确认。
