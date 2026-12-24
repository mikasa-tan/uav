# 几何检查失败：本次处理

**解释器更新：**用户一直使用现有 `planenv`。依赖修复及候选节点也统一使用该环境，见 [planenv 修复步骤](PLANENV_zh.md)。

你提供的 JSON 表明：机体位置差最大 3.45 cm、姿态差最大 0.242°，均满足旧检查阈值；方块正面深度 P95 为 1.65 cm。真正未通过的是侧面/顶面，分别只有 77.46% / 48.97% 的预期像素落在 8 cm 深度误差内，要求为 95%。顶面还有 6.8% 的预期像素缺少有效深度。这份汇总不足以确定具体的相机平移/旋转修正量。

旧脚本有两项需要修正：不必要地导入 SciPy，触发你当前 NumPy 1.17.4 与用户目录 SciPy 的兼容性警告；对 NaN 深度直接比较，引发 RuntimeWarning。现在已移除 SciPy 导入，改为只比较有限值，缺失深度仍计为失败。

另外，旧方块摆放使侧面和顶面接近掠射观察。脚本测量的是光轴深度差，不是点到表面的垂直距离：2.5 cm 的小幅高度偏差就可能产生超过 8 cm 的顶面深度差。新增的合成测试验证了这一机制，但它不是对你这份数据的拟合，不能据此宣布实际误差已经找准。

新版本将方块对角线朝向相机，让三个面都有较好的可见角度；仍要求每个面 95% 像素深度误差≤8 cm、至少20帧、三个面各至少100像素，机体阈值不变。还增加：

- 运行中的深度 CameraInfo 与规划器内参对照；不同则在生成方块前停止。
- Gazebo 实际深度相机 link 位姿作为独立对照，和桥接位姿各自计算深度残差。假设与你提供的 SDF 一致：depth sensor 在 camera_depth_frame 内没有额外 pose，并将 Gazebo 的 +X 观察轴转换到 ROS 光学 +Z。
- 相机相对机体的平移/旋转差，以及三个面有正负号的垂直残差，帮助区分外参、world/map 与掠射误差。
- 自动保存3帧抽样深度和相关位姿到 NPZ；下次若仍失败，不必先录制一个大 bag。

## 安装并重测一次

把 `step6_geometry_fix_20261110.zip` 放到 Ubuntu 的 `~/Downloads`。本更新只有 Python 工具/核心和说明，不改 C++、飞控、TF 数值或相机外参，**无需 catkin_make 或重启仿真**。

在上一轮检查已结束的终端中：

```bash
cd ~/ego-planner
tar -czf "$HOME/geometry_tool_backup_$(date +%Y%m%d_%H%M%S).tgz" \
  src/dynamic_obstacle_sim/tools/check_step6_geometry.py \
  src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/geometry_check.py
unzip -o ~/Downloads/step6_geometry_fix_20261110.zip -d ~/ego-planner
source /opt/ros/noetic/setup.bash
source ~/ego-planner/devel/setup.bash
python src/dynamic_obstacle_sim/tools/check_step6_geometry.py \
  --spawn-target --output "$HOME/step6_geometry_check_v2.json"
```

使用现有 `planenv` Python；这个几何检查工具只用 NumPy，不加载 SciPy。自由空间检查和候选优化仍需要 SciPy，按上述说明在 planenv 内修复。启动候选节点时将 `python_exec` 指向 planenv；已运行进程不会自动更换解释器。

保持本轮同一定位会话、Gazebo/PX4/MAVROS/state_camera_bridge/shadow 地图运行，飞机稳定悬停。若已经重启或重置定位，先按 Step6 文档生成当前会话的 TF 候选，再检查；不要载入旧 JSON 中的变换冒充当前标定。

预期报告包含 `version: 2`、`target_layout: diagonal_facing_camera`、`reference_depth`。方块会倾斜，这是主动改善观察角度；工具结束仍删除自己创建的方块。确认标志只在所有原有门槛和新增相机对照都通过后开启。

## 如何判断下一步

| 结果 | 下一步 |
|---|---|
| `passed: true` | 当前会话影子几何检查通过，继续运行自由空间检查；不表示闭环动态避障已完成 |
| `reference_depth.passed: false` | Gazebo 相机对照也失败，先检查图像内参/传感器坐标假设、遮挡与同步；不能先修改 world/map 来补偿 |
| `reference_depth.passed: true`，总 `passed: false` | 看机体误差和外参误差，定位桥接位姿与当前对齐的问题 |
| `Planner intrinsics differ...` | 将完整报错回传，先统一 CameraInfo 与规划器内参；不要直接扩大门槛 |

请回传 `~/step6_geometry_check_v2.json` 和同目录的 `step6_geometry_check_v2.npz`。若通过，再执行原文档中的 `check_step6_free_space.py --goal 2.0 0.0 1.2`。本次没有证据要求你重做 IMU 标定。

说明：新版本的面编号0/1/2对应倾斜方块的局部坐标面，不再固定等于世界中的正面/侧面/顶面。

来源：[Gazebo 相机 +X 与 ROS 光学 +Z 约定](https://gazebosim.org/api/sdformat/15/classsdf_1_1SDF__VERSION__NAMESPACE_1_1Camera.html)、[SciPy/NumPy 兼容性表](https://cache-docs.scipy.org/doc/scipy/dev/toolchain.html)。
