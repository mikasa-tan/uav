# Step6：复查本次保存的几何误差

这份补丁用已有 NPZ 离线区分平移、偏航和倾斜误差，不重新采样，不改动 TF、定位或对齐确认。继续使用 planenv。先验地图也依赖 world/map 对齐，当前检查失败时不能开启确认。

## 本次报告说明什么

- Gazebo 实际相机位姿重投影的三个面 P95 为 6.25、9.59、3.95 mm，全部通过；深度图与已知目标几何基本吻合。
- 相机相对机体的外参误差 P95 为 0.160 mm、0.00241°，没有证据支持调整 D435i 安装外参。
- MAVROS 位姿经当前 world/map 关系转换后，机体最大位置差 4.32 cm、总旋转差 1.80°；桥接投影仍未通过。两个机体指标虽在原单项门限内，不能代替逐面深度检查。
- 1.8° 在约 2 m 处对应约 6 cm 的横向偏移；目标投影移位可能选到背景或其他表面，放大轴向深度残差。面 P95 接近 1 m 不等于机体平移偏差 1 m。
- 仅凭总旋转差不能分辨偏航与倾斜，也不能完全排除采样时序影响。

## 安装和运行

将补丁放在 Ubuntu 的 `~/Downloads/step6_geometry_replay_20261111.zip`。在已激活 planenv 的终端执行：

```bash
cd ~/ego-planner
tar -czf "$HOME/step6_before_geometry_replay_$(date +%Y%m%d_%H%M%S).tgz" src/dynamic_obstacle_sim
unzip -o ~/Downloads/step6_geometry_replay_20261111.zip -d ~/ego-planner
source devel/setup.bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
python -c "import sys,numpy; print(sys.executable); print(numpy.__version__,numpy.__file__)"
python src/dynamic_obstacle_sim/tools/analyze_step6_geometry.py \
  --samples "$HOME/step6_prior_geometry.npz" \
  --report "$HOME/step6_prior_geometry.json"
```

无需编译或重启节点。输出为 `~/step6_prior_geometry_analysis.json`，回传该文件即可；无需重新起飞或重录 bag。检查器原来保存第 0、14、29 帧，因此回放只分析这 3 帧，不能覆盖原始 30 帧的结果。

此前报告确实使用 planenv，但加载到 NumPy 1.17.4。上述路径设置优先使用 planenv 内已安装的版本，同时保留 ROS 路径。若仍为 1.17.4，保留打印的版本与目录继续核对；不盲目重装。几何回放只需要 NumPy，不依赖 SciPy。新在线报告增加 `numpy_file`，便于定位包路径。

## 如何据此修正

工具对同一深度图做四组回放：桥接原位姿、仅换成 Gazebo 位置、仅换成 Gazebo 姿态、位置与姿态都用 Gazebo 参考。每帧同时给出世界坐标中的相机位置差和旋转差 RPY（弧度转换为度，旋转顺序 Rz Ry Rx）。

- 如果仅替换姿态即可消除失败，优先查看 RPY 分量；如果仅替换位置即可消除失败，优先检查当前平移与定位漂移。两者都需要或两种替换均可通过时，结合各分量共同判断。
- 若主要为当前会话稳定的平移或偏航差，重新采集当前会话对齐候选，更新唯一的 world/map 发布者，再用独立几何检查确认。不要使用旧会话结果。
- 若主要为横滚/俯仰差，纯偏航变换不能消除；先核对 MAVROS 与 Gazebo 机体姿态的一致性及时间配对。单姿态下得到的完整旋转补偿不一定能用于其他飞行姿态，不能直接当作固定 world/map 变换。
- 若需要快速推进已知环境中的规划验证，可另行设计全链路一致使用 Gazebo 真值定位的影子试验，但不能仅替换相机姿态、继续混用 MAVROS 轨迹，也不能据此宣称 PX4 闭环已经验证。

以上替换是定位误差来源的诊断，不会生成修正 TF 或自动批准对齐。原始样本和报告不修改，静态先验与候选的检查门限保持不变。

本地检查覆盖合成深度、平移/偏航/倾斜误差分解、无效深度和坏旋转拒绝；实际失败样本尚需在 Ubuntu 上回放或提供原 NPZ 后确认。
