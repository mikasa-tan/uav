# 本项目使用现有 planenv

用户于 2026-11-10 明确：Ubuntu 一直使用 `planenv`。后续修复、检查和候选节点启动均使用该环境的解释器，不要求新建或切换到 `.venv-dynamic-candidate`。旧 Step5/Step6 文档中专用虚拟环境的安装和解释器路径由本说明替代。

已知日志：Python 3.8，NumPy 1.17.4；SciPy 从 `~/.local/lib/python3.8/site-packages` 加载并要求 NumPy >=1.19.5。版本冲突与包路径混用需要一起检查。固定 NumPy 1.24.4、SciPy 1.10.1、OSQP 1.0.4；它们提供 Python 3.8 的 Linux 二进制包。

## 在已激活 planenv 的 Ubuntu 终端修复

保留当前 ROS 环境。把下面整段执行一次；括号使失败时停止本段，不退出交互终端。先检查实际解释器，再限定安装到该环境。`--ignore-installed` 用于避免卸载共享的系统或用户目录包；不使用 sudo 或 --user。

```bash
(
  set -e
  python - <<'PY'
import sys
from pathlib import Path
print("Python:", sys.executable)
print("Prefix:", sys.prefix)
assert Path(sys.prefix).name == "planenv", "Current Python does not belong to planenv"
assert sys.version_info[:2] == (3, 8), "Expected the reported Python 3.8; stop before installing"
PY
  python -m pip freeze > "$HOME/planenv_before_fix_$(date +%Y%m%d_%H%M%S).txt"
  python -m pip install --no-user --ignore-installed --only-binary=:all: \
    --prefix "$(python -c 'import sys; print(sys.prefix)')" \
    "numpy==1.24.4" "scipy==1.10.1" "osqp==1.0.4"
)
```

安装成功后，在同一个终端执行以下两行。以后新开项目终端时，也在激活 planenv、source ROS/工作空间之后执行，以避免旧 PYTHONPATH 或用户目录中的包抢先加载。保留原 ROS 路径，不把所有用户目录包一并禁用。

```bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
```

## 验证实际加载的版本、目录和计算

```bash
python - <<'PY'
import sys
from pathlib import Path
import numpy as np
import scipy
import osqp
from scipy import sparse
from scipy.ndimage import minimum_filter
from scipy.interpolate import BSpline

root = Path(sys.prefix).resolve()
assert root.name == "planenv", str(root)
for module, version in [(np, "1.24.4"), (scipy, "1.10.1"), (osqp, "1.0.4")]:
    print(module.__name__, module.__version__, module.__file__)
    assert module.__version__ == version
    assert root in Path(module.__file__).resolve().parents, "Package loaded outside planenv"
assert minimum_filter(np.ones((3, 3, 3)), size=3).min() == 1
spline = BSpline([0, 0, 0, 0, 1, 1, 1, 1], [0., 1., 2., 3.], 3)
assert abs(spline(.5) - 1.5) < 1e-12
qp = osqp.OSQP()
qp.setup(P=sparse.csc_matrix([[1.]]), q=np.array([-1.]),
         A=sparse.csc_matrix([[1.]]), l=np.array([0.]), u=np.array([2.]),
         verbose=False)
result = qp.solve()
assert result.info.status == "solved", result.info.status
assert abs(result.x[0] - 1.) < 1e-3
import rospy
from plan_env.msg import VoxelMap
from dynamic_obstacle_sim.static_free_space import FreeGrid
print("PLANENV_OK: numerical dependencies, solver and ROS imports passed")
PY
python -m pip check
```

`PLANENV_OK` 验证本项目使用的计算与 ROS 导入。`pip check` 检查当前可见环境的依赖声明；若报其他包冲突，保留原文进一步处理，不凭这一轮数值测试声称整个 planenv 的所有应用均兼容。

## 继续原工作

```bash
cd ~/ego-planner
python src/dynamic_obstacle_sim/tools/check_step6_free_space.py --goal 2.0 0.0 1.2
```

启动候选 launch 时，原有 `python_exec` 参数统一写为 `python_exec:="$(python -c 'import sys; print(sys.executable)')"`；其他当前会话参数照旧。当前正在运行的进程不会随安装自动切换解释器；不为本次依赖修复重启 Gazebo、PX4 或建图。之后正常重启候选进程时再使用该参数。

版本依据：[NumPy 1.24.4](https://pypi.org/project/numpy/1.24.4/)、[SciPy 1.10.1](https://pypi.org/project/scipy/1.10.1/)、[OSQP 1.0.4](https://pypi.org/project/osqp/1.0.4/)。依赖修复不会改变地图中的未知体素。

## 2026-11-30：visual_depth_tracker 启动退出

已复现两个启动问题：

- 从节点脚本 `obstacle_cv_predictor` 导入函数时，Python 找到的是 catkin 在 `devel/lib` 生成的包装脚本，触发 `ImportError: cannot import name 'prediction_message'`。共享消息和标记函数现已移到 `dynamic_obstacle_sim.prediction_ros`，两个节点均通过包导入。现有 devel 工作空间无需重新编译即可使用此 Python 修复。
- 本机 planenv 的 `libffi.so.7` 实际链接到 `libffi.so.8.1.2`。初始化 `CvBridge` 时，系统 OpenCV 依赖的 `libp11-kit.so.0` 因缺少 `LIBFFI_BASE_7.0` 符号而退出。下面仅为本次启动预加载本机系统 libffi 7，不修改 Conda 库文件。

在本机已激活 planenv 的终端运行：

```bash
cd ~/ego-planner
source devel/setup.bash
export PYTHONPATH="/home/hanning/anaconda3/envs/planenv/lib/python3.8/site-packages${PYTHONPATH:+:$PYTHONPATH}"
LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libffi.so.7${LD_PRELOAD:+:$LD_PRELOAD}" \
  roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:=/home/hanning/anaconda3/envs/planenv/bin/python3
```

验证：16 项预测测试、11 项视觉跟踪测试、1 项 catkin 入口回归测试通过；独立 ROS master 下，使用上述依赖设置启动真实视觉节点，输入合成深度图和位姿后收到有效 DepthScene 与预测消息。未运行完整 Gazebo/PX4 联合仿真。

## 2026-11-30：visual_image_pose_contract 警告

在线读取 346 对图像和位姿时，尺寸为 640×480、编码为 16UC1、位姿坐标系为 sim_world，时间戳完全匹配，接收延迟为 3–21 ms。复现旧处理方式后，警告的具体原因是节点内部积压导致 `depth_age > 0.2 s`：聚类计算在同步订阅回调中执行，阻塞了消息接收；深度订阅还使用默认的 64 KiB 接收缓冲。

修复后，接收回调仅保存最新一对图像和位姿，独立线程执行视觉处理；深度接收缓冲为 8 MB，订阅队列仍为 1。过期、坐标系、编码和同步检查保留，失败警告与 status 会包含具体原因及实际数值。

使用当前仿真相机数据、将所有测试输出重映射到独立话题，先后各运行约 14 秒：旧方式在 374 次处理中出现 86 次输入检查失败；新方式在 249 次处理中出现 0 次输入检查失败，处理完成时最大图像年龄为 197 ms。这是短时对比结果，不保证过载时永不丢帧。3 项节点入口/输入检查/线程队列测试和 11 项视觉跟踪测试通过。

正在运行的 Python 节点不会自动加载修改；停止原 launch 后，使用上节同一启动命令重新启动，无需重新编译。采样还观察到 `dynamic_track_lost` 和 `visual_track_limit`，属于独立的跟踪生命周期问题，本次未修改其有效性判定。

## 2026-11-30：方盒点云停住、跟踪 ID 不断增加

后续检查确认：195 条 `/ego_shadow/occupancy` 消息内容完全一致，地图 revision 固定为 50，状态为 `visual_scene_invalid`；跟踪器积累了 32 个动态 ID。尺寸关联错误导致同一目标被拆成多个 ID，丢失的旧 ID 又使地图停止接收有效事务。

修复了两个原因：关联改为比较相邻观测的尺寸，而不是拿保守预测盒的历史尺寸匹配当前可见表面；已有合理候选但存在歧义时保留未标记像素，不再为同一观测反复创建新 ID。预测盒仍保留保守尺寸，真正丢失目标时仍输出无效预测。

实际相机数据回放保存在 `tests/data/visual_crossing_detections.json`：262 帧，修复前累计 41 个 ID，218 帧 `dynamic_track_lost`、2 帧 `visual_track_limit`；修复后只有一个持续动态 ID 和一个短暂杂点 ID，16 帧初始化、246 帧 ready，无上述失效。该数据不使用障碍物生成器真值。

RViz 新增橙色 `LIVE observed objects - orange depth points`，来自 `/visual_depth_tracker/observed_object_points`，只显示当前深度图中测到的前景表面点；其显示不代表预测或规划已验证。灰色层是静态规划地图，绿色盒子是未来三秒的预测范围。当前场景障碍物本身是 0.6×0.6×1.6 m 箱体，方盒外形正常。

完整重启 `step6_truth.launch` 才能同时清除跟踪器与地图的旧状态，不要只重启跟踪节点。无需重新编译。15 项视觉测试和 3 项节点测试通过；在线地图联合验证时原仿真已经停止，未取得新的在线地图推进验证结果。

## 2026-12-11：ROS Python 依赖装入 planenv

现象：以 planenv 解释器启动 `visual_depth_tracker.py`、`dynamic_candidate_refiner.py` 等节点时，`import rospy` 报 `ModuleNotFoundError: No module named 'rospkg'`；由于节点在 launch 中为 `required="true"`，进程退出直接触发整个 launch 关闭。

原因：planenv 是 Conda 解释器，默认 `sys.path` 不包含 Debian 的 `/usr/lib/python3/dist-packages`。`rospy → roslib → rospkg` 所需的 `rospkg`、以及 `cv_bridge` 间接使用的 `cv2` 只存在于该路径；`~/.bashrc` 在 Conda 激活时还会把该路径从 `PYTHONPATH` 中剔除，因此两者都不可见。

处理：在 planenv 内安装以下包，未改动数值栈（保持 NumPy 1.24.4、SciPy 1.10.1、OSQP 1.0.4），也不需要再把 `/usr/lib/python3/dist-packages` 加回 `PYTHONPATH`：

| 包 | 版本 | 说明 |
|---|---|---|
| rospkg | 1.6.3 | 修复 `rospy` 导入链 |
| catkin_pkg | 1.1.1 | rospkg 依赖（附带 distro、docutils） |
| PyYAML | 6.0.1 | rospkg 依赖；仓库内只用 `yaml.safe_load` |
| opencv-python | 4.8.1.78 | 提供 `cv2`，用 `--no-deps` 安装以免升级 NumPy |

验证：按原数值验证脚本得到 `PLANENV_OK`；两个节点的全部顶层依赖（`rospy`、`tf`、`cv_bridge`、`plan_env`、`onboard_detector`、`ego_planner`、`dynamic_obstacle_sim.*` 等）导入通过，输出 `NODE_IMPORTS_OK`；`CvBridge` 的 `16UC1`/`32SC1` 双向转换通过。

仍需 `LD_PRELOAD`：`cv_bridge` 的 C++ 扩展会加载系统 OpenCV，其 `libp11-kit` 要求 `libffi.so.7`，与 planenv 的 `libffi.so.8` 冲突。手动启动前执行：

```bash
export LD_PRELOAD="/usr/lib/x86_64-linux-gnu/libffi.so.7${LD_PRELOAD:+:$LD_PRELOAD}"
```

`tools/visual_acceptance_env.bash` 已包含同样的设置；手动 `roslaunch` 需自行导出。`python_exec` 继续指向 planenv 解释器，不再需要额外的 `PYTHONPATH` 调整。
