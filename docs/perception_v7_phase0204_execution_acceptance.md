# V7 阶段02—04：直接仿真执行与验收

更新：2026-12-10。阶段02、03、04源码修改及先前的本机离线检查已完成；Ubuntu Release 构建和本轮直接仿真实测仍需执行。`map_prepare_ms` P95 ≤15 ms 是目标，不是已取得的结果。

Codex 可通过内置 SSH 直接在 Ubuntu 终端执行以下命令和读取回传文件。两机同步目录中的源码修改会自动同步；不要在两机同时编辑同一文件。下文只使用项目相对路径，不假定 Ubuntu 的实际绝对路径。

## 一、本轮代码和验收范围

- 阶段02：C++ 维护并发布紧凑碰撞地图；Python 直接消费碰撞字节层，避免重复膨胀和多层地图转换。在线检查地图契约、有效快照、地图准备时间和地图年龄。
- 阶段03：复用 QP 几何约束、矩阵及工作区，优化种子调度和安全记录。在线统计求解调用、失败阶段、静态与动态验证次数及规划周期时间。
- 阶段04：地图与规划分进程，后台维护 EGO 参考，修复动态边缘归属及预测时刻。在线检查地图合并数、诊断丢弃数、普通候选数和已发布起点回退。

本轮使用 Gazebo 实时深度、位姿、里程计和动态障碍物运行**影子规划**。采集器把此专用 Gazebo 场景的重力设为零，并将无人机模型一次性放到 1.2 m，使其保持无地面碰撞的固定悬停位姿；这不是 PX4 飞行控制或真实悬停验收。不回放旧 bag，不录制新 bag，不保存原始图像、逐帧地图、完整轨迹或每周期大 JSON。新入口不启动控制桥，候选只用于验收，不会向无人机发送执行许可。

先前的地图逐体素等价、QP 输入一致性和离线检查结果见 `artifacts/perception_v7_phase0204/`；那是历史证据。本轮轻量报告不能重新证明全量逐体素等价，也不能单凭在线统计证明预测误差、风险框覆盖率或 PX4 闭环跟踪。需要这些结论时另立专项采集，不把本轮报告写成已经通过。

## 二、Ubuntu 构建

在 Codex 当前连接的 Ubuntu 工作空间终端执行，先用 `hostname`、`pwd` 确认主机及项目根目录。以下命令从项目根目录运行：

```bash
PX4_ROOT="$(rospack find px4)"
conda activate planenv
source src/dynamic_obstacle_sim/tools/visual_acceptance_env.bash
export PYTHONDONTWRITEBYTECODE=1
catkin_make -DCMAKE_BUILD_TYPE=Release -DPYTHON_EXECUTABLE="$planenv_python"
source devel/setup.bash
export ROS_PACKAGE_PATH="$PX4_ROOT:$PX4_ROOT/Tools/sitl_gazebo:$ROS_PACKAGE_PATH"
source "$PX4_ROOT/Tools/setup_gazebo.bash" "$PX4_ROOT" "$PX4_ROOT/build/px4_sitl_default"
rosmsg show plan_env/CollisionMap
```

构建输出直接留在终端；仅失败时从终端截取相关错误，不为成功构建复制一套日志或二进制。ROS/C++ 修改后必须在 Ubuntu 重新构建并重启节点。构建失败则停止，不启动仿真。

## 三、一次直接仿真验收

确保没有已运行的 ROS master、Gazebo 或同名节点；新运行器会在检测到现有 master 时拒绝启动，避免同时控制同一仿真。为本次运行选择一个**尚不存在**的结果目录，例如项目同步目录内的 `artifacts/v7_phase0204_live_01`。从项目根目录执行：

Gazebo 深度相机需要可访问的 X 显示。当前 Ubuntu 主机实测 `:1` 可用，认证文件在运行用户的 `XDG_RUNTIME_DIR/gdm/Xauthority`；换主机时先以实际桌面会话为准核对。

```bash
export DISPLAY=:1
export XAUTHORITY="$XDG_RUNTIME_DIR/gdm/Xauthority"
xdpyinfo >/dev/null
python3 src/dynamic_obstacle_sim/tools/run_phase0204_live.py \
  "artifacts/v7_phase0204_live_01" \
  --python "$planenv_python" --seconds 45
```

运行器启动 `perception_phase0204_live.launch`：Gazebo 房间场景、真实深度桥、动态横穿物体、优化地图节点和影子规划节点，PX4 以非交互模式启动。采集器固定 Gazebo 模型高度，在收到有效地图和里程计后向 `/ego_shadow/waypoints` 发布一个影子目标（默认世界坐标 x=2、y=0，z 取当前仿真里程计）；目标不会触发飞行控制。可在命令中添加 `--goal-x`、`--goal-y` 或 `--hover-z` 调整场景。若地图无效、无规划周期或未生成候选，报告如实保留原因，不能据此判定通过。

运行期间只保留内存中的计数与耗时样本。完成后结果目录最多有两个文件：`summary.json` 和最多 64 KiB 的 `launch_tail.log`。ROS 临时日志写入临时目录并在退出时清理；不产生 bag、源码副本、逐帧快照和多轮重复目录。运行器退出码非零时检查 `summary.json` 中的 `missing`、`errors` 及 `launch_tail.log`；修复原因后使用新的结果目录重跑一次即可。

## 四、判读与回传

直接在同步结果目录读取 `summary.json`，无需压缩、上传或复制。先确认 `status` 为 `MEASURED_REQUIRES_REVIEW`、`missing` 和 `errors` 为空，且 `goal_cycles`、`solve_details`、`valid_collision_snapshot` 均大于零。再按下面标准判断：

| 项目 | 本轮检查 |
| --- | --- |
| 阶段02 | `timing_ms.map_prepare_ms.p95` 争取 ≤15 ms；报告 P50/P95/P99/最大值、有效地图数、`selected_map_age_ms`、`map_arrival_age_ms`。`errors` 中不得有碰撞地图契约或尺寸错误。 |
| 阶段03 | `solver_calls`、`static_verified`、`dynamic_verified`、`failure_phase` 和 `phase_wall_ms` 有实际样本；结合 `cycle_status` 检查预算耗尽和验证长尾。无同条件基线时只报告本轮值，不声称“改善”。 |
| 阶段04 | `published_candidates` 和 `cycle_status` 证明普通轨迹是否生成；`published_start_regressions` 应为 0；同时报告 `diagnostic_dropped`、`map_updates_coalesced`、周期 P95、`deadline_miss` 和地图年龄。 |

若 `cycle_status` 中没有 `DYNAMIC_CANDIDATE`、`UNCHANGED_CANDIDATE` 或 `GOAL_HOLD`，本轮没有证明普通轨迹生成；查看 `rejection_reasons`、`source_reasons` 排查。启动时少量 `map_prepare_errors` 中的 `visual_scene_invalid` 可作为预热记录，不把它计为正式地图契约失败。若缺少动态避让见证、独立真值关联、近墙/遮挡场景证据，阶段04感知质量仍记为待验。单次 45 秒固定悬停仿真无法替代长时稳定性、轨迹执行和机载验收。

**回传只需保留本轮结果目录的两个文件。** Codex 从同步目录直接读取；若当前 SSH 工作空间本身位于 Ubuntu，也可直接读取该目录。无需旧 bag、六轮回放、source.zip、重复的参数快照、进程日志或 tar 包。

### 2026-12-10 本次 Ubuntu 实测

Release 构建成功；45 秒固定悬停仿真结果保存在 `artifacts/v7_phase0204_live_01/`，只有 `summary.json` 与 `launch_tail.log`，目录约占 80 KiB。报告状态为 `MEASURED_REQUIRES_REVIEW`，`missing`、`errors` 均为空。为节省磁盘，本次新生成的 `build/` 缓存已在验收后清理，保留运行所需的 `devel/`；下次修改 C++ 后需重新构建。

- 阶段02：217 次地图准备，P95 5.449 ms、最大 20.185 ms；216 张有效碰撞快照。15 ms P95 目标在本轮满足，但最大值仍需关注。
- 阶段03：350 个目标周期，1083 次 solver 调用，238 次静态和动态验证均通过；周期 P95 66.920 ms。`failure_phase` 中有 `seed_total` 66 次、`constraint_generation` 50 次，长尾仍需结合基线评估。
- 阶段04：9 个 `DYNAMIC_CANDIDATE`，216 个 `FALLBACK_REUSE`，13 个 `FALLBACK_BRAKE`；已发布起点回退、诊断丢弃均为 0。普通候选约占目标周期的 2.6%，没有同条件旧版基线，不能宣称生成率已改善。

本轮没有独立真值的预测误差、近墙/遮挡专门场景或 PX4 闭环飞行数据，这些结论仍待验。

## 五、回退

只停用紧凑地图和后台调度：停止本次节点，再以 `optimized_pipeline:=false` 重启旧入口。此开关不回退 QP 和感知改动。完整源码回退仍参考 `artifacts/perception_v7_phase0204/change_manifest.json`、`changes.patch` 和 `before/`；保留后续人工修改，不执行整仓库 reset。回退后在 Ubuntu 重新 Release 构建并重启。
