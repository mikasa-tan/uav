# 实时查看源轨迹、候选和回合更新

## 截图中的三个现象

1. **画面不变**：截图勾选 `Historical verified pair`、未勾选实时显示。标题明确是 `Historical shadow pair | t=3842.057`。这是最近一次通过检查的结果，后续请求失败不会更新它。此前默认展示历史结果，不适合观察持续重规划；本版改为默认实时显示，历史结果默认关闭。
2. **看不到两条分开的曲线**：截图状态是 `UNCHANGED_CANDIDATE`。候选与源轨迹窗口重合。本版在青色候选上增加青色采样点，重合时仍能辨认；没有通过的候选则明确显示 `candidate=NONE`。
3. **轨迹短**：源轨迹指向自由空间内的局部子目标。上次 v3 报告里，47次请求的局部子目标离机体约1.046–1.139m，主要位于 `(0.45, 0.95, 1.25/1.35)`，原始目标仍在 `(2, 0, 悬停高度)`。候选还有约4秒的规划窗口和速度限制。截图本身不能给出当前精确长度；本版直接显示实际曲线的采样长度及时间跨度。

现有代码在真值影子模式下，输入有效时约每0.5秒请求一次新EGO源轨迹，回合切换会使旧源失效并重新请求。上次 v3 的47次请求全部取得新源，能证明那次运行进行了重算；本截图不能单独证明当前节点停止重规划。

当前无人机保持悬停，候选没有交给PX4执行。因此起点和局部子目标相近时，新轨迹的几何形状可能相近；源轨迹编号变化才是新规划的直接线索。不会因为障碍移动就强行生成形状不同的曲线。

## 本次修改

- 默认打开 `LIVE full source + candidate + status`，关闭历史轨迹显示。
- 橙色画本次完整源曲线，包括候选精修被拒绝时的源曲线。
- 青色画通过检查的候选，附青色采样点。每次更新清除上一帧，拒绝时不保留旧青线作为当前候选。
- 文字显示当前尝试的仿真时间、回合、源编号、候选编号、状态、原因、源/候选长度和时间跨度。
- 橙色小球标记源曲线终点，粉色球标记原始请求目标。原有较大的子目标球默认关闭，可自行打开。
- 保留D435i深度图、灰色占据点云和绿色膨胀点云；降低绿色点云透明度并拉近默认视角，减少遮挡。
- `check_step6_truth.py` 在原JSON内增加 `trajectory_samples` 和 `source_ready_by_episode`。曲线采样与候选报告按相同时间戳配对，附源/候选编号。拒绝帧的候选数组为空；默认检查无需额外录bag。

没有调整规划速度、机体包络、碰撞阈值或执行权限。短轨迹是否需要进一步延长，应依据实际自由通道处理，显示修改不会越过占据/未知体素强行拉长曲线。

## 更新并启动一次

本次改动了Python实时发布节点，需要重启该节点所在的启动流程；不需要重新编译。将 `step6_live_planning_view_20261113.zip` 放到 Ubuntu `~/Downloads`。先用原有面板落地，再停止当前 `step6_truth.launch`。

在planenv终端执行：

```bash
conda activate planenv
cd ~/ego-planner
tar -czf "$HOME/step6_before_live_view_$(date +%Y%m%d_%H%M%S).tgz" src/dynamic_obstacle_sim
unzip -o ~/Downloads/step6_live_planning_view_20261113.zip -d ~/ego-planner
source devel/setup.bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
chmod +x src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$(python -c 'import sys; print(sys.executable)')" \
  loop:=true duration:=8.0
```

本包不覆盖你的障碍配置和launch文件。上面的参数明确启用8秒一程的往返，匹配当前 `truth_crossing.yaml` 中的0.5m/s横穿速度。

继续用原面板起飞并悬停约1.2m。另开planenv终端，只运行一次：

```bash
conda activate planenv
cd ~/ego-planner
source devel/setup.bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
python src/dynamic_obstacle_sim/tools/check_step6_truth.py \
  --goal 3.0 0.0 --seconds 40 --output "$HOME/step6_live_planning_check.json"
```

它会重启一次障碍回合，发送影子目标，并记录40秒墙钟时间。实际跨过几次回合以JSON的 `episodes` 为准，仿真慢于实时会减少观察到的回合数。记录结束后，只要规划节点继续运行，它仍会继续请求源轨迹。

RViz会自动加载新版配置。若仍打开的是旧窗口，只关闭旧RViz，在已加载工作空间的终端重新打开：

```bash
rviz -d "$(rospack find dynamic_obstacle_sim)/config/truth_shadow.rviz"
```

## 在画面上如何判断

| 观察 | 含义 |
| --- | --- |
| `t` 与 `source` 编号不断更新 | 正在生成新的规划尝试；形状相同也可能是有效重算 |
| 回合编号变化，随后出现新源编号 | 本次可见的回合切换后恢复了源轨迹 |
| `UNCHANGED_CANDIDATE`、青点沿橙线重合 | 此窗口无需精修改形 |
| `DYNAMIC_CANDIDATE`、青线局部离开橙线 | 本次发布了通过检查的精修候选 |
| `REJECTED`、`candidate=NONE` | 看下一行原因；当前没有合格候选可显示 |
| 红色 `waiting_for_new_measured_start_source` 等 | 当前等待或输入被拒绝；不能把历史成功轨迹当作本次输出 |
| 时间与曲线都停止，深度图仍更新 | 需检查候选节点是否继续发布；新版文件会记录收到的帧数 |

`length~` 是对实际样条采样得到的近似弧长，单位米；不是屏幕长度或碰撞证明。橙色完整源曲线可以长于青色候选窗口。粉色原始目标与橙色局部终点分离时，可直接看出源轨迹尚未通向最终目标。

实时图形不锁存，约1.2秒仿真时间未更新会消失。历史显示仍可手动打开作回顾，并保留历史标签；观察实时变化时保持它关闭。

回传只需要 `step6_live_planning_check.json`。其中 `source_ready_by_episode` 用于核对各回合是否产生新源，`trajectory_samples` 保存实际画出的完整源与候选采样点，最多保留300帧。它们用于可视化与更新诊断，不替代完整预测和地图的碰撞重放。

本地148项测试通过，覆盖实时重合显示、拒绝后清除候选、同形状新编号/回合更新、曲线与报告按时间配对，以及原有规划检查。尚未在Ubuntu/RViz现场查看更新后的窗口；当前仍是悬停影子规划，尚未实现飞机执行候选后的移动重规划。
