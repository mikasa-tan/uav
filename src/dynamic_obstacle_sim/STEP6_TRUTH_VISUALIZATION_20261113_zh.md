# Step6 本轮结果与源轨迹/候选轨迹可视化

## 最新 step6_truth_check_v2.json 的结论

这份文件已是一次完整检查结果，状态为 `DUAL_CHECK_PASSED_NO_AVOIDANCE_WITNESS`。此前读到的 `ros_shutdown` 中断文件已被本次结果替换。

- 共 26 条候选报告，收到 12 条实际 EGO 源样条，5 次 `SOURCE_READY`。
- 3 条候选同时通过静态和动态检查，均为 `UNCHANGED_CANDIDATE`；其预测净间隙分别约 0.963、0.850、0.842 m。
- 3 条成功候选的速度界不超过 0.395 m/s，加速度界不超过 0.599 m/s²，在当前 0.5 m/s、0.8 m/s² 限制内。
- 未出现原轨迹冲突、精修后消除冲突的案例，所以 `passed:false` 是如实保留未完成的避让验证。

仍需处理的两处问题：

1. 源轨迹处理过程中 9 次遇到 `map_preprocessing`。代码每次接收新地图都先清空当前地图，并释放锁做预处理，其他回调会读到这个中间状态。本补丁让预处理与完整地图替换在同一把锁内完成；提交时重新检查地图年龄。无效地图、重置和过期数据仍会被拒绝。
2. 15 次找不到至少 0.5 m 的可见自由绕行子目标。这些记录的起点包围体都是 1331 个自由体素、0 个未知、0 个占据；前方约 0.5–1 m 的机体检查范围内开始出现占据，目标处也有占据。有限搜索未找到可用子目标，不代表整个场景不存在路径。当前 JSON 没有完整地图，不能确认占据来自移动障碍残留还是实际通道限制，因此本补丁不清空这些体素。

两条 `truth_input_invalidated_during_solve` 也可能受到原来地图暂时为空的影响，因为该判定包含地图状态；仅凭此理由不能认定真值插件自身失效。完整检查结束时真值输入和静态先验均为 ready。

## 可视化内容

复用现有候选节点，不增加规划器或控制节点：

| 显示 | 含义 |
| --- | --- |
| 橙色粗线 | 与该候选匹配的完整 EGO 源曲线，已按当前动力学上限调整时间 |
| 青色细线 | 从该源曲线窗口生成且在发布前通过静态/动态检查的候选 |
| Historical shadow pair 标签 | 最近一次通过检查的历史影子结果、时间与状态 |
| Depth occupancy | 当前深度地图占据，用于观察前方阻挡 |

`UNCHANGED_CANDIDATE` 的青色线会沿橙色线的一段重合，粗细差让两者都能看见；这表示该窗口无需修改，不能当作绕行成功。完整源曲线可能比候选更长，动态检查只覆盖候选窗口。

新增话题为 `/ego_shadow/dynamic_candidate_refiner/last_verified_markers`。只保留最近一对成功结果；后续拒绝不会把它清空。它明确标为历史记录，不能用于判断当前是否可以飞行。原实时比较话题仍保留，可在 RViz 勾选 `Live comparison window` 查看；实时被拒绝时可能只显示源段或清空。

当前 JSON 不含样条控制点或轨迹采样，无法还原这次已经结束的3条曲线。可视化读取下一次在线运行产生的真实源样条和候选，没有根据起终点伪造曲线。

## 更新并启动

适用前提：已安装上一轮 `step6_truth_channel_fix_20261113.zip`。将本次 `step6_truth_visualization_20261113.zip` 放到 Ubuntu `~/Downloads`。

先用原有面板落地，再 Ctrl+C 停止当前 `step6_truth.launch`。本次只有 Python 和 RViz 配置修改，使用现有 devel 工作空间即可，无需重新编译。

```bash
conda activate planenv
cd ~/ego-planner
tar -czf "$HOME/step6_before_visualization_$(date +%Y%m%d_%H%M%S).tgz" src/dynamic_obstacle_sim
unzip -o ~/Downloads/step6_truth_visualization_20261113.zip -d ~/ego-planner
source devel/setup.bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
chmod +x src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py
roslaunch dynamic_obstacle_sim step6_truth.launch \
  python_exec:="$(python -c 'import sys; print(sys.executable)')"
```

入口会自动打开新的 RViz 配置，Fixed Frame 为 `sim_world`。继续用原有面板起飞并悬停约 1.2 m。

## 产生轨迹并查看

另开 planenv 终端，执行一次原检查流程：

```bash
conda activate planenv
cd ~/ego-planner
source devel/setup.bash
planenv_site="$(python -c 'import sysconfig; print(sysconfig.get_path("purelib"))')"
export PYTHONPATH="$planenv_site${PYTHONPATH:+:$PYTHONPATH}"
python src/dynamic_obstacle_sim/tools/check_step6_truth.py \
  --goal 2.0 0.0 --output "$HOME/step6_truth_check_v3.json"
```

只要本轮产生一条静态/动态双通过候选，RViz 就会保存显示这一对曲线。若所有请求均被拒绝，不会伪造或展示新“成功候选”。检查结束后曲线继续显示，无需暂停仿真或放宽检查阈值。

若关闭了 RViz，可单独重新打开，已发布的最近一对曲线会自动补发：

```bash
rviz -d "$(rospack find dynamic_obstacle_sim)/config/truth_shadow.rviz"
```

之后仅需回传新的 JSON。无需重新进行 world/map 标定，也不需要为了看轨迹额外录制大 bag。

## 验证范围

146 项本地自动测试通过，包括地图并发更新、预处理后过期拒绝、真实曲线采样显示及双检查通过后才保存可视化。Python 3.8 语法和 RViz 配置结构已检查。

本机不能运行 Ubuntu ROS/RViz，实际窗口效果与更新后在线结果尚待运行确认。当前仍为影子规划，候选没有接入 PX4 执行；本轮没有消除所有通道拒绝，也没有完成闭环动态避障。
