# Step 10.2 · T2 静态闭环 FAIL

2026-12-16，hanning-QNLXS，DEVELOPMENT。仅此一次，授权已用完。见[六分项原报](../sitl/20261216T021828Z-9f1b6d42a95e/report.json)、[判定](acceptance.json)、[独立复核](review.md)、[全量运行索引](run_files.sha256)。下文原始路径相对 `artifacts/sitl/20261216T021828Z-9f1b6d42a95e/`。大型原件保存在 Ubuntu。

## 基线与命令

运行 HEAD 为 bfda51284c8c1b476043255a8145ef925a3778a5，含 18 项已有跟踪修改及未跟踪代码。data_fingerprint 下 git_diff.patch、source_sha256.txt、executable_sha256.txt 固定实际版本。已核对[前轮差异](../step10_20261215/pre_review.patch)反向应用检查、模块来源和空段拒绝。23 项配置一致，config_sha256.json 摘要 d01f19f7b815167b8df2290da163dd231744990cef6cb3c21f4b86b70f6d779c。沿用前轮 123 项回归记录。本轮无生产改动。

```bash
tools/sitl.py check
/usr/bin/python3 -B tools/research_guard.py
tools/sitl.py run --main-agent-sitl --scenario T2 --timeout 420 --detach
```

预检 pre.json、guard.json、pending.json 和本地 once.sh 记录锁空闲及无阻塞。T2 governed，visual_acceptance_room.world，种子 42，计划 60 s，实际总耗时 164.759 s。audit.json 记录真实组件、status/recover 同一任务。657 次锁观测未发现提前释放，终检及延迟复查无残留。SSH NOT_RUN。

## B 判据与失败顺序

- data_fingerprint/scenario.sdf、scenario.json、frame_alignment.yaml 与模型记录确认唯一静态 stage_G_static_wall，无旋转，碰撞箱 0.3 × 0.6 × 2 m。世界中心 (0.987977, −0.002540, 1.090240) 变换至 map (1,0,1)，横挡到 (2,0,1.2) 的直路。真值只供评价。
- data/integrity.json 记录 312 个快照事件，284 有效，28 无效。原 static_audit 在地图回放后因未越墙抛错，t2_wall、t2_permit_maps、t2_truth_window 原值全部保留 false。另用 replay.py 调用原 replay_maps，见 [逐许可版本](replay.json)。77 个版本逐一验证 map 身份、裁剪内部与占据拒绝，153 条提交均匹配并通过完整三次样条静态复验，半径 0.4 m 加余量 0.1 m，最大图龄 0.393 s ≤ 1 s。未发现空图、空段或错版获许可。紧凑图不能追溯每个原始体素。
- data/stage_G_analysis.json、data/scene.bag 和 lease_audit.json 显示 595 周期，普通提交 153，激活 152，备用 0。84.240 s 以 odometry_clock_wait_timeout 撤销，84.248 HOLD，84.300 周期 841 缺 ACK，85.537 AUTO.LAND。442 次拒绝含错过起点 1、缺 ACK 1、断链后 440。至采样自动降落授权覆盖 92.47%，尾缺 1.237 s。launch.log 记录 no RC and no offboard 失效保护、快速电池警告及 7 条 brake_solver_budget 告警，备用制动能力未验证。尚不能从 bag 接收时间确定节点内等待超 20 ms 的原因。
- 实际侧移至 y 约 −1.353 m，最大世界 x 1.0271 m，未越远面 1.137977 m。最近距目标 1.747 m，结束误差 1.798 m，授权停车 0 s，要求至少 2 s。753/753 PVA 输出精确匹配，无越权输出，实际输出位置误差峰值 0.02535 m，全跟踪统计峰值 0.02691 m。C² 衔接无缺项，逐轴控制点 v/a/j 峰值 0.16794、0.12571、0.17000，实测逐轴速度峰值 0.14307 m/s，指令加速度峰值 0.11611 m/s²，原 axis_limits 通过。
- [窗口](window.json)以实际 PVA header 69.108–84.228 s 为准，最大间隔 40 ms。无头模型与链节用 ROS 仿真时钟下的 bag 时间，模型 66.181–128.381 s，链节 66.181–128.375 s，窗口内最大间隔分别 29、19 ms。/clock 无倒退，最大间隔 13 ms。模型独立覆盖，不用 iris::iris::base_link 补窗。不能证明逐帧零丢失或物理采样与接收时刻完全同步。接触原始仿真时间 0.380–141.554 s，窗口内 15121 个连续毫秒时刻，七次回跳均在窗前。data/truth_geometry.json 中 15115 个模型样本最小净距 0.27938 m，iris 接触 0。仅为离散观察，不能推出连续安全或整段授权。

## 退出与数据边界

data_fingerprint/shutdown.json 及 launch.log、data/px4.ulg 证明着陆、解除武装、日志关闭。原件与归档 ULog 同为 8069250 字节，十流齐，零 dropout。bag 95139808 字节，回读完成。archive_checks.json、audit.json 记录哈希比对，参数恢复通过。result.json 确认先关日志再请求停机，gazebo_exit.json 记录单调时间 88925.290 请求、88925.381 SIGINT、88925.627 SIGSEGV，内核 PID 123761 佐证。严格失败，退出码 1。第七项不满足，拒绝许可。仅登记 D_alloc 失败诊断，不能用于签署 B。先离线复盘里程计、时钟、撤销和 ACK，核查制动预算，保留失败前已算出的专项诊断。无重飞，无 C。
