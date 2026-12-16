# Step 10.3 · B 执行连续性离线诊断

DEVELOPMENT。仅复用 D_alloc 失败记录 [20261216T021828Z-9f1b6d42a95e](../sitl/20261216T021828Z-9f1b6d42a95e/report.json)，未增加样本。历史 B FAIL、Step 8 严格 FAIL、第七项不满足、许可不适用、SSH NOT_RUN。无新仿真或授权。

## 版本与复现

hanning-QNLXS，master bb7b056400d93e25f15e766ab8e7d815fbd17bea。运行基线 bfda51284c8c 加当时工作区。[修改前核对](verify.log)确认原 18 项跟踪修改与 data_fingerprint/git_diff.patch 逐字节一致，运行源码、可执行文件清单及 23 项配置核对通过。配置清单 SHA-256 为 d01f19f7b815167b8df2290da163dd231744990cef6cb3c21f4b86b70f6d779c。未跟踪的 refiner 与时钟测试分别留有 refiner.before 和 clock.before，不能单靠 HEAD 重建。完整[本轮增量](changes.patch)包括未跟踪代码的修改，另存原 18 项 [base.patch](base.patch)。不改生成规则、控制参数或阈值。

在仓库根目录使用以下离线命令。原始 scene.bag、px4.ulg、参数、节点日志与报告见[索引](../step10_2_20261216/run_files.sha256)。synthetic_before.jsonl 是修改前运行 synthetic.py 的结果。

```bash
d=artifacts/step10_3_20261216
b=artifacts/sitl/20261216T021828Z-9f1b6d42a95e
source artifacts/step10_20261215/env.sh
python -B "$d/extract.py" "$b"
python -B "$d/stats.py"
python -B "$d/replay.py" "$b"
bash "$d/run_tests.sh"
/usr/bin/python3 -B tools/research_guard.py
sha256sum --quiet -c artifacts/step10_2_20261216/run_files.sha256
```

## 时钟与执行链

详见 [83–86 秒记录](timeline.jsonl)、[时序统计](stats.log)。/use_sim_time=true，MAVROS pose 与 velocity_local 在 state_camera_bridge.py 约 53–103 行近似同步，/ego_bridge/odom 继承 pose.header。90 条位姿、里程计与回调输入时间戳逐条相同，无重复和回跳，最大间隔 40.003 ms。窗口内 /clock 载荷最大间隔 1 ms，无回跳，不能排除节点时钟投递延迟或真实时间上的暂停。bag_ros 是录包端 ROS 接收时间，header 是消息标记，received_ros 是回调进锁前的 ROS 取样。start_mono/end_mono 来自 perf_counter，等待用 monotonic，各自取差。日志墙钟仅作索引，不与 ROS 时间相减。

dynamic_candidate_refiner.py 的 Node.odom_received 在订阅线程持 RLock 读取 ROS 时间，未来帧暂存，既不改戳也不消费。锁外没有阻塞等待。首帧入缓存启动单调计时，更新的未来帧继承首帧起点。rospy 接收 /clock 独立更新本节点时间。20 ms ROS 安全定时器 safety_tick、100 ms 墙钟源请求 request_source 或异步源验证 consume_trajectory_async 在锁内经 source_inputs 调 release_odometry。新未来帧到来时也可先释放已就绪旧帧。检查使用外层事务的 ROS 快照。历史路径中仍未来且单调耗时大于 20 ms、不超过 200 ms 会撤销，当前补齐更长等待仍未来的拒绝。20 ms 是轮询时判据，不能保证停钟后恰好 20 ms 调用。已到帧仍受原 200 ms 等待丢弃、ROS 新鲜度与回跳检查约束。没有跨域直接相减证据。地图重处理、异步制动与主要规划求解在接收锁外，输入检查及提交会持锁。没有等待条件变量或通知丢失路径。

| 观察 | 结论与可检验假设 |
|---|---|
| 84.214313947 帧，入口 ROS 84.214，回调计时 88867.701587375–88867.701607675，锁等 0.000537 ms。下一帧 84.246313947 在撤销后回调 | LIKELY 为挂起目标。四次回调入口时间早于目标，仅这一次紧邻撤销。入口时间早于锁内读取，不能直接确定 pending 内容 |
| 84.240 撤销事件在判断之后重新取时。若目标是该帧，判定快照必早于 84.214313947 | NOT_VERIFIED。可能是取样后抢占或节点时钟滞后。下次比较 snapshot_ros、live_ros、目标及三段单调计时，判断时钟是否在检查前追上。禁用新鲜实时读数替代事务快照 |
| 回调等锁峰值 16.14 ms 在 83.611，840 规划回调在该里程计进入前已结束 | NOT_VERIFIED。未见该帧等锁阻塞或 QP 直接导致超时。GIL、操作系统调度及具体检查调用者缺证 |
| 合成 replacement 情形首帧已可用，新帧仅等 12 ms 触发首帧累计 21 ms 门限 | VERIFIED 机制，历史未见连续未来帧替换。保留首帧预算，避免连续刷新掩盖故障 |
| 合成 long_stall 在 201 ms 仍未来时旧实现直接丢弃，保留两条许可 | VERIFIED 独立拒绝缺口。改为撤销两条并使备份失效。历史有撤销，排除此分支为当次直接触发 |
| 合成 snapshot_lag 外层 10.000、目标 10.010、实时 10.024 | VERIFIED 可产生较晚撤销时间戳。未复现历史并发调度 |

只在超时 revoke 事件附加固定字段 odom_wait，包含调用者、线程、原始和最新目标、替换次数、开始、目标更新、快照前及检查时单调时间、快照与实时 ROS、最近已接收可用帧。复用 callback_timing 的锁等待与线程计时。现场缺失时保持 NOT_VERIFIED。合成[修改前](synthetic_before.jsonl)和[修改后](synthetic_after.jsonl)可比较。

## 撤销与 ACK

151 的标称许可 [84.199999999,84.299999999)，152 的标称许可 [84.299999999,84.399999999)，各样条时长 3 s。84.200 激活 151，84.204 签发 152，84.207 排队，84.230 仍有双槽。84.240 revoke_candidates 清 issued、失效备份，84.241 bag 收到，84.243 cutoff 153，84.244 trajectory_schedule.h 的 cancelBefore 清双槽。84.248 桥 HOLD，84.249 状态到包，84.300 周期 841 缺 ACK，85.537 录得 AUTO.LAND。撤销前尚有标称时长，时钟证据失效后不能继续依赖原验证。

VERIFIED。active_curve 必须从 issued 匹配新鲜执行器状态，已撤销后不能为已提交槽续接。tick 的 executor_ack_missing_for_continuation 是续接条件不成立的通用原因。152 按 cutoff 和执行器清槽确认为已取消未激活。无独立 ACK 丢失证据。拒绝需明确拒绝事件，只有未激活记录不能确定原因。独立超时需未撤销、到期且缺确认，非法丢失还需完整收发证据。activation=true 仅核验非空已激活集合属于许可和原始激活集合，未要求取消后再激活。保留定义，permits 与 uninterrupted 仍失败。

## 备用制动

[局部周期](brakes.jsonl)与 launch.log、节点日志交叉核对。以下为近邻关联，异步日志没有唯一请求 ID。

| 告警 ROS s | 前序周期 | 后续首次记录预算错误 |
|---|---|---|
|69.638|694|695|
|74.128|739|740|
|75.950|757|758|
|77.667|774|775|
|80.636|804|805|
|81.832|816|817|
|83.339|831|832|

另有 72.865 s solved inaccurate。日志按 1 s 节流，七条不等于七次精确失败。candidate_fallback.BackupManager 首次运动同步准备，后续异步准备下槽。0.1 s 周期的外层期限 0.4 s，tracking_brake.py 预计算后再取三轴共享 20 ms 上限，每轴建立或更新后剩余 ≤1 ms 拒绝。无逐轴建模、求解耗时，无法分摊。准备失败可保留旧证书，take 必须重验槽、epoch、地图、预测、状态和完整安全约束。840 有 84.300 证书记录，至 841 求解计数 384→387，不能证明新证书可用。841 已因撤销失效，未见合法备用激活请求失败。正常周期普通提交足够，撤销后没有授权用旧证书替代。无证据支持调整预算或将七次告警视为主因，备用能力未通过。

## 回放及下一次验证

[独立回放](replay.json)只重读静态专项所需主题，通过内存替换提供新专项结果给原评估入口。stage_G_analyze.py 原有外层捕获保留。实体、77 图、153 曲线与模型真值窗口通过，越墙、停车、许可和连续性失败。模型 66.181–128.381 s 覆盖 PVA 69.108–84.228 s，最大间隔 29 ms，不能证明零丢帧或连续时间安全。旧三项失败与历史报告不变。

下次仅在另行批准后由主 Agent 预检同配置 T2。确认实际加载本轮源码，保留 performance_trace 和 submission_events，逐次对齐 odom_wait、callback_timing、/clock、位姿与里程计、撤销、双槽、ACK 和备用证书。比较快照前与检查单调差、目标替换及 live_ros 是否追上。若无异常现场，不据此宣称根因消除。仍要求实际越墙、到达、连续授权停车至少 2 s、无断链、完整静态与动态复验、归档与资源释放及 Step 8 逐项审查。未申请重飞。

## 独立结论

[原生审查](review.md) APPROVE，仅限 OFFLINE_PASS 及诊断性复验准备。见 [130 项回归](regression.log)、[2 项报告测试](report_tests.log)、[83 个执行调度检查](schedule.log)、[数据隔离检查](guard.json)和[机器结论](decision.json)。本轮按停止条件 B 收尾，历史主因 NOT_VERIFIED，闭环 B FAIL，新 SITL NOT_RUN。
