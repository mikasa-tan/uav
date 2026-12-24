# 阶段01回传验收：尚未通过

核查日期：2026-12-09。输入为 `D:/同步文件/v7_phase01` 及旁边的 `v7_phase01_return_20261209_174429.tar.gz`。按阶段01执行验收文档核查；未改生产代码，也未改原始回传数据。

## 结论与门槛

当前有两次可用的计时回放，阶段01整体尚未通过。不能因为零样本文件存在，或单次起点倒退计数为零，就认定全部完成。

|门槛|证据及判断|
|---|---|
|Ubuntu构建与单测|build_01 日志显示构建到100%、79项单测全部通过；运行源码版本追溯仍不完整|
|三次固定bag回归|replay_01、02有效；replay_03无bag，仅458字节 INCOMPLETE_TELEMETRY 文件，solves/cycles均0；未完成|
|取消、重启、时钟异常与执行交接|没有专项JSON、注入记录或专项bag；replay_01 executor_samples、switches均0；未验证|
|计时与失败路径|两轮原始bag可读，独立重算phase01指标与回传JSON完全一致；有锁/seed/phase/失败记录，部分复现输入缺失|
|trace开销三次A/B|未发现任何 replay_off_* 或其他trace-off记录，无节点CPU/RSS时序；无法验证额外P95/CPU开销≤1%|

SITL/ULog并非本轮影子回放必交项；600秒×3和实机100ms目标属于后续闭环门槛，不用它们单独否决阶段01。

## 文件核查

- replay_01：四个scene bag、参数/节点/连接/日志齐；先前缺失的 rolling_report.json、cycle_timing.csv、v7_report.json 已补齐。原始 capture.log 的 master 断连仍保留，但补跑分析日志及产物已存在。
- replay_02：四个scene bag、基础日志、phase01_metrics.json 已有；仍缺 rolling_report.json、cycle_timing.csv、v7_report.json 及对应分析日志。capture.log同样含 `Unable to communicate with master!`。
- replay_03：仅有零样本报告，不能计作第三次回放。`published_start_regressions=[]` 在此没有验收意义。
- 压缩包SHA256与旁边校验文件一致：`af93395d4f3e27fac66fb3c0ad80c04a094cd17124e2d19e6d43a7142bf448ab`。包内44个文件，仅含build_01、provenance、replay_01，是早期快照。未在包中发现缺失的trace-off或交接材料。
- 两轮参数均为 execution_enabled=false，且没有显式 performance_trace。实际phase/callback记录说明细分计时已工作，但缺少实际launch留档和显式开关对照。

## 原始数据复核

通过 rosbags 直接读取8个scene bag中的solve_details与submission_events，再调用仓库analyze_phase01.analyze重算，没有依赖报告内汇总数来替代原始核验。

|指标|replay_01|replay_02|
|---|---:|---:|
|solve_details记录数（不是实际QP调用数）|1908|1908|
|目标后cycle数，含预热|1586|1586|
|有phase的求解记录|1000|1006|
|solver_calls总数|991|1044|
|目标后周期release_sequence内部缺号|0|0|
|已报告missed releases|0|0|
|同session/epoch已发布起点倒退|0|0|
|release→return P95/ms|91.32|89.23|
|release→return P99/ms|102.78|105.45|
|release→return最大/ms|118.65|116.53|

有phase的记录全部可按session/epoch/release_sequence关联目标后cycle。这里没有证明所有ROS话题零丢包，也没有证明重启/时钟回退后的恢复正确。release→return由cycle_ms+queue_delay_ms计算，不等同release→commit。

replay_01正式10秒预热窗口报告有1485周期，cycle P95=90.21ms、P99=101.79ms，fresh_plan_ratio=47.68%，deadline_misses=71。rolling_report的NOT_PASSED还受至少599秒、expect-feasible等条件影响，不能直接当作阶段01最终判决。

v7_report状态NOT_VERIFIED：6条prediction_invalid:visual_input_stale在录包时间0.239–0.441秒，另有2条无效地图。它们早于32.422秒目标消息，属于需要解释的启动输入证据；不能写为协议全通过，也不能仅凭这些启动记录推断正式规划阶段发生安全违规。

## 长尾可确认的事实

两轮solve阶段墙钟P99为41.49/39.60ms，线程CPU P99为19.70/19.60ms；矩阵转换墙钟P99为27.16/25.60ms，线程CPU P99仅1.28/1.20ms。墙钟与线程CPU统计明显不同，指向等待/抢占等非本线程计算因素，但这些聚合分位数不是配对差值，不能据此确定是GIL、调度或哪一个锁。

地图回调墙钟P95为69.63/69.16ms，线程CPU P95为49.20/48.97ms。tick锁等待P99仅0.505/0.641ms，但最大14.77/14.25ms，存在少量锁尾部，不能将全部QP长尾归结为锁等待。

更关键的单周期证据：replay_01，session=8be59b999cbc4d5b906980e481e74203，epoch=0，release_sequence=1783，cycle=118.494ms、submit_ms=33.689ms、source维护=0.027ms、solve=16.148ms。约84.806ms发生在submit计时结束到cycle采样之间。源码dynamic_candidate_refiner.py在804行记录processing_ms，810行发布solve_details，813–814行生成/发布markers，818行采样cycle_ms。因此需要测量这个区间的序列化、发布、可视化及调度等待；现有证据不能把118ms解释为QP求解耗时，也不能把84.806ms全部归给某一个函数。

已生成每轮最慢20个“带QP phase的完整cycle”记录，按cycle_ms排序，附全部solve_details和cycle；不是按单次OSQP solve排序。最大非seed_total阶段在这20条中的分布：第一轮solve12、candidate_verify5、original_unit_residual2、baseline_verify1；第二轮solve11、candidate_verify6、original_unit_residual3。最大phase也不一定解释整个cycle最大部分。

另外保留零solver_calls的REJECTED原始记录。两轮全部solve_details均未记录previous和goal字段；源码solve_details()也没有序列化这两项，因此无法保证逐周期精确重建previous种子。已有source/reference/state/prediction/map_revision字段不代表每条值都非空。此缺口不能靠重新压缩补齐。

## 源码追溯与此前补采工具问题

已有commit、diff、输入四个bag SHA、CPU/内存/版本/线程环境文件。environment.txt记录MKL/OMP/OPENBLAS为1，两个OpenBLAS线程池均为1；这证明收集脚本进程的环境，不能倒推两轮运行中节点的实际线程配置或CPU用量。输入SHA已收到，但没有本轮独立核算原始输入bag内容，也缺每run不可变的输入SHA关联记录。

此前我提供的collect_phase01_return.sh使用git ls-files及git diff HEAD，漏掉Git未跟踪源码。git_status明确列出src/dynamic_obstacle_sim/、src/onboard_detector/为未跟踪；manifest不包含关键refiner/stage_timing/detector文件。因此已有源码追溯不能证明这些关键文件在运行时的版本。需按实际源文件枚举采集（包含未跟踪文件），并保留源文件正文或快照；事后采集应明确标为事后快照，不能伪装为运行时留档。

此前补采指令还存在两项限制：trace-off命令仍调用固定launch的旧replay脚本，没有提供完整接入launch副本的执行链；analyze_phase01要求phase和tick日志，真正trace-off会返回INCOMPLETE，而set -e的收集脚本会提前退出。不要把这个预期的trace-off缺细分日志当成运行失败，也不要直接沿用旧脚本判定A/B完成。capture脚本结束前访问master、replay外层固定sleep后清理进程的生命周期也需完善，避免后处理再次被中断。本轮仅检查验收，没有改写这些执行工具。

## 补齐顺序

1. 对replay_02现有bag补跑rolling和v7分析；保留错误与退出码。无需为这两份分析重录第二轮。
2. 修正回放/收集工具的launch开关、进程等待、未跟踪源码留档和trace-off分析规则后，再进行新运行。
3. 完成第三次trace-on及三次trace-off；若无法证明前两次与新对照使用相同源码/线程配置，前两次保留为探索数据，另做一致条件下三对试验。每run启动前保存源码/输入SHA、显式开关、实际参数及launch，运行中记录节点CPU/RSS。
4. 在11321隔离环境完成带许可的交接测试，以及验收表各时间异常注入；保存bag、JSON、注入时刻和命令日志。现有零执行器样本不能替代。
5. 对previous/goal与submit后耗时缺口明确补测，保留失败/零求解样本，再判定阶段01是否闭合。

## 核查产物与复现

全部本次派生文件在 `artifacts/perception_v7_phase01_return_review/`：audit_results.json、archive_members.json、两轮recomputed_metrics、slowest20、zero_solver_failures，以及audit_return.py。脚本仅读取同步回传目录，输出到项目artifacts。当前Windows复现命令：

```powershell
& 'C:/Program Files/WindowsApps/OpenAI.CodexPrimaryRuntime.v26-1207-868-0_26.1207.868.0_x64__3k8sg7r9htsxt/dependencies/python/python.exe' -X utf8 artifacts/perception_v7_phase01_return_review/audit_return.py
```

脚本使用项目现有refiner_runtime与analysis_runtime依赖。报告结论基于本次目录快照，后续新增文件需重新核查。未执行Ubuntu ROS仿真、SITL或真实执行器测试。
