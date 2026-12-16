# 多 Agent 共享知识库 · 当前状态

**2026-12-16 · [Step 10.4 诊断性 T2](../artifacts/step10_4_20261216/README.md)**　A 短时低速 PASS，B 仅本次 governed 短时开发闭环 PASS，C/D/E NOT_RUN。DEVELOPMENT，D_alloc 9 条。Step 8 严格 FAIL，本次九项通过，仅此窗口适用开发许可，SSH NOT_RUN。Step 9 开发治理 PASS，正式 NOT_READY。

**2026-12-16 · [Step 10.3 离线诊断](../artifacts/step10_3_20261216/README.md)**　DEVELOPMENT。诊断增强及报告修复 OFFLINE_PASS，reviewer APPROVE 仅限诊断性复验准备。历史超时主因 NOT_VERIFIED，B 闭环 FAIL。A 仅短时低速 PASS，C/D/E、真实 SSH 与新仿真 NOT_RUN。Step 8 严格 FAIL，上次 T2 不适用许可。

**2026-12-16 · [Step 10.2 验收](../artifacts/step10_2_20261216/README.md)**　A 短时低速 PASS，B 当前闭环 FAIL，C、D、E 均 NOT_RUN。DEVELOPMENT，D_alloc 登记 8 条。Step 8 严格 FAIL，本次不适用开发许可，SSH NOT_RUN。Step 9 开发机制 PASS，正式科研 NOT_READY。

**2026-12-16 · Step 10 首轮 B 静态避障**　[Step 10 首轮证据](../artifacts/step10_20261215/README.md)。A 仅短时低速已有证据。B 离线修复 PASS，当前闭环 BLOCKED，未获新 T2 授权，未启动仿真。历史 T2_run04 的 297 个关联地图版本均拒绝箱内冲突探针，594 条提交重验通过。严格 Step 8 FAIL、开发 CONDITIONAL、SSH NOT_RUN、DEVELOPMENT 和正式 NOT_READY 保持。

**2026-12-15 · Step 9 开发机制 PASS，正式科研 NOT_READY**　[Step 9 核验](../artifacts/step9_20261215/README.md)。DEVELOPMENT，已登记 7 条开发记录，独立性未验证。允许后续 Step 10 开发，本轮未进入。Step 8 严格 FAIL、开发许可 CONDITIONAL、真实 SSH NOT_RUN 均保持。

**2026-12-15 · 可进入 Step 9 开发，Step 8 严格验收仍 FAIL**　[单次许可与独立审查](../artifacts/step8_scope_20261215_2134/README.md)。仅认可 20261215T125821Z-22eed417090e 的短时离散评价。暂停 Gazebo 专项，后续逐次核验，不授权新仿真。真实 SSH NOT_RUN。

**2026-12-15 21:02 · Step 8 正式复验 FAIL，reviewer REQUEST_CHANGES**　[复验与独立审查](../artifacts/step8_retest_20261215_205738/README.md)。单次授权已用完，20261215T125821Z-22eed417090e 退出 1，未重试。短时 T1、ULog 正常关闭和归档、完整六分项报告、互斥与清理 PASS。gzserver 再次 SIGSEGV，基础设施 FAIL。真实 SSH 断线及科研验收 NOT_RUN。下一步需另批隔离退出复现取栈。

**2026-12-15 20:49 · Step 8 离线修复 PASS，最终签署 BLOCKED**　[修复与复审](../artifacts/step8_fix_20261215_0843Z/README.md)已完成，16 项离线、1 项宿主机空运行及额外计数反例通过。预检无 blockers、锁空闲、无未完成任务。旧 T1 仍 FAIL。修订版正式 T1 与真实 SSH 断线均 NOT_RUN。须新授权，见[操作与验收条件](SITL.md)。

**2026-12-15 16:36 · Step 8 正式入口 FAIL**　单次授权已用完。唯一正式 T1 [20261215T083314Z-6be9cd3b3888](../artifacts/sitl/20261215T083314Z-6be9cd3b3888/report.json) 退出 1，未重试。组件启动、持锁、后台查询、2 m 短时飞行动作与资源释放 PASS。ULog 缺关闭确认，自动归档和完整分项报告 FAIL，Gazebo 收尾段错误。两轮复查未见残留，真实 SSH 断线恢复 NOT_RUN。[证据与独立审查](../artifacts/step8_t1_20261215_163151/README.md)记录后续待办，未授权再次执行。

**此前记录 · 2026-12-15 16:26 · Step 8 主机解阻 PASS**　[历史实例取证与归档](../artifacts/step8_cleanup_20261215_8ce0dda6/README.md)确认 T3_run05 的 14 个残留进程均已退出。宿主机 `tools/sitl.py check` 返回 0，原 43 个监听端口均已释放，观察期内未重启。[独立审查](../artifacts/step8_cleanup_20261215_8ce0dda6/review.md)通过解阻范围。Gazebo 退出期间发生段错误，正常退出 FAIL，见问题清单。新 SITL 及 T1 均为 NOT_RUN，未启动或排队。

**此前记录 · 15:47 仿真入口**　[统一入口与恢复命令](SITL.md)已建立，只有主 Agent 可在授权范围内调用正式入口。语法检查及主机空运行套件 6/6 PASS。[主机检查](../artifacts/sitl_checks/20261215/host_check.json)发现既有 PX4、Gazebo、MAVROS 与 ROS Master。已保留全部实例。用户已批准主机空闲后单次 T1。15:47 [授权后预检](../artifacts/sitl_checks/20261215/approved_t1_preflight.json)返回 75，启动 BLOCKED，正式 T1 为 NOT_RUN。下文原始指纹对照早于入口改动。

更新于 2026-12-15。工程已在 Gazebo/PX4 SITL 留下低速、短时基本飞行和静态绕障成功记录。最近可查的 T3 录包出现执行中断。**动态交叉避障、完整负载实时性和方案 A 校准后收益均未获证实。**

## 从这里开始

先读 [协作约定](../AGENTS.md)、[当前任务](../tasks/CURRENT_TASK.md) 和本页。按问题查下表。各角色将证据交主 Agent 汇总，阶段结束同步更新本页、[问题清单](KNOWN_ISSUES.md) 和 [实验日志](../tasks/EXPERIMENT_LOG.md)。源码与产物路径均相对项目根，历史报告中的绝对路径只描述当时主机。

| 想了解什么 | 权威入口 |
| --- | --- |
| 研究定义、完整推导、表格及原排期 | [方案 A 全文](PROPOSAL.md) · [原版 DOCX](proposal_source_20260915.docx) |
| 代码在哪里、哪些接口有差距 | [架构](ARCHITECTURE.md) · [决策及未决项](DECISIONS.md) |
| 怎样验收、能够主张什么 | [工程与方法验收](ACCEPTANCE.md) · [G0–G5](RESEARCH_GATES.md) |
| 如何划分、冻结、计数和留证 | [数据协议](DATA_PROTOCOL.md) · [实验日志](../tasks/EXPERIMENT_LOG.md) |

## 可追溯基线

本次直接读取 Ubuntu 20.04.6 LTS，主机 `hanning-QNLXS`，工作区 `/home/hanning/ego-planner`。分支 `master` 跟踪本地记录的 `origin/master`，HEAD 为 `bfda51284c8c1b476043255a8145ef925a3778a5`。检查时有 18 个已跟踪文件修改，另有未跟踪的包、消息、测试、配置、文档和实验目录。仅凭 HEAD 无法重建该工作区。

对照各次 [Stage G 运行目录](../artifacts/v7_stage_G_20261212/) 的 `*_fingerprint/source_sha256.txt`，按每一行的相对路径比较当前文件字节。T3_run01 清单 603/603 一致，T2_run04 为 601/603，差异在 `stage_G_mission.py` 与 `today_sitl_capture.sh`，T1_run01 为 582/595。范围限于各自清单。二进制、进程、依赖及未列文件不能由此认定相同。

## 证据分层

| 对象 | 代码或研究计划 | 已有记录与边界 |
| --- | --- | --- |
| 预测与地图 | CV、视觉跟踪、碰撞快照、占据域检查已有实现 | [CV 在线记录](../artifacts/cv_online_20261028/在线验收报告.md)覆盖一次生成器重启。[V7 阶段 02–04](perception_v7_phase0204_execution_acceptance.md)仅固定悬停。未建立全场景漏检、残影及误差上界 |
| 规划执行 | 影子 EGO、参考调节、OSQP、提交复核、许可、备用均有代码 | [12 月 12 日报告](../artifacts/v7_stage_G_20261212/stage_G_T1_T4_acceptance.md)中 T1_run01、T2_run04 限定范围 PASS，均未承受普通完整动态 QP 求解负载。T2 前三次失败保留 |
| 动态与长测 | T3 远离目标航线的运动物体，T4 预设横穿 | [T3 原始记录复核](../tasks/EXPERIMENT_LOG.md#t3_run01)更新旧报告的 NOT_RUN。采集成功，持续执行 FAIL。T4 未见运行证据。正式 600 s × 3 和 G4 仍缺 |
| C1 / RQ1 | 连续段场景联合校准 | 未找到完整重放、正式划分清单、联合统计量及有效证书。测距标定不证明统计覆盖 |
| C2 / RQ2 主问题 | 固定预算对偶管宽在最终校准后的增量 | 未见乘子汇总到投影的完整实现、独立校准、B2M/B6 同框配对结果。OSQP 残差和求解次数不能回答 RQ2 |
| C3 / RQ3 | 固定最终半径的连续硬精修与保守性归因 | 有名义几何检查，尚缺方案 A 全组合验证、确定性执行界、B5 与扫掠误拒绝结果 |

核查覆盖 `src/` 的相关 C++、Python、消息和 launch，已有 `docs/` 与选定历史报告、JSON、指纹、T3 bag。未见表示在此范围内未找到充分证据。未读取正式封存集，未构建、重跑实验或启动仿真。原计划 11 月 29 日是内部目标，不能据日期推定科研进度。
