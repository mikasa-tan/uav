# 当前任务与多 Agent 交接

**2026-12-16 · [Step 10.4 诊断性 T2](../artifacts/step10_4_20261216/README.md)**　本次 B 有限范围通过，reviewer APPROVE。一次授权已消耗，停止。下一优先项登记为 C 真实动态冲突场景离线设计，尚未进入。后续保留时钟、制动及落地检测诊断，不自动复飞。

**2026-12-16 · [Step 10.3 离线诊断](../artifacts/step10_3_20261216/README.md)**　按停止条件 B 暂停。下一次仅在另行授权后由主 Agent 预检同配置 T2，核对 odom_wait、callback_timing、/clock、执行槽与证书。未再触发也不证明根因消除。未申请授权、不重飞、不进入 C。

**2026-12-16 · [Step 10.2 验收](../artifacts/step10_2_20261216/README.md)**　B FAIL，reviewer REQUEST_CHANGES。一次 T2 授权已耗尽。暂停于 B，下一步仅建议离线核对里程计时间戳、/clock、20 ms 等待、撤销及 ACK 顺序和制动预算。无授权不复飞，不进入 C。以下交接按历史保留。

**2026-12-16 · 当前仅推进 B 静态避障**　[Step 10 首轮证据](../artifacts/step10_20261215/README.md)。已完成空段拒绝、T2 实体与逐许可地图重验、回归和独立复审。当前等待一次 T2 授权，不重跑 T1、不启动 C 或正式科研。以下首版交接保留为历史。

2026-12-15 · 共享知识库首版已建立。本轮范围为文档与历史证据复核。后续工程优先项为查清 [E1](../docs/KNOWN_ISSUES.md) 的 T3 断链，研究优先项为形成 G0 可审查材料。下列内容为建议待办，尚未启动开发或实验。

## 共用上下文

1. 阅读 [AGENTS.md](../AGENTS.md)、[当前状态](../docs/CURRENT_STATUS.md)、[方案 A](../docs/PROPOSAL.md) 和 [架构](../docs/ARCHITECTURE.md)。研究定义以保留的 [原稿](../docs/proposal_source_20260915.docx) 为准。旧报告按日期、分支、配置与试验范围使用。
2. 对照 [实验日志](EXPERIMENT_LOG.md)、[工程验收](../docs/ACCEPTANCE.md)、[研究门槛](../docs/RESEARCH_GATES.md) 和 [数据协议](../docs/DATA_PROTOCOL.md)。开发仅使用 D_alloc，封存阶段与真实飞行不在本轮范围。
3. 使用项目相对路径。Ubuntu 取证时记录 hostname、pwd、Git HEAD、diff、未跟踪文件与运行指纹。同步目录共用同一份文件，主 Agent 汇总写入，避免并发覆盖。

## 建议分工与交付

按 [现有角色配置](../.codex/agents/) 分配，默认只读、向主 Agent 返回证据，不递归创建 Agent。本表不表示角色已在本次任务运行。

| 角色 | 下一项工作 | 返回材料 |
| --- | --- | --- |
| integration | 据 T3 录包核查时钟、缓存写入、许可和桥状态 | 首次异常的因果候选、排除依据及缺失埋点 |
| experiment | 核对 T3 同次证据、真值和有效冲突定义，保留失败回合 | 运行清单、冲突是否成立、可判和不可判结局 |
| performance | 区分参考快分支、完整求解和拒绝，检查计时端点 | release 到 commit、数据年龄、等待的可计算范围和缺口 |
| calibration | 对照 A1–A3 整理 X/Y、独立抽样、连续界和冻结要求 | 字段与来源、泄漏风险、重放与证书缺口 |
| tube_optimizer | 对照 §4.2、4.5 和 §9 核查行乘子、形状、恢复与 B2M/B6 | 实现差距、有限差分及公平对照方案 |
| continuous_safety | 核查现有相对几何与方案 A、静态域、跟踪界、旧段和备用 | 全组合验证缺口、已知安全轨迹反例与 A4 证据 |
| reviewer | 独立复核未参与开发的本轮成果与 G0–G5 主张 | 逐项证据、反例、BLOCKER/MAJOR/MINOR 和审查结论 |

## 交接完成条件

每项写明任务范围、Git 与配置版本、已验证事实、推断、未知、源码符号和数据路径、问题、下一验证假设、剩余风险及 PASS / FAIL / BLOCKED / NOT_RUN。E1 要能解释 clock_epoch 与拒绝原因的关系，证据不足时指明哪些顺序无法重建。G0 要逐项注明规则冻结和评分上界是否有来源。主 Agent 将结果归入 [状态](../docs/CURRENT_STATUS.md)、[问题](../docs/KNOWN_ISSUES.md) 和 [日志](EXPERIMENT_LOG.md)，方法变更另记 [决策](../docs/DECISIONS.md)。
