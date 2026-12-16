# 已确认问题与证据缺口

**2026-12-16 · [Step 10.4 诊断性 T2](../artifacts/step10_4_20261216/README.md)**　时钟等待诊断已加载，0 次触发，历史底层根因 NOT_VERIFIED。制动预算告警 25 条，首动前安全拒绝一次，备用可靠性未验证。收尾落地检测短暂反转，垂直真值稳定，最终解除武装。Gazebo 停机 SIGSEGV −11 仍在。末槽超出录包，三条命令与状态差 1 ms 已核查。

**2026-12-16 · [Step 10.3 离线诊断](../artifacts/step10_3_20261216/README.md)**　84.214313947 s 里程计在回调入口超前 0.314 ms，实际检查快照及等待目标缺失。新增 revoke.odom_wait，修复仍未来且超过 200 ms 静默丢弃，保留 20 ms。替换帧继承首计时仅合成验证。ACK 缺失发生在撤销后，七条制动预算告警另查。越墙失败不再抹去地图和真值证据。

**2026-12-16 · [Step 10.2 验收](../artifacts/step10_2_20261216/README.md)**　84.240 s 里程计等待超时触发撤销，HOLD 及 ACK 缺失在后。未越墙，授权停车 0 s。7 条制动预算告警待查。越墙断言使三项静态报告同时失败，单独回放 77 图、153 曲线通过。停机 SIGSEGV −11 保留，根因未定。

## 2026-12-16 · B 静态验收

[Step 10 首轮证据](../artifacts/step10_20261215/README.md)。空样条段误通过与静态实体缺证误通过已离线修复。T2_run04 模型真值末端短 5 ms，ULog 关闭未记录，不能重签。首末覆盖仍需配合内部间隔、接触及原始记录。紧凑图不能证明原始体素归属。备用预算告警仍存在，未将其解释为此次许可中断。

## Step 9 · 正式使用前的阻塞项

[Step 9 核验](../artifacts/step9_20261215/README.md)。历史开发清单未穷尽，未来片段 NOT_VERIFIED。正式 D_cert、D_test 按项目登记 NOT_CREATED，外部封存状态 NOT_VERIFIED。开发账号与 Agent 共用 UID 1000，宿主账号属于 sudo 与 lxd 组，未测试提权，隔离 NOT_PROVISIONED。正式前须验收独立保管、拒读和撤权、合法采样、完整冻结与逐方法真实重放。

## 2026-12-15 · 已知退出缺陷，严格签署仍受阻

[单次许可与独立审查](../artifacts/step8_scope_20261215_2134/README.md)。保留 gzserver SIGSEGV −11、入口 1。插件根因及落地检测反复原因未验证。model_states 末端早 2 ms，机体 link_states 包围末条指令，只支持双流离散评价。若崩溃提前、真值或数据缺失、哈希不符、资源残留、退出时序变化或出现其他未解释故障，立即停用许可并重新诊断。

## Step 8 · 2026-12-15 21:02 正式复验

[复验与独立审查](../artifacts/step8_retest_20261215_205738/README.md)确认旧 ULog 归档和缺字段故障在本次 T1 均未复现。**MAJOR** 真实 gzserver 81820 在退出阶段再次 SIGSEGV，直接监督和内核一致。外层 launch 与 worker 为 0，必须读取顶层 acceptance。缺本次调用栈，原因未确认，需另行授权复现。另观察到落地判定反复，真值未见再次离地，估计高度变化待查。命令行匹配曾误报四个 Codex 观察进程，按归属复查无遗留。SSH 断线 NOT_RUN。

## Step 8 · 20:49 离线修订后仍需实测

[复审](../artifacts/step8_fix_20261215_0843Z/review.md)已通过时序、异常分项和退出监督的离线修复。落地至正常关闭、完整归档和真实 gzserver 退出待复验。历史 T3 栈提示插件析构中重置世界，T1 无对应栈，根因未确认。第三方改动与新增仿真需另批。真实 SSH 断线 NOT_RUN。以下为修复前记录。

## Step 8 · 16:33 正式 T1 收尾和验收报告

**BLOCKER · 归档与报告**。[实际运行](../artifacts/sitl/20261215T083314Z-6be9cd3b3888/)已记录落地与参数恢复。原始 ULog 可读，末条消息为 Landing detected，未见解除武装或关闭日志确认，收集返回 2，data/px4.ulg 缺失。随后 [assess](../tools/sitl_stage_g.py#L78) 访问缺失的 ulog_required_streams，[异常](../artifacts/sitl/20261215T083314Z-6be9cd3b3888/supervisor.log)导致 result.checks 整体缺失。应核实落地、解除武装、日志关闭与 launch 停止的顺序，确保缺项仍保留其余分项结果。不能从可解析反推完整关闭。

**MAJOR · Gazebo 异常复现**。宿主机 [gzserver 53425 段错误](../artifacts/step8_t1_20261215_163151/kernel.txt)，但 launch 退出 0。需单独识别子节点异常退出。两轮主机检查均无残留。另保留 21 条 brake_solver_budget 告警。真实 SSH 断线恢复尚未实测。此次未修改执行入口、算法或阈值，下一次正式运行需重新授权。

## 此前 Step 8 · 16:24 主机占用已解除，Gazebo 退出异常仍待定位

2026-12-15 15:47 [主机预检](../artifacts/sitl_checks/20261215/approved_t1_preflight.json)曾返回 75。16:24 核实并定向清理 T3_run05 的 14 个孤儿进程及后代，16:26 [全端口复查](../artifacts/step8_cleanup_20261215_8ce0dda6/final_host/listener_check.json)通过。旧脚本未设置退出清理，roslaunch 为各节点独立建会话，可能在监督进程退出时留下节点。未证实父进程消失的具体原因，未发现直接自启命令。普通沙箱仍可能看不到主机进程，正式预检必须在宿主机执行。

**MAJOR · 正常退出 FAIL**。16:24:08，历史 gzserver 32687 收到 SIGINT 后出现 [SIGSEGV](../artifacts/step8_cleanup_20261215_8ce0dda6/after/kernel_gzserver.txt)。[Apport](../artifacts/step8_cleanup_20261215_8ce0dda6/after/apport_gzserver.txt)记录此前已有多次崩溃，本次未生成可确认的新转储。崩溃根因未知，不能以端口释放推断正常收尾。建议另行验证统一入口对子节点异常退出的检测及报告能力。真实 SSH 中断和正式闭环归档仍未验证。此次未启动新 SITL。

截至 2026-12-15。编号供交接使用，按影响范围排序。仅凭缺少记录不判断算法失败。关闭问题时附运行 ID、输入与版本、验收条款、原始证据及剩余适用边界。

## E1 · T3 持续执行中断

**已确认**。[T3 事件线](../tasks/EXPERIMENT_LOG.md#t3_run01) 中最后一条已提交候选为 180。109.4 s 评估报 clock_reset，随后断链拒绝、桥许可过期、AUTO.LAND。采集通过，不能签署持续执行。该次运动障碍位于目标外侧，未建立交叉冲突证据。

**待证**。录包时钟未见倒退，相关周期 clock_epoch 仍为 0。[节点 clock](../src/dynamic_obstacle_sim/scripts/dynamic_candidate_refiner.py) 检测到回退时会递增 epoch，而 [Monitor.clock](../src/dynamic_obstacle_sim/src/dynamic_obstacle_sim/collision_monitor.py) 也可从 set_prediction/set_spline 进入并写 trajectory_error。需辨别取时、锁内消费顺序、旧时间参数与实际时钟变化，不能从错误字符串确定根因。

**关闭证据**。对齐 109.3–109.6 s 的 release 1091–1093、时钟、回调、提交、激活与桥事件，给出可复核触发路径。若缺节点内部时序则明确待补字段。后续须覆盖正常调度、真回退与许可拒绝，并按 [验收](ACCEPTANCE.md) 独立核实恢复和动态冲突。

## E2 · 运行材料与闭环范围

- T3 同次 ULog 及来源、完整执行和接触分析报告、完整实发命令待补。T2_run04 的 ULog 关闭标记未记录。不同运行的同名文件不能互补。历史证据无法恢复时保留缺失。
- [T1/T2](../artifacts/v7_stage_G_20261212/stage_G_T1_T4_acceptance.md) 只覆盖短时低速，未覆盖完整动态 QP、广泛速度和转弯、真实备用接替、长时负载及全部失效恢复。T4 有场景定义，未见对应结果。
- [V7 回传](perception_v7_return_review_20261209.md) 当时缺 regions.json 和配套图，无法判断墙面保留及动态清理。需同场景 ROI、时间对齐真值、占据保留和误清统计。未知可通行策略需单列适用域。
- 工作区含未跟踪包，未确认这些内容已归档到可从 Git 还原的版本。运行清单仅证明列出文件的字节关系，不能替代构建与依赖指纹。

## R1–R4 · 缺失的研究材料

| 编号 | 缺失或尚未证实 | 关闭依据 |
| --- | --- | --- |
| R1 采样与校准 | 正式场景来源及去重清单、连续界推导、冻结配置、规则重放等价记录、各方法证书和哈希未见 | 按 [数据协议](DATA_PROTOCOL.md) 提交 A1–A3 证据及独立覆盖和波动报告 |
| R2 形状增量 | 代理乘子、投影、失败输出、有限差分、B2M/B6、公平预算和统计分析预案待证 | 在 D_alloc 明确机制和效应判据，冻结后独立评价。保留被 q 抵消、无收益和不确定结论 |
| R3 几何与执行 | 已有相对几何和名义界，缺方案 A 整段支持、固定 ρ 全组合终验、B5 及误拒绝报告、A4 的跟踪定位与时序界 | 按 [架构差距](ARCHITECTURE.md) 核对接口，补真实执行与拒绝后行为记录 |
| R4 复现与投稿 | 平台截止、正式样本精度、外部对照可比性、G4 长尾和 G5 受控验证、作者及适用审查声明缺完整记录 | 按 [决策](DECISIONS.md) 和 [科研门槛](RESEARCH_GATES.md) 逐项补据。当前不得推定已具备投稿或实飞条件 |
