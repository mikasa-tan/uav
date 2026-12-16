# Step 10.4 · T2 governed 短时开发闭环

**B PASS，限本次配置及实际 PVA 窗口。** [原报告](../sitl/20261216T121338Z-9c255d9219b1/report.json)严格基础设施 FAIL，飞行 PASS，退出 FAIL，归档 PASS，清理 PASS，真实 SSH NOT_RUN。总退出码 1。本次数据仅获开发评价许可。历史时钟根因 NOT_VERIFIED。见[判定](decision.json)、[复核](review.md)及[全量运行 SHA-256 索引](run_files.sha256)。

## 实际执行

Ubuntu hanning-QNLXS，master bb7b056400d93e25f15e766ab8e7d815fbd17bea 加 Step 10.3 工作区。保留原 18 项修改及未跟踪文件。before.patch 为运行前 Git 差异，reviewed-code.patch 含未跟踪精修节点的已审增量。原始目录 artifacts/sitl/20261216T121338Z-9c255d9219b1/ 下 data_fingerprint/source_sha256.txt、executable_sha256.txt、git_diff.patch、config_sha256.json（运行根目录）固定版本。精修源码 e31034f9313b66dadbbf1eae7b0ceff87aef9e3ce84632ed8742f5cf917a381c。配置摘要 2b11ee4b067f8efed7ee4b6b5ba18065b257eb1be5eed71762d5e00f6a537d9c。与上次的 23 项清单相比，差异仅两个报告脚本、输出路径和自动生成的 spawn 节点名。conditions.json 与初始参数逐字节相同，名义 v/a/j 各 0.17，地图新鲜度 1 s，等待 20 ms。

```bash
tools/sitl.py check
/usr/bin/python3 -B tools/research_guard.py
tools/sitl.py run --main-agent-sitl --scenario T2 --timeout 420 --detach
tools/sitl.py status 20261216T121338Z-9c255d9219b1
tools/sitl.py recover 20261216T121338Z-9c255d9219b1
```

授权已消耗，不重跑 once.sh。预检无阻塞，后台无待完成任务，锁可用。seed 42，计划录包 60 s，实际总耗时 196.308 s。781 次锁观测未见提前释放，status 与 recover 同一任务。post、recheck 两次宿主复查无残留、端口冲突及锁占用。

## 诊断与因果

实际 ROS 包入口和 Step 10.3 文件哈希匹配。probe.log 记录 14 个字段的合成 String 消息往返，synthetic.bag 仅用于采集预检。启动前四项提交测试、一项分项测试通过。dynamic_candidate_refiner.py 的 source_inputs 可在 release_odometry 撤销后返回，撤销增加 revision、清 issued、失效备份。异步源请求和源验证不签发许可。其二次读取可能在 epoch 比对后发生，但签发须经过 tick 的最新输入复验和锁内最终 revision、地图、预测与前槽激活检查（994–1002、1372–1409）。未见旧事务绕过提交保护。本次运动中无撤销，未在闭环中实测超时拒绝分支。

真实 /ego_shadow/dynamic_candidate_refiner/submission_events 仅在 71.288 s 记录 goal_changed 撤销，revision 333，早于首次运动。71.300 等待新参考，71.487 录得首动前制动准备拒绝，71.600 激活 ID 0，71.620 首条 PVA。无超时、无运动中撤销或 ACK 缺失。未触发 odom_wait，正常等待时长、目标替换和历史原因均不可推断。见 [metrics.json](metrics.json)、[首动局部记录](timeline.jsonl)、[边界采样](boundaries.json)。

- performance_trace 开启。1867 条 /ego_bridge/odom 与 pose、odom_received 回调输入戳逐条匹配。velocity_local 少一条对应 68.639222051 s，早于评价窗口。里程计头最大间隔 40.005 ms，无倒退或重复。PVA 内回调单调时间间隔 P50/P95/最大 32.442/36.727/52.871 ms，最大等锁 17.783 ms。/clock 载荷最大间隔 1 ms，无回跳，bag 记录戳最大间隔 9 ms。这些量不能替代等待时长。
- 622 个周期事件，目标后 596 个，其中首动前拒绝 2 个。周期耗时 P95 19.513 ms、最大 84.912 ms，deadline_miss 0。594 次提交，266 普通保持、328 GOAL_HOLD，594 个授权报告均标记静态与动态验证通过。提交回调至提交耗时 P95 18.881 ms，最大 58.102 ms。无正式实时性结论。
- 594 个许可和排队，593 个激活。metrics.json 的 unexplained 为仅按集合做的初筛。原包 130.816 排队 ID 593，末状态仍在等待，计划起点 130.899999999 晚于 bag 结束 130.874。最终窗外待激活 1、合法取消 0、未解释丢失 0，不推断窗外激活。C² 无缺项，槽连续，实际 PVA 许可覆盖 100%，2373/2373 匹配，无许可外输出。
- [辅助分析](lease_audit.json)保留 invalid_position_commands=3。264、309、329 的命令头比 activated 状态戳早 1 ms。traj_server.cpp 242–244 先取时再激活，36 行状态重取时，297–300 复用入口时刻及实际 active ID。三条均有提前许可且激活记录不晚于首条命令到包，没有调宽容差。
- [制动告警近邻](brakes.jsonl)记录全程 25 条预算告警，PVA 内 18 条。另有 solved inaccurate。日志节流及证书状态重复使精确失败次数和分轴建模求解耗时不可知。首动前一次拒绝后通过准备门槛，后台 322 次请求，ready 仅说明有证书，使用时仍需逐槽、epoch、地图、预测及状态复验。未见备用激活，不能证明必要时可用，未见与时钟超时的因果证据。

## B 五项和开发许可

visual_acceptance_room.world，目标 (2,0,1.2) m。静态碰撞箱 stage_G_static_wall 为 0.3 × 0.6 × 2.0 m，实测世界中心 (0.993792,−0.016133,1.092850)，映射至 map (1,0,1)，阻挡直路。313 有效快照，0 无效。t2_wall、t2_crossing、t2_permit_maps、t2_curves、t2_truth_window 均通过。297 版地图拒绝箱内探针，594 条完整样条复验通过，最大图龄 0.392 s。85.199 s 通过墙心平面时横向偏移 1.278 m，终点越过远面。最小采样净距 0.272 m，距目标最近 0.00172 m，末端误差 0.02467 m，最长连续授权停车 15.84 s。实际输出位置误差峰值 0.02662 m，实测轴速度峰值 0.15246 m/s，指令轴加速度峰值 0.11329 m/s²，原动力学判据通过。

[真值窗口](window.json)覆盖完整 PVA 71.620–130.860 s。模型 68.629–130.868 s、链节 68.629–130.862 s，内部最大间隔分别 23、22 ms。接触 0.377–167.547 s，9 次回跳均早于窗口，窗内 59241 个逐毫秒时刻齐全，机体接触 0。无连续时间物理安全或零丢帧保证。

[九项条件](../step8_scope_20261215_2134/decision.json)逐次核对如下。

1. 评价结束后才请求停机，单调秒 603.661 发出请求，603.732 SIGINT，603.973 SIGSEGV。
2. 任务后 143.200 ROS 秒主动停止跟随进入 HOLD，评价窗仅 OFFBOARD。收尾降落，602.631 单调秒确认落地解除武装。ULog 落地检测短暂反转，148–166 秒有记录的垂直真值 z 恒为 0.1459961、vz 为 0，未见实际复飞。最终 163.740 ULog 秒落地，165.748 解除武装，见 [landing.log](landing.log)。三种时钟独立解释。
3. ULog 在停机前正常关闭，15005203 字节，零 dropout，未报损坏。
4. bag 105103939 字节，十路 ULog、日志、配置和六分项齐全，参数恢复。
5. 真值与接触覆盖完整实际 PVA 窗口。
6. 运行清单、采集哈希与原始和归档 ULog 一致，见 archive_checks.json、audit.json。
7. 首动前拒绝、时间戳差异、备用告警及收尾检测反转均已核查，未见使当前窗口失效的其他故障。备用可靠性与落地检测稳定性不在签署范围。
8. 进程、端口、互斥锁释放。
9. 原始 Gazebo -11、基础设施 FAIL、总退出码 1 均保留。

仅登记 D_alloc，不能用于正式科研。A 限短时低速 PASS，B 限本次 T2 PASS，C/D/E NOT_RUN。下一优先项为 C 真实动态冲突场景的离线设计，未启动。后续保留时钟及制动诊断，禁止自动套用本次许可。
