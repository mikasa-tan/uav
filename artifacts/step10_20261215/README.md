# Step 10 首轮 · B 阶段静态避障

2026-12-15 启动，12-16 完成离线核验。hanning-QNLXS，/home/hanning/ego-planner，bfda51284c8c，原有 18 项跟踪变更逐字节保留。见 [计划](plan.md)、[本轮差异](changes.patch)、[机器报告](report.json)、[复审](review.md)。研究阶段 DEVELOPMENT，Step 8 严格 FAIL、开发许可 CONDITIONAL、SSH NOT_RUN，正式科研 NOT_READY。没有使用正式池。T2_run04 是既有开发和故障分析记录，未列入 Step 9 首批七条清单，仅按[历史用途](../v7_stage_G_20261212/stage_G_T1_T4_acceptance.md)诊断，不赋予独立样本资格。

## 实际完成度

| 层级 | 证据及限制 |
|---|---|
| 已验证的部分 | A 按 ACCEPTANCE.md 的 T1 短时范围和 Stage G 定义通过。最新 T1 1973/1973，停车 23.60 s，无许可间断及指令窗接触，限[开发许可](../step8_scope_20261215_2134/decision.json)。不主张完整长期安全。B 的历史 T2_run04 有短时绕行，当前版本未实飞或仿真 |
| 有实现待验证 | 视觉跟踪/CV、连续名义动态检查、制动备用和许可有历史及单测。T3 远处移动不证实有冲突；C 实际可行交叉冲突待验 |
| 已确认缺陷 | 空段验证及缺少实体证据的验收误放行已在本轮修复。原有 Gazebo 退出段错误和落地检测反复保留。最新 T1 日志有 2 条 brake_solver_budget，T2_run04 有 18 条，不能等同于 18 次执行中断 |
| 未见完整实现 | 冻结的 CV/KF 尺度、在线对偶规则、正式逐方法校准、固定认证管硬精修及公平对照；Step 9 仅为管理机制 |
| 证据不足 | D/E 完整 QP、正式计时、长期安全未验。T2 为参考通过路径，普通完整 QP 0 次；无法据此判定当前 QP 建立或 Python 地图处理耗时。最大许可地图年龄 426 ms 未超过既定 1 s。模型真值末端和 ULog 关闭证明不足 |

## 核查与最小修复

1. 生产链由深度碰撞快照经 ego_static_candidate_shadow.launch 接入 GridMap::collisionCallback / externalOccupancy 与 Python FreeGrid。候选节点提交前核新地图并发布 checked_grid 身份。旧 FreeGrid.verify 在空段集合不进入循环却返回成功，已改为 static_empty_spans。真实 T2 未发现传入空段的证据。没有改变非空路径、未知体素策略、控制器、数值门槛或规划目标。
2. [旧版反例](before.log)显示框架内仅有裁剪边界的空图允许直穿，历史摘要替换成错误模型、负净距和零样本后仍通过。历史 truth_geometry.py 对静态箱使用声明坐标，旧汇总仅比较数量及布尔值。新增 T2 专项离线判据，核实 SDF 碰撞盒、坐标变换、实体存在与静止、绕行和接触。真值仅用于事后验收，不输入规划器。对每份许可按候选 ID、时间和提交地图 ID/revision 匹配原始快照，按现有 0.4+0.1 m 和 1 s 约束重验样条及箱内冲突探针。掩码能证实箱体位置有阻挡，不能证明每个原始体素的来源。空房不因缺箱被错误拒绝。
3. [回放](final/data/stage_G_analysis.json)中 311 份快照，297 个许可地图版本均拒绝箱内穿越，594 条提交全部通过完整静态样条验证，且原周期均有静态验证计时。世界实测中心 (0.992007,0.017253,1.08189) m，指令摆放变换到 map (1,0,1) m。首次回放发现姿态记录舍入差约 3.65 微米，身份比较用 10 微米，净距按实测中心重新计算，未扣减任何安全余量。59201 个窗口内样本，最小采样净距 0.298324 m。
4. [历史许可审计](../v7_stage_G_20261212/T2_run04/lease_audit.json)记录 596 次释放、两次拒绝（新目标等待源、起步备用预算）、594 提交、593 激活、无备用激活。2369/2369 实发匹配，停车 20.14 s，OFFBOARD，跟踪 P95 19.07 mm，许可无空档，C² 最大误差约 1.19e−13，逐轴导数控制点速度/加速度峰值 0.16874/0.12515。未据此推断其他回合。复用[接触与真值报告](../v7_stage_G_20261212/T2_run04/truth_geometry.json)，接触 59240 条、最大间隔 3 ms、无 iris 接触。离线仅重跑分析部分，未重写历史真值脚本或重算接触，分析内的 physical_collision_proof 是独立真值脚本合并前的占位。
5. **当前闭环 BLOCKED**。末条 PVA 150.820 s，model_states 150.815 s，link_states 150.810 s。未截断评价区间。新判据拒绝缺少末端包围的记录。模型采样最大间隔 24 ms，首末判据不能排除内部缺测。ULog 可解析但[历史关闭确认](../v7_stage_G_20261212/T2_run04/ulog_provenance.json)为 NOT_RECORDED。既有 B 短时结果保留，不重签历史，不继承 T1 许可。

## 命令与证据

```bash
a=artifacts/step10_20261215
/usr/bin/python3 -B tools/research_guard.py
source "$a/env.sh"
# probe.py 的旧版结果见 before.log。当前代码须拒绝空段和缺证。
python -B "$a/probe.py"
bash "$a/tests.sh"
# 新输出名须唯一，原始录包和 ULog 经链接只读引用
bash "$a/replay.sh" replay_new
sha256sum -c "$a/inputs.sha256"
```

初始失败为 [空段反例](red.log)、[姿态精度](first.log)和 [rosbag 导入引发的测试时钟错误](regression_import_error.log)。延迟导入后 Python 编译和[98 项回归](final_tests.log)通过，[入口离线 17 项](sitl.log)通过，宿主专项跳过，[治理 8 项](guard_tests.log)通过。无 C++ 修改，无工作区重编。最终以 [final.log](final.log) 为准，早期试跑未链接 ULog，最终引用同次 ULog。原数据摘要见 inputs.sha256。

下一步仅在取得主 Agent 单次授权并复核 DEVELOPMENT、宿主 check、互斥与后台任务后，执行一次下列命令。T2 governed，seed 42，实体箱 0.3×0.6×2 m，目标 (2,0,1.2) m，60 s 录包，420 s 预算。逐次检查实体、快照与许可、轨迹与真值覆盖、采样间隔、接触、完整关闭、归档、退出及清理，SIGSEGV 须保留 FAIL 并逐项独立复核九条许可条件。任何缺口不签署，禁止自动重试。
```bash
tools/sitl.py run --main-agent-sitl --scenario T2 --timeout 420 --detach
```
