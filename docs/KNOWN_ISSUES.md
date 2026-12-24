# 已确认问题与证据缺口

## 2026-12-24 高速双柱摸底

高速三场首断均在失败拍 QP 前。H1/D1 提交全复核预算不足，H2 主路径超时，tick 非线程 CPU 时间 63–83 ms，具体阻塞尚待调度证据。H2 接触流后段乱序，官方归档 FAIL，命令期独立复算 2261/2261 零接触。三场收尾 SIGSEGV。3 s 恒速外推跨折返，目标距二柱仅 0.7 m。PX4 垂直 AUTO 加速度最低 2，指令链限制 1。扩展套件 seq655 3 ms 性能门在改前改后均有失败。

[参数、全量指标、失败证据及后续方案](../artifacts/mvp04_high_1224/report.md) · [配置与证据哈希](../artifacts/mvp04_high_1224/final.sha256)

## 2026-12-24 · MVP04-open-active 视场与首段制动修复，安全验收 FAIL

[取证与独立审查](../artifacts/mvp04_visibility_1224/report.md) · [全量指标和报告](../artifacts/mvp04_visibility_1224/summary.md) · [命令与原始索引](../artifacts/mvp04_visibility_1224/commands.md)

**BLOCKER** D2 f59632846880 一柱边缘观测偏离，真中心在 59.950 s 已沿 x 超出估计箱 .038 m，63.050 s 超出 .443 m。63.055 s expired_3s，63.532 s 侵入包络，64.063–64.079 s rotor_1 共 9 条接触。64.103 s moving_acceleration_unobserved 晚于碰撞。先离线检查截断观测、回摆可达域及退役条件。延长存活期或修正浮点比较均不能单独结案。

**MAJOR** D1 dced2b5d611d 87.284 s 输出与 87.285 s 源 PVA 一致，时间顺序不符，outputs 1607/1608。保留原门禁。四场 gzserver 退出 SIGSEGV，归档及清理通过。历史包缺少深度和检测明细，首帧漏检的具体过滤条件未知。

## 2026-12-24 · `recover()` 废 `CONTINUATION` 已修复，Desktop 暴露二柱 `unresolved` 失检膨胀 + 跟踪误差 `>0.05 m` 阻断（`bd218f3ad60e`）

- **已解决**：`dynamic_candidate_refiner.py` `recover()` 不再在 `forward_multi=True` 下返回 `continuation_lookahead` 已冲突/余量不足的 `CONTINUATION`，并允许主候选 `NOMINAL_CONFLICT` 直接触发单次重求（59/59 单测 PASS；Headless `4b4f21abc82b` 达成 **19/19 PASS** 且**巡航零倒退**、`z∈[1.121, 1.304] m`）。
- **剩余阻塞（Desktop 1/3 `bd218f3ad60e` 止损）**：与历史 Desktop 3/3（`7575dcb11d66` `seq=647`）完全同源——在 `x≈3.3 m` 逼近二柱时，Desktop 模式下二柱 `id=9` 持续 `0.58 s` 未检出进入 `unresolved` 膨胀至 **`2.00 × 1.95 m`**，同时因前期 `2.02 s` 减速/倒退致 `state_error_bound = 0.0845 m > 0.05 m`（`backup` 被 `candidate_fallback.py:511` 拒签、6 种子重求全部不可行），在 `seq=669` 触发 `latest_prediction_recheck_failed:box_overlap_witness`。需先排查 Desktop 下二柱 `0.5–0.6 s` 失检进入 `unresolved` 的感知/帧率/视角根因及过一柱后倒退，再进入提速阶段。 [Desktop 1/3 报告](../artifacts/sitl/20261224T012455Z-bd218f3ad60e/report.json)

## 2026-12-23 · `MVP04-open-active` Headless 达成 19/19 真实水平双柱闭环，Desktop 3/3 仍受 `box_overlap_witness` 预测复核竞态阻断

- **已解决**：① `20638881ad35` `seq=670` `latest_tracking_tube_exceeds_margin`（由 `aim` 抢二柱柱头 + `TrackingGovernor` 未限幅 QP 自由加速度引发）已修复，Headless 2/2（`6453eb3ab840`）达成 **19/19 PASS**，真实水平绕过一、二两根 `3.2 m` 动态柱；② `depth_clusters.h` / `visual_tracking.py` `max_object_height` 已参数化回默认 `2.5 m`（`MVP03` 零影响）；③ Desktop `0-3 / 4-11 / 12-15 (nice -n 15)` 核池隔离与 `RViz 10 FPS` 彻底消除 `RTF min=0.08` 与 `87–89 ms` 墙钟尖峰（3 场 `RTF min = 0.92–0.95`、`all_max = 15.8 / 71.1 / 66.2 ms`）。
- **剩余阻塞（Desktop 0/3）**：`3703b523616a`（`seq=542`，`proc=15.8 ms`）、`0cac5fc05854`（`seq=677`，`proc=71.1 ms`）、`7575dcb11d66`（`seq=647`，`proc=66.2 ms`）均在 `solve -> recheck` 间隔 50 ms 新预测到达时触发 `latest_prediction_recheck_failed:box_overlap_witness` 断链（其中 2/3 已水平绕过一柱、零倒退、跟踪误差 `<=0.053 m`）。
- **次要遗留**：Headless 2/2 巡航段仍有 `0.60 s / 9.4 mm` 轻微负速（`min_vx=-0.023 m/s`）；`gzserver -11`（M12–M13）继续暂缓。在 Desktop 预测复核断链修复前暂不宜进入 `0.5–0.8 m/s` 提速阶段。 [Headless 2/2 报告](../artifacts/sitl/20261223T095606Z-6453eb3ab840/report.json)

## 2026-12-23 · `MVP04-open-active` 拖影墙已根治并实现水平绕一柱，新暴露 `seq=670` `latest_tracking_tube_exceeds_margin`（`20638881ad35`）

- `depth_clusters.h`（窄柱高度 `2.5→4.0 m`）+ `grid_map` `clear_free_rays` 已彻底消除开放世界静态拖影墙（全程 `static=0`、`0` 次 `static_reachable_set_blocked`），成功实现 `z∈[1.248, 1.289] m` 水平绕过一柱（`53` 次 `DYNAMIC_CANDIDATE` / `73` 次 QP、`corr95 = 0.7 ms`、`max = 37.2 ms`）。
- 越过一柱后在 `x=3.15 m`（`seq=670`）因大幅横移回摆/急刹（`cruise min_vx=-0.136 m/s`，`reverse_s=1.76 s`）引发位置跟踪误差升至 `0.0899 m`，触发 `latest_tracking_tube_exceeds_margin` 断链。已止损停止并保留全部 3× Desktop 预算。 [报告](../artifacts/sitl/20261223T092509Z-20638881ad35/report.json)

## 2026-12-23 · `MVP04-open-active` 锁平飞后暴露：无墙开放空间动态柱体在静态占据图留下不可清除拖影（`8010a8239915`）

- 跳过青色靶标、加高柱体至 `3.2 m` 并锁定高度走廊 `z∈[0.95,1.55] m` 后，青色区鬼影归零（`0`）、`src_z0=(1.200, 1.203)`、实际飞行高度稳锁 `1.259..1.295 m`。
- 但在无墙开放世界中，移动柱体残留在 `grid_map / collision_map` 的占据体素因后方无墙体反射深度射线而无法被 raycast 清除，形成横跨航线的静态“拖影墙”，导致 `20261223T085051Z-8010a8239915` 在 `seq=569` 触发 `static_reachable_set_blocked`（`0` 次 `DYNAMIC_CANDIDATE`）。已止损停止并保留全部 3× Desktop 预算。 [报告](../artifacts/sitl/20261223T085051Z-8010a8239915/report.json)

## 2026-12-23 · `MVP04-open-active` 18/18 全绿达成（`9f88be1abc25`），仅保留既定暂缓项

- `FreeGrid.corridors()` 局部 ROI 3D 前缀和已彻底消除全图 `cumsum` `20–28 ms` 尖峰（`corridor_build_ms` p95 降至 `0.7 ms`，端到端最大耗时 `39.77 ms`）。
- 本轮 3 次预算全部记录：Run 1（`f4a9da0cb460`）17/18（仅一柱后方回摆 `-5.7 mm`）、Run 2（`27f69267117f`）15/18（`period=24 s` 致 `seq=697` `static_reachable_set_blocked`）、Run 3（`9f88be1abc25`）**18/18 PASS**。
- 既定暂缓项不变：Gazebo 收尾 `SIGSEGV -11`（M12–M13）暂缓；`MVP03-dual-osc` 极端盲区往复特例与历史三包缺口保留原记录。 [报告](../artifacts/sitl/20261223T040343Z-9f88be1abc25/report.json)

## 2026-12-23 · `MVP04-open-active`（`2b373103c2fa`）15/18 FAIL：新地图前缀和构建尖峰 + `seq=817` `rechk=50.6 ms` `box_overlap_witness` 断链

1. 本轮已彻底解决 `scenario/geometry/archive` 误报及无墙开放空间 `known_braking` 限速停滞（`cruise stall_s=0.0 s`、`reverse_s=0.0 s`、`min_vx=+0.089 m/s`）。
2. 新地图版本变动时 `FreeGrid.corridors()` 重建 `240×200×40` 前缀和仍耗时 `19.6–24.9 ms`（`seq=800/802/809`），且一柱在 `x≈1.49 m` 横切时 `seq=802` 落入 `FALLBACK_BRAKE`，`seq=817` 因 `rechk=50.6 ms`（总 `86.7 ms`）触发 `latest_prediction_recheck_failed:box_overlap_witness` 断链（最近目标距 `4.707 m`）。已按止损规则停止，未自动启动 Desktop。 [报告](../artifacts/sitl/20261223T033845Z-2b373103c2fa/report.json)

## 2026-12-23 · `MVP04-open-active`（`7e1888235973`）FAIL：起飞直面一柱停滞 + `box_overlap_witness` 断链 + `sitl_report.py` 缺场景登记

1. `20261223T032951Z-7e1888235973` 中 `active_short_segment_risk` 防抖生效（捕获期内 0 次误撤销），两柱净距 `+0.5792 m / +3.3185 m`、`contacts: 0`。
2. 一柱 `phase=0` 初始位于 `(2.2, 0.0)` 正前方，无人机停滞 `7.80 s`（`cruise reverse_s=1.66 s`、`reverse_m=0.034 m`），至 `seq=764`（`t=76.592 s`）触发 `latest_prediction_recheck_failed:box_overlap_witness` 断链（最近目标距 `5.405 m`）。
3. `tools/sitl_report.py` 的 `validate_configuration` 尚未登记 `MVP04-open-active`，导致 `scenario: false` 及 `archive` 抛出 `unexpected simulation configuration`。已止损停止，未自动拉起 Desktop。 [报告](../artifacts/sitl/20261223T032951Z-7e1888235973/report.json)

## 2026-12-23 · 3ba4436a0335（headless FAIL）：过强减速倒退 + 耗时贴近 75 ms + `active_short_segment_risk` 断链

`20261223T000546Z-3ba4436a0335` 在 `seq=752..760`（`t=75.48..76.24 s`）连续触发 `DYNAMIC_CANDIDATE`（`qp=1..3`，最大 `72.37 ms`，`seq=757` 回退 `CONTINUATION`），期间 `ref_ax` 降至 `-0.372 m/s²`、`ref_vx` 降至 `-0.092 m/s`、`measured_vx` 降至 `-0.135 m/s`（`reverse_s=1.54 s`，`reverse_m=0.134 m`），位置跟踪误差从 `0.013 m` 升至 `0.074 m`。随后 `t=76.33..78.41 s`（`seq=761..782`）恢复 `UNCHANGED_CANDIDATE`，但 `t=78.484 s` `safety_tick` 触发 `active_short_segment_risk` 撤销 `revision 333`，导致 `78.500 s` 许可过期与 `seq=783` `executor_ack_missing_for_continuation` 断链（最近目标距 `4.065 m`）。物理净距本身安全（一柱 `+0.2672 m`、二柱 `+1.5402 m`、零接触），已止损保留 Desktop。收尾 `gzserver -11` 继续暂缓。 [报告](../artifacts/sitl/20261223T000546Z-3ba4436a0335/report.json)

## 2026-12-23 · 605 第一柱离线修复 · Gate BLOCKED

仅延长旧预测仍高估净距，短时偏好依赖对侧目标，不能覆盖单目标消失或任意回摆。原实测界下复核通过，改用满额 0.095 m 则 726/727 均冲突。第二柱余量收窄，末段仍有微小负速。71 固定仍 5/8，合并 p95 有增加。

[离线报告与原始索引](../artifacts/false605/README.md) · [独立代码审查 APPROVE，0 BLOCKER](../artifacts/false605/review.md)。cfd、029、6b 缺原包，无法确认全量无退化。0 SITL，保留 Desktop，暂停至重新审批。M12–M13 继续暂缓。

## 2026-12-22 · MVP03 双往复柱 5.30 m · 20261222T124402Z-605139765ba7（FAIL）

第一柱 0.50 m 包络最小采样净距 −0.12284 m，第二柱 +0.69871 m，接触计数 0。721–728 横向位置与旧包不同，求解输入仅含 ID 7。需离线核查一柱感知与包络时序，不能将规划成功视为几何通过。收尾 gzserver −11 继续暂缓。 [报告与证据](../artifacts/seed71_sitl_20261222/README.md)

## 2026-12-22 · MVP03 双往复柱 71edb 离线复核（Gate 未通过）

旧记录中的 717–722 有五拍静态失败，719 已解出。717/718 的无主 pending 无法追溯到具体像素，720–722 owner 11 已确认，保留全部占格。原始 720–722 的 +1 s 可达盒全阻塞，715 起滚动即使用续段也在 722 失败。617 起干预改变视角，冻结输入无法证明闭环。723–725 无真实交接状态。cfd/029/6b 原包缺失，历史固定仅 418/426。补包 649 的 805 净距下降，518 有计时波动。不得宣称无回退或自动放行 SITL。 [取证、命令与审查](../artifacts/seed71/README.md)

## 2026-12-22 方案 A (`goal_x=5.3`) Run 1 新发现：一柱前 `static_seed` 跳过 QP 引发 `CONTINUATION` 断链

`20261222T121223Z-71edb73220ca` 中 `seq=717,718,720,721,722`（`uav=(1.84..1.99, -0.20..-0.10)`）均因 `first_fail=static_seed_intersects_occupied_or_boundary` 直接抛出、未尝试 QP 而回退 `CONTINUATION`；至 `t=72.30 s` 一柱 `id=11` 重入前向视野并向无人机运动，导致 `seq=722` 续段触发 `active_short_segment_risk` 断链（与 `goal_x=5.3` 无关）。另保留系统边界说明：**前向相机对已越过的后方回摆柱体盲区无感知**。

## 2026-12-22 验收 Run 1 (`649c0c7ed946`) 新发现：二柱后方盲区擦边（-2.50 cm）

`t=87.85 s` 后二柱（`x=3.60`）离开前向相机视野并从 `/ego_shadow/predictions` 清除（`89.0–91.0 s` 预测为空）。`t=90.50 s` 无人机已在二柱前方 `0.76 m`（`uav=(4.36, -0.06)`）减速进终点 `(4.50, 0.00)`，二柱回摆至 `(3.60, -0.46)` 时与 `0.5 m` 包络发生 `-0.0250 m` 擦边（`iris_contact_count=0`）。属**场景终点与二柱间距仅 `0.90 m` + 前向相机后方盲区**耦合问题，而非 R2 前向避障 QP 失败。

## 2026-12-22 首发槽位与磁盘前置阻断已离线修复

1. `execution_slot.py` 首发槽位 `first_slot_release_too_late` 自锁已离线修复并经独立审查 `APPROVE`（待下次桌面 SITL 复验）。
2. `tools/sitl.py check` 已新增 `5 GiB` 磁盘可用空间阻断检查。
3. Run 1 起步 `0.68 s / 3.04 mm` 确认为 PX4 测速微负伪影（`ref_vx/cmd_vx > 0` 且 `odom.x` 单调增），不改动 R2 核心。
4. Gazebo 退出 `SIGSEGV -11`（M12–M13）继续暂缓。

## 2026-12-22 阶段 C 诊断性 SITL 发现项

1. **桌面 Run 2 (`539c4b2c1eb4`) `first_slot_release_too_late` 全段锁死**：在 `execution_slot.py:113-118`，当 `previous is None` 且 ROS 定时器 `current_expected` 落后于 `now` 超过 `lead - min_lead` 时，首发槽位持续被拒且无法锚定新时隙，导致 `372/372` 周期全部拒绝、未起飞。
2. **Run 1 (`518bd8b80d8d`) 起步微倒退**：飞行段穿越双柱零停滞零倒退，但起步 `t=73.44–75.78 s` 仍有 `0.68 s / 3.04 mm` 实测微倒退。
3. **基础设施**：`gzserver` 退出 `SIGSEGV -11`（M12–M13 暂缓）。

## 2026-12-22 MVP03 双往复柱第二轮离线攻关

`029` 与 `6b` 离线滚动中断及 `governed_reference` 42/42 负速已离线解决；`6b` 起步悬停微倒退已于首发槽位（`executed_previous is None`）完成前向夹紧修复。剩余事项：（1）离线滚动为固定外部预测反事实验证，真实 SITL 视野/跟踪耦合待验证；（2）`0.45` 压测 `90/270 deg` 50 ms 抖动最小净距较紧（`+0.0147 m`），`135/315 deg` 开阔侧移达 `2.57 m`；（3）既有 14 项基线测试非通过已完成归因（7 项历史缺失夹具、5 项接口/测试漂移、1 项 `--host` 参数跳过、1 项真实旧模式隐患 `test_rolling_v6`），暂未删除；（4）Gazebo 退出 SIGSEGV（M12–M13）继续暂缓。 [报告与原始证据](../artifacts/dual_offline_r2_20261222/README.md)

## 2026-12-22 MVP03 双往复柱离线复核

两段滚动复验仍在 #756、#863 中断，6b 前三个活动候选存在首窗负速。全量单测 3 失败 5 错误，工具 2 失败 3 错误，均复现于基线。旧夹具缺失，退出 SIGSEGV 本轮未处理。 [报告与原始证据](../artifacts/dual_offline_20261222/README.md)

## 2026-12-22 论文方案 A 第二轮配对回放

旧 R2 的 S1/S3 加速度特征含未来机动信息，配对区间忽略截止，跨几何 Ours 管宽变化，旧报告仅留档。修正回放中 mn 覆盖 90.5%，S3 仅 70%。B2M/sync 在 S3 有 25/50 场有效但超时。尚缺全链路计时与独立连续安全验证。 [报告与原始记录](../artifacts/proposal_r2_audit_20261222/README.md)

## 2026-12-21 前向相机与双柱横穿

第 710 拍地图准备和预测更新期间三次拒签 publication_inputs_changed。倒退 56 个移动样本均偏出水平视野。单射线调速未证明未知区刹停。历史 T2/T3 测试夹具缺失。 [报告与证据](../artifacts/forward_multi/README.md)

## 2026-12-19 Research-MVP-03.6

三场降落后 gzserver 均返回 −11，统一验收 FAIL。alignB 有 10 次求解拒绝、1 次认证制动、2 次非 QP 复验超过预留，零超期。03.4 旧状态 677、678 仍拒绝。后续工程验收需单独定位退出异常。 [报告与证据](../artifacts/Research_MVP_03_6/README.md)

**2026-12-18 · [Research-MVP-01](../artifacts/Research_MVP_01/README.md)** 对齐横穿 7.5 s 续行耗尽，远障碍对照 14.4 s 续行端点出现非有限基函数值。 综合滚动 FAIL，SITL NOT_RUN，论文主张未验证。Step 10.14R 保留 DIAGNOSTIC_PASS + ENGINEERING_FAIL，STOPPED_ON_P1_THRESHOLD。

**2026-12-17 · [Step 10.12](../artifacts/step10_12_20261217_222102/README.md)**　`20261217T142202Z-71c416a3879b` 确认主规划 `trajectory_prepare` 尖峰已解决（P95 `4.20 ms`、max `10.73 ms`、`0` 超时），`goal_stop=PASS`、`283` 许可激活。剩余阻塞：(1) `92.565 s` `safety_tick` `odometry_clock_wait_timeout` 撤销 `cid 283` 导致 `92.602 s` `executor_ack_missing_for_continuation` 断链（`uninterrupted=false`）；(2) 真实 Gazebo+PX4+ROS 负载下严格 20 ms 备用制动仍有 `32/284` 次 `brake_solver_budget`（认证率 `88.73% < 99%`、`solve_ms` P95 `22.42 ms`、`0` 激活，`backup_execution_status=NOT_VERIFIED`）；(3) Gazebo 停机 `SIGSEGV -11` 根因仍 `NOT_VERIFIED`；(4) 真实动态冲突 C/D/E/T4 与 Step 8 严格 FAIL 保持。

**2026-12-17 · [Step 10.11](../artifacts/step10_11_20261217/README.md)**　已在离线真实重建输入上解决 Step 10.10 暴露的两项主要阻塞：(1) 参考生成 P95 降速 `5.56x–10.08x`（`0.403 / 0.530 ms`）并加入主规划早退与 `10 ms` 恢复预留（保持 `100/90/15/10 ms` 与 `<=3` 次硬合同）；(2) 三轴备用制动经严格数学等价的 `S1_scaled_3axis` 缩放后，103 代全量 `103/103` 在严格 `20 ms` 内求解（P95 `1.856 ms`、CPU 压力 P95 `2.025 ms`、max `3.447 ms`，无需非等价设计变更）。剩余未验证与阻塞项：真实 Gazebo+PX4+ROS 在线调度争抢下的实时性与备用在线可靠性（`backup_online_reliability`）仍 **`NOT_VERIFIED`**，须待授权的 Step 10.12 `T3-tracked` 在线复验；Gazebo 停机 `SIGSEGV -11` 根因仍 **`NOT_VERIFIED`**（已在 `gazebo_exit_diagnostic.md` 给出隔离 `gdb` 抓栈方案）；真实动态冲突 C/D/E/T4 与 Step 8 严格 FAIL 保持。

**2026-12-17 · [Step 10.10](../artifacts/step10_10_20261217/README.md)**　`20261217T123910Z-2ca8275853fa` 暴露两项 **MAJOR** 在线性能阻塞：(1) 周期 `846`（`84.803 s`）`trajectory_prepare` 耗时尖峰 `76.18 ms`（总 `solver_ms=93.69 ms > 90 ms`）导致 `publication_budget_exceeded` 断链（`goal_stop=false`）；(2) 真实 Gazebo+PX4+ROS 负载下严格 20 ms 备用求解失败率达 `76/103`（`73.8%`：`33 run time limit`、`27 brake_solver_budget`、`16 solved inaccurate`），释放点就绪仅 `25/102`、`0` 激活（`J9=NOT_VERIFIED_HIGH_RISK`）。Step 10.9R 统一恢复调度（周期 `774`/`818` 切换 `CONTINUATION`）与严格 3 次/20 ms 门控在线验证有效。Gazebo 停机 `SIGSEGV -11` 与真实动态冲突 C 仍未解决。

**2026-12-17 · [Step 10.9R](../artifacts/step10_9R_20261217/README.md)**　已纠偏 Step 10.9 的 6 次认证与 50 ms 备用预算偏差，恢复 3 次上限与 20 ms 共享预算并补齐统一恢复调度、强绑定静态缓存（7/7 反例）、同输入 20 ms 对照与 6000 槽压力测试，Step 10.7 套件恢复 26/26 PASS。剩余已知风险：离线 20 ms 备用尾部 P99/max 为 `13.421 / 14.129 ms`（余量 ~5.87 ms），真实 Gazebo/ROS CPU 争抢下的 20 ms 达标率与备用在线接替可靠性（J9）仍 `NOT_VERIFIED`；真实动态冲突 C、Gazebo 停机 `SIGSEGV -11` 与 Step 8 严格 FAIL 仍保持。

**2026-12-17 · [Step 10.9](../artifacts/step10_9_20261217/README.md)**　（历史记录，外部审查 `REQUEST_CHANGES`）原 6 次认证与 50 ms 异步预算偏差已在 Step 10.9R 纠偏。

**2026-12-17 · [Step 10.8](../artifacts/step10_8_20261217/README.md)**　`20261217T085421Z-8b45b232bc5b` 已验证候选 `174` 精确取消与 `175` 同槽恢复、到达目标及 `3.900 s` 授权停车、`198/198` 备用请求与桥 `seq 4..1594` 零丢包。但周期 `838`（`83.964 s`）连续 3 次复验依次遇 `publication_inputs_changed`、`publication_prediction_changed`、`publication_state_changed` 耗尽，触发断链与 `cutoff=199`；虽有 `generation=539` 已认证备用缓存，因非几何失败未触发接替。备用准备仍有 `39/200` 次 `brake_solver_budget`。备用在线可靠性、真实动态冲突 C 与 Gazebo 停机 `SIGSEGV -11` 仍未解决。

**2026-12-17 · [Step 10.7](../artifacts/step10_7_20261217/README.md)**　779 断链、备用负年龄与旧任务写回已离线修复。签前跨龄、矛盾同戳及旧回调覆盖反例已回归。快速回放 3/145、100 ms 定步 145/145 采到槽与 epoch 基础资格，不能外推在线可用率。原包末 PVA 顺序不可补证，真实桥事件、持续接替和真实冲突仍待验证。历史 T3 和 Step 8 严格 FAIL 保留。

**2026-12-17 · [Step 10.6](../artifacts/step10_6_20261217/README.md)**　78.011 s publication_state_changed 触发 cutoff 141 清双槽，78.040 HOLD，79.533 AUTO.LAND。桥末帧与取消同毫秒，回调顺序未知。131/140 次提交最新状态戳晚于释放时间且未增加备用请求，疑似负年龄异常被吞。历史等待根因及备用可靠性 NOT_VERIFIED。

**2026-12-16 · [Step 10.5 C 离线开发](../artifacts/step10_5_20261216/README.md)**　已离线修复重试净距错配、预发至出证跨龄、备用错槽和非有限状态、governed 横穿数值阻塞。10/10 次合成 OSQP 触及单次时限，原单位和终验通过，未证明收敛。锁内检查、动态撤销和 ACK 连续性需闭环核查，已发未许可轨迹必须保留。备用可靠性、历史时钟根因仍 NOT_VERIFIED。T4 预声明已有，统一入口不支持。C/D/E NOT_RUN。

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
