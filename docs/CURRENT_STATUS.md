# 多 Agent 共享知识库 · 当前状态

## 2026-12-24 高速双柱摸底

独立 MVP04-open-active-high 高速开发摸底 **0/3 FAIL**。头两场 Headless 15/19、11/19，Desktop 15/19。三场在一柱前超预算，最大实测 vx 仅 0.344 m/s。不得视为已验证 1.5 m/s 巡航。独立参数与 Stage G 离线导出已落地，专项 68/68，扩展 406 项仍 4 失败、60 错误。授权预算已用完，暂缓 S 弯优化。

[参数、全量指标、失败证据及后续方案](../artifacts/mvp04_high_1224/report.md) · [配置与证据哈希](../artifacts/mvp04_high_1224/final.sha256)

## 2026-12-24 · MVP04-open-active 视场与首段制动修复，安全验收 FAIL

[取证与独立审查](../artifacts/mvp04_visibility_1224/report.md) · [全量指标和报告](../artifacts/mvp04_visibility_1224/summary.md) · [命令与原始索引](../artifacts/mvp04_visibility_1224/commands.md)

Headless 19/19，Desktop 18/19、12/19、19/19。飞行门禁 Desktop 1/3，四场均因 gzserver 收尾 SIGSEGV 等原因总验收 FAIL。D2 一柱回摆与旋翼发生接触，最低净距 −0.1625 m，独立复审 REQUEST_CHANGES。当前补丁仅供开发，禁止据此进入 S 型塑形、提速或冻结。授权 1+3 已用尽。

更正上一条推断，bd218 倒退发生于过一柱前，晚期误差主要在 y 轴。两次历史失观均有右侧出视场证据。仅 MVP04 使用激活槽目标偏航及首跨纵向 jerk 下界。四场巡航零倒退，进入 x=2.8–3.5 m 的三场二柱均持续 observed，D2 未到达。专项 62/62，扩展套件仍有 63 项既有失败或错误。

## 2026-12-24 · `MVP04-open-active` `box_overlap_witness` 恢复链修复 + 门控验证（Headless 19/19 PASS；Desktop 1/3 止损）

已完成上一轮 3 场 Desktop 断链（`3703b523616a` `seq=542`、`0cac5fc05854` `seq=677`、`7575dcb11d66` `seq=647`）纯离线取证与最小修复：在 `dynamic_candidate_refiner.py` 的 `recover()` 中，① 当 `forward_multi=True` 时，若 `CONTINUATION` 的 `continuation_lookahead` 已为 `NOMINAL_CONFLICT`（或 `clearance_lower_bound <= latest_state_error_bound`），不再浪费提交重试次数返回注定失败的 `CONTINUATION`；② 允许 `UNCHANGED_CANDIDATE`/`DYNAMIC_CANDIDATE` 在 `full_dynamic_recheck == 'NOMINAL_CONFLICT'` 时直接触发单次 `_replan_continuation_on_reserve(..., allow_primary_conflict=True)`（未放宽任何安全/净距/全尾复核阈值）。新增 3 项恢复回归单测，全量 **59/59** 单测 PASS（`0.216 s`）。
- **Headless 1/1 (`20261224T012209Z-4b4f21abc82b`)**：**19/19 PASS**（`flight/archive/cleanup=PASS`、`worker_exit=0`、`horizontal_bypass=true`），真实水平绕双柱 `z∈[1.121, 1.304] m`、`max|y|=2.428 m`、两柱净距 **`+0.3260 / +0.5150 m`**、`contacts=0`、`track_max=0.0686 m`、**巡航零倒退**（`min_vx=+0.0137 m/s`、`reverse_s=0.0 s`）、`22` `DYNAMIC` / `35` QP、`proc p50/p95/max = 5.6/16.5/41.7 ms`（`corr95=0.5 ms`）、`RTF mean/p10/min = 0.99/0.99/0.83`、终点距 `0.011 m`、授权悬停 **`8.94 s`**。
- **Desktop 1/3 (`20261224T012455Z-bd218f3ad60e`)**：`16/19 FAIL`（`horizontal_bypass=true`、`contacts=0`、过一柱 `(-0.698, +1.086, 1.289)`、`z∈[1.256, 1.290] m`、`clears=+0.1177/+0.6506 m`、`RTF min=0.81`、`max=67.3 ms`）。`recover()` 已消除废 `CONTINUATION` 尝试，但 `seq=669`（`x=3.31 m`）因二柱 `id=9` 失检 `0.58 s` 进入 `unresolved` 膨胀至 `2.00×1.95 m` 且 `state_error_bound=0.0845 m > 0.05 m`（致 `replan` 与 `backup` 均不可行），在 Attempt 1 触发 `latest_prediction_recheck_failed:box_overlap_witness`。按止损规则立即停止（保留 Desktop 2/3、3/3 预算），主机 `blockers: []`。 [Headless 报告](../artifacts/sitl/20261224T012209Z-4b4f21abc82b/report.json) · [Desktop 1/3 报告](../artifacts/sitl/20261224T012455Z-bd218f3ad60e/report.json)

## 2026-12-23 · `MVP04-open-active` 越一柱后急刹修复 + 2× Headless / 3× Desktop 门控验收（Headless 19/19 PASS；Desktop 0/3，核池隔离生效）

已完成 `20638881ad35` `seq=620..670` 取证与最小修复：① `depth_clusters.h` / `depth_detector_node.cpp` / `visual_tracking.py` 将窄柱高度阈值参数化回默认 `2.5 m`（完整隔离 `MVP03`），仅 `mvp04_open_active_sitl.launch` 传入 `/depth_detector/max_object_height=4.0`；② `candidate_refiner.py`（严格限定 `z_bounds is not None`）修复 `aim` 对横穿二柱盲目抢柱头的侧向偏置，并在 `tracking_scale < 0.75` 时对 QP 自由加速度做温和限幅。`onboard_detector` 清洁编译通过，**43/43** 单测 PASS。授权 SITL（2× Headless + 3× Desktop 全部用毕，主机 `blockers: []`）：
- **Headless 1/2 (`20261223T095047Z-f251bab32fe9`)**：16/19 FAIL（临时硬 `vx>=0` 约束致 `156` 次 QP / `73.0 ms`、`seq=672` `box_overlap_witness`，随后移除该约束）。
- **Headless 2/2 (`20261223T095606Z-6453eb3ab840`)**：**19/19 全项 PASS**（`flight/archive/cleanup` 全 PASS、`worker_exit: 0`、`horizontal_bypass: true`），首次实现**真实水平绕过一、二两根 `3.2 m` 动态柱**（`z∈[1.254, 1.593] m`、`max|y|=2.718 m`、过一柱 `(-1.267, +1.316, 1.284)`、过二柱 `(-2.693, +0.540, 1.575)`），两柱净距 **`+0.4860 / +0.7931 m`**、`contacts=0`、`track_max=0.0572 m`、`29` 次 `DYNAMIC_CANDIDATE` / `36` 次 QP、`proc p50/p95/max = 6.2/17.2/32.7 ms`（`corr95=0.6 ms`）、`RTF mean/p10/min = 1.00/0.98/0.96`、终点距 `0.018 m`、授权悬停 **`5.66 s`**（仅残余 `0.60 s / 9.4 mm` 微倒退）。
- **Desktop 1/3–3/3 (`3703b523616a` / `0cac5fc05854` / `7575dcb11d66`)**：**0/3 PASS**（14/19、16/19、16/19）。新核池隔离彻底根治了历史 `RTF min=0.08` 与 `87–89 ms` 尖峰（3 场 `RTF min = 0.92–0.95`，Desktop 2/3 与 3/3 均水平绕过一柱且 `reverse_s=0.0 s`、`track_max=0.043/0.053 m`），但 3 场均因发布前 50 ms 预测更新命中 `latest_prediction_recheck_failed:box_overlap_witness` 断链。暂不具备进入提速阶段条件，需先解决预测刷新与发布复核竞态。 [Headless 2/2 报告](../artifacts/sitl/20261223T095606Z-6453eb3ab840/report.json)

## 2026-12-23 · MVP04 防拖影与 3.2 m 窄柱识别修复 · 20261223T092509Z-20638881ad35（16/19 FAIL，水平绕一柱成功，3× Desktop 保留）

已完成拖影墙双重根因修复：① `onboard_detector/depth_clusters.h`（及 `visual_tracking.py`）将窄柱高度上限由 `2.5 m` 提至 `4.0 m`（宽墙 `>2.0 m` 保持静态背景），恢复 `3.2 m` 柱体动态检测；② `grid_map` 新增可选参数 `clear_free_rays`（默认 `false` 隔离 `MVP03`，`MVP04-open-active` 开启），对 `raw_depth==0` 开放空射线投射 `owner=-3` 仅清自由空间。42/42 单测 PASS。Headless 1/1（`20261223T092509Z-20638881ad35`）：**16/19 PASS**，**`horizontal_bypass: true`**，静态拖影彻底归零（全程 `static=0`），`z∈[1.248, 1.289] m`、`max|y|=0.884 m`，`53` 次 `DYNAMIC_CANDIDATE`（`73` 次真实 QP、`0` 次 `CONTINUATION`），成功水平绕过一柱（`uav=(2.18, -0.70, 1.28)` vs `obs1=(2.18, +1.06)`，净距 `+0.0922 m`、`contacts=0`），真实 QP 负载下耗时 **`p50/p95/max = 8.9/25.5/37.2 ms`**（`corr95 = 0.7 ms`）。但在越过一柱后（`x=3.15 m`）因急转刹车导致跟踪误差达 `0.0899 m`、`seq=670` 触发 `latest_tracking_tube_exceeds_margin` 断链（`goal_stop/permits/uninterrupted=false`）。按止损规则停止，保留全部 3× Desktop 预算。 [报告](../artifacts/sitl/20261223T092509Z-20638881ad35/report.json)

## 2026-12-23 · MVP04 水平 S 弯三项修复验证 · 20261223T085051Z-8010a8239915（Headless 15/19 FAIL，已止损保留 3× Desktop）

已完成三项严格隔离在 `MVP04-open-active` 的最小化修复（跳过悬空青色靶标、柱高增至 `3.2 m` + 高度走廊 `z∈[0.95,1.55] m` + 水平门控 `horizontal_bypass`、`4-11` vs `12-15` 核池隔离与 `duration_s=42`），40/40 单测（含 4 项新增）PASS。第 1/1 次 Headless（`20261223T085051Z-8010a8239915`）全部三项修复生效：首图青色区鬼影体素 **`0`**（原 15–23）、`src_z0=(1.200, 1.203)`、实际高度 **`z∈[1.259, 1.295] m`**（彻底杜绝越顶）、横向绕行 `max|y|=1.222 m`、两柱净距 `+0.1173 / +2.6940 m`、`contacts=0`、耗时 `p50/p95/max = 5.8/8.0/25.6 ms`、`RTF min=0.81`。但锁平飞后暴露出新结构性阻塞：无墙开放世界中 3.2 m 动态柱体移动后因缺乏后墙深度回波清除，在静态 `collision_map` 留下永久拖影，导致 `seq=560..568` 连续 9 拍 `CONTINUATION` 并于 `seq=569` 触发 `static_reachable_set_blocked`（`goal_stop/permits/uninterrupted/horizontal_bypass=false`）。已按止损规则立即停止，保留全部 3× Desktop 预算。 [报告](../artifacts/sitl/20261223T085051Z-8010a8239915/report.json)

## 2026-12-23 · MVP04 无墙开放场景全绿闭环 · 20261223T040343Z-9f88be1abc25（18/18 PASS）

通过将 `FreeGrid.corridors()` 全图 3D 前缀和改为局部 ROI 前缀和（30-span `25 ms → 2.84 ms`、`corridor_build_ms` p95 `0.7 ms`），并微调 `MVP04-open-active` 振幅至 `1.35 m`（`period=20 s`，峰值横穿速度 `0.424 m/s`），第 3/3 次 headless SITL（`20261223T040343Z-9f88be1abc25`）达成 **18/18 全项 PASS**（`flight_status: PASS`、`archive_status: PASS`、`cleanup_status: PASS`、`worker_exit: 0`）。`339/339` governed 零失败（`64` 次 `DYNAMIC_CANDIDATE`、`74` 次 QP、`0` 次 `CONTINUATION` / `FALLBACK_BRAKE`）；两柱物理净距 **`+0.7199 m / +0.1686 m`**、`contacts: 0`、最大跟踪误差 **`0.0352 m <= 0.095 m`**；巡航零停滞零倒退（`min_vx=+0.2012 m/s`、`stall_s=0.0 s`、`reverse_s=0.0 s`）；抵达 `x=6.2 m`（最近 `0.0257 m`）并连续授权悬停 **`5.38 s`**；端到端耗时 p50/p95/p99/max **`6.88 / 23.49 / 33.09 / 39.77 ms`**。收尾 `gzserver -11` 继续暂缓，未自动启动 Desktop，已停在只读状态。 [报告](../artifacts/sitl/20261223T040343Z-9f88be1abc25/report.json)

## 2026-12-23 · MVP04 无墙开放场景二轮验收 · 20261223T033845Z-2b373103c2fa（15/18 FAIL，已止损）

已完成 `sitl_report.py` 的 `MVP04-open-active` 登记、`mvp04_open_active_sitl.launch` 关闭 `known_braking`（消除无墙开放空气 `UNKNOWN` 限速）、两柱侧向切入相位（`±1.2 rad`）及 `static_free_space.py` 3D 前缀和缓存；36/36 单测及 `7e18` 复算 PASS。唯一授权 headless 运行 `20261223T033845Z-2b373103c2fa`：**15/18 PASS**（`scenario/geometry/crossing/generator/contacts/tracking/archive/cleanup` 全绿），巡航段实现**零停滞零倒退**（`cruise min_vx=+0.089 m/s`、`stall_s=0.0 s`、`reverse_s=0.0 s`），两柱最小净距 `+0.2232 m / +2.6850 m`、最大跟踪误差 `0.0449 m`。但 `seq=802` 触发 `FALLBACK_BRAKE`，`seq=817`（`t=81.894 s`）因 `rechk=50.6 ms`（总 `86.7 ms`）触发 `latest_prediction_recheck_failed:box_overlap_witness` 断链（`goal_stop/permits/uninterrupted=false`，最近目标距 `4.707 m`）。已止损停止，未自动启动 Desktop。 [报告](../artifacts/sitl/20261223T033845Z-2b373103c2fa/report.json)

## 2026-12-23 · MVP04 无墙开放场景 · 20261223T032951Z-7e1888235973（FAIL，已止损）

已完成 `3ba` 精简取证、四项改动（`out_of_fov` 引导前向分量 `.2→.65`、`safety_tick` `active_short_segment_risk` 3 连击防抖、新建 `open_dynamic_world.world` 与 `MVP04-open-active`），36/36 单测 PASS。唯一授权 headless 运行 `20261223T032951Z-7e1888235973`：无墙世界正常加载，两柱物理净距 `+0.5792 m / +3.3185 m`、`contacts: 0`、`tracking: true`、无 `active_short_segment_risk` 误撤销，但因 `seq=764`（`t=76.592 s`）`latest_prediction_recheck_failed:box_overlap_witness` 断链（最近目标距 `5.405 m`，`stall_s=7.80 s`，`reverse_s=1.66 s`）且 `sitl_report.py` 未登记 `MVP04-open-active`（`scenario/archive` 报错），按止损规则停止，未自动启动 Desktop。 [报告](../artifacts/sitl/20261223T032951Z-7e1888235973/report.json)

## 2026-12-23 · MVP03 双往复柱 5.30 m · 20261223T000546Z-3ba4436a0335（FAIL，已止损保留 Desktop）

headless 1/1，desktop 0/1 NOT_RUN（严格止损）。15/18 PASS（`geometry: true`，一/二柱物理净距 `+0.2672 m / +1.5402 m`，`contacts: 0`，最大跟踪误差 `0.0734 m <= 0.095 m`，`archive_status: PASS`，`cleanup_status: PASS`，主机 `blockers: []`）。`seq=752..760` 连续触发 `DYNAMIC_CANDIDATE`（`qp=1..3`，耗时 `39.9..72.4 ms`，`seq=757` 回退 `CONTINUATION`）并大幅减速至反向（`cruise min_vx=-0.136 m/s`，`reverse_s=1.54 s`，`reverse_m=0.134 m`）；`t=78.484 s` 触发 `active_short_segment_risk` 撤销 `revision 333`，`seq=783`（`t=78.507 s`）因 `executor_ack_missing_for_continuation` 断链（`goal_stop/permits/uninterrupted=false`，最近目标距 `4.065 m`）。`governed`（89 次）p50/p95/p99/max `14.65/54.70/70.13/72.37 ms`（0 超 75 ms），收尾 `gzserver -11`（M12–M13 继续暂缓）。 [报告](../artifacts/sitl/20261223T000546Z-3ba4436a0335/report.json)

## 2026-12-23 · 605 第一柱离线修复 · Gate BLOCKED

605 原包首柱 −0.122839 m，失视后恒速预测漂移并超时退役。已在有界 unresolved 风险下提前引导并请求受约束 QP。固定旧观测的 C² 滚动 338/338，首柱名义 +0.295617 m、迁移残差 +0.331161 m，第二柱迁移残差 +0.566298 m，最大 31.38 ms。实际新闭环未验证。

[离线报告与原始索引](../artifacts/false605/README.md) · [独立代码审查 APPROVE，0 BLOCKER](../artifacts/false605/review.md)。cfd、029、6b 缺原包，无法确认全量无退化。0 SITL，保留 Desktop，暂停至重新审批。M12–M13 继续暂缓。

## 2026-12-22 · MVP03 双往复柱 5.30 m · 20261222T124402Z-605139765ba7（FAIL）

首轮 headless 17/18，geometry 失败，已止损。预算 headless 1/1，desktop 0/1，不自动续跑。338/338 governed，无断链或静态种子拒绝，归档与清理 PASS。 [报告与证据](../artifacts/seed71_sitl_20261222/README.md)

## 2026-12-22 · MVP03 双往复柱 71edb 离线复核（Gate 未通过）

71edb73220ca 已完成静态走廊修复与因果失视引导。617 起滚动至 722 为 106/106，723–725 反事实延拓 3/3。717–722 主候选 6/6，0 次续段，DAQP 拒绝 0/4，规划与候选复验最大 10.88 ms。代码 APPROVE，0 安全 BLOCKER。固定状态及 715 冷启动无法全通，指定历史三包缺原始输入，整体未验收。0 SITL，M12–M13 暂缓，等待审批。 [取证、命令与审查](../artifacts/seed71/README.md)

## 2026-12-22 方案 A 前移终点（`goal_x=5.3`）验收 Run 1（15/18，因一柱前 `static_seed` 冲突 + 重入触发 `active_short_segment_risk` 止损暂停 Run 2）

已仅对 `MVP03-dual-osc` 将终点移至 `[5.3, 0.0, 1.2]`（实测东墙 `x=6.0` 下 `5.50` 被 `FreeGrid` 判边界拦截，`5.30` 合法且留 `0.20 m` 东墙余量与 `0.90 m` 二柱清出距离）。`31/31` 单测 PASS，R2 与感知哈希未变。Run 1（`20261222T121223Z-71edb73220ca`，headless，`1/2` 预算）：`15/18` PASS（`geometry: true`，双柱净距 `+0.1588 m / +1.2576 m`，`contacts: 0`，`tracking: 0.0513 m <= 0.095 m`，`archive: PASS`，`governed` p50/p95/max `10.32/15.86/32.14 ms`）；`seq=717,718,720,721,722` 在一柱前（`uav=1.84..1.99`）因 `first_fail=static_seed_intersects_occupied_or_boundary` 未进 QP 而回退 `CONTINUATION`，至 `t=72.30 s` 一柱 `id=11` 重入视野触发 `active_short_segment_risk` 断链（`goal_stop/permits/uninterrupted=false`）。已按门禁止损暂停 Run 2（`1/2` 保留），`gzserver -11`，主机 `blockers: []`，磁盘剩余 `20G`。

## 2026-12-22 完整验收 SITL Run 1（17/18 PASS，因二柱后方盲区擦边 -2.5 cm 止损暂停 Run 2）

`20261222T115729Z-649c0c7ed946`（headless `MVP03-dual-osc`，预算 `1/2`）：**17/18 项检查 PASS**，`goal_stop: true`（连续授权悬停 **`6.88 s`**，最近目标距 **`0.0082 m`**，末端误差 `0.0128 m`），`first_break: null`、`bridge_stops: []`、`iris_contact_count: 0`、`archive_status: PASS`、最大跟踪误差 **`0.0785 m <= 0.095 m`**、`max|y|=0.716 m`、巡航零停滞零倒退、`qp=43`、`daqp_rejected_-1=0`、`fast_pred_refresh=5 (5/5 err=None)`、`governed` p50/p95/max `5.89/34.10/66.09 ms`（0 超 75 ms）。**唯一失败项 `geometry: false`**：第二柱物理净距 `-0.0250 m`（发生于 `t=90.50 s`，无人机已在 `x=4.36 m` 越过二柱 `x=3.60 m` 后减速进终点；二柱早在 `87.85 s` 即离开前向相机视野，`89.0–91.0 s` 预测列表为空）。已按止损规则暂停 Run 2（`1/2` 保留），`gzserver -11`，主机 `blockers: []`，磁盘剩余 `20G`。

## 2026-12-22 首发槽位滞后修复、磁盘前置检查与 Run 1 起步归因（离线 Gate PASS）

已完成纯离线最小修复（0 SITL，R2 核心与感知/配置 100% 未改）：（1）`execution_slot.py` 仅对未激活首发槽位（`previous is None`）增加整周期滞后重锚定与持续相位滞后恢复，保留 `self.min_lead` 与已激活态全部连续性校验；（2）`tools/sitl.py inspect_host()` 增加 `5 GiB` 可用空间前置阻断检查（当前根分区剩余 `19G`，`blockers: []`）；（3）Run 1 起步段 `0.68 s / 3.04 mm` 诊断确认为 `ref_vx/cmd_vx` 全程严格为正、`odom.position.x` 单调递增，仅两段 PX4 测速微负（`73.44–73.71 s` 悬停残余 + `75.48–75.78 s` `known_braking` 减速滞后）。31/31 单测 PASS，独立审查 **`APPROVE`（0 BLOCKER）**。等待批复下一轮 1 次 headless + 1 次 desktop 完整 18/18 验收预算。

## 2026-12-22 阶段 C 诊断性 SITL 完成（2/2 预算已用完，只读停止）

- **Run 1 (`20261222T112557Z-518bd8b80d8d`, headless)**: 飞行段零故障穿越双往复柱（`161/161` 连续激活、`first_break: null`、`bridge_stops: []`、`iris_contact_count: 0`，双柱最小净距 `+0.2158 m / +0.2520 m`，跟踪误差 max `0.0621 m <= 0.095 m`，`max|y|=0.547 m`，巡航零停滞零倒退，在线规划 p50/p95/max `14.83/26.55/32.62 ms`，`daqp_rejected_-1=0/65`，`0` 超预算），于 `t=89.339 s`（距目标 `0.493 m`）因根分区剩余 `994M < 1G` 触发 `rosbag record` 停录（`CAPTURE_EXIT 2`）。
- **Run 2 (`20261222T113743Z-539c4b2c1eb4`, desktop)**: 磁盘已恢复至 `19G`，但全段 `372/372` 释放均在起飞前被 `execution_slot.py:118` `first_slot_release_too_late` 拒绝（`0` 运动、`0` QP、`0` 碰撞）。两次运行 `gzserver` 退出均仍 `SIGSEGV -11`（M12–M13），主机清理 `blockers: []`。预算 `2/2` 已用完，等待下一步审批。

## 2026-12-22 阶段 C 诊断性 SITL 第 1 次（headless）因磁盘不足提前停录，第 2 次 desktop 暂停

Run 1（`20261222T112557Z-518bd8b80d8d`，headless `MVP03-dual-osc`）飞行段零故障穿越双柱：`161/161` 连续候选激活、`first_break: null`、`bridge_stops: []`、`iris_contact_count: 0`，双柱最小净距 `+0.2158 m / +0.2520 m`，最大跟踪误差 `0.0621 m <= 0.095 m`，最大 `|y|=0.547 m`，巡航 `stall_s=0.0 / reverse_s=0.0`，在线规划 p50/p95/max `14.83/26.55/32.62 ms`、`daqp_rejected_-1=0/65`、`0` 超预算。但 `t=89.339 s`（距目标 `0.493 m`）因 `/` 分区可用空间低于 `1G`（`994M`），`rosbag record` 自动停录（`CAPTURE_EXIT 2`），未录到目标悬停。`gzserver` 退出仍 `SIGSEGV -11`（M12–M13），清理后 `blockers: []`。已按止损规则暂停第 2 次 desktop（预算 `1/2` 已用、`1/2` 保留），待用户清理磁盘空间后决策。

## 2026-12-22 MVP03 双往复柱第二轮离线攻关（早选路与零倒退）

离线 Gate PASS，独立只读审查 APPROVE（0 BLOCKER）。`029`（自 74.0 s）32/32 连续通过（最小净距 `+0.0854 m`，最大 `|y|=0.695 m`，max `19.18 ms`）；`6b`（自 83.0 s）36/36 连续通过（最小净距 `+0.1822 m`，最大 `|y|=0.548 m`，max `14.14 ms`）。426 周期固定快照合法 `418/426`，DAQP `-1` `3/122`，p50/p95/max `3.68/12.53/23.08 ms`。`0.45` 与 `0.60` 多相位压测均 `16/16` 零停滞零倒退通过，无冲突对照 0 QP / `0.0000 m`。专项测试 15/15 PASS，全量回归零新增失败，35/35 保护文件未改。SITL NOT_RUN（0 次），待审批 1 次 headless + 1 次 desktop 诊断性 SITL。 [报告与原始证据](../artifacts/dual_offline_r2_20261222/README.md)

## 2026-12-22 MVP03 双往复柱离线复核

M1–7、M11、M14 离线修复完成，Gate FAIL。目标刷新竞态复现通过。426 个活动输入中，最新几何复核前后均为 415 个。续段安全阻断经复审解除。SITL NOT_RUN。 [报告与原始证据](../artifacts/dual_offline_20261222/README.md)

## 2026-12-22 论文方案 A 第二轮配对回放

第二轮 D_alloc 修正输入并重放 600 场，17 项测试 PASS。扫掠 Bézier 下全尝试及时率 Ours 36.5%、B2M 43%、B6 40%。C2 开发增益 FAIL，独立审查仅认可开发诊断，正式门槛仍 BLOCKED。 [报告与原始记录](../artifacts/proposal_r2_audit_20261222/README.md)

## 2026-12-21 前向相机与双柱横穿

前向航向与双柱有限视野离线回放 PASS（197/197 段）。双柱 SITL FAIL，首柱前许可中断。1/1 次已用，未进入正式校准或测试。 [报告与证据](../artifacts/forward_multi/README.md)

## 2026-12-19 Research-MVP-03.6

同版 origB、alignB、C 均完成 4.5 m 授权停点。指定 Python 测试 91/91，C++ 检查 207/207。最小飞行闭环 PASS，统一工程验收 FAIL。未验证论文贡献。 [报告与证据](../artifacts/Research_MVP_03_6/README.md)

**2026-12-18 · [Research-MVP-01](../artifacts/Research_MVP_01/README.md)** 原始横穿离线到达，对齐横穿单窗通过、滚动失败。 综合滚动 FAIL，SITL NOT_RUN，论文主张未验证。Step 10.14R 保留 DIAGNOSTIC_PASS + ENGINEERING_FAIL，STOPPED_ON_P1_THRESHOLD。

**2026-12-17 · [Step 10.12](../artifacts/step10_12_20261217_222102/README.md)**　单次 `T3-tracked` 在线复验（`20261217T142202Z-71c416a3879b`）**`flight_status=FAIL`、`step8_strict=FAIL`（`exit_code=1`）**，独立 `reviewer` 签署 **`APPROVE_RECORD_AS_DIAGNOSTIC_FAIL`**。Step 10.11 主规划实时性优化在线全面见效：`trajectory_prepare`（422 周期）P50 `1.89 ms`、P95 **`4.20 ms`**（达标 `<=15 ms`）、P99 **`8.60 ms`**（达标 `<=25 ms`）、max **`10.73 ms`**（对比 Step 10.10 `76.18 ms`），`0` 超 `30 ms`、`0` `publication_budget_exceeded`、`0` `deadline_miss`、缓存命中 `282/283`，`283` 连续许可与激活、`closest_goal_distance_m=0.00598 m`、**`goal_stop=PASS`**、`0` 未授权 PVA、`max_attempts=3`。但 `92.565 s` `safety_tick` 触发 `odometry_clock_wait_timeout` 撤销 `cid 283`，导致 `92.602 s`（周期 `924`）发生 `executor_ack_missing_for_continuation` 断链（`uninterrupted=false`）。备用制动 `S1_scaled_3axis` 认证率由 `26.2%` 提升至 **`252/284 (88.73%)`**、释放就绪 **`240/282 (85.11%)`**、`0` `solved inaccurate`、`0/27` 超 `20 ms` 误认证，但受在线负载影响仍有 `32` 次 `brake_solver_budget`（`solve_ms` P95 `22.42 ms`、P99 `29.93 ms`），未发生在线备用激活（`backup_execution_status=NOT_VERIFIED`）。Gazebo 仍于 `SIGINT` 后 `204.3 ms` `SIGSEGV -11`（根因 `NOT_VERIFIED`）。A/B 原限定 PASS，T3-tracked FAIL，真实 C/D/E/T4 NOT_RUN，`DEVELOPMENT`，`D_alloc` 13 条，正式 NOT_READY。

**2026-12-17 · [Step 10.11](../artifacts/step10_11_20261217/README.md)**　真实输入驱动的规划实时性修复、预算感知恢复与 20 ms 备用制动优化 **`OFFLINE_PASS`**，独立只读 `reviewer` 签署 **`APPROVE`** 与 **`CONDITIONAL_GO_FOR_STEP10_12`**（零 BLOCKER）。从 Step 10.10（`20261217T123910Z-2ca8275853fa`）重建 `103/103` 参考周期（`max_err=0.0`）与 `102/103 EXACT + 1/103 PARTIAL` 备用代次：(1) `tracking_reference.py` 不可变几何键控缓存与标量递推使参考生成 P95 单线程 `2.240->0.403 ms`（`5.56x`）、4 线程 CPU 压力 `5.339->0.530 ms`（`10.08x`），数值等价 `max_err=1.25e-13 <= 1e-8`；(2) `candidate_refiner.py` / `dynamic_candidate_refiner.py` 在既有 `100/90/15/10 ms` 与 `<=3` 次认证硬合同内预留 `10 ms` 恢复预算并加入提前退出检查点，模拟周期 `846` 卡顿于 `66.59 ms` 提前退出并以 `CONTINUATION` 于 `67.24 ms` 完成（距 `90 ms` 余量 `22.76 ms`）；(3) `tracking_brake.py` 采用数学等价对角变量平衡与行归一化（`S1_scaled_3axis`，保持 `eps=1e-7`、`polishing=True`、`status_val==1` 与严格 `20 ms` 三轴共享预算），103 代全量 `103/103 (100%)` 求解成功，P50 `7.896->1.419 ms`、P95 `11.024->1.856 ms`、P99 `16.198->2.058 ms`、max `3.041 ms`（CPU 压力 P95 `2.025 ms`、max `3.447 ms`），原单位残差 `1.11e-16`、终端 `v/a` 误差 `9.43e-14`，无需非等价设计变更；(4) 综合 Python `276/276`、Step 10.7 `26/26`、Step 10.9R `13/13`、Step 10.11 `4/4`、预算恢复 `7/7`、治理 `8/8`、C++ `207/207`、6000 槽压力测试（`5990/5990` 提交、`10/10` 拒绝、`0` 未授权 PVA）全量 PASS；`gazebo_exit` 根因保持 `NOT_VERIFIED`。未启动 SITL；历史 `T3-tracked` FAIL、真实 C/D/E/T4 NOT_RUN、备用在线 NOT_VERIFIED、Step 8 严格 FAIL、`DEVELOPMENT`、`D_alloc` 12 条、正式 NOT_READY 保持。

**2026-12-17 · [Step 10.10](../artifacts/step10_10_20261217/README.md)**　单次 `T3-tracked` 在线复验（`20261217T123910Z-2ca8275853fa`）**`flight_status=FAIL`、`step8_strict=FAIL`（`exit_code=1`）**，独立 `reviewer` 签署 `APPROVE_RECORD_AS_DIAGNOSTIC_FAIL`。Step 10.9R 统一恢复调度在线验证通过（周期 `774` `cid 31` 与 `818` `cid 75` 两次双次竞争均切换 `CONTINUATION` 于第 3 次提交激活），`max_attempts=3`、静态缓存命中 `6` 次、`0` 未授权 PVA、严格 20 ms 门控 `0/74` 超限误认证；但周期 `846`（`84.803 s`）因 `trajectory_prepare=76.18 ms`（总 `solver_ms=93.69 ms`）触发 `publication_budget_exceeded` 断链（`goal_stop=false`，`exact_output_matches=407/408`），且真实在线负载下 20 ms 备用求解失败率达 `76/103`（`73.8%`）。A/B 原限定 PASS，T3-tracked FAIL，真实 C/D/E/T4 NOT_RUN，备用在线 NOT_VERIFIED（`J9=NOT_VERIFIED_HIGH_RISK`），`DEVELOPMENT`，`D_alloc` 12 条，正式 NOT_READY。

**2026-12-17 · [Step 10.9R](../artifacts/step10_9R_20261217/README.md)**　针对外部审查对 Step 10.9 的 `REQUEST_CHANGES` 完成纠偏与离线验收补全：**恢复 3 次完整提交认证上限与 20 ms 三轴共享备用预算（同步/异步）**，实现统一时隙级恢复调度、事务局部不可变静态认证缓存（7/7 反例 PASS）、备用 20 ms 数学等价优化（同输入 P50 `1.507->1.014 ms`、P95 `1.727->1.413 ms`，但 P99/max 为 `13.421/14.129 ms` 且在线争抢未验证）及 **6000 槽连续执行压力测试 PASS**（`5990/5990` 提交、`10/10` 故障拒绝、`max_attempts=3`、`0` 未授权 PVA）。综合 Python 276/276、Step 10.7 冻结套件 **26/26**、C++ 207 断言、治理 8/8 全量 PASS，I1–I12 与 J1–J8/J10 PASS（J9 在线 NOT_VERIFIED）。独立 `reviewer` 签署 **`APPROVE`** 与 **`CONDITIONAL_GO_FOR_STEP10_10`**。未启动 SITL；历史 `T3-tracked` FAIL、真实 C/D/E/T4 NOT_RUN、备用在线 NOT_VERIFIED、Step 8 严格 FAIL、`DEVELOPMENT`、`D_alloc` 11 条、正式 NOT_READY 保持。

**2026-12-17 · [Step 10.9](../artifacts/step10_9_20261217/README.md)**　（历史记录，已被外部审查判定 `REQUEST_CHANGES` 并由 Step 10.9R 纠偏）原离线修复将认证上限放宽至 6 次、异步备用预算扩至 50 ms，Step 10.7 套件 25/26。原归档保留不改写。

**2026-12-17 · [Step 10.8](../artifacts/step10_8_20261217/README.md)**　Antigravity 接管并执行唯一一次 `T3-tracked`（`20261217T085421Z-8b45b232bc5b`），**`flight_status=FAIL`（`exit_code=1`）**。到达目标（`0.00670 m`）并连续授权停车 `3.900 s`（`goal_stop=true`），`81.526 s` 候选 `174` 精确取消与同槽 `175` 恢复通过，备用请求 `198/198`（`149/198` 释放时 `slot_epoch_eligible`），桥事件 `seq 4..1594` 零丢包、`0` 未授权 PVA；但周期 `838`（`83.964 s`）连续 3 次发布复验遇输入/预测/状态变化断链，触发 `cutoff=199` 与桥 `HOLD`。A/B 原限定 PASS，真实动态冲突 C、D/E、T4 均 NOT_RUN，备用在线可靠性 NOT_VERIFIED，Step 8 严格 FAIL（开发许可第 7 项 FAIL），DEVELOPMENT，D_alloc 11 条，正式 NOT_READY。

**2026-12-17 · [Step 10.7](../artifacts/step10_7_20261217/README.md)**　C 提交与执行链 OFFLINE_PASS，独立复审 APPROVE。145 个连续后继、14 次竞争原槽恢复，另有一次受控制动模拟激活。A、B 原限定 PASS。T3-tracked 历史 FAIL，真实 C、D/E NOT_RUN，备用在线 NOT_VERIFIED，Step 8 严格 FAIL，DEVELOPMENT，D_alloc 10 条，正式 NOT_READY。未新增仿真。

**2026-12-17 · [Step 10.6](../artifacts/step10_6_20261217/README.md)**　单次 T3-tracked 前置 FAIL，reviewer REQUEST_CHANGES。周期 779 预发后状态更新，拒绝 140 并撤销 139，授权停车 0 s。A、B 原有限 PASS，C 离线保留，真实 C/D/E NOT_RUN。Step 8 严格 FAIL，条件 7 不满足。Step 9 DEVELOPMENT 登记 10 条，正式 NOT_READY。

**2026-12-16 · [Step 10.5 C 离线开发](../artifacts/step10_5_20261216/README.md)**　DEVELOPMENT，D_alloc 9 条。合成横穿已验证动态约束改变普通解，名义连续净距下界由 −0.07583 m 变为约 +0.09586 m。reviewer APPROVE 仅限离线增量和申请一次 T3-tracked。A 短时低速 PASS，B 仅上次短时 T2 PASS，C/D/E NOT_RUN。Step 8 严格 FAIL、开发 CONDITIONAL，Step 9 开发治理 PASS，正式 NOT_READY。未启动仿真。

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
