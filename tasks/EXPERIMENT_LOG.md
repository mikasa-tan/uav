# 实验日志与原始证据索引

## 2026-12-24 高速双柱摸底

MVP04-open-active-high，ee584b5 加工作区差异，1.5 m/s、2/2/1 m/s²、6 m/s³，周期 5.654867 s。串行 H1 20261224T052309Z-cbce5106db04、H2 20261224T052556Z-d1dbb9f56601、D1 20261224T052851Z-7c7c4ce2436f，全部 FAIL。自动 viz 3/3，量化及换柱关联修复后离线复导 1691/1713/1450 行，保留原件。独立复审导出 APPROVE，闭环未通过。

[参数、全量指标、失败证据及后续方案](../artifacts/mvp04_high_1224/report.md) · [配置与证据哈希](../artifacts/mvp04_high_1224/final.sha256)

## 2026-12-24 · MVP04-open-active 视场与首段制动修复，安全验收 FAIL

[取证与独立审查](../artifacts/mvp04_visibility_1224/report.md) · [全量指标和报告](../artifacts/mvp04_visibility_1224/summary.md) · [命令与原始索引](../artifacts/mvp04_visibility_1224/commands.md)

基线 ee584b5 + 脏工作区，增量 change.patch 与 hashes 见证据目录。专项 59+3 PASS，扩展 397→400，3 失败与 60 错误名称相同。52 拍离线 C² 对照负槽 16→0，实际四场巡航零倒退。D1 outputs 失败，未触发指定止损。D2 一柱接触，D3 同配置完成，未追加重试。飞行验收 Desktop 1/3，总验收 0/3。独立复审 REQUEST_CHANGES，安全 BLOCKER。科研验收 NOT_RUN。



飞行、仿真退出与监督器总状态分列。净距单位 m，过柱快照取 (无人机 y, 柱 y, 无人机 z)，横向绝对值与高度取实际输出区间。

|模式 / 报告|检查|飞行 / gz退出 / 总状态|两柱净距|接触记录|跟踪峰值|一柱 / 二柱|z 范围 / 最大绝对 y|动态 / QP|巡航最低速度 / 停滞 / 倒退|RTF 均值 / p10 / 最低|规划 p50 / p95 / max (走廊 p95) ms|终点距 / 授权悬停 s|
|---|---|---|---|---|---|---|---|---|---|---|---|---|
|[H 20261224T015251Z-a0154c217c3f](../artifacts/sitl/20261224T015251Z-a0154c217c3f/report.json)|19/19|PASS/FAIL/FAIL|0.493/0.409|0|0.079|(-1.171/1.191/1.289) / (-1.978/0.807/1.277)|1.248/1.296/2.422|69/94|0.060/0.000/0.000|0.989/0.983/0.793|8.855/26.570/39.055 (0.655)|0.023/12.160|
|[D1 20261224T015519Z-dced2b5d611d](../artifacts/sitl/20261224T015519Z-dced2b5d611d/report.json)|18/19|FAIL/FAIL/FAIL|0.161/0.329|0|0.067|(-0.631/0.941/1.288) / (-0.488/1.315/1.264)|1.257/1.310/0.967|100/234|0.016/1.600/0.000|0.991/0.980/0.796|9.452/29.937/60.937 (0.817)|0.016/8.320|
|[D2 20261224T015758Z-f59632846880](../artifacts/sitl/20261224T015758Z-f59632846880/report.json)|12/19|FAIL/FAIL/FAIL|-0.163/1.581|9|0.050|(0.173/1.130/1.312) / 未过|1.256/1.321/0.293|44/67|0.028/0.600/0.000|0.980/0.972/0.774|16.139/32.004/48.788 (0.710)|3.634/0.000|
|[D3 20261224T020052Z-3af86be2ce48](../artifacts/sitl/20261224T020052Z-3af86be2ce48/report.json)|19/19|PASS/FAIL/FAIL|0.476/0.462|0|0.068|(-1.177/1.158/1.258) / (-1.944/0.797/1.278)|1.244/1.292/2.359|68/86|0.031/0.520/0.000|0.992/0.981/0.788|9.900/22.997/60.658 (0.628)|0.014/13.580|

## 2026-12-24 · `MVP04-open-active` `box_overlap_witness` 恢复链修复 + 门控验证（Headless 1/1 PASS；Desktop 1/3 FAIL 止损）

- **单测**：新增 `test_submission_recheck_recovery.py`（3 项），全量 **59/59** 单测 PASS（`0.216 s`，含 `test_mvp036.py` 13 项）；无 C++ 改动。
- **Headless 1/1 (`20261224T012209Z-4b4f21abc82b`)**：**`19/19 PASS`**（`flight/archive/cleanup=PASS`、`worker_exit=0`、`horizontal_bypass=true`）。过一柱 `(-1.329, +1.329, 1.262)`、过二柱 `(-2.263, +1.389, 1.142)`；`z∈[1.121, 1.304] m`、`max|y|=2.428 m`；两柱净距 **`+0.3260 / +0.5150 m`**、`contacts=0`、`track_max=0.0686 m`；`22` `DYNAMIC` / `35` QP / `0` `CONTINUATION`；巡航 `min_vx=+0.0137 m/s`、`stall=0.76 s`、**`reverse=0.0 s`**；耗时 `p50/p95/max = 5.6/16.5/41.7 ms`（`corr95=0.5 ms`）；`RTF mean/p10/min = 0.99/0.99/0.83`；终点距 `0.011 m`、授权悬停 **`8.94 s`**。 [报告](../artifacts/sitl/20261224T012209Z-4b4f21abc82b/report.json)
- **Desktop 1/3 (`20261224T012455Z-bd218f3ad60e`)**：`16/19 FAIL`（`goal_stop/permits/uninterrupted=false`、`horizontal_bypass=true`、`contacts=0`）。过一柱 `(-0.698, +1.086, 1.289)`、未过二柱；`z∈[1.256, 1.290] m`、`max|y|=0.839 m`；两柱净距 `+0.1177 / +0.6506 m`、`track_max=0.0718 m`；`58` `DYNAMIC` / `124` QP / `3` `CONTINUATION`；巡航 `min_vx=-0.152 m/s`、`stall=0.32 s`、`reverse=2.02 s`；耗时 `p50/p95/max = 12.1/32.4/67.3 ms`（`corr95=4.8 ms`）；`RTF mean/p10/min = 0.99/0.97/0.81`；`seq=669`（`x=3.31 m`）因二柱 `id=9` `unresolved` 膨胀至 `2.00×1.95 m` 且 `state_error_bound=0.0845 m` 触发 `latest_prediction_recheck_failed:box_overlap_witness`。按止损规则停止，保留 Desktop 2/3、3/3 预算，主机 `blockers: []`。 [报告](../artifacts/sitl/20261224T012455Z-bd218f3ad60e/report.json)

## 2026-12-23 · `MVP04-open-active` 越一柱急刹修复 + 2× Headless / 3× Desktop 门控验证（Headless 19/19 PASS；Desktop 0/3）

- **编译与单测**：`onboard_detector` 清洁编译通过；**43/43** 专项与新增单测 PASS（`0.126 s`，含 `test_default_max_height_preserves_mvp03_2p5m_cutoff`）。
- **Headless 1/2 (`20261223T095047Z-f251bab32fe9`)**：`16/19 FAIL`（`goal_stop/permits/uninterrupted=false`，临时硬 `vx>=0` 约束引发 `156` 次 QP、`proc p50/p95/max = 10.4/45.5/73.0 ms`、`corr95=4.3 ms`、`seq=672` `box_overlap_witness`、`cruise min_vx=-0.139 m/s`、`reverse_s=1.82 s`）。移除该硬约束后进入 Headless 2/2。 [报告](../artifacts/sitl/20261223T095047Z-f251bab32fe9/report.json)
- **Headless 2/2 (`20261223T095606Z-6453eb3ab840`)**：**`19/19 PASS`**（`flight/archive/cleanup=PASS`、`worker_exit=0`、`horizontal_bypass: true`）。真实水平穿过两柱：`z∈[1.254, 1.593] m`、`max|y|=2.718 m`、过一柱 `(-1.267, +1.316, 1.284)`、过二柱 `(-2.693, +0.540, 1.575)`；两柱净距 **`+0.4860 / +0.7931 m`**、`contacts=0`、`track_max=0.0572 m`；`29` 次 `DYNAMIC_CANDIDATE` / `36` 次 QP / `0` 次 `CONTINUATION`；耗时 `p50/p95/max = 6.2/17.2/32.7 ms`（`corr95=0.6 ms`）；`RTF mean/p10/min = 1.00/0.98/0.96`；`cruise min_vx=-0.023 m/s`、`stall=0.54 s`、`reverse=0.60 s (9.4 mm)`；终点距 `0.018 m`、授权悬停 **`5.66 s`**。 [报告](../artifacts/sitl/20261223T095606Z-6453eb3ab840/report.json)
- **Desktop 1/3 (`20261223T100220Z-3703b523616a`)**：`14/19 FAIL`（`seq=542` 起飞初段 `latest_prediction_recheck_failed:box_overlap_witness`，`qp=0`、`proc p50/p95/max = 5.9/9.3/15.8 ms`、`RTF mean/p10/min = 0.99/0.95/0.95`、`contacts=0`）。 [报告](../artifacts/sitl/20261223T100220Z-3703b523616a/report.json)
- **Desktop 2/3 (`20261223T100457Z-0cac5fc05854`)**：`16/19 FAIL`（`horizontal_bypass: true`，水平绕过一柱 `(-0.998, +1.153, 1.290)`、`z∈[1.262, 1.300] m`、`clears=+0.3782/+0.6694 m`、`contacts=0`、`track_max=0.0435 m`、`cruise min_vx=+0.031 m/s`、`reverse=0.0 s`、`56` `DYNAMIC`/ `86` QP、`proc p50/p95/max = 13.3/33.2/71.1 ms`、`corr95=4.7 ms`、`RTF mean/p10/min = 0.99/0.96/0.92`，于 `seq=677` `x=3.34 m` 触发 `box_overlap_witness` 断链）。 [报告](../artifacts/sitl/20261223T100457Z-0cac5fc05854/report.json)
- **Desktop 3/3 (`20261223T100738Z-7575dcb11d66`)**：`16/19 FAIL`（`horizontal_bypass: true`，水平绕过一柱 `(-0.726, +1.351, 1.408)`、`z∈[1.257, 1.425] m`、`clears=+0.5400/+0.8901 m`、`contacts=0`、`track_max=0.0527 m`、`cruise min_vx=+0.095 m/s`、`stall=0.0 s`、`reverse=0.0 s`、`51` `DYNAMIC`/ `66` QP、`proc p50/p95/max = 15.9/33.3/66.2 ms`、`corr95=4.4 ms`、`RTF mean/p10/min = 0.99/0.95/0.93`，于 `seq=647` `x=3.26 m` 触发 `box_overlap_witness` 断链）。主机复查 `blockers: []`，`gzserver -11` 继续暂缓。 [报告](../artifacts/sitl/20261223T100738Z-7575dcb11d66/report.json)

## 2026-12-23 · `MVP04-open-active` 防拖影与 3.2 m 窄柱识别修复（1× Headless 16/19 FAIL 止损，Desktop 0/3 保留）

- **编译与单测**：`onboard_detector` / `plan_env` / `ego_planner` 清洁编译通过；**42/42** 单测 PASS（含新增 `test_mvp04_open_space_clear.py` 2 项）。
- **Headless 1/1 (`20261223T092509Z-20638881ad35`)**：**`16/19 PASS`**（`horizontal_bypass: true`、`geometry: true`、`contacts: 0`、`archive: PASS`、`cleanup: PASS`）。静态拖影全程 `static=0`（`first=(0,0,0)`、`peak=(798,0,798)`、`last=(11,0,11)`）；`src_z0=(1.200, 1.206)`、`z∈[1.248, 1.289] m`、`max|y|=0.884 m`；过一柱 `(uav_y=-0.704, obs_y=+1.056, uav_z=1.281)`，一/二柱净距 **`+0.0922 / +0.6550 m`**；`53` 次 `DYNAMIC_CANDIDATE`（`73` 次 QP、`0` 次 `CONTINUATION`/`FALLBACK_BRAKE`）；耗时 `p50/p95/max = 8.9/25.5/37.2 ms`（`corr95 = 0.7 ms`、`corr_max = 5.4 ms`）；`RTF mean/p10/min = 0.99/0.94/0.49`。失败项：`goal_stop/permits/uninterrupted=false`（`seq=670` `x=3.15 m` 触发 `latest_tracking_tube_exceeds_margin`，`track_max=0.0899 m`，`cruise min_vx=-0.136 m/s`、`reverse_s=1.76 s`）。按止损规则停止，保留全部 3× Desktop 预算，主机 `blockers: []`。 [报告](../artifacts/sitl/20261223T092509Z-20638881ad35/report.json)

## 2026-12-23 · `MVP04-open-active` 水平 S 弯三项修复验证（1× Headless FAIL 止损，Desktop 0/3 保留）

- **离线回归**：40/40 单测 PASS（含新增 `test_mvp04_horizontal_corridor.py` 4 项），空运行 `20261223T085050Z-9feb43a0f850` PASS。
- **Headless 1/1 (`20261223T085051Z-8010a8239915`)**：`15/19 FAIL`（`goal_stop/permits/uninterrupted/horizontal_bypass=false`）。青色区残留体素 **`0`**、`src_z0=(1.200, 1.203)`、实际高度 **`z∈[1.259, 1.295] m`**、`max|y|=1.222 m`、一/二柱净距 `+0.1173 / +2.6940 m`、`contacts=0`、最大跟踪误差 `0.0545 m`、巡航 `min_vx=+0.182 m/s`（`stall=0`、`reverse=0`）、`RTF mean/p10/min = 0.99/0.96/0.81`、耗时 `p50/p95/max = 5.8/8.0/25.6 ms`（`corr95=0.0 ms`）。因无墙开放空间中动态柱体在静态占据图留下不可清除拖影，`seq=569` 触发 `static_reachable_set_blocked`（`56 UNCHANGED + 9 CONTINUATION + 1 REJECTED`，`0` 次 `DYNAMIC_CANDIDATE`）。按止损规则停止，未消耗 Desktop 预算。 [报告](../artifacts/sitl/20261223T085051Z-8010a8239915/report.json)

## 2026-12-23 · `MVP04-open-active` 全链路瓶颈根治（3/3 预算，Run 3 达成 18/18 PASS）

- **Run 1 (`20261223T035816Z-f4a9da0cb460`)**：`17/18 PASS`（`goal_stop/permits/uninterrupted=true`，`318/318` governed，p50/p95/max `9.8/28.7/37.1 ms`，`cruise min_vx=+0.144 m/s`、`stall=0`、`reverse=0`，一/二柱净距 `-0.0057 m / +0.3336 m`，仅一柱越后回摆 `-5.7 mm`）。 [报告](../artifacts/sitl/20261223T035816Z-f4a9da0cb460/report.json)
- **Run 2 (`20261223T040113Z-27f69267117f`)**：`15/18 FAIL`（`period=24 s`，p50/p95/max `5.8/14.6/26.3 ms`，一/二柱净距 `+0.0262 m / +2.5488 m`，`seq=697` `static_reachable_set_blocked`）。 [报告](../artifacts/sitl/20261223T040113Z-27f69267117f/report.json)
- **Run 3 (`20261223T040343Z-9f88be1abc25`)**：**`18/18 PASS`**（`flight_status=PASS`、`archive_status=PASS`、`cleanup_status=PASS`、`worker_exit=0`，`period=20 s / amp=1.35 m`）。`339/339` governed 零失败（`176 UNCHANGED + 64 DYNAMIC + 99 GOAL_HOLD`，`74` 次 QP，`0` 次 `CONTINUATION`/`FALLBACK_BRAKE`）；一/二柱物理净距 **`+0.7199 m / +0.1686 m`**、`contacts=0`、最大跟踪误差 **`0.0352 m <= 0.095 m`**；巡航 `min_vx=+0.2012 m/s`、`stall_s=0.0 s`、`reverse_s=0.0 s`；目标最近距 `0.0257 m`、授权悬停 **`5.38 s`**；耗时 p50/p95/p99/max **`6.88 / 23.49 / 33.09 / 39.77 ms`**（`corridor_build_ms` p95 `0.7 ms`）；主机 `blockers: []`，收尾 `gzserver -11`。 [报告](../artifacts/sitl/20261223T040343Z-9f88be1abc25/report.json)

## 2026-12-23 · `MVP04-open-active` 二轮验收 · 20261223T033845Z-2b373103c2fa（15/18 FAIL，已止损）

headless 1/1，desktop NOT_RUN。36/36 单测 PASS，`7e18` `sitl_report` 复算 PASS，空运行 `20261223T033833Z-b93040042132` PASS。正式 headless：**15/18 PASS**（`scenario/geometry/crossing/generator/contacts/tracking/archive/cleanup` 全绿），一/二柱净距 `+0.2232 m / +2.6850 m`、`contacts: 0`、最大跟踪误差 `0.0449 m <= 0.095 m`、巡航 `min_vx=+0.0891 m/s`、`stall_s=0.0 s`、`reverse_s=0.0 s`。`governed`（86 次，1 失败）p50/p95/p99/max `24.47/66.41/77.88/86.68 ms`。失败项：`goal_stop/permits/uninterrupted=false`（`seq=802` `FALLBACK_BRAKE`，`seq=817` `rechk=50.6 ms` 触发 `latest_prediction_recheck_failed:box_overlap_witness` 断链，最近目标距 `4.707 m`）。主机 `blockers: []`。 [报告](../artifacts/sitl/20261223T033845Z-2b373103c2fa/report.json)

## 2026-12-23 · `MVP04-open-active` 无墙开放场景 · 20261223T032951Z-7e1888235973（FAIL，已止损）

headless 1/1，desktop NOT_RUN。36/36 单测 PASS，空运行 `20261223T032944Z-53682298c05f` PASS。正式 headless：`contacts: 0`，一/二柱净距 `+0.5792 m / +3.3185 m`，`tracking: true`，`governed`（150 次，1 失败）p50/p95/p99 `11.17/47.32/- ms`（`all_releases` max `84.60 ms`），`goal_stop: false`（`closest_goal_distance_m=5.405 m`），`first_break: seq=764 latest_prediction_recheck_failed:box_overlap_witness`，`cruise min_vx=-0.027 m/s`、`stall_s=1.50 s`（full `7.80 s`）、`reverse_s=1.66 s`、`reverse_m=0.034 m`。另 `sitl_report.py` 未登记 `MVP04-open-active` 触发 `unexpected simulation configuration`。主机 `blockers: []`。 [报告](../artifacts/sitl/20261223T032951Z-7e1888235973/report.json)

## 2026-12-23 · MVP03 双往复柱 5.30 m · 20261223T000546Z-3ba4436a0335（FAIL，止损保留 Desktop）

headless 1/1，desktop 0/1 NOT_RUN。基线 `ee584b5` + 605 第一柱修复工作区，`tools/sitl.py run --main-agent-sitl --scenario MVP03-dual-osc --detach`，`exit_code=1`。**15/18 PASS**：`geometry: true`（一/二柱净距 `+0.2672 m / +1.5402 m`）、`contacts: 0`、`tracking: 0.0734 m <= 0.095 m`、`archive_status: PASS`、`cleanup_status: PASS`、`governed`（89 次，`0` 失败）p50/p95/p99/max `14.65/54.70/70.13/72.37 ms`（`qp=27`）。失败项：`goal_stop/permits/uninterrupted=false`（`t=78.484 s` `active_short_segment_risk`，`seq=783` `executor_ack_missing_for_continuation`，最近目标距 `4.065 m`），且 `cruise min_vx=-0.136 m/s`、`stall_s=0.30 s`、`reverse_s=1.54 s`、`reverse_m=0.134 m`。收尾 `gzserver -11`，主机复查 `blockers: []`。已按止损规则停止并保留 Desktop 预算。 [报告](../artifacts/sitl/20261223T000546Z-3ba4436a0335/report.json)

## 2026-12-23 · 605 第一柱离线修复 · Gate BLOCKED

基线 ee584b5，20261222T124402Z-605139765ba7 原记录仍 FAIL。74.042 s 左后盲区侵入。338 拍控制点原样复现，修复后 DAQP 5→53，零拒绝。两柱完整真值时间覆盖各 306/306 通过分段复核。专项 40/40，扩展 72/72，71 固定 5/8、滚动 109/109 与旧版一致，低机动两组各 16/16。命令与指纹见报告。

[离线报告与原始索引](../artifacts/false605/README.md) · [独立代码审查 APPROVE，0 BLOCKER](../artifacts/false605/review.md)。cfd、029、6b 缺原包，无法确认全量无退化。0 SITL，保留 Desktop，暂停至重新审批。M12–M13 继续暂缓。

## 2026-12-22 · MVP03 双往复柱 5.30 m · 20261222T124402Z-605139765ba7（FAIL）

headless 1/1，desktop 0/1 NOT_RUN。17/18，唯一失败 geometry，第一柱 −0.12284 m。338/338 governed，DAQP 5/5，最大 26.65 ms，最大跟踪误差 .03949 m，授权停车 6.46 s，巡航零停滞零倒退，接触 0。归档与清理 PASS，收尾 gzserver −11。独立复核止损。 [报告与证据](../artifacts/seed71_sitl_20261222/README.md)

## 2026-12-22 · MVP03 双往复柱 71edb 离线复核（Gate 未通过）

基线 ee584b5，原包 20261222T121223Z-71edb73220ca。固定主候选 3/8→5/8，720–722 严格拒绝。617 起滚动 106/106 通过，断链后延拓 3/3。715–725 动态/静态最小净距 .26073/.72563 m。专项 35/35、附加 53/53、.45 多相位历史与 5.30 m 扩展各 16/16。指定历史 426 周期及两段滚动 BLOCKED，另补 649/518 共 496 拍配对。独立代码 APPROVE，0 安全 BLOCKER，总 Gate 未通过。0 SITL、0 提交、0 推送。 [取证、命令与审查](../artifacts/seed71/README.md)

## 2026-12-22 方案 A（`goal_x=5.3`）完整验收 Run 1（headless，止损暂停 Run 2）

`20261222T121223Z-71edb73220ca`（`goal=[5.3, 0.0, 1.2]`，budget `1/2`）。**15/18 PASS**：`geometry: true`（一/二柱净距 `+0.1588 m / +1.2576 m`）、`contacts: 0`、`tracking: 0.0513 m`、`archive_status: PASS`、`governed`（106 次）p50/p95/max `10.32/15.86/32.14 ms`、`qp=4`、`daqp_rejected_-1=3`、`max|y|=0.340 m`、`cruise min_vx=+0.246 m/s`。因 `seq=717..722` 连续 `static_seed_intersects_occupied_or_boundary` 回退 `CONTINUATION` 并于 `72.30 s` 一柱 `id=11` 重入视野触发 `active_short_segment_risk` 断链（`goal_stop/permits/uninterrupted=false`），已止损暂停 Run 2。`gzserver -11`，主机 `blockers: []`，磁盘 `20G`。 [报告](../artifacts/sitl/20261222T121223Z-71edb73220ca/report.json)

## 2026-12-22 完整验收 SITL Run 1（headless，止损暂停 Run 2）

`20261222T115729Z-649c0c7ed946`（ee584b5 工作区 + R2 + 首发槽位修复，budget `1/2`）。**17/18 PASS**：连续授权悬停 `6.88 s`、`closest_goal_distance_m=0.0082 m`、`task_end_goal_error=0.0128 m`、`first_break: null`、`bridge_stops: []`、`iris_contact_count: 0`、一/二柱净距 `+0.0467 m / -0.0250 m`、跟踪误差 max `0.0785 m`、`max|y|=0.716 m`、巡航零停滞零倒退、`qp=43`、`daqp_rejected_-1=0`、`fast_pred_refresh=5/5`、活动 p50/p95/max `5.89/34.10/66.09 ms`（0 超 75 ms）、`archive_status: PASS`、`gzserver -11`、主机 `blockers: []`。仅 `geometry: false`（二柱在 `87.85 s` 后离开前向相机视野，`90.50 s` 后方回摆擦边 `-2.50 cm`），已按门禁止损暂停 Run 2。 [报告](../artifacts/sitl/20261222T115729Z-649c0c7ed946/report.json)

## 2026-12-22 首发槽位滞后修复与磁盘前置检查（离线，0 SITL）

仅改 `execution_slot.py` 与 `tools/sitl.py` 并新增 `test_execution_slot_reanchor.py`（R2 与感知/配置哈希未变）。专项与回归单测 `31/31 PASS`；Run 2 `scene.bag` 首发槽位离线回放（`0.09 s` / `0.10 s` 滞后）均成功重锚定并进入连续链；`tools/sitl.py check` 实测 `blockers: []`（根分区剩余 `19G >= 5 GiB`）；Run 1 起步 `0.68 s / 3.04 mm` 归因为两段 PX4 测速微负（指令 `ref_vx/cmd_vx > 0`，实测 `x` 单调递增）。独立审查 `APPROVE`（0 BLOCKER）。

## 2026-12-22 阶段 C 诊断性 SITL 第 2 次（desktop）

`20261222T113743Z-539c4b2c1eb4`（ee584b5 工作区 + R2，budget `2/2`）。磁盘恢复 `19G`。`372/372` 释放均报 `first_slot_release_too_late`（`execution_slot.py:118`），未起飞（`published_candidates=0`、`qp=0`、`closest_goal_distance_m=4.481 m`、`truth.py` 无 PVA 区间），`gzserver -11`，主机 `blockers: []`。 [报告](../artifacts/sitl/20261222T113743Z-539c4b2c1eb4/report.json)

## 2026-12-22 阶段 C 诊断性 SITL 第 1 次（headless）

`20261222T112557Z-518bd8b80d8d`（ee584b5 工作区 + R2，budget `1/2`）。双柱最小净距 `+0.2158 m / +0.2520 m`，接触 `0`，`first_break: null`，`bridge_stops: []`，跟踪误差 max `0.0621 m`，`max|y|=0.547 m`，巡航零停滞零倒退（全段起步微倒退 `0.68 s / 3.04 mm`），在线规划 p50/p95/max `14.83/26.55/32.62 ms`，`qp=65`，`daqp_rejected_-1=0`，双候选比较 `3` 次，`fast_pred_refresh=1 (err=None)`。于 `89.339 s`（距目标 `0.493 m`）因根分区剩余 `994M < 1G` 触发 `rosbag record` 保护停录（`CAPTURE_EXIT 2`），`gzserver -11`，主机 `blockers: []`。已止损暂停第 2 次 desktop。 [报告](../artifacts/sitl/20261222T112557Z-518bd8b80d8d/report.json)

## 2026-12-22 MVP03 双往复柱第二轮离线攻关（r2）

ee584b5 工作区（0 SITL，不改配置与感知核心）。离线 C² 滚动回放：`029` 32/32 PASS（最小净距 `+0.0854 m`，`min_vx=+0.253 m/s`，max `19.18 ms`），`6b` 36/36 PASS（最小净距 `+0.1822 m`，`min_vx=+0.324 m/s`，max `14.14 ms`）。426 周期固定快照：合法 `418/426`，DAQP `-1` `3/122`，`no_cand` `5`，超预算 `0`，p50/p95/max `3.68/12.53/23.08 ms`，三包最大 `|y|` 降为 `1.067/1.012/0.929 m`，负 `vx` 由 `45` 降至 `19`（参考段非首发 `0`）。多相位压测 `0.45` 16/16 与 `0.60` 16/16 均零停滞零倒退且无冲突对照 0 QP。专项测试 15/15 PASS，全量回归零新增失败。独立审查 `APPROVE`（0 BLOCKER），Offline Gate PASS。 [报告与原始证据](../artifacts/dual_offline_r2_20261222/README.md)

## 2026-12-22 MVP03 双往复柱离线复核

ee584b5 工作区，三包 426 对。DAQP -1 为 66/117 → 0/59，搜索无解 5 → 5，主调用 p95 9.856 → 10.322 ms。9 项新增测试通过，滚动未恢复。未启动仿真。 [报告与原始证据](../artifacts/dual_offline_20261222/README.md)

## 2026-12-22 论文方案 A 第二轮配对回放

ee584b5 工作区。仅 D_alloc，200 dev / 200 q_dev / 200 val，15 组共 3000 次尝试。扫掠 Bézier 下 Ours−B2M 为 −6.5 个百分点，Ours−B6 为 −3.5。固定管宽时最终几何由扫掠 B 样条改到同步 Bézier，Ours 和 B2M 各提升 17 个百分点。复核 PASS，C2 开发增益 FAIL，SITL NOT_RUN。 [报告与原始记录](../artifacts/proposal_r2_audit_20261222/README.md)

## 2026-12-21 前向相机与双柱横穿

D_alloc · ee584b5 工作区 · MVP03-dual 20261221T022029Z-5fe0ac9c9542 · 1/1 次。85 帧同时观测多轨，执行动态候选 36，许可 71.2 s 到期，最大 x=1.027 m，未到达，SITL FAIL。已确认降落上锁、恢复和清理。离线 04 前向 V4 通过 197/197。 [报告与证据](../artifacts/forward_multi/README.md)

## 2026-12-19 Research-MVP-03.6

基线 ee584b5。共 15 次运行，flight 通过 7 次。最终 origB 922408508764、alignB 5d81c1694d28、C bf257c72e7e7 严格动态执行 17、14、0 次。两横穿物理净距 0.9708、0.8179 m。飞行 PASS，统一验收 FAIL。 [报告与证据](../artifacts/Research_MVP_03_6/README.md)

**2026-12-18 · [Research-MVP-01](../artifacts/Research_MVP_01/README.md)** seed 42，原始 B 194/195 主返回，1 次续行到达。对齐 B 46/76 主返回，29 次续行后停止。 综合滚动 FAIL，SITL NOT_RUN，论文主张未验证。Step 10.14R 保留 DIAGNOSTIC_PASS + ENGINEERING_FAIL，STOPPED_ON_P1_THRESHOLD。

**2026-12-17 · [Step 10.12](../artifacts/step10_12_20261217_222102/README.md)**　`20261217T142202Z-71c416a3879b`，`T3-tracked` seed 42，`governed`，422 活动周期，283 许可与激活（153 `UNCHANGED_CANDIDATE` + 128 `GOAL_HOLD` + 2 `CONTINUATION` `cid 126/261`）、139 拒绝、0 完整 QP；`trajectory_prepare` P50 `1.89 ms`/P95 `4.20 ms`/P99 `8.60 ms`/max `10.73 ms`，`0` 超时、缓存命中 `282/283`，`closest_goal_distance_m=0.00598 m`、`goal_stop=true`、`0` 未授权 PVA、`max_attempts=3`。`92.565 s` `safety_tick` `odometry_clock_wait_timeout` 撤销 `cid 283`，触发 `92.602 s`（周期 `924`）`executor_ack_missing_for_continuation` 断链。备用 `252/284 (88.73%)` 认证、`240/282 (85.11%)` 释放就绪、`32` `brake_solver_budget`、`0` `solved inaccurate`、`0/27` 超 `20 ms` 误认证、`0` 激活（`NOT_VERIFIED`）。`flight_status=FAIL`、`gzserver -11`、`exit_code=1`，归档与清理 `PASS`，计入 `D_alloc` 第 13 条 `diagnostic`。

**2026-12-17 · [Step 10.11](../artifacts/step10_11_20261217/README.md)**　仅离线（无新 SITL/bag/ULog/样本）。基于 `20261217T123910Z-2ca8275853fa` 重建 `103/103` 参考周期（`max_err=0.0`）与 `103` 备用代次（`102 EXACT + 1 PARTIAL`）。优化 `tracking_reference.py`（P95 单线程 `2.240->0.403 ms`、CPU 压力 `5.339->0.530 ms`，`max_err=1.25e-13`）、`candidate_refiner.py` / `dynamic_candidate_refiner.py`（早退 + `10 ms` 恢复预留，7/7 预算恢复测试 PASS）及 `tracking_brake.py`（数学等价 `S1_scaled_3axis`，`103/103` 求解成功，P50 `7.896->1.419 ms`、P95 `11.024->1.856 ms`、P99 `16.198->2.058 ms`、max `3.041 ms`，原单位残差 `1.11e-16`）。综合 Python `276/276`、Step 10.7 `26/26`、Step 10.9R `13/13`、Step 10.11 `4/4`、治理 `8/8`、C++ `207/207`、6000 槽压力测试（`5990/5990` + `10/10`）全量 PASS；`reviewer APPROVE`、`CONDITIONAL_GO_FOR_STEP10_12`；核心包 `step10_11_review_core.zip` 已验证。`D_alloc` 保持 12 条。

**2026-12-17 · [Step 10.10](../artifacts/step10_10_20261217/README.md)**　`20261217T123910Z-2ca8275853fa`，`T3-tracked` seed 42，`governed`，目标后 118 周期，102 许可与激活（100 `UNCHANGED_CANDIDATE` + 2 `CONTINUATION`）、16 拒绝、0 完整 QP。周期 `774`/`818` 双次竞争成功切换 `CONTINUATION` 于第 3 次提交，静态缓存命中 `6` 次，精确取消 `cid 2`，`0` 未授权 PVA（`exact_output_matches 407/408`），桥 `seq 4..826` 零缺号。周期 `846`（`84.803 s`）因 `trajectory_prepare=76.18 ms`（总 `solver_ms=93.69 ms`）触发 `publication_budget_exceeded` 断链，`goal_stop=false`。备用 `103` 代中 `27` 认证、`76` 失败（`73.8%`），`0/74` 超 20 ms 误认证。`flight_status=FAIL`、`gzserver -11`、`exit_code=1`，归档与清理 `PASS`，计入 `D_alloc` 第 12 条 `diagnostic`。

**2026-12-17 · [Step 10.9R](../artifacts/step10_9R_20261217/README.md)**　仅离线。代码补丁 `31c302c8…`（相对 Step 10.7 基线）恢复 3 次认证上限与 20 ms 三轴共享备用预算，实施统一恢复调度、强绑定事务内静态缓存与备用数学等价优化。综合 Python 276/276、Step 10.7 26/26、C++ 207 断言、治理 8/8、缓存 7/7、恢复 5/5、GOAL_HOLD 1/1、6000 槽压力测试 PASS；20 ms 备用基准 200/200 certified（P50 `1.507->1.014 ms`，P99/max `13.421/14.129 ms`）。`reviewer APPROVE`，`CONDITIONAL_GO_FOR_STEP10_10`。无新 SITL、bag、ULog 或样本。

**2026-12-17 · [Step 10.9](../artifacts/step10_9_20261217/README.md)**　（历史记录，外部审查 `REQUEST_CHANGES`，已由 Step 10.9R 纠偏）原补丁 `bf2298af…` 曾放宽至 6 次认证与 50 ms 异步预算。无新 SITL、bag、ULog 或样本。

**2026-12-17 · [Step 10.8](../artifacts/step10_8_20261217/README.md)**　`20261217T085421Z-8b45b232bc5b`，`T3-tracked` seed 42，`governed`，目标后 216 周期，198 许可与激活（156 `UNCHANGED_CANDIDATE` + 42 `GOAL_HOLD`）、18 拒绝、0 完整 QP。到达目标（`0.00670 m`）并连续授权停车 `3.900 s`，`81.526 s` 候选 `174` 精确取消与 `175` 同槽恢复，`1980/1980` PVA 匹配，桥 `seq 4..1594` 零丢包，备用请求 `198/198`（`149/198` 释放就绪，`39/200` `brake_solver_budget`）。`83.964 s` 周期 `838` 三次复验耗尽触发 `cutoff=199`，`flight_status=FAIL`、`gzserver -11`、`exit_code=1`，归档与清理 `PASS`，计入 `D_alloc` 第 11 条 `diagnostic`。

**2026-12-17 · [Step 10.7](../artifacts/step10_7_20261217/README.md)**　仅离线。ee584b5 加既有工作树，代码增量 f38ceef7…。周期 779 取消未许可 140，同槽 141 获许可，保留 139 原期限。145 槽 14 次竞争、0 空档，另测备用 145 模拟 ACTIVE 和风险撤销。Release、综合 276 项、调度 207 断言和治理 8 项通过，I1–12 离线 PASS。无新 run、bag、ULog 或样本。

**2026-12-17 · [Step 10.6](../artifacts/step10_6_20261217/README.md)**　20261217T013352Z-c26d8f6e8f3f，T3-tracked seed 42，目标后 382 周期，140 快返、242 拒绝、0 完整 QP。121 次非空对象进入许可检查，ID 140 排队后取消。557/557 PVA 匹配，停车 0 s。前置 FAIL，Gazebo −11、退出 1，归档清理 PASS。仅 D_alloc 失败诊断，无重飞。

**2026-12-16 · [Step 10.5 C 离线开发](../artifacts/step10_5_20261216/README.md)**　master ee584b5 加原 18 项及未跟踪文件。仅对已有 D_alloc T3_run05 做选择性回放，365/382 提交含对象，完整 QP 记录 0，最小对箱采样净距 1.625 m。合成 V3/V6 横穿同一输入重复 10 次，原版均预算拒绝，修后各 118 条动态行且终验通过，全部达到单次求解时限。197 项 Python、8 项治理和 83 项调度断言通过。reviewer 初审 REQUEST_CHANGES，修后 APPROVE 限离线和申请。无新仿真或样本，C/D/E NOT_RUN。

按日期、运行目录和检查范围定位。以下为选取的历史节点，具体尝试及原始指标沿用链接中的完整记录，不从汇总行计算成功率。状态按 [验收](../docs/ACCEPTANCE.md) 解释。

## 2026-12-15 只读证据复核

本轮工作为原稿转换、源码阅读、历史 JSON、指纹与录包核对。未编译、未运行测试、未启动 ROS 节点或仿真，新实验 NOT_RUN。主机、Git 和差异范围见 [当前状态](../docs/CURRENT_STATUS.md)。无新实验种子、bag 或 ULog。未重算全部历史测量值。

## T3_run01

2026-12-12 的 [阶段报告](../artifacts/v7_stage_G_20261212/stage_G_T1_T4_acceptance.md) 写 T3/T4 尚未运行。之后的 [T3 运行目录](../artifacts/v7_stage_G_20261212/T3_run01/) 与 [指纹目录](../artifacts/v7_stage_G_20261212/T3_run01_fingerprint/) 有实际数据，以下补记 T3。

- [场景](../artifacts/v7_stage_G_20261212/T3_run01_fingerprint/scenario.json) 目标 (2,0,1.2) m，物体起点 (3.5,1.4,0.8) m，速度 (0,0.04,0) m/s，map 坐标。[生成器](../artifacts/v7_stage_G_20261212/T3_run01_fingerprint/generator_config.json) 种子 42，运动时长 20 s。该布置不能单独证明存在交叉冲突。
- [实际参数](../artifacts/v7_stage_G_20261212/T3_run01_fingerprint/conditions.json) 为 governed，名义速度、加速度、jerk 数值均 0.17，MPC_XY_P 试验值 2.0。Git HEAD 与 [当前基线](../docs/CURRENT_STATUS.md) 一致，另见指纹目录 git_diff.patch、git_status.txt 和 source_sha256.txt。
- [采集日志](../artifacts/v7_stage_G_20261212/T3_run01_fingerprint/mission.log) 记录 45 s 采集请求、目标发布 91.089 s、CAPTURE_EXIT 0。[完整性报告](../artifacts/v7_stage_G_20261212/T3_run01/integrity.json) 有 211 张有效快照、182 个完整固定输入周期，候选、许可和激活 ID 均覆盖 0–180。**采集 PASS，持续执行 FAIL，动态交叉避障验收 BLOCKED**。
- [scene.bag](../artifacts/v7_stage_G_20261212/T3_run01/scene.bag) SHA-256 为 `8a599b95b6ebb8eb4ffe78a9715f82ca4193d9177925c4c98925881581b4a932`。本轮在 Ubuntu 用 Python rosbag.Bag 只读遍历。时间列为 bag 记录时间，字段中的评估时刻另列。

| 时间 / s | 主题或消息 | 观测 |
| --- | --- | --- |
| 91.102、91.268 | solve_details | 先因新目标需要新源拒绝，再报 backup_unavailable_before_motion:brake_solver_budget |
| 91.359 至 109.323 | solve_details | 首次 UNCHANGED_CANDIDATE，108.422 首次 GOAL_HOLD。最后候选 180 的评估时刻为 109.3 |
| 109.401 | solve_details | release_sequence 1092，评估 109.4，clock_epoch 0，REJECTED，clock_reset |
| 109.494 至 109.507 | /ego_dynamic/position_cmd、solve_details、/ego_offboard_bridge/status | 最后一条指令，109.502 已报 execution_chain_broken:clock_reset，109.507 桥报 dynamic execution permit expired 并停止跟随 |
| 110.534 | /mavros/state | 录包内首次观察 AUTO.LAND |

全包 473 条 solve_details，其中等待目标 34，初始两类拒绝各 1，UNCHANGED_CANDIDATE 171，GOAL_HOLD 10，clock_reset 1，后续断链拒绝 255。完整性计数有 47,295 条 /clock，按 bag 顺序检查 clock 字段未见倒退。该观察不能替代节点内部回调取时顺序。触发来源和目标稳定停车结论待核。仅凭 GOAL_HOLD 不签署到达。

[收尾](../artifacts/v7_stage_G_20261212/T3_run01_fingerprint/shutdown.json) 与 [参数恢复](../artifacts/v7_stage_G_20261212/T3_run01_fingerprint/parameter_rollback.json) 有记录，但录包期间已出现降落模式。指纹目录有接触压缩流，本次未独立解析。运行目录未见 px4.ulg、ULog 来源核对、stage_G_analysis.json、truth_geometry.json。未核实原始完整启动命令。不得以其他回合的复现命令、ULog 或无接触结论补齐。

<details>
<summary>Ubuntu 项目根目录只读复核 T3 时间线的命令</summary>

按消息记录时间遍历，不发布 ROS 话题。输出包括各类 solve_details 计数、模式与桥状态变化、时钟后退次数和最后一条指令时间。

```bash
PYTHONPATH=/opt/ros/noetic/lib/python3/dist-packages /usr/bin/python3 -B - <<'PY'
import collections, json, rosbag
topics = ['/clock', '/mavros/state', '/ego_offboard_bridge/status',
          '/ego_shadow/dynamic_candidate_refiner/solve_details', '/ego_dynamic/position_cmd']
counts, previous = collections.Counter(), {}
last_clock, backwards, last_cmd = None, 0, None
with rosbag.Bag('artifacts/v7_stage_G_20261212/T3_run01/scene.bag', 'r') as bag:
    for topic, msg, stamp in bag.read_messages(topics=topics):
        if topic == '/clock':
            if last_clock is not None and msg.clock < last_clock:
                backwards += 1
            last_clock = msg.clock
            continue
        if topic == '/ego_dynamic/position_cmd':
            last_cmd = stamp.to_sec()
            continue
        if topic == '/mavros/state':
            value = msg.mode
        elif topic.endswith('/status'):
            data = json.loads(msg.data)
            value = data.get('following'), data.get('reason')
        else:
            data = json.loads(msg.data)
            value = data.get('status'), data.get('reason')
            counts[value] += 1
            if data.get('release_sequence') in (1091, 1092, 1093):
                print(stamp.to_sec(), data.get('evaluation_time'), data.get('clock_epoch'), data.get('candidate_id'))
        if previous.get(topic) != value:
            print(stamp.to_sec(), topic, value)
            previous[topic] = value
print(counts, backwards, last_cmd)
PY
```

</details>

## 2026-12-12 Stage G 及前序失败

[复现命令](../artifacts/v7_stage_G_20261212/stage_G_reproduce.md) 是 Ubuntu 操作记录。每次运行查同名目录 scene.bag、params_*.yaml、integrity.json、px4.ulg 和对应 *_fingerprint/。统计来自各自记录，未核齐的种子、完整实发命令或版本字段保留未知。

| 运行与证据 | 范围与结果 |
| --- | --- |
| [G1 控制辨识](../artifacts/v7_stage_G_20261212/stage_G_root_cause.md) | 多次断链。run07 到达后仍出现队列超时，整段无故障要求 FAIL |
| [T1_run01](../artifacts/v7_stage_G_20261212/T1_run01/stage_G_analysis.json) | 低速 2 m 短程 PASS。普通提交 396，包内激活 395，实际输出 1578 条全部匹配。81.640 s 完成到达停车，最长授权停车 15.34 s。录包后 164.52 s 跟踪越界停发另记 |
| [T2_run01](../artifacts/v7_stage_G_20261212/T2_run01/stage_G_analysis.json) 与 [run02](../artifacts/v7_stage_G_20261212/T2_run02/stage_G_analysis.json) | 均 FAIL，普通候选 0，FAIL_NO_COMMANDS。源规划失败及无效消融见 [回归报告](../artifacts/v7_stage_G_20261212/stage_G_regression_report.md) |
| [T2_run03](../artifacts/v7_stage_G_20261212/T2_run03/stage_G_analysis.json) | FAIL，57 条普通候选后 73.403 s 报 executor_activation_unconfirmed |
| [T2_run04](../artifacts/v7_stage_G_20261212/T2_run04/stage_G_analysis.json) | 实体静态箱体短时 PASS。普通提交 594，包内激活 593，2369 条实际输出均匹配，无未许可指令。122.020 s 完成到达停车，最长授权停车 20.14 s。[真值](../artifacts/v7_stage_G_20261212/T2_run04/truth_geometry.json) 记录 iris 接触 0，最小采样净距 0.2983 m。[ULog 来源](../artifacts/v7_stage_G_20261212/T2_run04/ulog_provenance.json) 缺关闭行 |

T1 与 T2_run04 均为 governed 低速参考验证分支。节点处理 P95 各 17.09、18.81 ms，完整普通 QP 求解均为 0 次。禁止据此推算动态求解或 G4。T4 未见后续运行证据。

## 较早里程碑

| 日期与材料 | 已知结果和限制 |
| --- | --- |
| 12-11 [短时 SITL](../artifacts/v7_today_sitl_20261211/today_sitl_fix_summary.md) | 旧参考 T1 六次均 FAIL，含状态不一致、ACK、衔接等原因。勿与次日同名 run 混用 |
| 12-11 [专项 A–F](../artifacts/v7_phase05_implementation/phase05_AF_status_v2.md) | 446 个固定输入的影子对照有记录，旧时隙 91 ms 空档复现。该阶段未完成集成验收 |
| 12-10 [阶段 05](../docs/perception_v7_phase05_sitl_acceptance_20261210.md) | FAIL，普通候选 0、备用许可 6、许可中断后降落。12 周期 release→结束 P95 103.29 ms，无法给出普通提交分位数 |
| 12-10 [阶段 02–04](../docs/perception_v7_phase0204_execution_acceptance.md) | 固定悬停 350 个目标周期、9 个动态候选、216 个复用、13 个制动。正式闭环 NOT_RUN |
| 12-09 [阶段 01](../docs/perception_v7_phase01_return_acceptance_20261209.md) | 第三次固定回放缺 bag，trace 开销对照不足，整体 BLOCKED |
| 10-28 [名义 CV](../artifacts/cv_online_20261028/在线验收报告.md) | 历史在线功能 PASS，513 帧含 511 ready、2 warming_up。无人机静止，未验证校准或闭环 |

## 后续追加格式

每条记录包括日期、运行 ID、场景与目的、数据划分、主机、HEAD/diff/源码和可执行文件指纹、配置与种子、完整命令、日志/bag/ULog/真值及哈希、全部尝试与各分支分母、指标单位与统计窗口、验收条款、状态、缺失证据、失败原因和待证假设。附原始相对路径。未采字段写明原因，保留原结论和后续更正。

## 2026-12-15 · Stage G 工程续测（T3）

本节补充并更新此前的只读复核。主机 hanning-QNLXS，HEAD bfda51284c8c1b476043255a8145ef925a3778a5，工作树含未提交用户代码。以下相对路径以 [G 产物目录](../artifacts/v7_stage_G_20261212/) 为根。各 <run>_fingerprint/ 内保存 git_diff.patch、git_head.txt、git_status.txt、source_sha256.txt、executable_sha256.txt、cpu.txt、PX4 参数、conditions.json、scenario.json、generator_config.json（种子 42）、连接图、启动和任务日志、接触流、降落及参数回退记录。自 run02 起 commands.txt 保存启动、任务、接触、ULog 收集及分析命令。<run>/ 内保留 bag、ULog、参数、完整性与逐周期分析。命令及补充审计见 [复现说明](../artifacts/v7_stage_G_20261212/stage_G_reproduce.md)。全部为开发诊断，未使用正式校准或封存测试集。

- T3_run01 仍 FAIL。已按 launch 中打开和关闭行补收 03_43_40.ulg，完成接触流和实际输出分析。109.4 s 的 clock_reset 在双重取时回归中复现。此前没有内部第二次取时的直接值。确定性同输入修复前 FAIL，修复后含真实回退的 80 项 PASS。
- T3_run02 FAIL。434 次目标后释放，1 次普通激活。首周期 138.94 ms 超期，下一回调迟到 28 ms，首预约相位随之偏移，64.1 s 提前索要激活确认。新首预约绑定计划释放，迟到拒绝和续接确认不变。82 项 PASS。
- T3_run03 FAIL。436 次释放，181 条激活，95.2 s 遇到过期的物体观测。后继含合法退役的消息 95.203 s 到达。核对 95.15 和 95.202 s 原始消息，旧消息仍拒绝，新消息通过有效性和退役证明检查，94 项 PASS。
- T3_run04 PASS，限低速非冲突飞行和一次提前制动接替。438 次释放，437 次提交，436 条激活含 1 条制动。普通授权区间覆盖 99.77%，位置误差 P95 24.32 mm，实际授权停车最长 19.74 s，未记录无许可指令和接触。独立记录起步制动求解超时拒绝 1 次。视觉预测 945 帧均为空，因此追加远处 0.5 m/s 横移验证。验收细节见 [场景报告](../artifacts/v7_stage_G_20261212/stage_G_T1_T4_acceptance.md)。

## 2026-12-15 · Ubuntu SITL 统一入口及隔离空运行

工作区 hanning-QNLXS，master，HEAD `bfda51284c8c1b476043255a8145ef925a3778a5`，原有 18 个跟踪文件变更保留。主 Agent 计划为核查现有启动、采集和收尾逻辑，复用 Stage G，做语法和隔离测试、独立复审，再申请单次 T1。限开发工程环境。无构建、真实飞行或封存数据访问。

- integration 确认 roslaunch 会为节点独立 setsid，确认宿主机 MAVROS UDP、ROS_HOME 与 EEPROM 来源。experiment 核对 T1 40 秒命令及录包返回码未透传的风险，复核 T2、T3 开发报告。主 Agent 加入监督进程、独立网络和 PID 空间、匹配激活记录与关闭日志的检查。执行方式见 [SITL 手册](../docs/SITL.md)。
- [原始变更与测试目录](../artifacts/sitl_checks/20261215/)保留新增及原先未跟踪文件的 git diff --no-index（final.patch）、[语法日志](../artifacts/sitl_checks/20261215/syntax_final.log)和[主机回归日志](../artifacts/sitl_checks/20261215/host_final.log)。既有 Git 差异、源码和可执行指纹可查各次 data_fingerprint。首轮 [空运行失败](../artifacts/sitl/20261215T073854Z-380f80c546a3/supervisor.log)因精简 PATH 无 rg，已改用系统工具。603 项源码路径与 T3_run04 指纹清单一致。
- 实际执行 `tools/sitl.py check`、`tools/sitl.py run --dry-run --timeout 45`、`/usr/bin/python3 -B tools/test_sitl.py --host`。套件包含实际派生、竞争、status 和 recover 命令。最终 6/6 PASS，已有无关 sleep 和宿主仿真进程仍在。另用开发报告核对短时指标，T2_run04、T3_run04 满足所查指标，T3_run03 被拒绝。仅回放现有 JSON，不重新签署历史验收。
- reviewer 初审 REQUEST_CHANGES，指出空激活列表与过早的 ULog 关闭行可能误判。补充反例、修复超时和任务前检查后复审 APPROVE，范围限脚本及空运行。未实际切断 SSH。未启动正式仿真，本轮 bag、ULog、闭环指标均 NOT_RUN。
- 用户批准主机空闲后一次 T1，限 governed、40 秒录包、总时限 420 秒。15:47 CST 主 Agent 再次执行 `tools/sitl.py check`，返回 75。[主机仍有既有实例](../artifacts/sitl_checks/20261215/approved_t1_preflight.json)，启动 BLOCKED，T1 NOT_RUN。未清理、未排队重试。下一步仅在确认空闲后由主 Agent 按手册启动一次。

| 最终空运行报告 | 观测结果 |
|---|---|
| [20261215T074514Z-6c6af26e1d6e](../artifacts/sitl/20261215T074514Z-6c6af26e1d6e/report.json) | T1 后台 7 s，竞争者 75，恢复返回 0。配置清单 SHA-256 为 `9a1b398e0fd029a192b823e45edc322b0fbd5036f550dcf71557d67e82e1c04b` |
| [20261215T074523Z-031849f6a9b9](../artifacts/sitl/20261215T074523Z-031849f6a9b9/report.json) | 4 s 超时 124，仅本次 sleep 收到 SIGINT |
| [20261215T074528Z-15333f865777](../artifacts/sitl/20261215T074528Z-15333f865777/report.json) | T3-tracked 空运行重新取得锁并返回 0 |

## 2026-12-15 · Step 8 历史 Stage G 清理与主机复查

本节更新此前 15:47 的主机阻塞。范围限历史 T3_run05。主机 hanning-QNLXS，Git `bfda51284c8c1b476043255a8145ef925a3778a5`，保留原 18 项跟踪文件改动。清理前后 Git diff 哈希相同，5 项配置哈希复核通过。[任务计划、分工、命令及证据索引](../artifacts/step8_cleanup_20261215_8ce0dda6/README.md)和[机器可读结果](../artifacts/step8_cleanup_20261215_8ce0dda6/result.json)已保存。

- integration 查明 14 个同 UUID 节点，原监督器及管理端口均已消失，未见直接自启。experiment 确认历史任务已落地、参数恢复、录包结束，ULog 关闭。独立归档 48 项并保留 9 项收尾日志。[原始数据复核](../artifacts/step8_cleanup_20261215_8ce0dda6/source_verification.json)确认仅 launch.log 追加，未覆盖原实验目录。历史分析未补跑。
- 主 Agent 持锁逐个核验身份，16:24:06–16:24:10 用 pidfd 发送 13 次 SIGINT，32442 随子进程退出，无 SIGTERM。[操作日志](../artifacts/step8_cleanup_20261215_8ce0dda6/retirement.jsonl)可查。gzserver 32687 退出时触发 SIGSEGV，正常退出 FAIL。
- 宿主机 `tools/sitl.py check` 从 75 变为 0。16:24:35、16:24:47、16:26:34 三轮复查未见重启、残留或原 43 个监听端口占用。[独立 reviewer](../artifacts/step8_cleanup_20261215_8ce0dda6/review.md)判定解阻与数据保全 PASS，保留 Gazebo 异常。未操作实机、未启动新 SITL，T1 NOT_RUN。

## 2026-12-15 · Step 8 单次正式 T1，入口 FAIL

主机 hanning-QNLXS，HEAD `bfda51284c8c1b476043255a8145ef925a3778a5`，原 18 个跟踪文件差异保留，运行前后 Git diff 相同。16:33:14–16:35:30 CST，运行 `20261215T083314Z-6be9cd3b3888`，governed、MPC_XY_P 2.0、40 s 录包、种子 42，配置清单 SHA-256 `9f107a714fc392a279aaa1eb44ea5eda572485b5312c90b8e704e9e9dfb2911f`。主 Agent 在两次 check 无阻塞后调用一次 `tools/sitl.py run --main-agent-sitl --scenario T1 --timeout 420 --detach`。授权已用，未重试。未修改算法、安全阈值或启动代码。[证据索引及原始命令](../artifacts/step8_t1_20261215_163151/README.md) · [入口原始报告](../artifacts/sitl/20261215T083314Z-6be9cd3b3888/report.json) · [独立审查](../artifacts/step8_t1_20261215_163151/review.md)。

- integration 核实四组件实际启动与连接。537 次运行期采样持锁，终态释放。status 为 RUNNING，recover 与原报告一致。总用时 135.519 s，退出码 1。真实 SSH 断线 NOT_RUN。
- experiment 独立解析原始 bag、ULog 及接触流。目标 2 m，连续授权停车 23.12 s，394 次激活，1969/1969 实发匹配，无记录许可空档或接触，跟踪位置 P95 21.63 mm，21 条备用制动预算告警。基本飞行动作 PASS，完整证据签署 BLOCKED。
- 原始 ULog 10316830 字节，缺少关闭确认，自动收集返回 2，归档 FAIL。离线分析与真值脚本返回 0，汇总时 KeyError 导致分项缺失。gzserver 53425 退出期间 SIGSEGV，正常退出 FAIL。16:36:09、16:36:21 主机检查返回 0，无残留或端口占用，资源释放 PASS。
- reviewer 结论 REQUEST_CHANGES。Step 8 不能最终通过。下一轮优先复核封口时序、缺项报告和 Gazebo 异常检测，再单独安排真实 SSH 断线验证。科研验收 NOT_RUN。

## 2026-12-15 20:49 · Step 8 离线回归与宿主机空运行

基线 bfda51284c8c。主 Agent 修改入口、Stage G 收尾、归档、报告与测试。[补丁、命令、线程及结果](../artifacts/step8_fix_20261215_0843Z/README.md)。开发样本 20261215T083314Z-6be9cd3b3888 只读回放，飞行与清理 PASS，归档、Gazebo 退出及基础设施 FAIL，原始文件与专项证据哈希未变。

16 项离线通过，宿主专项另跑 1 项通过，正数流计数不一致被正确拒绝。后台空运行 20261215T124629Z-2157a98319b6 重复恢复一致，竞争返回 75，超时任务返回 124，后继空运行重新取得锁。reviewer 离线 APPROVE，experiment 离线 PASS。20:49 宿主预检无阻塞、无未完成任务。未新增正式 SITL，未改算法和阈值。修订版 T1、真实 SSH 断线、科研验收 NOT_RUN。Step 8 最终签署 BLOCKED。

## 2026-12-15 21:02 · Step 8 修订版 T1 正式复验 FAIL

[复验与独立审查](../artifacts/step8_retest_20261215_205738/README.md)。bfda51284c8c，20261215T125821Z-22eed417090e，governed，种子 42，录包 40 s，预算 420 s，报告耗时 153.654 s，退出 1。一次授权已消耗，未重试。

experiment 核实 1973/1973 输出、停车 23.60 s、跟踪 P95 22.92 mm，指令窗无接触。短时飞行 PASS。落地状态曾反复，最终自动解除武装，ULog 正常关闭 11882188 字节，归档 PASS。六项报告完整。Gazebo 退出 −11，基础设施 FAIL。611 次采样持锁，终态解锁，进程与端口释放 PASS。reviewer REQUEST_CHANGES。SSH 断线和科研验收 NOT_RUN。

## 2026-12-15 · Step 8 开发许可复核

[单次许可与独立审查](../artifacts/step8_scope_20261215_2134/README.md)。沿用 T1 20261215T125821Z-22eed417090e，未启动新实验。77 项运行文件与 51 项专项证据哈希复核通过。experiment 认可短时数据，reviewer 仅批准 Step 9 开发。严格 FAIL，SSH NOT_RUN。

## 2026-12-15 · Step 9 仅离线治理

[Step 9 核验](../artifacts/step9_20261215/README.md)。bfda51284c8c，2 条 T1 和 5 条 T3 开发记录已核对。8 组反例与合成演练通过，reviewer APPROVE 限开发。DEVELOPMENT 保持，正式科研 NOT_READY。无新 bag、ULog、冻结、正式校准、测试或 SITL。

## 2026-12-16 · Step 10 首轮 B 离线回放

[Step 10 首轮证据](../artifacts/step10_20261215/README.md)。bfda51284c8c，仅历史公开开发 T2_run04 和合成反例。297 个地图版本与 594 条许可关联，最大地图年龄 426 ms，最小实测采样净距 0.298324 m。模型真值未覆盖末 5 ms，历史 ULog 缺关闭证明。98 项规划安全、17 项入口、8 项治理通过，1 项宿主专项未跑。reviewer APPROVE 限离线，当前 B BLOCKED。无新 SITL，未改变科研定义或阈值。空段拒绝须纳入未来冻结实现摘要。

**2026-12-16 · [Step 10.2 验收](../artifacts/step10_2_20261216/README.md)**　20261216T021828Z-9f1b6d42a95e，bfda51284c8c 加工作区，T2 governed，42，60 s，超时 420 s，仅一次。飞行与基础设施 FAIL，归档与清理 PASS，SSH NOT_RUN。第七项失败，仅作 D_alloc 诊断。见[原始报告](../artifacts/sitl/20261216T021828Z-9f1b6d42a95e/report.json)。

**2026-12-16 · [Step 10.3 离线诊断](../artifacts/step10_3_20261216/README.md)**　bb7b056 加工作区，复用 D_alloc 20261216T021828Z-9f1b6d42a95e。只读提取 83–86 s 及告警近邻，离线回放保留 77 版地图、153 曲线和 PVA 窗口，越障与停车仍失败。130+2 项 Python 测试和 83 项 C++ 检查通过。历史报告及数据清单未改，无新样本。

**2026-12-16 · [Step 10.4 诊断性 T2](../artifacts/step10_4_20261216/README.md)**　20261216T121338Z-9c255d9219b1，bb7b056 加 Step 10.3 工作区，T2 governed，42，60 s，超时 420 s，一次。297 版地图，594 条样条，593 激活和 1 个窗外待激活，2373/2373 PVA 匹配，停车 15.84 s。五项 PASS，时钟超时 0。基础设施 FAIL，九项开发许可通过。见[原始报告](../artifacts/sitl/20261216T121338Z-9c255d9219b1/report.json)。
