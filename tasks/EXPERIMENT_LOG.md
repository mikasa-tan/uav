# 实验日志与原始证据索引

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
