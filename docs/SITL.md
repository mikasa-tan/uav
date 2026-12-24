# Ubuntu Stage G 统一 SITL 入口

仅主 Agent 可在用户批准对应任务后调用正式入口。子 Agent 只读检查，禁止启动正式任务或绕过锁。仅限本机 Gazebo Classic / PX4 SITL 开发实验。禁止连接实机、使用外部 ROS Master、运行封存实验或清理他人进程。

## 检查与空运行

在 Ubuntu 主机的项目目录执行。主机检查只读取进程名和端口，既不连接 ROS Master，也不发送飞控指令。Codex 的普通沙箱看不到 Ubuntu 全部进程，主机检查需在 Ubuntu 主机上下文执行。

```bash
cd /home/hanning/ego-planner
tools/sitl.py check
tools/sitl.py run --dry-run --scenario T1 --timeout 45
/usr/bin/python3 -B tools/test_sitl.py
/usr/bin/python3 -B tools/test_sitl.py --host HostDry
```

`check` 无冲突时返回 0，已有进程、端口占用、非本机 URI 或看不到主机 PID 空间时返回 75。即使已有实例，仍可在隔离空间空运行。空运行加载 planenv、Noetic、工作区、PX4 和 Gazebo 路径，解析 launch 包含关系与参数，生成指纹，运行 sleep。不会启动 ROS 节点、Gazebo、PX4、录包或飞行任务。测试套件使用既有开发报告、合成 ULog 和空运行子进程。

## 正式入口与 SSH 恢复

下列 T1 命令用于重新单独批准后的一次复验。使用 `--detach` 后，返回的 JSON 给出 run_id 和报告路径。以实际返回值替换示例变量。无参数的 status / recover 默认查当前账号最近一次取得锁的运行，跨工作区请明确给 ID。

```bash
cd /home/hanning/ego-planner
tools/sitl.py run --main-agent-sitl --scenario T1 --timeout 420 --detach
run_id='替换为返回的运行编号'
tools/sitl.py status "$run_id"
tail -n 80 "artifacts/sitl/$run_id/supervisor.log"
tools/sitl.py recover "$run_id"
```

`status` 立即返回，`recover` 等待原任务并返回最终退出码。断线重连后可重新执行后两种查询。后台监督进程独立建会话，将标准流转到运行目录，忽略 SIGHUP。SSH 断开不会触发自动重飞。主机重启、登录管理器终止整个用户会话或监督进程被强杀后，若没有终态且原锁已释放，查询返回 INTERRUPTED / BLOCKED。保留现场及未关闭的 .bag.active、原始 ULog 和日志，核对原因后另开新 ID。不得续发上一次的目标或根据旧 PID 杀进程。

| 参数或状态 | 约定 |
|---|---|
| 场景 | 既有 T1 空房间 40 s，T2 静态箱体 60 s，T3 远处运动 45 s，T3-tracked 远处 0.5 m/s 横移 40 s。按场景单独批准，遵守[验收前置条件](ACCEPTANCE.md) |
| 配置 | governed，名义 v/a/jerk 均 0.17，MPC_XY_P 试验值 2.0。Gazebo 固定种子 42 并检查进程参数，T3 生成器沿用原种子 42，T1/T2 无生成器。未承诺跨运行逐位一致 |
| 超时 | 单调时钟计入初始化、任务和分析。在同一预算内为正式任务预留 105 s 收尾，进入保留窗口即停止任务并记超时 124。到硬截止前优先回收隔离进程，宿主机终检和报告落盘另计。前台 Ctrl-C 同样走收尾 |
| 退出码 | 0 为当前操作成功，1 为失败或异常中断，2 为用法或查询错误，75 为锁忙或主机阻塞，124 为超时，130 为取消。后台提交成功仅说明已派生监督进程 |
| 互斥 | 同一 Ubuntu 账号跨检出目录使用 `~/.ego-planner-sitl.lock`。文件保留，内核 flock 决定是否持锁。不要删除锁文件 |

## 生命周期与证据

1. 主 Agent 运行 [sitl.py](../tools/sitl.py)。`--main-agent-sitl` 是显式操作声明，主 Agent 身份与用户批准由项目协作规则约束，同一 Linux 账号下没有角色认证。取得独占锁后创建 UTC 时间加随机后缀的目录。派生的监督进程继承同一已锁文件描述符，直至子进程、收尾、分析与最终 JSON 写入完成。
2. 正式任务遇到已有 ROS、Gazebo、PX4、MAVROS 等进程或相关端口占用即拒绝启动。使用 Ubuntu 上的 bubblewrap、独立 PID 空间、仅回环网络、私有 /dev、ROS_HOME、ROS_LOG_DIR 和临时目录。仅传入显示与图形所需设备，不传串口。使用主机 :1、GDM Xauthority 和现有模型。初始化失败直接退出。仅正式任务从 ~/.ros/eeprom/parameters_10016 复制当前仿真参数到本次目录，记录初始哈希。
3. [Stage G 适配器](../tools/sitl_stage_g.py) 复用 stage_G_env.bash、stage_G_launch.sh、stage_G_mission.py、today_sitl_capture.sh、today_sitl_collect_ulog.sh、stage_G_analyze.py 与[既有真值分析](../artifacts/v7_stage_G_20261212/truth_geometry.py)。保留原有仿真检查、订阅就绪、落地与回退流程。只向本次持有的子进程发送信号。roslaunch 可给节点另建会话，PID 空间负责隔离残留后代。禁止使用全局进程名清理。历史多终端命令仅用于追溯。
4. 查看 `artifacts/sitl/<run_id>/report.json`。顶层 state、exit_code、acceptance、research 与 result.checks 区分运行、短时工程检查和科研验收。空运行的 acceptance 恒为 NOT_RUN。核对采集退出、完整性、实发匹配、许可、目标停车、真值接触、降落、参数恢复和 ULog。缺少关键证据不能 PASS。T3 的短时通过不能证明动态冲突成立。G4、连续安全证明和科研主张不在本检查范围。

| 运行目录内路径 | 内容 |
|---|---|
| supervisor.log、sandbox.json、commands.json | 环境初始化、隔离命令与计划调用的参数。实际子命令状态查 result.exits 和日志 |
| launch_config.json、config_sha256.json、data_fingerprint/ | 解析参数、配置哈希、Git 差异、源码及可执行指纹，正式运行另有 launch.log、mission.log、场景、接触流、落地和回退记录 |
| ros_logs/、ros/log/ | ROS 日志和本次 PX4 原始 ULog |
| data/ | scene.bag、px4.ulg 与校验值、参数、integrity.json、stage_G_analysis.json、truth_geometry.json 等。中断时可能不全，禁止从其他运行补齐 |

## Step 8 收尾与终态审计

任务结束或中断时保留 ROS 通信，申请 AUTO.LAND，关闭跟随。最多 40 s 内取得新的地面状态、已连接且未武装状态、再次地面确认。只在确认后回退并读回原参数。禁止强制解除武装。用 shutdown.json 检查观测、辅助进程退出与异常。未确认时保留失败现场。监督器在 launch 仍存活时最多再等 12 s 核对唯一 full log 打开路径与关闭字节行。先取得关闭证明，再停止 launch，最后从本次私有 ROS_HOME 校验已稳定文件。所有等待受总预算限制。

- 对照 data/ulog_archive.json、launch.log、ros/log/ 原件、data/px4.ulg、px4_sha256.txt 和 stage_G_analysis.json。核验关闭字节数、十路实例 0 计数一致、无损坏或 dropout、源与归档 SHA-256 一致。缺关闭证明时保留原始日志，归档 FAIL。检查 initial.params、配置清单、ROS 参数及日志、bag 完整性与分析前后的摘要、接触流 gzip 完整性。
- 查看 gazebo_exit.json 中实际 gzserver 的 argv、命名空间 PID、时间、returncode、signal 与 kind。只有收到收尾请求后正常返回 0 才能通过。超时和信号终止均失败，记录缺失判 NOT_VERIFIED。另查宿主机进程映射、内核日志与 roslaunch 日志，有冲突须停止签署。
- report.json 的 infrastructure_status、flight_status、archive_status、cleanup_status、gazebo_exit_status、ssh_recovery_status 各自对应 sections 内的 status、reason、evidence、paths、missing 和 errors。异常时检查 result.exits、错误栈和 supervisor.log。保留已完成检查。硬中断且监督器丢失时，recover 只读合成中断结果，不能重飞。

## Windows 真实 SSH 断线专项（待配合，当前 NOT_RUN）

1. 单独打开 Windows PowerShell，用自己的 Ubuntu 别名执行 `ssh ubuntu-uav`。不要断开 Codex 或其他工作会话。在 Ubuntu 执行以下命令，预检有阻塞则停止。

```bash
cd /home/hanning/ego-planner
tools/sitl.py check && tools/sitl.py run --dry-run --scenario T1 --dry-hold 180 --timeout 240 --detach
run_id='替换为这次实际返回值'
tools/sitl.py status "$run_id"
cat ~/.ego-planner-sitl.lock
flock -n -s ~/.ego-planner-sitl.lock true
echo "$?"
```

如需检查断线期间是否提前解锁，在确认 RUNNING 后、断开前执行以下只读采样。输出在运行目录之外，记录路径，重连后查看。每秒检查一次，首次解锁即停止。若采样进程随会话终止或出现长间隔，断线期间锁证据标记 NOT_VERIFIED。

```bash
trace=$(mktemp "/tmp/$run_id.lock.XXXXXX")
echo "$trace"
nohup timeout 245 bash -c 'for ((i=0;i<240;i++)); do
  date -Is
  cat ~/.ego-planner-sitl.lock
  flock -n -s ~/.ego-planner-sitl.lock true
  rc=$?
  echo "probe=$rc"
  [ "$rc" = 1 ] || break
  sleep 1
done' </dev/null >"$trace" 2>&1 &
```

2. 用 PowerShell 的 Start-Transcript 在每次连接前分别留档，退出后 Stop-Transcript。保存终端输出、run_id、pid、created、started、日志路径及断开时间。确认 dry_run=true、RUNNING、锁文件内容同 ID 且共享锁探测返回 1。在空行输入 OpenSSH 转义序列 `~.` 仅中断本次独立连接，保留 PowerShell 窗口。尽快在新窗口重连同一账号与主机，争取在 180 s 内再次看到 RUNNING。不要第二次执行 run。

```bash
cd /home/hanning/ego-planner
run_id='填回断线前记录的编号'
tools/sitl.py status "$run_id"
cat ~/.ego-planner-sitl.lock
flock -n -s ~/.ego-planner-sitl.lock true
echo "$?"
tools/sitl.py recover "$run_id"
tools/sitl.py recover "$run_id"
ls -l "artifacts/sitl/$run_id"
cat "artifacts/sitl/$run_id/supervisor.log"
flock -n -s ~/.ego-planner-sitl.lock true
echo "$?"
tools/sitl.py check
```

3. 保存两次连接的输出与时间。两端锁探测只能证明采样时刻，连续持锁还需独立观察记录。核对同一监督 PID、启动时间、唯一目录、断线前后在运行时锁均被占用，两次 recover 的终态和日志一致，COMPLETED、exit_code=0、清理 PASS，锁释放后探测返回 0，主机无阻塞。另存客户端记录与断开时间，独立审查后单独签署。重复启动、状态丢失或提前解锁判 FAIL。重连太迟或无断线证据判 NOT_VERIFIED。登录管理器可能清理整个会话，setsid 和忽略 SIGHUP 不能证明真实断线存活。

## 下一次 T1 的签署条件

仅主 Agent 在收到新的一次性授权后复查 check、跨工作区锁和未完成任务，再使用上文正式命令。仅 T1 governed，种子 42，录包 40 s，总预算 420 s，不自动重试。记录同一编号的实际四组件、全程锁采样、后台查询、落地至日志关闭的时间线、六项终态、退出码、内核异常和前后进程及端口。结束后再次 check 并延迟复查。experiment 独立解析 bag、ULog、接触和分析输入，reviewer 对照实际差异、配置、原始证据和验收标准。飞行与工程项均通过、无遗留与冲突证据、无阻塞意见后方可签署本次 T1。Step 8 还须单独验证真实 SSH。科研验收保持 NOT_RUN。

## 开发阶段已知退出异常的单次判定

严格签署条件保持不变。另存[单次许可](../artifacts/step8_scope_20261215_2134/decision.json)，只允许开发阶段使用指定评价窗的数据。每个 run_id 都须有以下九项独立证据。

1. 仅 gzserver 在评价和任务结束、明确请求停止之后发生已记录的 SIGSEGV（−11）。
2. 实际落地且已解除武装。
3. 停止前取得 ULog 正常关闭证明。
4. bag、ULog、规定流、参数、日志、配置和评价输出完整。
5. 实际评价窗有对应的真值与接触记录，核实两端、间隔及对象，明确采样限制。
6. 数据完整性检查、源与归档及配置哈希一致。
7. 无其他影响数据有效性的异常，已记录评价范围外的异常及其影响。
8. 本次进程、端口和锁释放并经复查。
9. 保留原日志、非零退出码、严格 FAIL 和独立审查结果。

任何一项失败、未知或证据冲突均不适用。出现运行期崩溃、其他退出信号、时序变化、真值缺失、数据损坏、残留或新的未解释故障，立即停用并重新诊断。不得继承前次结论、重写报告或自动授权下一次仿真。仅限开发，不适用于正式校准、论文测试或实机。
