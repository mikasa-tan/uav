# V7 性能与架构专项审查

日期：2026-12-09。工作区：`D:/ego-planner`。本轮只新增本报告与独立审查目录；未修改生产源码、配置或安全阈值，未启动无人机。审查要求为根目录`Codex_V7_性能架构审查_增强版Prompt.md`全部章节。

证据等级：E1=本轮可复现复算/隔离实测（明确运行条件），E2=源码与调用路径，E3=有依据设计，E4=未验证。**分析状态：完成主要源码、数据及隔离实验，部分细粒度归因待补证；优化状态：局部算子/接口契约已验证，生产方案待实现与整机测试；闭环状态：未测试，原录包不能证明通过。**

配套目录：[审查产物](../artifacts/perception_v7_performance_architecture_review/)。核心表：[阶段审计41项](../artifacts/perception_v7_performance_architecture_review/stage_audit.csv)、[复算基线](../artifacts/perception_v7_performance_architecture_review/baseline_metrics.json)、[27项消融](../artifacts/perception_v7_performance_architecture_review/ablation_results.csv)、[本轮测量附表](../artifacts/perception_v7_performance_architecture_review/measurement_tables.md)。所有源码位置以当前工作树文件为准，详细行号、函数、频率、线程和失败行为见阶段表。

## 1. 执行摘要

当前首要障碍是**候选准备及验证路径经常耗尽可用截止时间，并受到地图消费和共享调度的影响**，而不是已有证据能够单独证明的“OSQP太慢”或“Python所有计算都慢”。834次最终计算超限中，223次尚未记录QP装配，563次进入装配但没有solve调用记录，48次调用了solve；最后两项不能进一步凭旧日志拆成setup、几何约束或GIL占比（E1/E2）。

本轮得到五项会影响决策的新结果：

1. **缓存键修正不是主救济措施。** 直接重读四个bag的947条有效快照，原始cells相同24次，occupied语义相同27次，只增加3次机会；24/944是实际Python准备回调口径，947是有效发布快照口径，不能混用（E1）。
2. **复用C++膨胀有充分的本包等价证据，但必须补边界。** 本包947个有效快照逐体素检查，给C++ crop补上Python同样的5格阻塞边缘后差异为0。未经边界处理不能直接替换。此结果覆盖本包完整crop，不等于未来移动crop或真实墙面清理已通过（E1）。
3. **不能把百毫秒QP尾部全部归因于dense→CSC。** 12个真实输入派生fixture中，最终dense堆叠/切片/转换的“各fixture中位数的中位数”0.458ms，预索引CSC原型0.218ms；setup约2.258ms、update约0.093ms。原型省约0.24ms，且未包含首次triplet构造，无法解释线上101ms P95（E1）。
4. **提交计时少算了排队。** 24个正式普通候选的release→commit P95为132.83ms，9/24超过100ms；成功样本本身也不能用69ms中位计算时间宣称100ms通过。全正式周期release→return P95为241.22ms，且有239个跳过的释放，另行报告（E1）。
5. **生产代码已有重要优化。** `fixed_qp_matrices/qp_structure`有LRU；OSQP已有setup/update分支；`WallTimer`会跳过旧释放；`Node.map`重建在锁外；提交有净空变化界。不能将这些当作拟新增功能。仍有锁内源验证、提交完整重验、重复地图数据转换及跨模块重复工作（E2）。

推荐：**C++单一地图写者 + 精简碰撞快照 + Python有界规划worker + 后台源维护 + 统一验证证书**。先保留Python研究流程与OSQP，按实测决定批量C++热点。备选是统一C++地图/规划核心；只有推荐方案在同机三次A/B仍不能同时满足延迟、新鲜度、普通候选供给和安全门槛时启动。不能为了性能删掉3s连续验证、0.1s执行许可、C2交接或预测风险生命周期。

## 2. 材料、版本、统计窗口与基线复算

### 2.1 身份和环境

官方master本轮读取commit为`bfda51284c8c1b476043255a8145ef925a3778a5`，恰与工作区HEAD相同，**不代表工作树是官方原版**。工作树已有大量修改和未跟踪模块，本轮保留。`worktree_before.txt`、`worktree_diff_stat.txt`及`source_hashes_before.json`记录审查基线。官方五个文件实际下载到独立`upstream/`，生成[实际diff](../artifacts/perception_v7_performance_architecture_review/upstream_diff.patch)，不是凭印象比较。

本轮重新SHA-256核验：bundle 88/88、四个bag 4/4、source_manifest 219/221。两处不一致是`test_visual_acceptance.py`和`package_perception_results.py`，不是此次运行算法改动；逐项结果在[材料验证](../artifacts/perception_v7_performance_architecture_review/material_verification.json)。原始文件在`D:/同步文件/review_bundle.zip`及`scene_0.bag`至`scene_3.bag`，bundle解包和旧提取数据在`artifacts/perception_v7_return_review_20261209/`。本轮对所有bag重新哈希并重读地图，另用新脚本逐条核对1835求解、12609事件、142源报告和949发布计时的JSON载荷及录制时刻，与旧提取数据完全一致（`raw_event_verification.json`），再进行独立复算；没有重跑旧总结脚本冒充新分析。

回传环境Linux 5.15、ROS Noetic、Python3.8.20、NumPy1.24.4、SciPy1.10.1、OSQP1.0.4，CPU i7-12650H/16逻辑核。工作区CMakeCache显示Release及`/usr/bin/c++`，但不是本轮可执行的Windows编译器；回传没有可复核的每个ELF构建ID/实际BLAS线程和完整内存信息，构建日志成功不能独立证明二进制与源码逐字一致。

本轮离线环境Windows11、i7-11800H/16逻辑核、CPython3.12.16、NumPy1.26.4、SciPy1.13.1、OSQP1.0.4，OPENBLAS/OMP线程设为1；利用已有`artifacts/refiner_runtime`，未安装升级生产依赖。普通PATH的MSYS Python与轮子ABI不兼容，改用Codex自带CPython成功。物理内存CIM读取受限，未伪造容量；[环境文件](../artifacts/perception_v7_performance_architecture_review/environment.json)记录可得值。上述硬件/系统/NumPy差异意味着Windows微基准不能与Ubuntu旧耗时相减当系统收益。

实际launch日志为`step6_truth.launch`；节点连线为depth_detector→visual_depth_tracker→depth_scene→EGO地图/源规划及predictions→dynamic_candidate_refiner。frame为`sim_world`，resolution=.1m、inflation=.5m、Python radius=.4/margin=.1、horizon=3s、lead=.1s、budget=.075s、max_prediction_age=.2s、max_map_age=1s、snapshot_period=.2s。参数依据回传`bundle/parameters.yaml:110–158,211–221`，不是launch默认值推测。无动态执行器样本，本次为影子规划。

### 2.2 四类窗口不能互换

四个bag时间连续0.187～190.881s，共332284消息/1323260245字节，是一次录制。goal录制时间32.425s。共有1835条solve_details、1851条cycle事件；两个topic独立发布，不强行按下标一一对应。

|窗口|规则及n|用途|
|---|---|---|
|全包求解|1835|故障分类/前后目标分离|
|目标前等待原因|`reason==waiting_for_private_goal`，338|排除无任务等待，不等同按evaluation_time截断|
|非上述等待|1497|原报告所说“其余记录”；含边界在途回调|
|严格goal录制时刻后求解|`evaluation_time>=32.425`，1495|另2条在目标接收/回调跨界；具体行见goal_wait_reconciliation|
|目标epoch周期|goal_epoch>0，1513|任务周期的主要分母|
|正式周期|首次目标epoch wall_start+10s后，1431|正式墙钟跨度168.650980s，含全部失败/备用|
|正式时间后可见solve_details|按ROS起始时间筛出1416|比cycle少15条，不能拿来替代1431的阶段样本分母|
|正式普通提交|24：21 dynamic+3 unchanged|仅用于条件提交延迟，不作全周期性能|

全包普通候选26（23dynamic+3unchanged）、其中4条baseline NOMINAL_CONFLICT、备用65。名义0.1s段取并集2.492s/158.456s=1.5727%，不是26×.1机械相加，也不是实际执行覆盖。正式窗口61备用、1346 rejected、24普通。普通提交率24/1431=1.677%，无安全解需另分类，不能把所有未提交都当算法必可行失败。

|正式周期指标|P50|P95|P99|Max|样本/说明|
|---|---:|---:|---:|---:|---|
|cycle计算及尾部/ms|93.70|189.17|237.42|295.27|1431；650>100ms|
|残余queue_delay/ms|17.76|86.43|96.35|100.00|1431；850>10ms|
|实际周期/ms|106.35|190.33|237.88|295.73|1430间隔|
|release→return/ms|124.70|241.22|282.67|387.68|1431逐行queue+cycle，含失败|
|release→普通commit/ms|77.04|132.83|140.50|142.77|24；9>100ms；其余1407周期无普通提交|

993=650∪850，交集507；不是993个计算超100ms。`WallTimer`还报告正式窗口239次missed_releases，此数不能被1431已执行回调掩盖；周期全分母需同时报告释放/跳过/尝试/无提交。`release_to_return`是本轮对同一cycle相加得到，合法；不同阶段分位数相加不合法。

### 2.3 阶段样本口径

原报告665个QP/走廊、72个solve、916静态/动态来自正式cycle事件。全包solve_details复算为693/79/954；另正式时间截取solve_details又不同。`baseline_metrics.json`同时保存`stages_all`、`stages_formal`、`formal_event_stages`，不要选择最有利口径。C++快照字段949条含一次无融合/无效状态，fusion948；snapshot有效过滤不同会得到948或949，因此注明所取字段和正值过滤。ray包含endpoint，不能重复相加。

## 3. 当前完整流程、关键路径和失败归因

```mermaid
flowchart LR
 D[深度+相机位姿] --> DET[C++同步/深度簇/像素标签]
 DET --> TR[Python跟踪/失联生命周期]
 TR --> SC[DepthScene]
 TR --> PR[预测框序列 20Hz]
 SC --> MAP[C++投影/端点归属/射线/占据组合]
 MAP --> INF[全图膨胀]
 INF --> SNAP[200ms四层快照+诊断]
 INF --> EGO[EGO静态源规划 同一spin]
 SNAP --> FG[Python转换/再次膨胀/三轴前缀和]
 SNAP --> ACK[tracker区域及map ack]
 FG --> WORK[100ms worker]
 PR --> WORK
 EGO --> SRC[源有效性检查]
 SRC --> WORK
 WORK --> QP[参考验证/走廊/候选QP/连续验证]
 QP --> COM[最新版本/状态/C2复核]
 COM --> PUB[轨迹+0.1s许可]
 PUB --> EX[执行器排队/激活/控制桥]
 EX -.本包无证据.-> ODOM[里程计反馈]
 ODOM --> WORK
```

输入输出和触发见`stage_audit.csv`41行。重点边界：detector采用ApproximateTime(5)/.03s；tracker按新检测维护历史并50ms预测；视觉融合由新DepthScene调用updateOccupancyCallback，不能把20Hz计时器当实际有效融合率；snapshot为5Hz配置；EGO与GridMap同`ros::spin()`；Python各订阅连接/Timer/WallTimer有不同线程，但共享解释器和RLock，不能称所有阶段完全串行。

```mermaid
sequenceDiagram
 participant R as WallTimer
 participant L as Node锁/源维护
 participant W as 规划worker
 participant M as 地图回调
 participant C as 提交/执行器
 R->>L: release后实际开始/等待锁
 L->>L: request_source全源verify+101采样/输入深拷贝
 L->>W: 固定snapshot/prediction/state
 M->>M: FreeGrid重建在锁外/GIL与CPU竞争
 W->>W: rolling_reference→baseline verify→corridor→seeds
 W->>W: QP build含setup/update→solve→残差→连续verify
 M->>L: 完整grid切换
 W->>C: 最新输入复核（可能锁内全检）
 C->>C: 发布/许可/执行激活（本包缺后段）
 W->>W: solve_details/marker/事件序列化尾部
```

地图准备是异步接收工作，不包含在每次refine的75ms预算内，但增加CPU/GIL争用和输入年龄。`cycle_ms`从worker进入到诊断尾部，`processing_ms`在发布后/诊断前；release→提交必须加本cycle的queue。锁等待在tick进入后也占用cycle；现有queue只是进入回调前的残余释放延迟。

### 3.1 834超限的可证实分组

|组|n|求解状态字符串证据|能够断言的阶段|
|---|---:|---|---|
|before_qp|223|0条attempt、0条iterations|轨迹准备、基线验证、端点计算或其后budget；无法定位唯一行|
|qp_build_entered且solve=0|563|合计43条预筛attempt、0条iterations|至少进入过装配；可能在走廊/geometry/seed/setup/update/截止检查；不能全算dense转换|
|solve_called|48|56条attempt，48个记录含iterations|至少一次solve，后续预算/验证或多种子导致终止|

786=223+563。`measured(osqp_solve)`围绕调用且`qp_count`在其后，零计时同时没有iterations记录，支持未调用solve；旧日志没有调用入口ID，不能排除极端计时缺失。`finally`会将超预算的原失败覆盖为`compute_budget_exceeded`，所以最终reason不是精确退出phase；需保留first_failure/final_phase。各组前序阶段n/mean/P50/P95/P99/Max在timeouts字段，非零耗时既可能包含多个种子，也可能包含多个检查。

### 3.2 长尾证据与缺口

本轮输出前100慢样本`tail_samples.csv`，并按reason、障碍数、attempt数分组`tail_groups.json`。它们能区分参考失效、静态细分失败和动态几何工作；无法补出未记录的每周期访问体素、QP nnz、锁等待或CPU争抢。不能通过“只一个障碍”排除细分/种子长尾，也不能用函数wall确定GIL百分比。

新增90次离线Refiner回放（30输入×3、另1次预热、75ms预算、没有ROS竞争）wall P50/P95/Max=38.26/55.38/61.65ms，QP build=4.50/7.47/19.23ms；86输出通过、4预算拒绝。**它缺previous candidate和完整goal，且没有提交复核，既不是原包精确回放，也不是优化前后收益。** 支持“线上长尾需节点条件和真实全状态复现”，不支持“隔离快所以闭环通过”。独立cProfile显示verify、内部停顿根求解、boxes与索引为值得细分的调用热点；pybind及profile结果的嵌套计时有异常，不能将其cumtime直接当周期占比。以[补充埋点契约](../artifacts/perception_v7_performance_architecture_review/trace_spec.md)收敛归因。

## 4. 各阶段必要性及删除/合并清单

分类A实时必需；B必需可异步；C按需/缓存；D重复可合并；E诊断离线；F研究目标无必要。多数阶段是复合分类，不能因为一部分E就删除整个模块。

|阶段/源码|当前成本口径|分类与重复|推荐处置/收益证据|保留功能与风险|
|---|---|---|---|---|
|GridMap raycastProcess:374|P50 50.94/P95 62.98ms|B，重复坐标索引/全图flag清零|索引复用，访问戳与dirty计数；收益待E4|端点保护和后续ray传播不可删|
|clearAndInflateLocalMap:607|24.61/30.69ms，含清理|B/C|dirty块带halo重建；不是直接擦旧halo|保留重叠占据，需逐体素回归|
|snapshotCallback:1206|18.32/23.40ms，949字段|D/E|取消规划常态四层/JSON；E3减少反复hash查找/传输|证据仍由C++保留，按需诊断|
|FreeGrid:74–132|107.49/206.63ms，944回调|D/C|直接mask+边界，不再重膨胀；去tuple转三层；947本包等价E1|原始观测不能从mask推回；元数据/有效性保留|
|prefix/free_box:179|构建隔离5.44ms；2000小盒30.01ms|C|测试局部scan/批量查询；不可仅凭O(1)保留|大盒/大量查询可能更适合prefix|
|request_source:387|未独立计时，持锁|B/C|剩余源路径证书+后台维护|固定最终目标/失败恢复不删|
|rolling_reference:25|trajectory_prepare全包2.04/36.47ms|A/C|固定模板已有缓存；201采样按源/进度复用|绝对交接状态必须每slot更新|
|QP final dense:355–362|12fixture中位约.458ms|D/C|直接CSC且缓存结构；E1局部省.24ms|不能预言消掉101ms尾部|
|setup/update:369–379|包含qp_build|C|完善结构键、避免不必要结构翻转；已有持久化|保留正确P/A拓扑和dual映射|
|verify:140/assess:161|正式静3/33.38，动1.85/34.22ms|A/C|同对象同版本证书复用，数值/连续保障保留|QP几何线性化不能替代独立认证|
|recheck_updated_inputs:585|正式submission .01/4.52ms，失败偏样本|A/C|锁外相关变化复核+短锁CAS|最新输入、执行时隙、状态误差仍需确认|
|solve_details/live_markers|cycle尾部未细分|E|异步限频；保留最小审计ID/失败trace|不丢执行授权和故障关联|
|legacy restored_object_voxels|协议注释恒0|F（兼容后）|新schema可删；不是重要耗时|旧消费者兼容阶段保留|

可以彻底省去的是**正式规划消费者的重复膨胀、非诊断用途的static/pending数组转换、tracker不需要的完整体素传输、重复构造完全相同矩阵结构、实时marker/大JSON生成**。其中前三项需要新接口和等价检查后删除，当前不能直接删代码上线。不能删除证据归属、持续碰撞验证、原单位残差、交接和授权。清理、源路径、空间索引可按变化触发；地图融合/轨迹种子与数值solver仍可能是瓶颈。

## 5. 官方EGO与当前建图的源码级对比

基准为[官方固定commit](https://github.com/ZJU-FAST-Lab/ego-planner/tree/bfda51284c8c1b476043255a8145ef925a3778a5)。源码已本地保存，以下行号指`upstream/src/planner/plan_env/src/grid_map.cpp`；对照本地路径在diff中。

### 5.1 原始机制及动态局限

官方`projectDepthImage:201`把深度内参投影到世界系，过滤无效/范围和可配置深度过滤；`raycastProcess:327`对端点hit、沿ray miss计数，随后按hit/miss票数更新clamped log odds；因此**运动物体移开后重新被自由射线扫过时可以清掉历史占据**，不是完全不会清理。遮挡/不再观测区不能保证及时清除，也没有对象身份可在确认运动后立即撤回该对象过去贡献。

官方`clearAndInflateLocalMap:521`清局部边界外数据、在local_bound扫描占据并立方膨胀，`grid_map.h:getInflateOccupancy`为查询；优化器和FSM用其检测控制点/曲线采样碰撞。其unknown查询语义是占据证据优先，不生成本项目的三轴prefix、动态预测框、独立连续时间风险证明。官方默认可选虚拟天花板；当前研究约束要求无人工天花板占据，不能直接恢复默认该逻辑。

官方ray在已遍历体素遇重合`break`（420–422），本项目改为“重复写跳过但继续射线”（当前约498），这是清理语义变化。不能为了回到官方速度把continue改回break；两条ray共享体素不代表余下路径相同。完整替换原版可能重引入历史占据残留。

### 5.2 功能与代价对照

|功能|原始EGO|当前实现/新增|必要性与计算开销|可简化性|
|---|---|---|---|---|
|深度/位姿|原始同步投影|detector标签+tracker共同DepthScene后融合|动态归属必需；帧/深度/标签拷贝，新增检测并非官方地图固有成本|可减少重复图像转换，但要同帧标签|
|射线/log odds|端点hit、ray miss、重复ray提前退出|端点保护集合、每ray继续、对象reset+surface miss、多次索引|清理和墙面保护必需；访问次数增加，哈希访问新增|索引/访问戳优化，不能盲改传播语义|
|动态归属|无|ObjectOccupancy cell↔owner双向unordered集合|确认后撤销自己贡献、防墙误清；随贡献数线性|必须有归属或等价证据，不必固定当前容器|
|未归属/墙面|单层log odds|SurfaceEvidence stable/pending，3次新miss才移除，稳定结构不被动态claim删|真实结构保留和歧义处理必需；hash查询|stable/pending展示可简化，证据不可丢|
|膨胀|局部区域|occupancy_inflation.h全图清零+全域occupied查+每点halo|重叠障碍保留正确但更大扫描域；含在24.61ms|dirty块带halo/引用计数可选；计数溢出与边界要测|
|占据合成|log odds|背景∨hit∨object∨surface|多个unordered查询，snapshot重复调用occupied/static|每体素一次合成结果缓存，变更时维护|
|快照|没有VoxelMap跨Python流程|四层int8数组+pending512条JSON+元数据|架构适配，约2MB/帧；额外18.3ms构造|紧凑碰撞层，证据按需|
|碰撞地图|C++inflate buffer|PythonFreeGrid重新膨胀+prefix|架构适配重复；非动态避障理论必需|合并到唯一碰撞语义|
|连续静/动态验证|不具本项目证书|Bezier hull、相对距离变化界、提交新输入界|当前安全功能需要；不等于原EGO点查重复|缓存同对象证书，保留保障|

新增端点处理2.256ms P50属于ray内子项；全图清理/膨胀24.61ms、快照18.32ms是可识别成本，**没有同条件官方融合对照，不能说这些时间全部是新增开销**。射线总50.94ms不能归因于SurfaceEvidence单项。必要补测为原始相同深度输入频率/分辨率/尺寸/保护体的A/B及每模块开关；M5会改变观测语义，必须并列墙面/遮挡清理真值指标。

### 5.3 四种地图路线

|路线|动态清理/墙面|静态建图/碰撞|一致性/时耗依据|工作量与研究影响|
|---|---|---|---|---|
|A 原EGO+最小动态处理/M5|入口过滤只能防新污染，不能撤销确认前旧贡献；直接框内清除会伤背景|原静态地图可复用；仍需预测/连续验证|少一部分证据计算，但收益E4；历史拖影/遮挡不能假定等价|若补owner ledger及保护，已重新引入最小分层；研究对照有价值|
|B 当前C++证据、去Python重建|保留现有归属和墙面保护|C++mask补crop边界等价，本包947通过|消除已知重复；E1功能、E3端到端收益|M，推荐近期主线|
|C 地图与规划统一快照|保留证据可同B|EGO/走廊/验证同snapshot|最佳一致性，减少进程转换但所有权需改造|M–L；推荐逐步吸收，非一口气重写|
|D 最小缓存/消息/调度优化|原语义不变|保持旧双图|缓存仅新增3次，不能独力100ms|S、易回退、作为B前置诊断|

结论：当前复杂**消息层和双地图不必要**；对象贡献与独立背景/歧义证据代表的语义仍需要。可以以官方地图为底座实现更小的动态补丁，但要包含端点保护、确认前贡献撤销、重叠背景保留与正确自由ray；“只屏蔽动态深度”不足以满足当前目标。推荐B为基础、吸收C的统一snapshot协议，M5作为替代架构实验而非默认优化。

## 6. P0-A：地图重复工作、统一接口与消融

### 6.1 字节、执行和缓存

本包有效crop约49万格（精确shape/bytes逐快照见`map_scan.json`）；四层int8载荷约1.96MB，5Hz约9.8MB/s加元数据，TCPROS及多订阅者还有额外负载。单个bool mask约.49MB，padded int32 prefix约2MB；raw cells、static、pending、mask、filter临时、3次cumsum及ROS Python对象同时存在，峰值远超wire bytes，尚未测RSS。cpp全域膨胀扫描不一定等于crop N，不能以49万格推全局访问数。

数据路径：DepthScene浮点深度/标签→GridMap投影→endpoint哈希/对象表→ray唯一写→占据组合→inflate全局buffer→snapshot四次push_back/反复查询→ROS序列化→Python msg数组→np.asarray/astype→minimum_filter→np.pad/int32→三轴cumsum→走廊二分和验证递归free_box。射线访问数、唯一写、变化体素、query个数原记录未给；本轮map_scan给相邻occupied变化量，不能当ray访问计数。

947有效地图相邻比较：raw same24、occupied same27、语义相同但证据不同3。实际944prepare cache复用24。未知→自由的独立case，center_free及prefix不变而原cache不复用，已通过`bench.py`断言；并不意味着线上大量地图都只是未知→自由。

|缓存条件变化|碰撞数值缓存|观测/有效性元数据|
|---|---|---|
|只revision/stamp变化，几何与完整occupied相等|可复用|必须接受新证据stamp并重新有效性/覆盖判断|
|unknown↔free，unknown_allowed规则不变|可复用|原始证据不能篡改；diagnostic独立|
|occupied任一格变化|重建或严格dirty更新|版本推进|
|origin/shape/resolution/frame/map epoch变化|失效|旧坐标不能套用|
|body extent/ceil padding/形状/边界/unknown策略变化|失效|更新schema/policy并禁止旧证书|
|预测风险归属/退役变化|mask若相等可复用|scene coverage仍必须重验|

`contract_checks.py`覆盖上述键及clock reset；它是设计契约测试，非生产实现。哈希可作为快速不等判断，但匹配后用全内容比较或可信单写者变更计数；不能以version相等猜碰撞内容，不能把缓存当刷新观测时间。

### 6.2 新微基准与解释

一个真实crop、1预热+15次，Windows单线程：FreeGrid(array)13.26ms、tuple输入61.00ms；三层tuple→int8转换单项40.78ms；膨胀4.97ms、prefix5.44ms。生成消息`devel/lib/python3/dist-packages/plan_env/msg/_VoxelMap.py:384,427,435`的普通deserialize使用struct.unpack，输出Python int tuple；本轮以同类型tuple模拟其输入。额外测四层int8 struct.unpack为7.81ms，不包括完整ROS消息/网络，也不在FreeGrid时间内。不能将上述时间与线上107ms的差额等同GIL。语义比较并复用数值仅.082ms，但不含生产元数据/输入校验，不能当完整M1时间。

2000个固定随机小盒：prefix查询30.01ms，直接np.all scan9.78ms，结果2000/2000相同。这个负结果说明小盒里Python的8角prefix索引并不天然占优；大盒或高查询数可能反转。选择依据应是`T_build + Σ T_query(volume)`及最坏递归2048节点，继续测真实query体积分布/大盒/边界，不能凭当前小盒样本删除prefix。可选批量C++盒查询或按需scan，prefix只在实际查询量能摊销时建立。增量Fenwick等会增加更新与查询复杂度，在本包碰撞几乎每帧变化下未证明更优。

完整947crop在ceil(.5/.1)=5、未知可通行、crop外不可通行条件下逐体素对比：边界校正后零差异；未经校正947个都存在边缘差异。序列中含31次geometry变化，已覆盖本包这些变化；30保存crop额外验证同样通过。这优于旧1501个采样查询的证据，但仍不是任意crop移动、global halo外部占据、配置变更或人工ROI清理验收。

### 6.3 推荐设计、收益与交付

唯一写者GridMap，读者EGO静态参考、动态refiner、独立安全复核共用一致collision revision。详细字段/生命周期/增量恢复见[架构决策](../artifacts/perception_v7_performance_architecture_review/architecture_decision.md)。Python可**完全取消占据重建和重复膨胀**；首阶段仍保留消息解码、格式/时效/会话校验、crop边界约定以及可选prefix构造。若batch查询/同进程扩展接管盒验证，prefix亦可从Python取消；在目前独立ROS进程中不可能连传输和元数据成本都无条件归零。

M0已复算/微测，M1仅语义缓存原型，M2逐体素等价，M3转换算子，M4局部查询对照；M5和M6未运行。生产M2依赖明确body参数/边界契约，M3移除诊断层依赖诊断旁路，M4可能与查询下沉耦合。预计消除重复filter/prefix和转换的方向置信较高，端到端节省多少ms置信低；本轮不做跨硬件相减预测。接受条件：逐体素/边界/未知/真实轨迹可行性等价，墙面和真实占据无损，map age/normal供给不退化；失败切回legacy消费者。

## 7. P0-B：QP装配、工作区、候选调度

### 7.1 数学模型与构造

`rolling_reference.template:9`对3s/.1s建立30span、33控制点、三维99个变量。固定起点3控制点（C2）后常规自由90维；到目标时还固定末3点，自由81维。非均匀crop和其它horizon可变，不能硬编码所有QP都是90。

目标是控制点贴近参考、二阶差分平滑和二阶导加速度正则：`h3=I+.1 DdiffᵀDdiff`（每轴Kronecker），`objective=h3+.1 D2ᵀD2`。以fixed参考为偏移，`P=triu(2*objective[free,free])`、`q=(2*objective@fixed-2*h3@target)[free]`。约束包括控制点displacement±2m、起点/终点C2等式、逐轴速度1m/s、加速度1m/s²、静态走廊Bezier hull、每相关obstacle/span的4个相对Bezier分离平面。微小可动不等式内缩1e-4；不通过放宽阈值提速。

固定：knots/degree/derivatives/h3/P和固定基础行。变化：state/slot→fixed/endpoint；reference→target/q；map→corridor；prediction breaks→span与boxes；seed→分离normal/行值及预筛路径；arriving→固定自由集与等式拓扑。现有LRU已缓存固定块，但每seed仍装dense a、a@fixed、free切片、nonzero扫描、CSC转换、键bytes和setup或update。geometry循环在部分qp_build计时外，落入other_solver；种子名字存在但无每seed用时。

### 7.2 实测结论及不确定性

12个捕获QP：90变量、360–490约束、A nnz618–1163；原始dense矩阵、vectors与CSC保存于`qp_fixtures/`，来源replay时刻及限定在qp_benchmark.json。仅重放已保存地图关联的输入，缺previous/goal，不宣称与线上每次QP完全同构。

|算子|12个fixture各自15次P50的中位/ms|意义|
|---|---:|---|
|原dense末段装配|.458|尚非全部QP build|
|预索引CSC原型|.218|结构坐标预先建立，首次成本另计；矩阵/shift等价|
|新workspace setup|2.258|相同数值配置|
|同workspace update|.093|相同结构同数值实验；实际变化可能数值重分解|
|cold solve|20.269|无time_limit对照，4000迭代上限|
|warm solve|13.864|部分fixture不改善，不能承诺固定倍率|

冷解12个中仅2个status solved，11个满足原单位残差，1个不满足；随后update/热解12个满足残差，冷热最大目标差约0.000323。达到max_iter且残差过不代表收敛，更不代表连续轨迹安全。冷热目标差异记录但对未收敛不能要求“目标一致即等价”。Q2只对矩阵和shift的数学等价做了断言，完整候选认证与可行率仍待Q6/节点实验。保留负结果，不把fixture通过数当实际供给。

线上QP建立P95约101.57/Max223.84ms的**已知成因范围**是累计目标/约束/种子/矩阵/setup-update工作和被抢占墙钟；其中多个处理间没有budget抢占点，单块也可能越过截止；预算实际由tick剩余时间缩短，baseline/source检查已先消耗时间。未记录细分计时意味着无法指定“X占Y%”。90个隔离回放QP P95 7.47ms及末段.46ms，反驳“已证明单纯dense造成百毫秒”的结论；需要在原Linux节点条件复现多span几何/线程竞争，按trace_spec分开测。

### 7.3 工作区与调度设计

本地OSQP1.0.4实际接口已成功运行setup/update/warm_start；[官方接口](https://osqp.org/docs/interfaces/python.html)要求CSC更新保持稀疏结构，P只用上三角。结构键应含P/A shape、indptr、indices、自由变量/行语义及模型版本；当前key用A拓扑与P.data，未显式列出P拓扑，适用于现有固定模板不等于任意未来模板安全。直接CSC需固定slots容纳normal某轴变0，避免浮点零导致模式抖动；结构真变时新setup或有限容量工作区缓存，不能把旧约束留下。update非零成本，warm_start x/y按时隙和行含义重映射，错配就重置。

推荐前3项：①细分几何/检查/solver与CPU争抢并设阶段截止；②缓存实际可复用boxes/span/行结构及直接CSC，保留原残差；③有界候选调度+验证/提交预留。Q1固定缓存已经存在，需测命中，不写成新收益；Q3持久workspace也已存在，优化其结构稳定性而不是从零重写。

候选顺序可用合法移位的previous→reference→有区别的侧绕/上下拓扑；现有左右上下种子是否提供独有成功路径必须逐seed记录。预筛只能证明当前线性化不可行，不把所有可行轨迹排除；按每seed预测P95成本和剩余budget决定启动，留下连续验证及提交余量。库求解不可随意异步强杀；过期输出不得授权。无安全解使用已认证续段/制动，否则明确失效。伪代码和Q0–Q6实施项见implementation_plan；Q1/Q5/Q6完整消融NOT_RUN。

## 8. P0-C：调度、新鲜度、时隙与端到端响应

### 8.1 实际调度与年龄

|任务|现状/频率|当前队列/锁|推荐|
|---|---|---|---|
|检测/跟踪|检测按帧，预测20Hz|检测同步5；tracker最新帧worker、状态锁|保留时序dt/历史证据；单槽只合并可跳帧输入|
|融合/EGO|同一C++spin，视觉scene触发融合|scene queue1；fusion与EGO互不并发|独立写者+不可变读快照或独立队列；先解数据竞争|
|snapshot|.2s配置|publish queue1、全量构造|新内容按需，元数据/观测更新独立；消费者只要最新完整|
|Python map|queue1/buff_size4MB，连接线程|建图在锁外，切换前后锁|单槽准备worker/紧凑数据；旧准备完成不覆盖新epoch|
|规划|.1s墙钟单worker|错过释放跳过，非无限任务队列|保持单任务，统计所有释放，准入阶段保留commit预算|
|源维护|tick内每约.5s及失效|全曲线检查/101采样持锁|后台1worker+1合并请求，只重验剩余相关路径|
|提交安全|每候选，safety timer20ms|最新版本可能完整静/动检查持锁|锁外证书/变化界+短锁CAS，撤销优先|

全包实际选用地图年龄n1822、P50/P95=375.5/582ms；严格目标时间后n1495变为396/597.6ms，P99 688.18、Max829ms。预测消息年龄目标后P50/P95/P99/Max=26/58/92/147ms；它是publication stamp年龄，不是每对象last observation年龄，失联对象需另外统计。

地图为何已滞后数百ms：观测先经过检测/跟踪→C++融合和同spin等待→5Hz快照等待→四层传输/Python约107ms准备→规划选旧完整grid。新增复算：949次发布诊断的acquisition_age中位/P95为145/183ms，944次Python准备回调入口为174/309ms（均含无效入口；异常最大1241ms）；publish_enqueue_ms为.531/2.424ms。该字段只覆盖publish调用返回，不能当完整网络/反序列化时间。不同集合的中位数不能相减分配传输开销，更不能拼成375ms。`queue_size=1`不能消除已开始处理的旧帧、TCP缓冲和反序列化；map重活锁外也不代表无GIL竞争。`request_source`及提交长检查进一步延迟接收切换。动态融合有效频率和实时因子需由相邻scene/cycle stamps一起复核，而非从timer配置推断。

定义：map_age=`use_ros-acquisition_ros`；prediction_age同时记录发布与对象观测两个版本；queue=`actual_mono-scheduled_mono`；release→commit同monotonic clock；感知→激活需同clock或跨时钟有误差界。地图stamp代表最后完成融合观测，不是地图中每个静态体素最近被观测的时刻。静态证据可持久，但用于动态清理/风险覆盖的新鲜度另验。旧日志缺actual activation及完整跨进程墙钟，端到端不能报伪精确数字。

### 8.2 年龄阈值的物理约束

不能随意把max_map_age=1s放宽。沿候选最近障碍法线，以可靠自由距离d、机体/跟踪误差和不确定性余量m、当前法向速度v、制动a计算：`v*(A+L)+v²/(2a)+obstacle_travel(A+L+v/a)+error <= d-m`。A为观测年龄，L为剩余直到制动生效延迟；按轴上限1m/s、a=1m/s²时静止障碍的一轴制动距离.5m。若可用净空d-m=.8m，则A+L≤.3s；若只有.6m则≤.1s；这些是说明公式的条件例子，不是本场景实测阈值。斜向需按法线及逐轴可达集计算，不能把总速度硬当1m/s。

对运动障碍必须加其观测外推误差/速度界，当前有限封顶框没有证明覆盖任意运动，无法从本包给出统一可认证年龄。推荐基于每候选clearance/已校准error推导允许A，上限仍不超过原配置；不足则不授权并尝试认证备用。以更快融合/快照/准备改善A，而不是重写stamp。新鲜度测试以实际被选中版本计算，不能只看最新收到的map。

### 8.3 状态机与时隙协议

`WAIT_INPUT→SOURCE_REQUESTED(request_id,map_revision)→SOURCE_READY→PLANNING(slot,versions)→VALIDATED→COMMIT→ACK_ACTIVE`。源失败同输入退避；goal/相关地图/实际进度变化才重新请求；旧请求结果有版本检查。MAP_LAG/PRED_INVALID使未授权候选失效，优先维护有证据的当前短许可和安全备用；备用失效进入显式FAILSAFE，不能悬停未验证空间。时钟回退/执行器重启进入新epoch，清所有slot/permit/证书，等待新鲜状态；未来小消息有限暂存，到有效时间且未过墙钟等待上限才接纳，真实陈旧/乱序拒绝。

已复现候选38 94.244s→39 94.236s；根因是`previous.start+.1`与`now+.1`切换无单调预约。纯合同原型预留下一slot94.344s能避免倒退，但仍须检查延迟上限、预测时域、状态传播和C2；不能仅改start字段。未激活candidate只作暖启动，交接状态来自executor确认的获许可轨迹。迟到取消、同slot替换有generation、reset全部撤销，不扩大0.1s授权。

### 8.4 新增同输入调度争用微基准

本轮额外完成`contention_bench.py`：同30个记录派生Refiner输入，每条件3次、每次先预热，三次轮换条件顺序；5Hz地图任务使用真实crop和Python int tuple，强制重建（不传previous）模拟原线上低命中负载。没有ROS/原节点锁/网络，不模拟新地图有效性。

|条件|n|refine P50/P95/Max ms|每次重复P50 ms|通过/预算拒绝|
|---|---:|---|---|---|
|无地图并发|90|36.88 / 41.51 / 60.15|36.97,36.46,37.03|87 / 3|
|同进程地图线程5Hz|90|38.58 / 64.91 / 73.47|39.06,36.89,38.94|87 / 3|
|独立地图进程5Hz|90|37.78 / 42.12 / 60.25|39.08,37.71,37.71|87 / 3|

这是同机器控制条件的E1：共享进程地图工作使规划wall长尾变长，分离进程在该小型实验中恢复接近无并发水平。不能把P95差23ms当线上GIL精确占比；进程隔离同时改变解释器、分配器和调度，且Windows线程CPU时钟粒度粗。地图CPU成本仍在，完整系统还需传输/锁/新鲜度与候选供给验收。

S0复算、S2的隔离机制微基准已执行；S1锁细分、生产S2回调隔离、S3有界消费、S4后台源、S5组合仍未实现。压力测试需CPU负载、突发地图、延迟/乱序、慢时钟/reset、短预测失效、参考受阻、候选迟到及ACK延迟；报告被丢/合并输入对有效观测的影响。成功必须同时改善map age、release→commit、missed releases与普通候选，不能只降低refine时间。

## 9. Python热点与C++/C迁移

|模块|实际计算位置|迁移价值及成本|建议|
|---|---|---|---|
|FreeGrid输入转换|Python容器→NumPy，三层复制|高可消除成本，优先改协议而非把同一重复流程翻译C++|P0先去重；C++唯一mask|
|minimum_filter/cumsum|SciPy/NumPy编译实现|改语言本身收益有限；重复构造更值得消除|取消重复，按需prefix|
|走廊/free_box/verify|Python递归/每盒八角NumPy标量索引|批量C++可能有效，维护难度中等|profile真实query分布后热点扩展|
|B-spline evaluate_many/矩阵乘|SciPy/BLAS|核心已native；evaluate单点de Boor循环及重复basis可减少|先批处理/固定span缓存|
|moves_without_internal_stop|每span roots/对象创建调用native eigvals|隔离profile提示热点；语言迁移能减小调用和分配，不是取消任务条件|先基函数/二次根专用稳定实现A/B|
|预测/生命周期|Python对象管理，NumPy几何|本包少对象，未证为主耗时；不能删失联保护|保留，先计时|
|QP装配/normal/可达预筛|Python循环+NumPy小矩阵，最终SciPy CSC|最终转换局部省.24ms；上游约束遍历待测|直接稀疏+复用后决定迁移|
|OSQP|本来C/C++底层|重写接口不能消除求解迭代；setup/update正确复用优先|不换solver，不纯C重写|
|动态verify|NumPy批量sample/box及连续下界|需保留所有模型breakpoints；可批量而非缩短时域|先消重复boxes，C++按热点|
|提交与调度|Python锁/GIL/ROS序列化|缩锁和输入协议的收益不依赖语言；统一C++可减少IPC|中期条件迁移|

策略比较：优化Python（低成本、首选）；Python+C++批量热点（推荐按实测扩展）；地图/装配/连续验证核心C++（备选，数值回归M–L）；全部在线C++（成本最高，研究策略迭代更慢，无现证据要求）；纯C（比C++无已证明优势，破坏Eigen/ROS接口复用，不推荐）。Python是主要热点承载层之一，但更直接问题是重复数据和调度。不能按代码行数或语言声誉判定，不能承诺固定倍数。

## 10. 验证检查的必要性与最小安全链

完整入口至执行的41项阶段包含输入几何/时戳、map metadata/raw depth、prediction模型/coverage、source、rolling baseline、corridor、QP状态/残差、动力学/C2、静态连续、动态连续、提交最新版本、slot/permit、备用和诊断。源码函数/条件/频率/失败处理详见stage_audit；没有单项计时的明确标未测，不能用累计static_verify假造每个检查的耗时。

|检查组合|是否重复|处置及承担剩余保障的模块|
|---|---|---|
|source接收prepare_source vs request_source全旧曲线verify|同曲线/同碰撞语义/同覆盖区间时可重复；后者常含已走段|共享源证书，后台只检查剩余路径；当前reference改变需新验|
|source vs rolling reference vs优化candidate|曲线/绝对时间不同，不是天然重复|滚动重拟合改变几何，candidate改变控制点，分别认证|
|QP静态走廊 vs FreeGrid.verify|前者线性约束，后者独立数值/真实map连续几何|保留原单位残差与独立验证；可复用相同span变换|
|QP分离平面 vs assess|线性化保守平面与连续相对距离界是不同保障|保留动态独立连续界，不以采样clear替代|
|candidate verify vs提交最新map verify|map内容未变时重复；内容变必须重验相关体积|证书键collision revision+trajectory+policy；latest freshness和scene coverage始终检查|
|同预测同candidate多次assess|绝对时间、frame、风险生命周期/模型完全同才可复用|动态证书缓存，旧净空通过submission_change搬运到新预测；净空不足做完整复核|
|预测shape/finite重复validate|可合并一次immutable snapshot入口校验|每使用/提交仍检查年龄和覆盖；不可仅保留首次时效|
|marker/诊断sphere/cube对照/大JSON|不承担在线安全证明|异步/失败按需；授权最小事件日志保留|

静态P95长尾有递归细分、每节点indices/free_box、边界拒绝和GIL竞争等源码上可触发因素；动态P95随障碍/span/采样与重复检查增，当前日志不能定量唯一归因。原型小盒查询和profile揭示优化方向，不能声称已证实线上尾样本属于某具体原因。

最小验证链：输入immutable snapshot的结构/来源一次校验→每slot时效/风险覆盖→参考复用或新构造→必要QP+原单位残差→完整3s静态Bezier hull/动态连续下界/逐轴动力学/C2/任务条件→最新相关变化界和状态误差→短锁版本/slot事务→0.1s许可→执行器许可/顺序/取消/激活守卫。地图/预测/曲线未相关改变可复用证书；改变时只在有严格影响域/区间证明下增量验证，否则完整验。备用曲线的安全认证同样保留。没有证明安全等价的检查，本轮不建议直接删除。

## 11. 推荐最小架构、备选和预算

```mermaid
flowchart LR
 PER[检测/跟踪/风险生命周期] --> MAP[C++唯一证据写者]
 MAP --> SNAP[不可变紧凑碰撞snapshot]
 MAP -.按需.-> DIAG[证据诊断/可视化线程]
 SNAP --> SRC[后台EGO源/剩余路径证书]
 SNAP --> W[最新值slot与输入锁定]
 PER --> PRED[版本化预测]
 PRED --> W
 SRC --> W
 W --> SEED[有界种子/CSC工作区]
 SEED --> VER[3s独立验证/证书]
 VER --> CAS[相关变更复核/短锁CAS]
 CAS --> PERMIT[0.1s许可/执行确认]
 PERMIT --> W
```

核心实时路径slot/input→reference→corridor/QP→验证→commit；地图写入、源维护、诊断异步，固定模板、碰撞索引和证书按需。异步任务仍占CPU/RAM，需容量限额。主方案优于D，因为缓存新增仅3次；优于直接M5，因为保留归属/背景安全证据；优于立即全C++，因为当前末段矩阵转换并非百毫秒解释，先去重和缩锁更可逆。软目标不达且证实剩余Python细粒度/IPC是热点时再转C++备选。

|阶段|当前P50/P95 ms（各自口径）|推荐处理|推荐预算/依据|关键路径|
|---|---|---|---|---|
|C++融合|76.04/92.99|索引/dirty/有序worker|异步容量目标≤100ms每有效融合，E3待测|影响年龄和CPU|
|快照构造|18.32/23.40|compact/诊断旁路|目标≤5ms，E3，非实测收益|影响年龄|
|Python map_prepare|107.49/206.63|去重复转换/膨胀|目标≤15ms接收准备，E3|异步影响年龄|
|worker输入/参考|混合锁+trajectory字段|后台源+immutable输入|8ms（不含5ms队列）E3|是|
|走廊/种子/装配|正式1.07/24.72及33.70/101.57|CSC/几何复用/候选准入|20ms组合预算E3；不是两分位相加|是|
|setup/update+solve|setup在build；solve14.24/32.95|结构复用和截止|22ms预算E3|是|
|验证/备用|静3/33.38、动1.85/34.22|证书、批量查询|20ms预算E3，尾部须压制|是|
|提交|.010/4.52，含大量无candidate|CAS+版本语义|5ms预算E3|是|

保守路线90ms、推荐80ms、C++探索48ms的分项分配见architecture_decision；都是设计限额，**没有声称加总当前中位数得到未来总耗时**。最低验收release→commit P95≤90ms、超100ms<5%，未提交不丢，P99/Max独报。争取纯在线计算≤50ms；有限样本零超限不是硬实时WCET证明。

## 12. 与其它V7缺陷的依赖与实施顺序

|缺陷|对闭环/性能影响|接口依赖/顺序|缺证据|
|---|---|---|---|
|P0-2起点倒退|真实执行器拒绝，候选再快也无效|slot/epoch/executor ack；执行验收前必须修复|真实交接/C2/许可压力测试|
|P0-3外推误差|错误预测缩小安全可行域或虚假clear|prediction snapshot/动态证书，性能实验可并行，执行前必须约束误差|独立真值/校准覆盖，当前未来观测不等于独立真值|
|P1-1动态边缘归属|pending残留触发静态失败与重算|owner/surface语义及compact证据接口不能丢|ROI、墙面/遮挡/边缘标注|
|P1-2EGO源失败恢复|357等待、锁内重复检查|后台source request ID/相关变化触发，与S4一起|不同拓扑和恢复任务成功率|
|P1-3时间入口|轻微未来误拒引发无效输入/重算|各入口有界暂存+epoch，不能改戳|乱序/reset/慢时钟与真实陈旧拒绝|
|P1-4验收误读|影子/备用伪装闭环，指标选样|本轮已分清；工具保留全部失败与missing|执行激活/连续coverage/ULog|

研究功能核对：当前`prediction_geometry/cv_predictor/risk_lifecycle`实现名义CV、固定几何margin、有限失联框及来源/生命周期约束；在在线调用链没有找到已接入的联合共形校准、对偶管宽生成/冻结证书。`docs/planning_review_20261127.md:339–364`描述这些未来研究步骤，不能计入实测开销。C1统一风险表达可沿snapshot/风险ID契约扩展，C3覆盖保证尚需独立校准；改变管宽生成、筛选或时域必须重新冻结规则/校准/验证，不为性能突破保证。有限框不称任意运动严格可达集；未知可通行、无人工天花板、真实占据保护维持。

实施DAG：T00证据→T01细分计时→T02缓存语义→T03精简map；T01→T04稀疏结构→T05候选调度；T03→T06调度→T07源；T01→T08slot；T03/T06/T08→T09证书；组合不达标→T10C++；T08+预测/归属T11→T12 SITL。每项文件/函数、改前后、输入输出、命令、通过门槛和回退详见[实施计划](../artifacts/perception_v7_performance_architecture_review/implementation_plan.md)。本轮不把生产实现混入审查任务。

## 13. 微基准、消融、回归与SITL验收

本轮实际执行：哈希核验/原bag事件逐条核对/统计复算；947有效map全量对比与相邻内容分析；30保存crop等价；一个crop10组算子各15次/1预热；2000小盒查询等价；12派生QP各算子15次；30 Refiner输入×3/1预热；额外3种地图并发条件各90次；缓存/时隙纯合同断言；重新用g++ -O3编译当前生产trajectory_schedule头的独立起点探针，确认`queued→out_of_order_start`。原始样本、CPU/wall分开记录在JSON，`start_order_probe.cpp/.log`保存复现。没有运行ROS/Gazebo/PX4整机A/B；没有生产M6/Q6/S5/V3/L2，所以消融CSV分别写PARTIAL_MICRO、BASELINE_RECOMPUTED或NOT_RUN，不填虚假收益。

统一B0固定工作树哈希+参数+bag哈希+版本+硬件+Release+线程。M0–6、Q0–6、S0–5、V0–3、L0–2逐因素验证，再组合；每变体3次新进程、固定预热10s，bag微基准固定随机种子7，SITL使用独立场景种子且记录生成配置。禁止将四个分包当四次实验。OSQP建模/残差容差、安全margin和horizon完全固定；未实现变体只能留任务，不能在launch命令里捏造开关。

等价验收：M全格mask+边界/unknown/原点/分辨率/不同保护体、重叠owner和移除；Q相同目标/矩阵/原单位约束、可行性及连续认证，不要求非唯一解逐位相等；S检查丢帧/输入序列/生命周期含义、CAS和latest值；V证明取消检查由谁承担相同保障；L同模型同容差同输入。M5涉及语义必须用独立ROI/真值看墙面保留与动态历史清理，不凭速度通过。

|验收维度|量化目标/分母|停止条件|
|---|---|---|
|释放计算|100ms释放；正常条件P95 release→commit≤90ms，>100ms<5%；所有目标后release/跳过/失败均报|只给成功分位数、漏跳过周期或计算快但年龄更旧|
|严格声明|P99/Max/每次超限和无提交完整；有限样本不宣称WCET|任一超限时不能称每轮严格100ms|
|进一步计算|争取纯在线计算≤50ms，包括必需验证|降低保护/约束/预测保证换速度|
|年龄|用第8节净空/制动/误差推导动态上限；报告使用版本P50/P95/P99/Max及对象观测年龄|旧观测改戳、放宽有效期|
|普通候选|预声明可行基准正式每600s至少95%有效释放得到普通新候选，actual普通授权覆盖≥99%；gap最长≤.1s为设计目标，P99/Max独报|靠悬停/制动满足供给；无安全解场景强制每周期新轨迹|
|任务完成|每个有已标注动态交叉冲突的可行试验均需普通轨迹实际激活并解决，目标到达；按冲突episode计成功/失败|只有candidate日志，无执行/轨迹跟踪|
|安全|碰撞0、时隙倒退0、未许可执行0、C2/逐轴≤1m/s与≤1m/s²；近失按固定真实保护体统计|任何未经解释的真实占据误清或授权越界|
|备用/无解|逐失败原因，认证续段/制动覆盖与任务恢复时间；没有安全备用明确失效|备用也失效却继续授权|

95%候选供给和99%coverage是为正常可行场景设定的工程目标，当前1.57%名义覆盖远未达；目标可能受离散许可衔接影响，需要slot协议保证，不能数字美化。真实无安全解的场景单列，允许不发新普通轨迹但必须有定义明确的安全行为和后续恢复。

每平台正式≥600s×3，静动态混合、窄门/通道、贴墙、遮挡/重现/折返、失联>3s、地图变化、时钟异常、CPU压力全覆盖；不是一段660s把全部边界模糊合并。上位机和Jetson Orin NX各自建B0，记录功耗模式、温度/频率/线程；不能把本Windows数字当Orin结果。先开环bag回归，再交互Gazebo/PX4 SITL（未来真值只评估、不进在线）。实飞需另行明确授权且仿真门槛通过。

## 14. 遗留证据缺口、补测命令与回传

本轮无法完成的核心项：同Linux硬件原EGO/当前完整融合A/B、ray访问/变化计数、细分QP装配与锁/GIL/序列化计时、生产紧凑接口与新调度实现、动态mask真值ROI、预测覆盖校准、真实PX4激活/控制响应以及Orin结果。主报告没有用设计预算填这些实测空缺。

所有可直接运行的命令见[reproduce.md](../artifacts/perception_v7_performance_architecture_review/reproduce.md)。本轮新建`replay_ubuntu.sh`启动独立11322 master并只回放原始传感器/位姿/目标；现有`perception_replay.launch`不产生真实飞行命令。`trace_probe.py`只订阅，内部埋点按trace_spec在隔离副本实施后再测。已有SITL命令和前置缺陷门槛明确列出，不自动解锁飞行器。

必须回传：完整源diff+SHA、构建日志/二进制build-id+依赖/CPU内存/线程、launch与全参数、完整bag和哈希、所有cycle/seed/trace事件、QP fixture（含previous/goal/slot/corridor/model版本）、CPU/内存/锁/丢帧与实验操作记录；M5和清理需regions.json/static_map.png/dynamic_boxes.png及真值标注；SITL需execution permit/status/activation、position_cmd/实际pose velocity acceleration、固件commit/参数/ULog、任务起终点与到达结果。缺哪项则对应结论保持待补证，不能重复要求整项目无界重写。

## 15. 最终结论与百分制自审

五个问题的直接答案：

1. **可省计算**：Python重复膨胀和多层转换、tracker完整体素负载、相同结构重建、正式worker的非必要诊断；取消前依赖明确协议和等价验证。证据维护和安全授权链保留。
2. **能否直接用原EGO地图**：能用作底座，也能靠新自由射线清历史；直接原样替换不能满足对象确认后撤销历史贡献、遮挡清理与墙面保护。最小动态补丁仍需要归属/独立背景证据，M5须单独验收。
3. **最耗时新增操作**：可直接识别的Python再准备107ms、全图清理膨胀24.6ms和四层快照18.3ms是重点；ray50.9ms虽最大C++阶段，未有同条件模块消融，不能宣称其全部由新增功能导致。端点归属子项实测约2.26ms。
4. **迁移C++是否值得**：去重和紧凑接口优先，随后批量盒查询/静态连续验证/实际约束装配热点；OSQP与NumPy内部已native，没有全部改写或纯C必要性的证据。
5. **是否过度验证**：有可复用的相同源/地图检查和重复校验，但不同轨迹、绝对时隙、预测及连续安全保障不能合并掉；用证书/相关变化/CAS精简，保留原单位残差、全时域、C2和0.1s许可。

QP百毫秒尾部发生在累计准备路径：源码包含几何/种子/稠密处理/setup-update及被抢占wall；其中哪个占主因尚待细分，新的.46ms末段基准不能替代线上归因。地图数百ms旧来自感知→融合→5Hz快照→传输/准备→选择的流水线与共享调度；应同时缩短数据路径和锁/周期等待。**首要阻塞是截止时间内缺少足够的新鲜、可验证普通候选，求解前预算耗尽是最直接症状；仅调OSQP或只修cache都不够。** 主路线B+C局部结合Q/S/V，备选统一C++在真实整机对照失败且热点证实后启动。

### 15.1 完整性自审（评价报告，非飞行资格）

|维度|得分/满分|依据|未满足/改进|
|---|---:|---|---|
|源码与数据证据|18/20|源码路径、哈希、版本/实际参数、窗口重算、失败分组、947地图重读|精确二进制对应/CPU锁细分缺失；T01补证|
|官方EGO对比/必要性|14/15|固定commit五文件实际diff、ray语义/owner/膨胀/四方案公平比较|同条件原EGO运行成本未测；M5|
|三P0专项|21/25|地图全量等价、12矩阵与90回放、调度release指标、接口/消融/计时方案|百毫秒长尾的独占贡献未闭合；生产M/Q/S组合未实现|
|语言/验证链|9/10|native与Python分开、负结果、41阶段/检查、证书替代职责|C++同模型L2与真实验证成本尚未测|
|架构/实施可行性|14/15|主/备路线、数据所有权、时隙、预算、13任务DAG和回退|部署并发接口需要隔离实现后审查|
|实时/安全验收|13/15|所有失败/跳释放/未提交、600s×3、SITL/Orin、年龄物理条件|实际闭环/ROI/预测误差真值缺失|
|合计|89/100|分析和方案基本完整，有新证据纠正旧推断|不追求虚构100分|

自审补充了原报告没有分清的338原因等待与340时间截断差异、cycle/solve缺失、release到commit超限、缓存只多3次、C++crop边界、QP已有workspace、WallTimer已有跳释放以及负向微基准结果。最终状态保持：**分析完成但关键归因待补证；优化方案部分原型验证、待实现/整机测试；闭环未测试/未取得通过证据。**
