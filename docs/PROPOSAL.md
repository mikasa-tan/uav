# RA-L Paper Proposal 方案 A 修订版

> 原始文件 [2026-09-15 DOCX](proposal_source_20260915.docx) 为定义依据。下文按文档顺序转换，公式使用 LaTeX，表格转为 Markdown。原文的计划与目标均不代表已验证结果。

转换核对涵盖 164 个数学对象（21 个独立公式、143 个行内公式）与 11 张表（含表头共 91 行、291 格）。保留正文和原文 20 处链接，批注和版式见原件。研究状态另见 [当前状态](CURRENT_STATUS.md)。

原文件 SHA-256 `b142b1d2b556509d9282b7d110d73a99f48ff243ae86942c33c2f54f11459447`

## 四旋翼重规划研究计划

Dual Guided Tube Shaping with Joint Conformal Calibration for Continuous Time Quadrotor Replanning

方案 A 修订稿  2026年9月15日

| 项目 | 本版定义 |
| --- | --- |
| 目标期刊 | IEEE Robotics and Automation Letters (RA-L) |
| 研究对象 | 单架四旋翼；未知静态环境中的局部重规划；存在预测误差的动态障碍 |
| 实现底座 | 计划采用 EGO-Planner ROS1 与独立 dynamic_risk_planner 精修层；实际完成度待代码与日志核对 |
| 内部目标 | 保留 2026-11-29 为内部目标；先按 6 页双栏组织论文，必要时扩至 7–8 页；验证门槛未过则顺延 |
| 版本日期 | 2026-09-15；采用方案 A，保留对偶管宽，优先检验校准后的增量价值 |

研究主线  在固定单时域失覆盖目标和在线预算下，检验局部对偶反馈能否通过相对管宽调整，提高最终联合校准后、截止时间内通过完整验证的轨迹返回率。统计覆盖与连续分离是必要支撑；它们不能替代对该增量价值的证明。

## 0 研究决策与范围

本项目研究单架四旋翼在动态障碍预测误差下的局部重规划。主要问题不是能否把共形预测接入样条优化，而是在相同预测、覆盖目标和计算条件下，有限次数的在线对偶调整是否提供固定形状和离线优化形状无法解释的规划收益。研究尚处于方法与实验设计阶段，本文不报告已完成的性能结果。

主版本采用 CV/KF 预测器、EGO 初始轨迹与独立硬约束精修。先完成同框机制实验，再进行闭环仿真及受控实机验证。新增预测网络不作为主线成立的前提。

方案 A 保留扫掠支持约束。同步相对轨迹方案 B 用于开发阶段的几何瓶颈诊断和转向判断，不计入本版已实现贡献。有限方向联合校准方案 C 留作后续研究，不进入本版主算法和主实验。

开发阶段固定有限次对偶规则、恢复分支、统计采样单位与完整接受条件。正式校准后不根据结果选择规则、缩小半径或改变评分范围。

贡献集中在校准后的在线对偶增量及其适用边界。连续时间覆盖、最大评分、决策相关集合和样条连续分离均有先例 [2–5,8,11]，不能再列为三个互相独立的一般方法创新。

保证范围：先证明单次预测时域的边际联合覆盖，再在几何与执行条件下给出“接受且碰撞”的概率上界。当前场景条件覆盖、固定认证集的高置信风险界和整场任务保证均不自动成立。

研究阶段  本文是面向 RA-L 投稿的研究计划，保留原数学与实施框架，重写研究定位和验证标准。参数、样本量和时延指标凡属目标均按计划解释；正式结果、平台配置和作者声明须由实际研究记录补充。

## 1 题目与摘要

### 1.1 研究题目

中文题目：面向四旋翼连续重规划的对偶管宽优化与联合共形校准

英文题目：Dual Guided Tube Shaping with Joint Conformal Calibration for Continuous Time Quadrotor Replanning

标题突出需要被验证的具体方法。是否保留“对偶管宽”作为最终论文核心，取决于匹配求解努力和离线形状对照后的正式证据。

### 1.2 研究计划摘要

动态环境中的四旋翼重规划需要兼顾预测不确定性、连续碰撞规避与有限计算预算。已有工作已研究轨迹联合覆盖、决策相关不确定性集合及连续样条分离，但局部规划敏感度对最终校准后轨迹生成的增量价值仍需在具体系统中检验。

本研究拟构造固定计算预算的对偶管宽生成规则。该规则基于代理二次规划的约束乘子，调整各障碍物和样条时间段的正值相对尺度；冻结完整规则后，在独立完整场景上重放并校准连续段最大归一化误差，得到最终预测管。随后将固定预测管用于无动态松弛的硬约束精修与完整执行检查。

在场景级可交换性、连续误差上界有效和评分规则一致的前提下，次序统计量构造给出单个完整预测时域的边际联合覆盖。结合完整建模、几何分离与确定性的执行误差条件，可进一步界定“接受且在该时域碰撞”的联合事件；该结果不自动等同于接受条件下或整个闭环任务的风险保证。

研究将以全部尝试中及时返回有效轨迹的比例为主效能指标，分别比较固定形状、匹配求解努力、离线优化形状与对偶形状。最终半径、校准系数、恢复分支及几何误拒绝用于解释机制，独立场景测试与闭环、实机结果分别报告。若校准后增量不足，或收益由额外求解解释，则收缩方法主张并重新评估投稿贡献。

Quadrotor replanning in dynamic environments must account for prediction uncertainty while meeting continuous collision constraints and computational deadlines. This proposal investigates whether local constraint sensitivities provide an incremental planning benefit after joint conformal calibration. A fixed-budget proxy quadratic program generates positive relative obstacle-span widths through dual-guided updates. The complete rule is frozen and replayed on independent calibration scenes, where compensated continuous-span residuals form a joint maximum score. The resulting radii remain fixed during hard-constrained trajectory refinement and execution checks. Under scene-level exchangeability and valid residual bounds, the construction provides finite-sample marginal simultaneous coverage over one modeled prediction horizon. Bounding the joint event of acceptance and collision additionally requires complete modeling and valid geometric and execution conditions. Evaluation will compare all-attempt timely valid returns against fixed-width, matched-effort, and offline-optimized shape controls. Final radii, calibration factors, restoration branches, and geometric rejection will be examined to distinguish competing explanations. Closed-loop and physical-flight outcomes will be reported separately. The post-calibration benefit and real-time performance remain to be established.

### 1.3 主文论证顺序

Scene context → frozen dual-guided widths → joint calibration → continuous hard refinement

主文围绕一个效能问题展开：对偶信息改变了什么，独立校准保留或抵消了什么，这些变化是否在公平对照下改善最终轨迹输出。统计命题、连续几何和系统日志分别承担有效性、执行条件和机制归因的证据责任。

## 2 研究问题与可证伪假设

| 问题 | 核心提问 | 支持证据 | 需要重新设计的情况 |
| --- | --- | --- | --- |
| RQ1<br>联合校准 | 如何将连续段误差组成整个场景的联合覆盖事件？ | 检查单时域联合覆盖、连续补偿和校准波动；90/95/97/99% 为原稿敏感性网格，主目标须在正式测试前选定。 | 系统性欠覆盖，或样本机制／连续误差界无法成立。 |
| RQ2 主问题<br>校准后增量 | 在相同覆盖目标与预算下，对偶反馈是否优于匹配求解努力及离线优化形状？ | 主指标为全尝试及时有效返回率；报告配对差及区间，并与预设最小实际效应 ${\Delta }_{min}$ 比较。 | 收益被联合系数抵消，或只来自额外求解次数。 |
| RQ3<br>连续安全 | 如何用有限维约束验证整段轨迹，并量化其保守性？ | 解析证书检查与固定轨迹诊断；明确移除连续约束的离散对照；统一连续碰撞评价。 | 约束或验证存在遗漏，或过度保守使系统不可用。 |

## 3 预期贡献与证据要求

### C1 配套的连续段联合校准构造

沿用连续上界、最大归一化评分与分位数校准，把障碍物预测误差与样条时间段、独立场景采样规则和规划接口对齐。本项是主方法有效性的基础，不作为独立的一般共形理论创新。

拟用表述：We instantiate continuous-span scene-level calibration with explicit temporal, measurement, and modeling assumptions to support the proposed tube-shaping rule.

连续时间共形轨迹区域已有直接研究 [3]；参数化轨迹评分、独立校准和异质轨迹覆盖也已有先例 [2,6]。需要说明本协议如何与在线计算及连续硬约束一致，而不能以“覆盖采样间时刻”单独区分。

### C2 核心的固定预算对偶管宽规则

针对预测区域与局部通行约束不匹配的问题，利用代理 QP 中相关约束的对偶乘子，估计管宽变化对规划代价的局部影响；在固定迭代预算与正值尺度约束下生成 ${b}_{i,s}$(X)。冻结完整规则后，在每个独立认证场景中重放初始轨迹、代理求解和对偶更新，以联合分位数得到最终半径 ${\rho }_{i,s}$(X)=${q}_{joint}$ ${b}_{i,s}$(X)。各段调整量不再被解释为具有单独保证的风险概率。

拟用表述：We study a fixed-budget dual-guided rule for adapting relative obstacle-span tube widths and evaluate its incremental post-calibration planning value against matched-effort and offline-optimized shape controls.

标准对偶敏感度来自优化理论 [16]。Yeh 和 Chen 已把下游决策与校准集合联系起来 [4,5]；Fb-CP 也使用规划反馈 [7]。本研究拟比较的是当前场景、有限次数在线调整相对已有规则的增量，而不是宣称首次决策相关校准。收益、实时性和适用边界均待实验建立。

### C3 配套的连续验证与机制归因

保留原文以 B 样条局部凸包和扫掠区域支持函数形成有限个控制点半空间约束的主实现。统计层先生成最终误差半径，再加入实体尺寸、跟踪与数值余量。该几何条件是保守的充分条件；固定法向时形成 QP，更新法向后仍需重新验证。

拟用表述：We integrate fixed calibrated radii with continuous-time hard refinement and use controlled experiments to separate tube-shaping effects from solver effort, geometric conservatism, and execution failures.

样条凸包和时变分离已有工作 [11,12,14]。连续接口的研究价值需由可验证的执行条件和保守性分析支撑。若 C2 没有增量证据，C1 与 C3 的组合不能自动作为最低可投稿保障。

## 4 问题设定与数学方法

### 4.1 时间基准与场景单位

一次规划使用相对时间 t∈[0,T]。观测时刻记为 ${t}_{obs}$，新轨迹计划开始执行时刻为 ${t}_{start}$；预测中心和真实中心均按绝对时刻 ${t}_{start}$+t 对齐。初版冻结 T、节点间隔及计算截止时间；EGO 的时间重参数化须在构造 X 和管宽前完成 [17]。

$$
p\left( t;Q\right) =\sum _{j=0}^{M} {B}_{j,3}\left( t\right) {Q}_{j},\,\,t\in \left[ 0,T\right] .
$$

${Q}_{j}$∈R³ 为控制点。第 s 个 knot span（节点时间段）为 ${I}_{s}$；${J}_{s}$ 按实际非零基函数确定，三次样条在非退化段至多有四个支撑控制点，不能脱离节点向量硬编码索引。

$$
p\left( {I}_{s}\right) \subseteq {C}_{s}\left( Q\right) :=\operatorname{conv}\{{Q}_{j}:j\in {J}_{s}\}.
$$

X 包含当前无人机状态、静态局部地图、障碍历史、初始轨迹 Q⁰、节点与时间基准、建模对象集合和固定算法配置；Y 包含随后整个时域的真实障碍轨迹。正式认证样本为 (${X}_{n}$,${Y}_{n}$)，不是单个障碍或单个 span 的残差。

I(X) 表示该场景全部建模障碍物—样条段组合；同一场景内允许相关性。初版全部组合进入联合评分。优化器实际施加的组合记为 A(X)⊆I(X)，仅用于计算筛选，不改变统计评分范围。未检测到的目标、未来新进入但未建模的目标不由已有预测管自动覆盖。

障碍中心真实轨迹为 ${o}_{i}$(t)，预测为 ${\hat\{o\} }_{i}$(t)。${r}_{i}$、${r}_{u}$、${r}_{trk}$ 分别为障碍包围半径、无人机等效半径和跟踪／定位确定性余量；${\varepsilon }_{geo}$>0 为求解与几何验证余量。它们不参与误差分数归一化。

### 4.2 正值管宽与冻结规则

基础尺度 ${c}_{i,s}$(X)>0 由开发数据 ${D}_{alloc}$ 确定，可由预测器尺度按段汇总并加固定正下限 ${c}_{min}$ 构成。初版每个 span 的半径保持常数。θ 表示整套固定参数与分支规则，不要求采用神经网络。

$$
{b}_{i,s}\left( X\right) ={c}_{i,s}\left( X\right) \exp\left( {v}_{i,s}\left( X\right) \right) ,\,\,b\left( X\right) ={f}_{\theta }\left( X\right) .
$$

$$
\mathcal{V}\left( X\right) =\{v:\sum _{\left( i,s\right) \in \mathcal{I}\left( X\right) } {v}_{i,s}=0,\,\left| {v}_{i,s}\right| \le {v}_{\max}\}.
$$

c 和 b 的单位是米，v 为无量纲相对尺度；v<0 表示相对收窄，v>0 表示相对放宽。零和对数归一化固定乘法整体尺度，V 是形状集合而非概率预算。只有一个组合时 v=0，主方法自然退化为基础尺度。空组合的联合分数约定为 0。

冻结范围包括预测器、基础尺度、Q⁰ 生成器、代理系数 $\tilde{q}$、迭代数 L、步长 η、${v}_{\max}$、法向生成与更新、可行性恢复、随机种子协议、求解容差和失败输出。参数选择只使用 ${D}_{alloc}$ 及其内部开发／验证划分。冻结后重新运行算法得到不同 b(X)，不会改变规则本身。

代理迭代数记为 ${L}_{iter}$，残差连续上界记为 ${L}_{res}$，以避免把计算次数与米/秒量纲混用。原式中的迭代上限 L 统一按 ${L}_{iter}$ 理解。

### 4.3 连续误差与场景校准

每个认证场景先仅用 ${X}_{n}$ 完整运行冻结的 ${f}_{\theta }$，得到 b(${X}_{n}$)；随后才读取 ${Y}_{n}$ 计算误差。精确连续分数定义为：

$$
{E}_{n,i,s}=\sup_{t\in {I}_{s}}\Vert {o}_{n,i}\left( t\right) - {\hat{o}}_{n,i}\left( t\right) {\Vert }_{2},\,\,{R}_{n}=\max_{\left( i,s\right) \in \mathcal{I}\left( {X}_{n}\right) }\frac{{E}_{n,i,s}}{{b}_{i,s}\left( {X}_{n}\right) }.
$$

真值传感器仅在网格 G 上记录中心 ${z}_{i}$(τ) 时，若 ||${z}_{i}$(τ)−${o}_{i}$(τ)||₂≤${\varepsilon }_{gt}$，且真实残差 ${o}_{i}$−${\hat\{o\} }_{i}$ 在该段具有有效 Lipschitz 上界 ${L}_{res}$，则采用下面的含测量误差补偿上界。d 表示段内任意时刻到最近记录点的最大距离；网格含两端点、最大间隔为 ${\Delta }_{cal}$ 时，d≤${\Delta }_{cal}$/2。

$$
{\bar{E}}_{n,i,s}=\max_{\tau \in {G}_{n,s}}\Vert {z}_{n,i}\left( \tau \right) - {\hat{o}}_{n,i}\left( \tau \right) {\Vert }_{2}+{L}_{n,i,s}{d}_{n,s}\,+{\varepsilon }_{gt}\ge {E}_{n,i,s}.
$$

式中 z 为测得的障碍中心，${\varepsilon }_{gt}$ 必须涵盖所用真值链路的误差；上式的 L 对应正文定义的 ${L}_{res}$。精确真值时 ${\varepsilon }_{gt}$=0。

$$
{S}_{n}=\max_{\left( i,s\right) \in \mathcal{I}\left( {X}_{n}\right) }\frac{{\bar{E}}_{n,i,s}}{{b}_{i,s}\left( {X}_{n}\right) }\,\ge {R}_{n}.
$$

${L}_{res}$ 的单位为米/秒，${\varepsilon }_{gt}$ 为米。可由有效的真值与预测速度界、同步误差和坐标标定误差推导保守上界；每项来源须记录。日志最大变化率或最大跟踪误差只是观测量，不能直接充当确定性界。正式校准和测试采用相同测量、采样与补偿规则；缺少可信连续界时，仅报告网格覆盖。理想仿真可使用解析真值求 sup。

设正式校准集 ${D}_{cert}$ 含 N 个完整独立场景，按 ${S}_{(1)}$≤…≤${S}_{(N)}$ 排序；${\delta }_{H}$ 在正式测试前固定，取标准分位数规则 [15]：

$$
k=\lceil \left( N+1\right) \left( 1- {\delta }_{H}\right) \rceil ,\,\,{q}_{joint}=\left\{ \begin{array}{ll}{S}_{\left( k\right) }, & k\le N, \\ +\infty , & k=N+1.\end{array}\right.
$$

$$
{\rho }_{i,s}\left( X\right) ={q}_{joint}{b}_{i,s}\left( X\right) .
$$

${q}_{joint}$ 为无量纲校准系数，可以小于 1；ρ 为米。若 N=999、${\delta }_{H}$=0.05，则 k=950。有限阈值至少要求 ${\delta }_{H}$≥1/(N+1)，这只是分位数分辨率条件，不代表样本量已足够稳定；不再存在按组合数量乘 ${\delta }_{min}$ 的分配可行性条件。${q}_{joint}$=∞ 时返回“无有限认证管”，不得截断为样本最大值或执行未获验证的轨迹。

不同管宽规则必须分别生成自己的 ${S}_{n}$ 和 ${q}_{joint}$。最终 ${D}_{cert}$ 不参与规则或超参数挑选；开发阶段可在 ${D}_{alloc}$ 内用额外划分估计联合系数，评价校准后目标，防止只优化未经校准的局部代价。

### 4.4 预测截面与扫掠支持约束

$$
{\mathcal{T}}_{i,s}\left( t;X\right) =\mathbb{B}\left( {\hat{o}}_{i}\left( t\right) ,{\rho }_{i,s}\left( X\right) \right) ,\,\,t\in {I}_{s}.
$$

$$
{r}_{\Sigma ,i}={r}_{i}+{r}_{u}+{r}_{trk}+{\varepsilon }_{geo},\,{U}_{i,s}=\bigcup_{t\in {I}_{s}}\mathbb{B}\left( {\hat{o}}_{i}\left( t\right) ,{\rho }_{i,s}+{r}_{\Sigma ,i}\right) .
$$

T 是统计覆盖所指的同一时刻截面，U 是供原文几何实现使用的膨胀扫掠并集；二者不可混同。对单位法向量 ${n}_{i,s}$，定义预测中心支持上界 ${\beta }_{i,s}$(n)：

$$
{\beta }_{i,s}\left( n\right) \ge \sup_{t\in {I}_{s}}{n}^{\top }{\hat{o}}_{i}\left( t\right) ,\,\,{h}_{{U}_{i,s}}\left( n\right) \le {\beta }_{i,s}\left( n\right) +{\rho }_{i,s}+{r}_{\Sigma ,i}.
$$

$$
{n}_{i,s}^{\top }{Q}_{j}\ge {\beta }_{i,s}\left( {n}_{i,s}\right) +{\rho }_{i,s}+{r}_{\Sigma ,i},\,\,j\in {J}_{s}.
$$

恒速预测的中心支持只需比较段端点；多项式预测可用其控制点投影最大值作为上界。${\varepsilon }_{geo}$ 必须覆盖规定的求解与验证容差，避免将允许接触的非严格边界误写为正间隙。该约束同时分离整段控制点凸包与扫掠区域，是保守充分条件，不保证所有真实可行轨迹都可被找到。

初版对 I(X) 全部建模组合施加或验证约束。后续筛选只能在最终已校准预测管和允许轨迹域之间有确定性分离依据时删减 QP 行，最终验证仍遍历全部 I(X)；不能按对偶乘子为零或初始距离较远删除统计评分项。

### 4.5 代理求解与最终硬约束精修

为保持 QP 结构，将原文含义不明的长度项 L(Q) 改为固定二次参考项。所有空间优化保持已锁定的样条时间参数。基础目标可写为：

$$
J\left( Q\right) ={w}_{s}\Vert {D}_{3}Q{\Vert }_{2}^{2}+{w}_{r}\Vert Q- {Q}^{0}{\Vert }_{2}^{2}+{w}_{g}\Vert {A}_{g}Q- {g}_{ref}{\Vert }_{2}^{2}.
$$

D₃ 为三阶差分算子，${A}_{g}$ 选取目标／参考位置，${g}_{ref}$ 为对应参考值；${w}_{s}$≥0、${w}_{r}$>0、${w}_{g}$≥0。起始位置、速度、加速度用线性等式衔接。静态走廊 ${S}_{static}$ 须由单独验证获得，EGO 的软代价或引导平面本身不能冒充已验证走廊。

$$
\left| {V}_{j,d}\left( Q\right) \right| \le {v}_{\max,d},\,\left| {A}_{j,d}\left( Q\right) \right| \le {a}_{\max,d},\,Q\in {S}_{static}.
$$

V、A 为导数控制点；每轴界应满足各轴速度上界平方和不超过平台合速度上限平方，加速度同理，并由飞控执行范围验证。初版以此保留线性动力学约束；若直接使用二范数约束，则采用相应锥优化器。

代理阶段仅使用 ${D}_{alloc}$ 确定的 $\tilde{q}$>0。固定单位法向和支持上界时，同一半径进入每条 j 约束：

$$
{g}_{i,s,j}\left( Q,b\right) ={\beta }_{i,s}+{r}_{\Sigma ,i}+\tilde{q}\, {b}_{i,s}- {n}_{i,s}^{\top }{Q}_{j}\le 0.
$$

$$
{\Lambda }_{i,s}=\sum _{j\in {J}_{s}} {\lambda }_{i,s,j},\,\,\frac{\partial {J}^{*}}{\partial {b}_{i,s}}\approx \tilde{q}{\Lambda }_{i,s},\,\,{h}_{i,s}=\tilde{q}\, {b}_{i,s}{\Lambda }_{i,s}.
$$

λ≥0 汇总同一管宽进入的全部约束行。该敏感度只适用于固定几何、代理问题可行及相应正则条件；不可微处作为局部方向信息。它不包含最终联合分位数随形状变化的影响，也不保证最终校准后代价下降 [16]。开发时用小幅有限差分核对乘子符号、缩放和汇总方式。

$$
{v}^{\ell +1}={\Pi }_{\mathcal{V}\left( X\right) }\left( {v}^{\ell }- \eta {h}^{\ell }\right) ,\,\,{v}^{0}=0,\,\ell =0,\ldots ,L- 1.
$$

L 在开发阶段固定为 2 或 3。投影可通过单变量 τ 的二分求解：对更新前向量 z，令 ${v}_{a}$=clip(${z}_{a}$−τ,−${v}_{\max}$,${v}_{\max}$)，选择 τ 使各分量之和为 0。归一化和幅度限制控制形状自由度，不是失覆盖概率的分配。

若代理硬约束不可行，按冻结规则求解仅放松动态代理约束的恢复问题 min J(Q)+κΣξ，满足 g≤ξ、ξ≥0。相关乘子属于恢复问题，并受罚系数 κ 影响；需记录饱和比例与是否主导形状更新。恢复失败、初始轨迹失败或数值异常时，${f}_{\theta }$ 固定输出基础管宽 c，保留该场景及其评分。最终精修不允许沿用动态松弛。

对偶迭代结束得到 b 后，使用独立认证得到的 ${q}_{joint}$ 生成 ρ，再解无动态松弛的最终硬约束 QP。已校准预测管保持固定时，允许在预算内更新法向、增加约束或重新优化 Q；这些操作不能反过来改 b、降低 ${q}_{joint}$、改变 ${\delta }_{H}$ 或裁掉评分对象。

如全部场景的 b 同乘常数 c>0，则 S 与 ${q}_{joint}$ 同除 c，最终 ρ 不变。因此 C2 必须在最终校准后评价相对形状收益；局部收窄可能被较大的联合系数抵消，应在开发目标与实验中显式检查。

组合数量诊断：零和对数约束依赖 m=|I(X)|。无裁剪、初始 v=0 且仅一个分量梯度为 a 时，一步更新为 v₁=−ηa(1−1/m)，其余 ${v}_{j}$=ηa/m。增加远处对象也会改变关键更新，必须在固定规则的开发扰动实验中记录；不得通过删去应覆盖对象修饰统计结果。

## 5 理论主张与执行条件

统计有效性与规划效率分别论证。下面两个命题沿用标准场景级校准及几何充分性构造；它们不能证明 C2 的效能。本研究需要把每个前提对应到可检查的数据或系统条件。

### 5.1 假设与适用范围

A1（场景级可交换性）：给定冻结开发数据与配置 θ，N 个认证场景 (${X}_{n}$,${Y}_{n}$) 与新测试场景 (${X}_{new}$,${Y}_{new}$) 可交换。X 的生成不得由本次最终 ${D}_{cert}$ 或 ${q}_{joint}$ 诱导选择；主严格协议采用相同机制生成的独立场景起点。场景内可存在跨障碍、跨时间相关性。

A2（评分规则固定且可重放）：预测器、初始轨迹、${f}_{\theta }$、时间基准、建模集合规则和误差评分／补偿规则在认证前冻结，并对认证与测试采用相同流程。随机算法需采用一致且可审计的随机化协议。未来真值只用于评分，不用于生成该样本的 b。所有失败分支均有固定评分输出。

A3（连续评分与建模完整性）：R≤S 的连续段误差上界成立；I(X) 包含拟声称安全范围内的全部动态对象和时间段。未来障碍运动若会受本次无人机动作影响，需要匹配该交互生成机制；初版严格仿真使用外生障碍脚本。漏检、未建模新目标和未经验证的连续变化率不由本定理自动处理。

A4 接受与执行条件：Accept 必须同时满足全部动态组合连续验证、已验证静态自由域、动力学与跟踪有效范围、数值余量、观测和执行时间有效、截止时间及起点衔接。形状、定位和跟踪误差分别被 ${r}_{i}$ 与 ${r}_{trk}$ 的有效界覆盖。若这些条件仅高概率成立，其失败概率不能并入 ${\delta }_{H}$ 而不说明。

可执行 Accept 检查顺序：核对证书哈希和时间有效性；验证静态自由域与全部动态组合；核对动力学、跟踪界、数值裕量和初始状态衔接；确认计算未超过截止时间后才提交执行。旧轨迹或回退必须按实际执行区间另行通过同样检查。悬停、制动或返回状态名称本身不构成安全证书。

### 5.2 单时域边际联合覆盖

在 A1–A3 下，对预先固定的 ${\delta }_{H}$∈(0,1)，按第 4.3 节计算 ${q}_{joint}$ 和最终半径，定义覆盖事件：

$$
{E}_{joint}=\{\Vert {o}_{i}\left( t\right) - {\hat{o}}_{i}\left( t\right) {\Vert }_{2}\le {q}_{joint}{b}_{i,s}\left( X\right) ,\,\forall \left( i,s\right) \in \mathcal{I}\left( X\right) ,\,\forall t\in {I}_{s}\}.
$$

$$
\Pr\left( {E}_{joint}\right) \ge 1- {\delta }_{H}.
$$

证明要点：A1–A2 使按相同完整规则得到的 S₁,…,${S}_{N}$,${S}_{new}$ 可交换；保形次序统计量给出 P(${S}_{new}$≤${q}_{joint}$)≥1−${\delta }_{H}$（并列分数使下界保守）。由 A3，${R}_{new}$≤${S}_{new}$，因此 ${S}_{new}$≤${q}_{joint}$ 蕴含 ${E}_{joint}$。此推导直接处理整体事件，不对局部概率求和，也不要求障碍独立。

概率对认证场景与新测试场景共同取平均，可在开发数据／θ 固定后解释；不能再额外条件于当前 X 或某一已实现的 ${D}_{cert}$，却不改变定理。${q}_{joint}$=∞ 对应无有限区域的退化保证，工程上必须报告不可用。

### 5.3 接受与碰撞的联合事件

令 C 为该预测时域或其实际执行前缀内发生动态碰撞。若 A4 中的执行与建模条件确定性成立，则在 Accept∩${E}_{joint}$ 上，所有已覆盖障碍与被接受轨迹分离，因而：

$$
\Pr\left( \mathrm{Accept}\cap C\right) \le \Pr\left( {E}_{joint}^{c}\right) \le {\delta }_{H}.
$$

这不等于 P(C | Accept)≤${\delta }_{H}$。若系统每次都能返回且执行满足同一覆盖事件的有效轨迹，包括所有回退分支，才可进一步给完整输出行为的碰撞上界；仅有“悬停／紧急停止”名称不能证明该前提。报告中必须计入拒绝、超时和回退。

若 P(Accept)>0，最多可由该联合界得到 P(C|Accept)≤min{1,${\delta }_{H}$/P(Accept)}，不能直接写成 ${\delta }_{H}$。实验分别列出全尝试、接受轨迹和整回合的分母；对拒绝后的实际动作另作全过程记录。

### 5.4 闭环与外推边界

主定理针对独立场景起点的单次查询，不直接覆盖使用同一认证集反复闭环访问的所有状态。最终规划策略会改变下一时刻的 X，甚至改变交互障碍的 Y；旧数据重放只统一评分规则，不能证明闭环分布匹配。闭环 Gazebo 和实飞结果以完整任务经验指标报告，除非另外建立条件有效性或整条实验过程的联合校准证明。

不作自动外推：逐场景条件覆盖、各局部风险概率、固定认证集的高置信风险上界、在线分布变化后的精确覆盖、整场任务风险。任务风险记账只能记录资源分配，不能产生缺失的条件保证 [6,15]。若主定理假设不满足，应限定适用域并以经验结果说明，不能把不足改名为“认证通过”。

## 6 算法与数据流

### 6.1 离线开发与正式校准

```text
1  按完整 episode 分离 D_alloc、D_cert、D_test；固定场景抽取协议。
2  仅用 D_alloc 开发 predictor、c、f_theta、几何与失败规则。
3  冻结 theta、delta_H、时间网格、对象规则和配置哈希。
4  对 D_cert 中每个 (X_n,Y_n)：
       b_n = ReplayFrozenWidthRule(X_n)  // 不读取 Y_n
       S_n = JointCompensatedScore(X_n,Y_n,b_n)
5  k = ceil((N+1)*(1-delta_H))；越界时 q_joint = infinity。
6  导出 q_joint、N、theta 哈希、数据协议、有效范围；禁止再调参。
```

独立认证不只是存一份新残差：每个场景都必须重放完整管宽生成流程。若正式认证后修改 θ，应重新开发并使用未参与该次修改决策的认证数据；不能重复使用已暴露结果挑选最有利版本。

### 6.2 在线生成与精修

```text
1  获取带时间戳的状态、静态地图与障碍历史。
2  生成 Q0，锁定时间参数并补全 X；失败时记录固定缺失标志。
3  (prediction,c) = FrozenPredictAndScale(X)；v = 0；b = c。
4  重复 L 次：解代理 QP／固定恢复问题；汇总同一半径的乘子。
       h_is = q_tilde * b_is * sum_j(lambda_isj)
       v = ProjectLogShape(v - eta*h)；b = c * exp(v)
   按固定失败规则输出 b；禁止读取正式认证分数或改变规则。
5  rho = q_joint * b；若系数无穷或配置不匹配，返回认证不可用。
6  锁定 rho；解最终无动态松弛的硬约束 QP。
7  连续检查全部 I(X)、静态域、动力学、执行起点与延迟。
8  通过且未超时：接受并执行已验证前缀；记录全部诊断。
9  失败：在同一预测管下验证剩余旧轨迹／预设回退候选。
   无合格候选时报告安全证书不可用并触发实验安全处置。
```

认证后可以在固定 ρ 下重求轨迹或更新分离方向；不允许根据最终求解结果再缩小 b、${q}_{joint}$ 或更换未被整体认证的预测区域。阶段性优化失败不等同于碰撞，所有分支都应保留在评估日志中。

### 6.3 接受和失败处理

${t}_{start}$ 采用预先固定的计算延迟预算；实际完成早于该时刻则按验证的衔接方案执行，晚于截止时间则不提交旧时间轴上的新轨迹。若节点间隔或执行起点发生变化，需要按对应预测时刻重新构造输入与验证，不能平移轨迹而继续复用原时序结论。

GridMap 负责静态占据，动态跟踪器／预测器输出对象与时间信息，二者在精修层融合。仅禁止预测写回地图并不足以消除动态点云残影，还需说明动态点过滤或地图清理策略。主版本的认证数据和 ${q}_{joint}$ 离线冻结；运行中只追加评估日志，不自动更新正式认证模型。

最终已校准半径下的失败处置须覆盖等待衔接、陈旧预测、目标丢失与旧轨迹过期。若无任何通过验证的候选，记录“证书不可用”及实际实验处置；不能把此状态计为安全成功。

## 7 最近工作的差异定位

| 方向 | 最近工作 | 已覆盖的问题 | 本研究须证明的差异 |
| --- | --- | --- | --- |
| 连续轨迹校准 | Cleaveland [2]；Alvarez [3] | 参数化联合评分、连续误差上界与分位数校准 | 不重复主张联合评分或采样间覆盖的一般创新 |
| 决策相关形状 | Yeh [4]；Chen [5] | 下游任务相关集合、形状学习与校准 | 有限在线对偶调整相对离线规则的校准后增量 |
| 适应与反馈 | CAFHT [6]；Fb-CP [7] | 轨迹带适应、已实现反馈与特定风险机制 | 固定时域起点生成规则；保证口径与反馈来源不同 |
| 安全相关评分 | ECP [8]；FCP [9] | 自车相关误差、距离场校准 | 对象中心管与安全评分的适用性和成本；不移用其保证 |
| 时间与通行 | Time-aware [10] | 置信度与时间规划的耦合 | 固定 ${\delta }_{H}$ 下调形状，不把改变置信度等同于同一问题 |
| 连续几何 | Wang [11]；PANTHER [12] | 样条运算与连续动态分离 | 量化扫掠时间损失及连续检查代价 |
| 动态无人机 | ViGO [13]；SANDO [14] | 动态系统规划与不同建模条件 | 统一输入下的系统收益，清楚列出不可比条件 |

## 8 实现接口与可复现记录

保留 EGO 初始轨迹底座，将场景重放、管宽生成、联合校准、精修与验证放入独立 ROS 包。以下是拟修改的位置和责任分配，不表示当前代码已实现；实际 checkout、提交哈希、函数接口与依赖版本须在首阶段核对 [17]。

| 级别 | 现有文件 | 相应改动 |
| --- | --- | --- |
| 必须 | src/planner/plan_manage/src/planner_manager.cpp | 在初始轨迹与时间参数确定后调用 refine()；提交前检查实际开始时刻、总截止时间与最终验证。 |
| 必须 | src/planner/plan_manage/include/plan_manage/planner_manager.h | 增加精修管理器、认证配置哈希、结果状态与诊断结构。 |
| 必须 | src/planner/plan_manage/src/ego_replan_fsm.cpp | 接入动态连续验证；统一处理不可行、超时、预测陈旧和回退候选验证，记录实际执行行为。 |
| 必须 | src/planner/plan_manage/include/plan_manage/ego_replan_fsm.h | 声明预测管、认证可用性与失败状态；避免使用局部风险分配状态。 |
| 必须 | src/planner/plan_manage/CMakeLists.txt + package.xml | 链接 dynamic_risk_planner、消息及 OSQP 接口；安装配置和 launch。 |
| 必须 | src/planner/plan_manage/launch/advanced_param.xml | 加入固定 ${\delta }_{H}$、${q}_{joint}$ 文件、θ 哈希、L、η、${v}_{\max}$、时间与求解上限；删除主方法 ${\delta }_{min}$/max。 |
| 可选 | src/planner/bspline_opt/src/bspline_optimizer.cpp | 如增加初值辅助代价，须在正式认证前冻结；不能在认证后临时改变 Q⁰ 生成规则。 |
| 接口 | src/planner/bspline_opt/include/bspline_opt/bspline_optimizer.h | 暴露控制点、节点向量和静态验证信息；管宽与校准逻辑保持独立。 |
| 需核查 | src/planner/plan_env/src/grid_map.cpp | 不写入未来预测；核查原始动态点过滤与占据清理，防止残影影响静态约束。 |

### 8.1 独立精修包

新增模块按责任划分如下。原 risk_allocator 与局部风险消息不再用于主方法；离线认证脚本与在线生成器共用相同的核心实现。

```text
include/.../types.hpp              // SceneContext, TubeShape, Certificate
include/.../predictor.hpp          // 冻结预测器与基础尺度接口
include/.../tube_shape_optimizer.hpp // 对偶汇总、对数形状投影、失败规则
include/.../joint_calibrator.hpp   // 场景联合分数与次序统计量
include/.../tube_generator.hpp     // 截面半径、实体膨胀与支持上界
include/.../active_set.hpp         // 固定已校准管下的几何筛选
include/.../safety_refiner.hpp      // 代理恢复与最终硬约束求解
include/.../continuous_verifier.hpp // 全 I(X) 连续、静态、时序检查
include/.../execution_monitor.hpp  // 实际执行与失败状态
src/                              // 对应 .cpp 与 dynamic_risk_node.cpp
scripts/build_scene_dataset.py    // 完整场景、episode 与划分管理
scripts/replay_joint_calibration.py // 调用同一冻结核心并导出证书
scripts/evaluate_joint_coverage.py // 严格单次覆盖与诊断
msg/ PredictedTube.msg, TubeShape.msg, PlannerDiagnostics.msg
config/risk_planner.yaml; config/joint_certificate.json
launch/dynamic_risk_planner.launch; CMakeLists.txt; package.xml
test/ shape_projection, replay_consistency, quantile_edge_cases
test/ continuous_envelope, final_hard_constraints, failure_branches
```

证书文件至少记录 ${\delta }_{H}$、${q}_{joint}$、N、θ 哈希、预测／评分版本、时间网格、建模范围、数据清单哈希和校准日期。调参或模型版本变化应使旧证书失配；主方法不需要 risk_ledger 来产生单次联合保证。

建议 solver：固定 separating planes、component-wise v/a bounds 时使用 OSQP/OSQP-Eigen，直接读取 inequality duals；若坚持 2-norm dynamics constraints 则改用 SOCP solver，但会增加实时与部署成本。

### 8.2 输入输出与日志

| 类别 | 接口 | 最小字段 |
| --- | --- | --- |
| 输入 | /dynamic_obstacles | 对象 ID、历史中心／速度、尺度、半径、观测时间与有效标志。 |
| 输入 | EGO nominal spline | Q⁰、节点向量、${t}_{obs}$、${t}_{start}$、T、静态走廊／验证信息。 |
| 输出 | /predicted_tubes | 对象／段 ID、预测中心、b、ρ、${q}_{joint}$、时间范围、证书哈希。 |
| 输出 | /tube_shape | 完整 I(X)、QP 子集 A、c、v、λ 汇总、h、迭代数、恢复状态。 |
| 输出 | /planner_diagnostics | 预测／形状／最终 QP／验证／总耗时、超时、接受／拒绝、回退及实际执行。 |
| 记录 | rosbag + scene files | episode／scene／seed、划分标签、完整 X、未来真值、采样网格／连续界、最终覆盖与碰撞事件。 |

## 9 受控基线与消融

### 9.1 机制对照

| 方法 | 冻结配置 | 证据责任 |
| --- | --- | --- |
| B0 Deterministic | 同一精修器；CV/KF；开发集固定余量 | 确定性参考，不声称同等统计覆盖 |
| B1 Grid Joint | b=c；网格最大评分；同一连续几何后端 | 隔离连续误差补偿；只有网格预测覆盖 |
| B2 Base Joint | b=c；连续段联合校准；便宜的固定形状流程 | 基本校准管及额外计算成本参考 |
| B2M Matched Effort | b=c；匹配代理/最终求解、法向更新及热启动机会 | 主对照；排除额外求解努力的解释 |
| B3 Geometry Joint | 冻结 TTC/几何形状；分别校准 | 对偶是否优于简单当前场景规则 |
| B4 Feedback Joint | 自建松紧约束反馈形状；分别校准 | 反馈思想对照；不是原版 Fb-CP |
| B6 Offline Shape | 相同尺度族在开发数据上优化，冻结后独立校准 | 关键次对照；检验在线信息的额外价值 |
| Ours Dual Joint | 固定次数对偶形状；独立联合校准；连续硬精修 | 检验 C2 的最终增量及代价 |
| B5 Dual Discrete | 复用 Ours 的最终管；最终优化改为显式离散时刻避障约束 | 隔离最终连续几何约束；共同连续评价器测采样间失败 |
| Truth Reference | 同一优化器与相同几何，使用真实未来中心 | 预测真值参考，不是全局最优下界 |

主比较为 Ours 与 B2M，关键次比较为 Ours 与 B6。B2、B3 和 B4 用于分解计算成本与形状信息。所有共形形状规则分别校准自己的 q，不能共用 Ours 的系数。统一预测器、数据划分、${\delta }_{H}$、动力学与连续验证；报告在线总预算、实际求解努力以及离线开发/校准成本。B1 只控制网格事件。

B5 的代理管宽规则与 Ours 相同，仅最终轨迹优化使用离散时刻约束。统一连续评价器用于离线测量采样间碰撞和候选有效性；B5 不声称其离散约束自带连续证书。连续评价器不被调低频率，也不因方法不同更改容差。

B2M 与 Ours 先用相同在线总预算比较，再用匹配迭代配置检查归因；记录实际迭代、QP 次数、法向更新和累计耗时，不能仅以同一个 timeout 声称努力相同。B6 的参数化尺度族、训练目标和训练数据需明确，不能让比较退化为弱基线。

### 9.2 外部系统比较

ViGO 作为动态 B 样条系统对照 [13]，PANTHER 作为连续动态规划对照 [12]。先核对可运行性与输入接口，能够统一障碍信息、执行范围和预算时再做量化；不同传感与预测条件的结果分表报告。

Yeh、Chen、Cleaveland 和 ECP 是贡献差异必须面对的工作 [2,4,5,8]。B6 是本研究的同框离线形状对照，除非完成忠实移植和核对，否则不标为其原算法的复现。可运行外部原算法与同框机制对照承担不同证据责任。

FCP-MPC [9] 在首阶段评估代码、输入与计算成本；若不能公平统一，保留明确的方法差异分析，不移用作者公开性能数字作为本项目结果。

SANDO [14] 可在资源匹配时作为强系统对照；其安全假设与本研究的单时域边际统计保证分别说明。外部系统的选择与无法统一的原因须在正式测试前记录。

主实验不因可选预测器、跨 ROS 移植或新增系统基线延迟基本机制判别。每次改变生成规则或预测器后，重新冻结并合法校准。

## 10 实验场景与数据协议

| 场景 | 设置 | 论文作用 |
| --- | --- | --- |
| S0 采样间穿越 | Δt=0.01/0.05/0.1/0.2/0.5 s；另设自适应或带余量检查。 | 展示机制并与正常计算预算比较。 |
| S1 横穿 | 1/2/3 个目标；速度 0.5–2.0 m/s；固定场景采样协议。 | 单次联合覆盖与基础通行。 |
| S2 窄通道 | 宽度 1.5–3.0 m；迎面与横穿；动态／静态瓶颈。 | 比较最终 ρ 下的可行率与等待。 |
| S3 密集动态 | 障碍数 2/5/10/20；恒速／加速／转向混合。 | 联合系数、管宽占用和延迟随规模变化。 |
| S4 分布变化 | 认证速度 0.5–1.2 m/s，测试 1.2–2.0 m/s；提高急转概率。 | 固定规则失效诊断；不沿用原严格保证。 |
| S5 后续预测器迁移 | 主方法成立后再比较其他预测器；每个冻结版本重新校准。 | 后续接口迁移研究，不纳入方案 A 必做主实验。 |
| S6 错时／三维 | 安全跟随、错时穿越、允许高度内的上绕任务。 | 诊断扫掠几何保守性与真实三维价值。 |
| R1 人员横穿 | 起始低速，逐级增加至已验证范围；约 10–15 次。 | 受控实飞执行验证。 |
| R2 人员与小车 | 尺寸和速度不同的目标；约 10–15 次。 | 异质目标与感知接口验证。 |
| R3 窄通道 | 完成 R1/R2 与失效测试后，约 10–20 次。 | 系统级通行、回退与时序验证。 |

### 10.1 样本与分析单位

认证样本单位：一个独立完整场景起点及随后长度 T 的多障碍未来。先按 episode、地图／轨迹生成种子和复用模板来源划分数据，再生成窗口。主严格协议每个独立 episode 只选一个按预定规则确定、且不依赖未来结果的窗口；相同采样机制下的独立性是充分条件。

${D}_{alloc}$ 用于预测尺度、管宽规则及超参数开发，内部再留出验证部分；相邻窗口可供开发，但不按独立样本解释。${D}_{cert}$ 用于冻结后正式联合校准，${D}_{test}$ 用于最终单次预测评估，三者不共享 episode 或重复未来片段。独立性与分布一致性需要分别说明。

完整 X 至少含无人机初始状态、局部地图／走廊、障碍历史与 ID、Q⁰、时间参数和所有生成规则输入；Y 含全部建模障碍的未来真值与采样时间。不能只保留旧的分 bin 残差缓存，因为它无法重放几何与对偶相关的 b(X)。

保留原稿的资源目标：开发原型约 500–1,000 个独立场景；正式校准起始目标约 5,000 个完整场景；独立单次测试约 10,000 个场景。均为尚未完成的计划数量，不是效能分析或理论所需样本量。最终数量依据尾部分位数稳定性与主效应区间精度确定，不能按 span 数增加 N。

严格测试分两层：首先在与认证相同的、认证独立的场景起点分布上验证单次联合事件；其次在最终闭环策略下完整运行任务，报告任务成功、碰撞、回退与实际执行。不得用第二层的相邻重规划窗口直接冒充第一层的独立样本。

固定证书的独立场景测试可报告二项区间，但该结果不等于标准边际覆盖定理给出了固定认证集的高置信风险上界。对预先安排的独立评估池重复校准划分，分别报告 q 与覆盖波动；不选择最有利证书。正式数据反馈后若改 θ，回到开发并重新安排合法校准和测试。

闭环仿真保留每方法约 1,000 个配对 episode 的规划目标，是否扩充由预设精度要求决定。全过程记录输入失败、初始轨迹失败、无有限管、不可行、超时、拒绝、回退与碰撞。相邻重规划查询不作为独立样本；统计不确定性以独立 episode 或场景为单位。

受控实飞保留约 30–50 次总尝试的规划目标，用于验证执行、时序和回退。硬件、传感器、频率、外参、延迟与实际跟踪范围均待实测记录。若包含人员参与，确认适用的机构审查与同意要求并记录实际状态；不预写已获批准。小样本零碰撞不支持 1% 任务风险主张。

主要效应采用同一独立场景的配对差及预设置信区间；闭环以 episode 配对。主比较、主 ${\delta }_{H}$、${\Delta }_{min}$、置信水平和多重比较策略在正式测试前写入分析协议。等待与耗时同时报告全部尝试的结果状态；成功样本条件下的效率仅作次要描述，不解释为总体改善。

### 10.2 对偶增量的判别协议

仅在 ${D}_{alloc}$ 的内部开发/校准/验证划分上选择规则和估计 ${q}_{dev}$。主指标定义为“截止时间内返回且通过完整验证的次数/全部规划尝试次数”：分母为预定输入协议下全部规划尝试，初始轨迹失败、不可行、验证失败和超时均不能删除；缺失输入单独记录并纳入闭环总尝试。${\Delta }_{min}$ 按任务需求与开发方差确定，正式测试前冻结，当前不虚构数值。

主效应为 Ours−B2M 的及时有效返回率差，关键次效应为 Ours−B6。若效应区间仍涵盖有意义的不足或优势，报告不确定；不能把不显著当作等效。配对记录最终 q、关键 ρ、有效约束、恢复分支与实际求解工作量，判断收窄是否被校准抵消。仅代理目标下降不满足 C2 的证据要求。

几何瓶颈诊断：对 t∈[0,1]、p(t)=(t,0,0)、o(t)=(t+0.4,0,0)、${r}_{\Sigma }$=0.2、ρ=0，同步距离恒为 0.4，但扫掠区间相交。该解析例用于检查指定安全轨迹的误拒绝，不代表原优化问题无解。扩展到目标场景时，比较同管、同预算的扫掠和同步相对证书；若后者消除主要拒绝，应重新评估方案 B，而非继续把失败归于管宽。

## 11 指标与结果组织

| 类别 | 指标 | 报告原则 |
| --- | --- | --- |
| 统计覆盖 | 单时域全部对象／全部段覆盖；分组诊断；${q}_{joint}$。 | 主统计单位是完整独立场景；分组结果不冒充条件保证。 |
| 安全与失败 | 超管、采样间碰撞、任务碰撞、接受且碰撞、拒绝／回退。 | 预测失覆盖与真实碰撞分开；记录全部尝试。 |
| 可行与效率 | 主指标为全尝试及时有效返回率；次指标为任务成功、等待、通行时间与轨迹代价。 | 分母、排除规则与失败结局显式列出；成功条件效率单列，不掩盖拒绝和超时。 |
| 保守性 | 最终 ρ 分布、关键通道占用、绕行、真值预测参考差距。 | 参考不是全局最优下界；检验校准是否抵消收窄。 |
| 形状机制 | c、v、b、ρ、${q}_{joint}$、Λ、h、迭代及恢复状态。 | 用最终半径与任务结果解释 C2。 |
| 实时性 | 预测／形状／最终 QP／验证／总延迟的中位数、P95/P99。 | 离线认证成本单列；按对象数和约束数分析。 |

### 11.1 主图表计划

Fig. 1：一个具体规划场景与研究问题，展示最终校准对管宽调整的保留或抵消；无实验数据前不绘制示意性性能柱图。

Fig. 2：开发与冻结、独立场景校准、在线对偶生成及最终验证的数据流；显示禁止反馈的边界。

Fig. 3：b、q、ρ 与关键约束变化，配合恢复状态和求解努力解释机制。

Fig. 4：单时域联合覆盖、不同校准划分的波动，以及全尝试主效应区间；分布变化单列。

Table I：Ours、B2M、B6 与其余同框方法的主效应、实际覆盖、失败组成和总延迟；可统一的外部系统另表或另组。

几何诊断图：指定安全轨迹在零预测误差下的扫掠误拒绝；区分证书保守性与优化未找到解。

实机图和视频：展示完整执行与失败处理、最小间隙和时延。图表数量按 6 页主文统筹，保留承担不同证据责任的必要项目。

## 12 开发与投稿门槛

| Gate | 通过标准 | 失败动作 |
| --- | --- | --- |
| G0 理论 | 完整规则冻结；场景机制可说明；评分界与全部对象范围一致；命题边界正确。 | 先修复统计协议；不宣称缺失的保证。 |
| G1 覆盖 | 无超出统计波动的系统欠覆盖；${q}_{joint}$ 与半径在预设划分下可用、稳定。 | 检查采样单位、时序、补偿和分布；回开发阶段。 |
| G2 形状收益 | Ours 相对 B2M 的校准后主效应达到预设实际意义，区间支持；B6 等对照不能解释全部增量。 | 若 q 抵消、匹配努力后无收益或离线规则同样有效，收缩 C2；重新评价研究问题和新颖性。 |
| G3 连续几何 | 连续验证正确；正常离散频率对照配置明确；已知安全轨迹的扫掠误拒绝及目标场景占比有记录。 | 若几何主导拒绝，停止把失败归于管宽；回到方案 B 的独立评估，不自动并入 A。 |
| G4 实时性 | 原稿工程目标为 ≤10 个障碍时 P95<50 ms、P99<80 ms；先核对硬件并锁定截止时间，二者不得混作已达到结果。 | 减少迭代／合法筛选；更新规则后重新校准。 |
| G5 实飞 | 跟踪界、陈旧预测、超时、不可行、目标丢失及回退均完成低风险验证。 | 未完成前不进入窄通道实飞。 |

方案选择边界  方案 A 已作为本版研究路线。若开发证据不支持 C2，不能把 C1+C3 包装成最低可投稿版本。先区分最终校准抵消、求解努力、几何保守性和执行约束，再决定是否重新评估方案 B；方案 C 不因 A 失败自动加入。每次实质改线都需要重新界定贡献及校准规则。

## 13 从修订日开始的里程碑

| 阶段与日期 | 主题 | 计划工作 | 进入下一阶段的条件 |
| --- | --- | --- | --- |
| W1<br>09/15–09/20 | 基础核对 | 核对底座、时间、真值与静态域；建立全尝试日志；评估外部基线 | 基线可复现；F1/F5 对应条件有来源或明确缺口 |
| W2<br>09/21–09/27 | 共同校准与几何 | 实现基础尺度与完整场景重放；检查连续补偿、量纲和解析反例 | 无数据泄漏；独立验证与失败处理可运行 |
| W3<br>09/28–10/04 | 对偶及公平对照 | 实现对偶汇总、恢复与投影；建立 B2M/B6 | 配置可冻结；有限差分与失败分支检查通过 |
| W4<br>10/05–10/11 | 开发判别 | 比较最终 q/ρ 和全尝试收益；确定主 ${\delta }_{H}$、${\Delta }_{min}$ 及分析方案 | 支持继续 A，或明确停止并重新选线 |
| W5<br>10/12–10/18 | 正式冻结与校准 | 冻结规则；生成独立正式校准与测试场景 | 证书与配置一致；严格单次测试就绪 |
| W6<br>10/19–10/25 | 主实验 | 配对比较、覆盖波动、几何/计算消融与失败归因 | G0–G4 的结果和不确定性完整 |
| W7<br>10/26–11/01 | 系统与分布诊断 | 闭环、外部系统、分布变化；检查实机时序及回退 | 明确可比范围；实机进入条件有记录 |
| W8<br>11/02–11/08 | 受控执行 | 条件具备后进行 R1/R2；回放全部尝试 | 跟踪、陈旧预测、超时与失效处置已核对 |
| W9<br>11/09–11/15 | 补充验证 | 条件允许再做 R3；补主结果精度和重复性 | 不以日期替代实验门槛 |
| W10<br>11/16–11/22 | 主文整理 | 用实际结果完成 6 页主文、证明、图表及限制 | 方法、结果、引用与声明一致 |
| W11<br>11/23–11/29 | 投稿前审阅 | 科学复核、双匿名与模板检查；决定是否提交 | 全部门槛通过再提交，否则顺延 |

排期从 2026-09-15 起重新计算，不将此前日期视为已完成工作。2026-11-29 仍只是内部目标，是否按期取决于仿真底座、基础误差界、主效应及实机条件。开发判别约 3–5 人周为资源估计，不含全部实飞与写作。RA-L 普通投稿全年开放，无需为内部日期压缩必要验证 [18]。

## 14 期刊主文结构与页预算

| 主文部分 | 6 页目标 | 主要证据 |
| --- | --- | --- |
| Abstract 与 Index Terms | 0.25 | 具体问题、方法、已获得结果及保证范围 |
| I Introduction | 0.65 | 对偶增量问题与相对最近工作的差异 |
| II Related Work | 0.45 | 连续校准、决策相关形状、动态规划 |
| III Problem Formulation | 0.50 | X/Y、独立场景、时间与建模边界 |
| IV Method and Guarantees | 1.55 | 对偶规则、最终校准、硬约束与条件命题 |
| V Experiments | 1.70 | 主效应、匹配努力、离线形状、失败与执行 |
| VI Conclusion 与 References | 0.90 | 有证据的结论、限制与必要引用 |

主稿先按约 6 页双栏组织；需要时在规则允许范围内扩为 7–8 页。图、表、参考文献和附录均计入上限，不能把必要证明或补充图表作为多媒体附件绕过限制。正式初稿使用官方 US Letter 双栏模板并遵循双匿名要求；本研究计划的展开篇幅不等于最终投稿篇幅 [18]。

## 15 投稿准备与未决事项

- C2 有明确的算法、最终校准后对照、效应阈值与结果；C1/C3 按支撑构造表述，不重复计算新颖性。

- 单时域边际联合覆盖、接受且碰撞、完整闭环任务事件明确分开。

- ${f}_{\theta }$ 在认证前冻结；每个认证场景重放同一规则；最终认证不用于调参。

- 评分覆盖全部 I(X)；筛选仅减少可证明冗余的几何行；${q}_{joint}$ 越界不截断。

- 认证与测试的 episode、生成种子和未来片段无泄漏；分布一致性另有说明。

- 最终半径、几何、时序、数值余量与执行误差一致；包含全部拒绝和回退。

- 实机测量与跟踪误差有明确处理；漏检和未建模目标不被已有半径冒充覆盖。

- 主比较控制求解努力及离线形状；外部方法复现状态、输入差异、计算成本和许可均有记录。

- 按核查日期 2026-09-15 的 RA-L 指南准备双匿名、官方模板及页数；作者在提交前复核最新规则，补齐实际作者、贡献、资金、冲突、数据代码与适用审查声明 [18,19]。

写作与引用记录：本次 proposal 使用 Codex 及 scientific-writing 组织和修订文本，科学主张与参考文献仍需作者逐条复核。若相关 AI 生成内容进入投稿论文，按 IEEE 要求说明系统、使用部分和用途 [19]。scientific-writing 的方法来源列于 [20]；该条不作为机器人方法有效性的证据。

尚需锁定：主 ${\delta }_{H}$、${\Delta }_{min}$、实际计算平台与截止时间、${L}_{res}$/${\varepsilon }_{gt}$/${r}_{trk}$ 的来源、B6 参数化和训练目标、正式样本精度、可统一的外部基线。作者、资金、利益冲突、数据/代码开放条件和审查状态均据实际记录填写，不预写肯定声明。

## 16 核心参考文献与方法来源

[1] X. Zhou, Z. Wang, H. Ye, C. Xu, and F. Gao, “[EGO-Planner: An ESDF-free Gradient-based Local Planner for Quadrotors,](https://arxiv.org/abs/2008.08835)” RA-L, 2021. Author manuscript arXiv:2008.08835.

[2] M. Cleaveland, I. Lee, G. J. Pappas, and L. Lindemann, “[Conformal Prediction Regions for Time Series Using Linear Complementarity Programming,](https://ojs.aaai.org/index.php/AAAI/article/view/30089)” AAAI, vol. 38, no. 19, pp. 20984–20992, 2024. doi:10.1609/aaai.v38i19.30089.

[3] J. Alvarez, M. Sesia, J. V. Deshmukh, and L. Lindemann, “[Conformal Prediction Regions for Continuous-Time Trajectories under Random Sampling,](https://arxiv.org/abs/2608.29559)” arXiv:2608.29559, 2026. Preprint.

[4] C. Yeh, N. Christianson, A. Wu, A. Wierman, and Y. Yue, “[End-to-End Conformal Calibration for Optimization Under Uncertainty,](https://arxiv.org/abs/2409.20534v2)” Transactions on Machine Learning Research, Dec. 2025. Author manuscript arXiv:2409.20534v2.

[5] S. Chen, W. Zhou, and S. Zhu, “[Learning Polyhedral Conformal Sets for Robust Optimization,](https://arxiv.org/abs/2605.08506v3)” arXiv:2605.08506v3, 2026. Preprint; v3 body title includes “Contextual”.

[6] Y. Zhou, L. Lindemann, and M. Sesia, “[Conformalized Adaptive Forecasting of Heterogeneous Trajectories,](https://proceedings.mlr.press/v235/zhou24l.html)” ICML, PMLR 235, pp. 62002–62056, 2024.

[7] H. Wang and C. Ning, “[Conformal Prediction in The Loop: A Feedback-Based Uncertainty Model for Trajectory Optimization,](https://arxiv.org/abs/2510.16376)” NeurIPS, vol. 38, 2025. doi:10.52202/085713-5427.

[8] J. Shin, J. Lee, and I. Yang, “[Egocentric Conformal Prediction for Safe and Efficient Navigation in Dynamic Cluttered Environments,](https://arxiv.org/abs/2504.00447)” CDC, pp. 4910–4917, 2025. doi:10.1109/CDC57313.2025.11312645.

[9] J. Shin, Y. Ra, and I. Yang, “[From Prediction Uncertainty to Conformalized Distance Fields for Safe Motion Planning,](https://arxiv.org/abs/2607.00776)” arXiv:2607.00776, 2026. Preprint.

[10] K. Liang, L. Luo, Y. Wang, M. Cai, and C. I. Vasile, “[Time-aware Motion Planning in Dynamic Environments with Conformal Prediction,](https://proceedings.mlr.press/v331/liang26a.html)” L4DC, PMLR 331, pp. 183–195, 2026.

[11] C. Wang, T. Xu, and M. Tomizuka, “[Continuous Trajectory Optimization via B-splines for Multi-jointed Robotic Systems,](https://arxiv.org/abs/2212.10500)” arXiv:2212.10500, 2022.

[12] J. Tordesillas and J. P. How, “[PANTHER: Perception-Aware Trajectory Planner in Dynamic Environments,](https://arxiv.org/abs/2103.06372)” IEEE Access, vol. 10, pp. 22662–22677, 2022. doi:10.1109/ACCESS.2022.3154037.

[13] Z. Xu, Y. Xiu, X. Zhan, B. Chen, and K. Shimada, “[Vision-aided UAV Navigation and Dynamic Obstacle Avoidance using Gradient-based B-spline Trajectory Optimization,](https://arxiv.org/abs/2209.07003)” ICRA, pp. 1214–1220, 2023. doi:10.1109/ICRA48891.2023.10160638.

[14] K. Kondo, J. Tordesillas, and J. P. How, “[SANDO: Safe Autonomous Trajectory Planning for Dynamic Unknown Environments,](https://arxiv.org/abs/2604.07599v2)” arXiv:2604.07599v2, 2026. Preprint.

[15] A. N. Angelopoulos and S. Bates, “[A Gentle Introduction to Conformal Prediction and Distribution-Free Uncertainty Quantification,](https://arxiv.org/abs/2107.07511v6)” arXiv:2107.07511v6, 2022.

[16] S. Boyd and L. Vandenberghe, Convex Optimization. Cambridge University Press, 2004, ch. 5. [Stanford book](https://web.stanford.edu/~boyd/cvxbook/)

[17] ZJU-FAST-Lab, EGO-Planner official repository. Accessed Sep. 15, 2026. [Repository](https://github.com/ZJU-FAST-Lab/ego-planner)

[18] IEEE Robotics and Automation Society, “[RA-L Information for Authors.](https://www.ieee-ras.org/publications/ra-l/ra-l-information-for-authors)” Accessed Sep. 15, 2026.

[19] IEEE Author Center, “[Submission and Peer Review Policies.](https://journals.ieeeauthorcenter.ieee.org/become-an-ieee-journal-author/publishing-ethics/guidelines-and-policies/submission-and-peer-review-policies/)” Accessed Sep. 15, 2026.

[20] T. Kassis, V. Agarwal, Y. He, D. Patel, and A. M. Brueckner, “[Scientific Agent Skills: A Library of Procedural Knowledge for Research Agents,](https://arxiv.org/abs/2609.00065)” arXiv:2609.00065, 2026. doi:10.48550/arXiv.2609.00065.

本研究需以最终校准后的规划收益证明对偶信息的增量价值，同时明确边际覆盖、执行条件与闭环经验结果的不同证据范围。

