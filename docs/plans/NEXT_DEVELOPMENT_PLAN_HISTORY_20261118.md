# 预测不确定性感知 6DoF 动态着陆窗口与接触点终端 NMPC 长期研究计划

## 当前剩余工作：主线检查、完整闭环与视频（2026-11-11）

当前已验证事实只见[SYSTEM当前实际结果](../reference/SYSTEM_OVERVIEW.md)；本节覆盖下方旧的次数上限、暂停状态与历史“下一任务”。用户已授权必要离线修复和有依据重试，不再次要求解除旧7次上限。

1. 由已排队的持久检查驱动器等待第11次原独立完整评价自然封口，核真实结果及原4594冻结成员，再执行主线集成与检查；原账本、全部失败和未知中断保留。
2. 按已封候选的精确字节集成主线，fresh构建21消费者对象与2归档，执行当前8个GTest、全套Python和原13控制夹具、隔离三包colcon构建/测试；核当前完整审查及输入身份。保持114/131/148/262/359/390和近边界回归；Source数学闭包若变，重验同序真实前缀。
3. 旧评价封口后，依据实际两分区可用空间重核完整功能、完整strict、独立评价和视频的总量；不缩减原2GiB终端预算、1GiB报告、2GiB scratch或各FS原floor，不预设strict早失败。必要的有限墙钟扩展仍绑定原起点。准入后只追加原账本运行原场景；新阻塞先定位修复再重试。
4. 实际完成接近、终端NMPC求解与命令采用、捕获、首次接触和连续驻留，由原独立评价器确认完整功能PASS；再执行同版本实际strict，分别报告功能和原50ms资格。
5. 从最终本次实际保存状态生成完整轨迹视频，显示模型时间、离板高度、控制阶段、首触/驻留及最终判定；全解码、核关键帧与来源后直接展示。保持原初态、seed、30秒、观测与丢帧、1e-9、39/42及全部物理门，限ROS-free离线。

以下完整保留先前文档及历史快照；其中旧的“当前”、运行中、预算、次数或暂停状态只适用记录当时，不覆盖本节。


## 当前剩余工作：完成正在运行的Full9、同版strict及本次实际视频

本次已授权必要修复和有依据重试；所有旧失败和账本保留，限ROS-free，原初态、seed、30s、观测/缺失、1e-9、50ms及39/42/物理门保持。

1. 等待当前唯一Full9及原独立完整评价自然封口，核实际ENTRY/求解/采用、捕获/首触/驻留。保持源码、controls及已封版本冻结；出现实际新阻塞时先按本次证据定位，不改门或盲重跑。主监督/Source-reader的112GiB授权与harness额外96GiB CLI门须分别报告；如出现已确认的容量不足或实际触限，先按证据预检/定位并做必要修复。
2. 仅在同版本完整功能PASS后，由既有launcher按真实剩余空间/截止重新预检完整strict预算，执行唯一actual-strict并独立报告原50ms资格；未运行保持NOT_RUN，不预设早失败或缩减完整预算。
3. 从本次最终实际封存轨迹生成视频，完成来源SHA、ffprobe/全段解码、root关键帧视觉QA；随后按实际结果更新SYSTEM及交付，功能、严格时序与视频结果分别报告。

已完成事实见[SYSTEM](../reference/SYSTEM_OVERVIEW.md)；本节只列未完成项。原scratch/free floor及完整视频/评价预留保持。

下方为此前有界性能候选计划，仅保留原作用域，不覆盖本节入口。

## 当前执行入口：有界的观测驱动离线闭环

2026-10-25 用户已暂停旧 Goal，并授权本轮直接调整执行方式。最终研究目标保持不变；本阶段只收口 **完整因果来源 → 实际可用窗口 → 当前状态可达性 → 实际命令采用**。本节优先于下方长期阶段和所有历史交接中的“下一任务”；不要从历史 STOP 后自动衍生新审计路线。

当前状态（2026-10-26）：**BLOCKED_ALGORITHM_DECISION / [[GOAL:BLOCKED]]**。剩余完整算法候选额度为 **1**，候选2尚未准入。已完成候选的结果只保留在SYSTEM及[工作集候选验证](../results/CONTACT_WORKING_SET_NATIVE_VALIDATION.md)。不得自动重跑已停止机制、调外层轮数/加行量，或以新名称开启同一路线；有区别于既有实现、能解释完整50 ms收益的具体机制后，才可登记剩余候选并恢复本阶段。

### 恢复后的执行与复用

1. 先核对暂停后的 HEAD/status，保留所有既有未提交内容、失败和原始证据；仅精确处理本阶段文件。
2. 复用 `terminal_nmpc_offline` 的名义 precontact runner、既有一般窗口/ownership、实际命令 plant 与独立物理接触阶段。不得因尚缺完整因果来源而重写已经通过的模块。先做受影响接口的小范围模块回归；已见失败实际任务不作为新资格重跑。
3. 在原五类 development 输入中固定 STATIC 任务作为第一个集成场景，保持原约 5 m 初态、30 s 预算及 actual previous/private history。沿用已有输入身份，不从正式 calibration/test 挑样本。来源必须由本轮实际传感器观测产生；原193静态/coasting档案只作回归，不能代替命令驱动 plant 的当前反馈。
4. 窗口、四态/交接、实际命令施加与接触评价接线可以先以明确标记的名义输入完成模块验证；这种结果只记 `nominal_integration`，不赋予因果来源、真实不确定性或完整 Goal 资格。

### 只允许两个完整算法候选

- 本轮候选额度为 **最多2个不同机制**，通过第一候选即停止尝试第二候选。更改目录/名称、只调常数或重做审计不重置额度。
- 开始一个候选前，只在本节登记机制、现有实现入口、会减少的必要工作、完整成本机会及固定运行命令。说明应简短；仅有“也许缓存更快”不足以准入。HPIPM prepare/内存复用可以作为完整算法中的实现细节，不能单凭它开启一条已知收益不足的独立路线。
- 先搜索复用已存在实现。新的数学/算法按 AGENTS 先写精确理论与构建说明；不为已有合同再造一套证明框架。
- 一个候选须在同一运行、同一代码版本及同一输入轨迹上，同时验证完整来源50 ms、实际消费时剩余有效窗口不少于原100 ms要求、真实命令驱动plant状态的可达性，以及命令实际采纳和对应状态更新；不得拼接不同实验的160 ms窗口、25 ms局部核或其它最快样本。
- 保留全部失败。实现/构建/测量缺陷允许一次有明确根因的修复；数学或时限失败不能改写成基础设施故障无限续跑。若无具有足够完整收益的候选，直接报告 `BLOCKED_ALGORITHM_DECISION`，不必用完额度。
- 两个候选均未通过，或同一阻塞没有可执行的新机制时，本阶段输出 `[[GOAL:BLOCKED]]` 并停止。报告实际数据与需要的算法决策，不自动追加第三候选、计数审计或“继续优化”任务。

| 候选 | 状态 | 机制/固定入口 | 同次联合结果 |
| --- | --- | --- | --- |
| 2 | NOT_ADMITTED | 尚缺与已试路径有明确区别、完整成本机会充足的机制和固定命令；不得用局部复用猜测代替准入 | NOT_RUN |

### 联合验收条件

1. 全部控制输入因果有效；GT仅用于传感器仿真和独立评价。原观测、时钟、frame、版本/epoch、模型、误差集合和失效语义保持。
2. 完整来源按原 **50 ms** 合同验收，包含初始化、更新、长失效重捕获、收缩/支持/端点/连续包络、必要编码与实际输出；报告全部周期及所有 native/phase/pivot。新完整源不继承旧静态 `native<=60/core25/owner10.290698/parent450` 等实验门，旧实验的数值门、结果与 STOP 均保留。原HPIPM配置、迭代及数值验收不变。
3. 用真实观测/输出可用/窗口消费/交接/命令采用时间检查剩余有效区间，满足原100 ms长度要求及当前状态可达性；不得用“160−假定50”代替实际时钟。
4. 至少一次合法 COMMIT、交接和命令采用，且能对应到原 plant 下一步状态。长期 WAIT、安全退出、仅 solver success 或只生成命令均不算通过。失败/stale/超时不得产生可采用命令。
5. 原5 mm捕获、path39/terminal42、推力/角速度/增量和实际previous约束保持。捕获时刻与已授权的独立物理首次接触窗口分别记录、分别按原定义和门限验收；捕获通过不能替代首次触地窗通过，旧捕获失败不得改判，新接触成功必须满足原连续驻留/恢复合同。
6. 相关模块/异常回归通过后，按影响执行集成和全仓必要回归。纯文档或只读分析不反复新建双树、复制全部旧档案或生成额外测试体系；算法交付仍须符合AGENTS的隔离构建与验证要求。

每轮报告仅需：完整来源耗时与超限数、真实消费时剩余窗口、可达性、实际命令采用数、接触/驻留结果、首个阻塞原因。实际结果和已用候选额度写入SYSTEM当前事实及原结果索引；NEXT只保留剩余额度和待执行工作，完成行移出本表。未执行保持 `null/NOT_RUN`，不能填0或猜通过。

### 本阶段之后与不变边界

联合阶段通过后立即完成/复用 `WAIT/COMMIT/RECOVER/ABORT → handoff → Terminal NMPC → actual plant → contact/retention/recovery`，随后执行既定五场景、独立未见controller、模型失配/非对齐和公平baseline/消融。只有完整清单通过才能置 `full_offline_goal_pass=true` 和 `[[GOAL:ACHIEVED]]`；本阶段通过仅是阶段结果。

本轮仍限ROS-free离线；不启动PX4 SITL/Gazebo/实机，不发送真实rate/thrust、Land或Disarm，不push/reset/clean，不删除历史证据或改正式数据/seed。原捕获/物理/solver/GT安全边界均不放宽。磁盘不足或运行依赖缺失时保留现场并报告具体阻塞，不通过删除证据或大规模重复构建强行推进。

> 本文件只描述尚未完成的工作、阶段门、正式实验设计和当前下一任务。已经实现并验证的事实以 `docs/reference/SYSTEM_OVERVIEW.md` 为唯一事实源；当前控制数学与既有接口见 `docs/reference/LANDING_CONTROL_THEORY.md`、`docs/reference/PREDICTION_INFORMED_RELATIVE_MPC.md` 与 `docs/reference/PREDICTIVE_LANDING_WINDOW.md`。

## 0. 研究主线重构结论

### 0.1 新的最终研究目标

从本版本起，传统控制研究主线正式调整为：

> **预测不确定性感知的 6DoF 动态着陆窗口 + 面向接触点相对状态的终端 NMPC。**

目标闭环为：

```text
GNSS coarse rendezvous
→ Planar Board / image-time aligned 6DoF deck observation
→ deck 6DoF state estimation
→ short-horizon 6DoF prediction + calibrated uncertainty set
→ uncertainty-aware dynamic landing window / future touchdown interval selection
→ terminal NMPC activation
→ contact-point relative pose/twist regulation
→ active deck attitude/rate synchronization
→ touchdown / contact confirmation / safe hold or recover
→ formal robustness, ablation and hardware validation
```

研究核心不再是继续给现有 4-state XY Relative MPC 增加局部修补，也不要求最终控制器兼容旧 MPC 的状态、输入、QP 结构、`TrajectorySetpoint.acceleration[x,y]` 接口或终端 rule-based tracking。

允许在完成理论、接口和安全审计后重新设计：

- NMPC 状态；
- deck/UAV 相对动力学；
- 接触点几何；
- 控制输入；
- PX4 接口层；
- 路径/终端代价；
- hard/soft/chance/robust constraints；
- uncertainty representation；
- prediction horizon、control horizon 和控制频率；
- nonlinear solver、QP 子问题求解器和 warm-start 策略；
- terminal fallback / abort 逻辑。

### 0.2 现有 MPC 的新定位

当前已实现的控制器全部冻结为 **baseline / benchmark**：

```text
Rule-based moving-target tracking
4-state XY Relative MPC
Prediction-informed Reference + Relative MPC (PIRMPC)
existing Reactive Landing Window
existing shadow Predictive Landing Window
```

它们的价值是提供：

1. 已验证的工程闭环与安全回退；
2. 低复杂度 horizontal tracking 基线；
3. 预测只进入水平参考时的增益上界；
4. 当前 Reactive / tilt-veto landing-window 基线；
5. 新方法失败时的安全退出路径候选；
6. 最终论文的公平消融与对照。

**不再要求新终端 NMPC 向旧 Relative/PIRMPC 做状态或求解器兼容。**

### 0.3 Procházka 2024 的新定位

`docs/reference/PROCHAZKA_2024_MPC_FAA_BENCHMARK.md` 保留为重要 literature benchmark。其 full-state LMPC + FAA 证明了动态甲板接触前主动姿态同步的重要性，但从本计划起不再把“复现 LMPC+FAA”作为最终主线或 Phase gate。

后续只借鉴其中可验证的研究问题、指标和实验组织：

- 6DoF deck reference；
- terminal attitude alignment；
- dynamic platform touchdown metrics；
- full-state prediction/control coupling。

最终方法允许采用与该论文不同的状态、非线性模型、控制输入、约束和求解器。

### 0.4 不可破坏的工程边界

以下规则在新控制器中仍然强制：

- Gazebo Ground Truth 不得进入在线 estimator、landing window、NMPC 或 state machine；
- Ground Truth 只能驱动仿真世界和离线 evaluator；
- 普通船舶 GNSS 只负责粗会合、视觉捕获和必要恢复，不承担最终精确接触；
- default 配置不得自动开放 dynamic descent/contact；
- `NAV_LAND` 和 automatic Disarm 未经独立计划不得启用；
- prediction stale/nonfinite、solver failure、deadline miss、invalid quaternion 或接口异常不得产生危险 setpoint；
- 正式 baseline 参数、seed、场景、阈值和失败样本不得根据 proposed 结果事后修改；
- 所有新模型/算法在编码前必须先有独立精确理论文档与构建说明，符合 `AGENTS.md`。

---

## 1. 论文核心研究问题与可证伪假设

最终论文只围绕以下三个问题组织。

### Q1：预测不确定性是否能改善动态着陆时机判断？

现有 Predictive Landing Window 只是 Reactive Window 打开后的 future-tilt veto，不能主动选择未来 touchdown interval，也没有把 6DoF prediction uncertainty 系统地传播到 landing feasibility。

新方法必须回答：

> 对未来 deck position / attitude / twist 的误差进行 horizon-dependent uncertainty calibration 后，是否能够在相同安全阈值下减少 false-safe commit，同时保留足够的可着陆机会？

可证伪假设：

```text
H1:
uncertainty-aware 6DoF window
相对 deterministic mean-prediction window
在不增加 observed false-safe 的前提下，
提高 commit-to-touchdown success 或减少 abort/recover。
```

### Q2：接触点相对状态是否比 deck-center tracking 更适合终端接触？

现有水平控制主要约束 UAV center 与 deck center；动态 roll/pitch 时，deck center 和真实接触位置的线速度不同，且 UAV landing gear contact point 也受 UAV angular motion 影响。

新方法必须回答：

> 用 UAV/甲板实际接触点的相对位置、相对速度、相对姿态和相对角速度作为终端状态，是否能够更直接地降低 touchdown slip、normal impact、attitude mismatch 和 angular-rate mismatch？

可证伪假设：

```text
H2:
contact-point-relative terminal state
相对 center-relative terminal state
显著降低 touchdown contact-point position/velocity error，
且不导致明显的 control saturation 或 solver instability。
```

### Q3：终端 NMPC 是否能在动态 6DoF 甲板上实现主动同步接触？

新控制器不是为了“换成更复杂的 MPC”，而是要利用非线性姿态/平移耦合与未来甲板轨迹，直接处理终端接触几何和控制约束。

可证伪假设：

```text
H3:
uncertainty-aware landing window
+ contact-point terminal NMPC
相对 Relative/PIRMPC baseline
在 dynamic roll/pitch / combined / rigid-body 场景中
提高安全 touchdown success，
并降低 touchdown attitude/rate/relative-velocity error。
```

若 H1/H2/H3 中某一项不成立，论文必须保留负结果，不允许换 seed、放宽安全阈值或删除失败 episode。

---

## 2. 最终目标架构

### 2.1 两层控制结构

新架构明确分成 approach 与 terminal 两层：

```text
APPROACH / TRACK:
现有 rule-based / Relative MPC / PIRMPC 中选定一个冻结 baseline controller
负责 rendezvous、visual handover 和高空 tracking。

TERMINAL:
uncertainty-aware 6DoF landing window 给出 WAIT / COMMIT / RECOVER/ABORT
一旦 COMMIT 且终端激活条件满足，切入独立 terminal NMPC。
```

终端 NMPC 可以完全替换现有 terminal rule-based horizontal tracking；不要求继续输出旧 Relative MPC 的 horizontal acceleration。

### 2.2 接触点状态定义

设：

- `N`：PX4 local NED；
- `D`：`deck_landing_up`；
- `B`：UAV `base_link_frd`；
- `r_Dc^D`：甲板期望接触点相对 deck origin 的固定向量；
- `r_Bc^B`：UAV landing-gear 等效接触点相对 UAV body origin 的固定向量。

接触点位置：

```math
p_{Dc}^N = p_D^N + R_N^D r_{Dc}^D
```

```math
p_{Bc}^N = p_B^N + R_N^B r_{Bc}^B
```

接触点线速度必须包含刚体 lever-arm 项：

```math
v_{Dc}^N = v_D^N + \omega_D^N \times (R_N^D r_{Dc}^D)
```

```math
v_{Bc}^N = v_B^N + \omega_B^N \times (R_N^B r_{Bc}^B)
```

终端相对平移状态优先在 deck frame 表达：

```math
e_p^D = R_D^N (p_{Bc}^N - p_{Dc}^N)
```

```math
e_v^D = R_D^N (v_{Bc}^N - v_{Dc}^N)
```

UAV 相对 deck 的姿态：

```math
R_D^B = R_D^N R_N^B
```

若冻结的期望接触姿态为 `R_D^{B,*}`，最小姿态误差采用 SO(3) logarithm：

```math
e_R = Log(R_D^B R_D^{B,*T})
```

相对角速度候选：

```math
e_\omega^D = R_D^N(\omega_B^N - \omega_D^N)
```

第一版 terminal state 候选为：

```text
x_terminal = [e_p^D, e_v^D, e_R, e_omega^D]
```

即 12 维 contact-relative state。是否加入 UAV absolute attitude、thrust state、actuator lag、integral/disturbance state 或 prediction-error state，必须在 Phase C 的可观测性/模型一致性/实时性审计后冻结，不得提前堆状态。

### 2.3 Prediction uncertainty representation

不强制当前 estimator covariance 继续承担 production uncertainty。允许三类候选：

1. 经过 held-out calibration 证明有效的 model covariance；
2. horizon/channel-specific empirical residual bound；
3. split-conformal / quantile-style prediction set。

不强制 Gaussian 假设，也不要求 translation / rotation 使用同一种 confidence law。

最终必须得到：

```text
mean deck trajectory:      x_D_hat(t + tau)
uncertainty set / margin:  E_D(tau)
valid horizon:             H_q for each used quantity
```

online window 和 NMPC 只能使用在 Phase B 冻结并通过 held-out calibration 的 uncertainty quantity。

### 2.4 6DoF Dynamic Landing Window

新 Landing Window 不再定义为“Reactive Window 已经打开后的 tilt veto”。它要直接回答：

> 在未来有限时域中，是否存在一个连续 touchdown interval，使 UAV 从当前状态出发，在已资格化控制能力和 prediction uncertainty 下可以进入终端区域并满足接触安全约束？

输出至少包括：

```text
WAIT
COMMIT
RECOVER
ABORT
candidate touchdown time / interval
first violated constraint
uncertainty margin / confidence provenance
predicted terminal feasibility margin
```

窗口必须同时考虑：

- contact-point relative position feasibility；
- relative normal/tangential velocity；
- relative attitude；
- relative angular rate；
- deck normal / heave / angular motion；
- prediction age / coverage / uncertainty；
- UAV thrust/rate/tilt/control authority；
- approach corridor / minimum clearance；
- minimum continuous feasible interval；
- terminal NMPC estimated time-to-contact / horizon coverage。

最终版本允许使用 robust constraint tightening、chance constraint 或 uncertainty tube，但具体形式必须由 Phase B/D 的 calibration 证据决定。

### 2.5 Terminal NMPC 控制接口不预绑定旧 MPC

Phase C 必须比较并冻结一种实际可实现的 terminal control interface。候选包括但不限于：

```text
collective thrust + body-rate setpoint
collective thrust + attitude setpoint
body wrench / moment + thrust（仅当 PX4 接口与安全性允许）
其他经过模型/接口审计的等价 terminal command
```

选择标准是：

- 能覆盖终端 6DoF control authority；
- 模型可辨识/可验证；
- 与 PX4 低层闭环的时间尺度清晰；
- 不重复或对抗 PX4 内环；
- 支持 hard safety limit；
- 在目标计算平台满足 realtime deadline。

不因为“旧代码已经输出 `TrajectorySetpoint`”而强制 NMPC 继续使用该接口。

---

## 3. Baseline 冻结

### 3.1 必须保留的 baseline

| ID | 方法 | 作用 | 允许修改 |
| --- | --- | --- | --- |
| `BL0` | Rule-based tracking + Reactive Window | 最低复杂度工程基线 | 仅 regression fix |
| `BL1` | 4-state XY Relative MPC + Reactive Window | 传统 MPC 强基线 | 仅 regression fix / 已预注册 qualification |
| `BL2` | PIRMPC + Reactive Window | 当前 prediction-informed control 基线 | 仅 regression fix |
| `BL3` | PIRMPC + existing Predictive Window | landing-decision 对照；当前仍以 shadow/offline 证据为主 | 是否进入 production 必须单独过 gate |

Baseline 不要求支持新 NMPC 的状态、输入或接口。

### 3.2 Baseline 参数冻结规则

正式论文实验前，为每个 baseline 冻结：

- Git commit；
- controller YAML；
- PX4 参数；
- scenario/motion profile；
- seed；
- estimator/prediction 配置；
- Landing Window 阈值；
- solver version；
- camera/Board 参数；
- evaluator version。

正式实验后不得根据 proposed 结果重新调 baseline。

### 3.3 高速匀速 Relative-MPC benchmark 的定位

`docs/plans/HIGH_SPEED_CONSTANT_VELOCITY_RELATIVE_MPC_BENCHMARK_PLAN.md` 继续有效，但只属于 baseline 能力包络子任务。

它用于回答：

```text
现有 capture + Relative MPC 在 2/4/6 m/s candidate 中的公平速度边界在哪里？
```

它不再是新终端 NMPC 的前置兼容要求，也不要求 proposed NMPC 复用同一状态、horizon 或 control input。

---

## 4. Proposed 方法与消融设计

最终完整方法记为：

```text
P-FULL = uncertainty-aware 6DoF Dynamic Landing Window
       + contact-point-relative terminal NMPC
```

正式消融至少保留：

| ID | 变体 | 被移除/替换的因素 | 回答的问题 |
| --- | --- | --- | --- |
| `A-UQ` | deterministic prediction | 去掉 uncertainty tightening，只用 mean prediction | uncertainty 是否真正有价值 |
| `A-WIN` | Reactive/current-state commit | 用 current-state window 替换 dynamic future window，NMPC 不变 | future landing window 是否有价值 |
| `A-CP` | center-relative terminal state | 用 UAV/deck center state 替换 contact-point state，其余尽量不变 | contact-point formulation 是否有价值 |
| `A-PRED` | no future deck motion | NMPC 内使用 current-state/ZOH deck reference | future 6DoF prediction 是否有价值 |
| `A-ATT` | no terminal attitude/rate objective/constraint | 关闭主动姿态/角速同步项，保留位置控制 | 主动姿态同步是否是收益来源 |
| `A-NMPC` | baseline terminal controller | 保留同一 dynamic-window decision，但终端使用冻结 baseline controller（仅在安全可执行场景） | NMPC 本身的增益 |

消融必须通过 configuration switch 或独立参数快照实现，不能复制出数学不一致的多套代码。

如果某个 ablation 因物理安全原因不能执行 touchdown，必须记录 `SAFETY_GATED / NOT_APPLICABLE`，不能强迫其接触后再统计为“失败”。

---

## 5. 统一评价指标与安全门

### 5.1 Prediction / uncertainty

至少报告：

- future contact-point deck position error vs horizon；
- deck normal / attitude error vs horizon；
- deck linear/angular velocity error vs horizon；
- uncertainty-set empirical coverage；
- nominal coverage 与 empirical coverage gap；
- tail exceedance rate；
- valid/trusted coverage；
- prediction age median/P95/max。

若使用概率式置信区间，必须在正式实验前冻结 nominal levels，例如 `80/90/95%`；若使用 non-probabilistic robust bounds，则必须报告 held-out violation rate 和 bound width。

### 5.2 Landing Window

至少报告：

- observed false-safe commit count；
- true-safe retention / missed-safe-opportunity rate；
- commit precision；
- commit lead time；
- feasible-window duration；
- WAIT→COMMIT delay；
- commit→touchdown time；
- abort/recover count；
- first reject / first violation reason；
- uncertainty margin at commit。

用于阶段 promotion 的 formal set 中：

```text
observed false-safe commit = 0
Ground Truth leakage       = 0
```

这里的 Ground Truth 只用于离线标注“false-safe”，不能进入 online decision。

### 5.3 Terminal control

终端控制主指标改为 **contact-point relative state**：

- `||e_p,xy^D||` RMSE/P95；
- normal distance error；
- tangential relative speed RMSE/P95；
- normal relative speed RMSE/P95；
- relative roll/pitch/yaw error RMSE/P95；
- relative angular-rate RMSE/P95；
- terminal constraint margin；
- control saturation ratio；
- control slew；
- solver iteration / status；
- solve-time mean/P95/P99/max；
- deadline miss；
- warm-start reset / fallback count。

### 5.4 Touchdown

至少报告：

- success rate + Wilson 95% CI；
- contact-point horizontal error；
- contact normal/tangential relative velocity；
- UAV-deck attitude error；
- UAV-deck angular-rate error；
- slip distance / slip speed（若仿真接触模型可可靠提取）；
- penetration / unsafe-contact event；
- hard-contact / bounce / tip-over 类失败；
- touchdown deck pose/twist；
- first terminal failure category。

### 5.5 Realtime gate

在 Phase C 冻结 terminal control period `T_ctrl` 后，后续默认 realtime gate 为：

```text
solve P95  <= 0.50 * T_ctrl
solve P99  <= 0.80 * T_ctrl
solve max  <= 1.00 * T_ctrl
formal deadline miss = 0
nonfinite solution   = 0
unsafe fallback      = 0
```

若目标硬件证明该比例不合理，只能在正式 NMPC 实现前基于 measured compute budget 修改一次，并记录原因；不能在看完最终结果后放宽。

---

# 6. Remaining Phase B–J

后续阶段必须遵守以下已冻结 reference contract，不得在实现时静默重定义：

- `docs/reference/TRADITIONAL_BASELINE_FREEZE.md`
- `docs/reference/CONTACT_POINT_TERMINAL_DYNAMICS.md`
- `docs/reference/TERMINAL_TOUCHDOWN_SAFETY_ENVELOPE.md`
- `docs/reference/UNCERTAINTY_AWARE_DYNAMIC_LANDING_WINDOW.md`
- `docs/reference/TERMINAL_NMPC_CONTROL_INTERFACE.md`

---

## Phase B — 6DoF Prediction Uncertainty Calibration

### 目标

建立真正可供 online decision/control 使用的 horizon-dependent prediction uncertainty，而不是把未经校准 covariance 当安全概率。

### 必须完成

1. 复用已有 replay-observable Marine 数据，并在上述 frozen reference contracts 下补充必要的新 capture。
2. 对以下 quantity 独立做 residual-vs-horizon 建模：
   - deck/contact-point position；
   - deck attitude / normal；
   - deck linear velocity；
   - deck angular velocity。
3. 比较：
   - existing covariance；
   - empirical quantile bound；
   - split-conformal / equivalent calibration；
   - 必要时 translation/rotation 分开建模。
4. 使用 design/held-out split；任何 uncertainty 模型的超参数只在 design set 冻结。
5. 输出在线 representation：

```text
mean trajectory
+ uncertainty set at each horizon
+ trusted horizon
+ invalid/stale behavior
```

6. 明确 uncertainty 在 Landing Window 与 NMPC 中的消费方式，不允许同一 uncertainty 在两个模块里重复放大而无解释。

### 验收条件

- held-out 数据上 nominal coverage 无系统性 under-coverage；
- 每个 production quantity 有明确 trusted horizon；
- coverage / bound width / tail violation 全量报告；
- no future-data leakage；
- uncertainty invalid/stale 时 online path fail closed；
- translation/rotation 若不能共享模型，明确保留独立表示。

### 解锁

解锁 uncertainty-aware window 的离线设计；不解锁 dynamic contact。

---

## Phase C — Contact-Point Relative Dynamics、Control Interface 与 Solver Contract

### 目标

冻结终端 NMPC 真正要优化的模型，而不是先写一个 solver 再倒推物理意义。

### 必须完成

1. 实现并验证 ROS-free contact-point kinematics。
2. 建立 UAV nonlinear terminal dynamics candidate。
3. 审计并比较 terminal control interface：
   - collective thrust + body rate；
   - thrust + attitude；
   - 其他受 PX4 支持的候选。
4. 若复用 PX4 Rate Loop，必须识别/验证 command→body-rate/thrust 的有效动态与延迟；若绕过某层内环，必须重新审计安全性。
5. 冻结 terminal state、control input、parameter vector 和 disturbance/prediction input。
6. 冻结 hard constraints：
   - thrust；
   - body rate / attitude；
   - control slew；
   - approach corridor；
   - clearance；
   - contact normal/tangential velocity；
   - terminal attitude/rate；
   - nonpenetration before touchdown。
7. A 路线唯一后端/配置以 TERMINAL_NMPC_PROBLEM_FORMULATION 为准：CasADi + 固定 acados 的 C 生成/ C++ 调用，不再泛化比较多个 solver；B 路线的真实执行 realtime 另验。
8. 冻结 `T_ctrl`、prediction horizon 和 terminal activation envelope。

### 验收条件

- model forward simulation 与 SITL/UAV response 在 `TERMINAL_TOUCHDOWN_SAFETY_ENVELOPE.md` 冻结包络内达到预注册误差门；
- contact-point state reconstruction 数值闭合；
- control interface 不与 PX4 内环形成明显重复/对抗；
- solver contract 明确输入、输出、deadline、失败状态和 fallback；
- `T_ctrl` 和 realtime gate 冻结；
- 所有模型与接口有 ROS-free tests 设计。

### 解锁

本节真实执行模型/接口的验收解锁 B 路线后续资格，不再串联为所有 nominal ROS-free NMPC 编码前置。A 路线只由独立 TERMINAL_NMPC_IMPLEMENTATION_READINESS 必要门解锁；C 的 uncertainty-aware/window 安全消费继续要求相应 calibrated 证据。

---

## Phase D — Uncertainty-Aware 6DoF Dynamic Landing Window

### 目标

从“当前阈值 + future tilt veto”升级为“未来 6DoF touchdown feasibility + uncertainty-aware commit”。

### 必须完成

1. 设计 future touchdown-time / interval search。
2. 在每个 candidate touchdown time 检查：
   - predicted contact-point position；
   - predicted contact-point velocity；
   - attitude/rate；
   - uncertainty-tightened safety envelope；
   - control-authority reachability proxy；
   - required feasible dwell。
3. 输出 `WAIT/COMMIT/RECOVER/ABORT` 与完整 reason/provenance。
4. 保留三个直接对照：
   - current Reactive Window；
   - existing Predictive tilt-veto；
   - deterministic 6DoF mean-prediction window (`A-UQ`)。
5. 第一阶段只做 offline replay + safe-altitude shadow，不控制下降。
6. 后续在 Phase E solver ready 后，允许将 coarse reachability proxy 升级为 NMPC feasibility check，但必须保持同一 frozen safety envelope。

### 验收条件

在 held-out dynamic scenario/seed 上：

- observed false-safe commit = `0`；
- Ground Truth online usage = `0`；
- uncertainty invalid/stale 全部 fail closed；
- 相对 deterministic window 不出现不可解释的 safe-opportunity collapse；
- reason code 可覆盖全部 close/abort 情况；
- 同输入 replay deterministic；
- runtime cost 满足 window task period。

### 解锁

只解锁 safe-altitude production-decision rehearsal；不解锁 physical contact。

---

## Phase E — ROS-Free Terminal NMPC Core

### 目标

完成独立于 ROS/state machine 的 nonlinear optimal-control core，并证明数学正确、约束正确和可实时求解。

### 必须完成

1. 冻结 optimal-control problem：

```text
initial contact-relative state
+ predicted deck 6DoF trajectory
+ uncertainty margins
+ terminal touchdown objective
→ constrained nonlinear control sequence
```

2. 代价至少区分：
   - contact-point position；
   - contact-point relative velocity；
   - attitude；
   - angular rate；
   - control effort；
   - control slew；
   - terminal penalty。
3. hard constraints 优先用于真实安全边界；tracking preference 不得伪装成 hard constraint。
4. uncertainty tightening 的位置必须明确：window-only、NMPC-only 或两者分工，禁止重复保守化而不记录。
5. 实现 warm start、solver status translation、timeout/nonfinite handling。
6. 构造离线 reference cases：
   - static deck；
   - constant translation；
   - heave；
   - roll/pitch；
   - combined 6DoF；
   - deliberately infeasible case。
7. 运行 `A-CP / A-PRED / A-ATT` 的 ROS-free 数值 sanity。

### 验收条件

- all reference cases finite；
- feasible case 约束 violation = `0`（在数值 tolerance 内）；
- deliberately infeasible case 正确返回 infeasible/fail，不输出伪可用 command；
- fixed input deterministic replay；
- warm start 不改变最优解语义；
- solve time 通过 Phase C 冻结的 desktop realtime gate；
- nonfinite/timeout/failure 均有明确 fail-safe output contract。

### 解锁

解锁 SITL safe-altitude shadow/rehearsal 接入。

---

## Phase F — Safe-Altitude Integration 与 NMPC Rehearsal

### 目标

把新 window/NMPC 接到真实 ROS2/PX4 data path，但保持在安全高度，不执行 terminal descent/contact。

### 必须完成

1. default-off 接入生产 node。
2. window 先 shadow；NMPC 先 shadow solve。
3. 证明同一输入下 shadow 不影响 baseline production command。
4. 接着开启 **safe-altitude active rehearsal**：
   - 只在冻结高空 envelope 内允许 terminal-like body-rate/thrust/attitude command rehearsal；
   - 明确禁止下降到 contact region。
5. 验证：
   - timestamp；
   - estimator→prediction→window→NMPC latency；
   - interface conversion；
   - solver realtime；
   - PX4 mode transition；
   - failover 回 baseline。
6. 回归 static/constant/rollpitch safe-altitude。

### 验收条件

- Ground Truth leakage = `0`；
- unauthorized descent/contact/NAV_LAND/Disarm = `0`；
- baseline shadow-isolation exact 或在定义 tolerance 内完全一致；
- active rehearsal 无 nonfinite / dangerous command；
- solver formal deadline miss = `0`；
- fallback transition 无 discontinuous unsafe jump；
- static/constant no material regression。

### 解锁

解锁有最低高度限制的 terminal descent rehearsal。

---

## Phase G — Dynamic Descent 与 Pre-Contact 6DoF Synchronization

### 目标

在不接触甲板的情况下，证明 window + NMPC 可以把 UAV 带入满足 touchdown 条件的终端状态。

### 必须完成

按以下顺序降低最低高度：

```text
safe altitude
→ high terminal rehearsal
→ medium terminal rehearsal
→ near-contact hover / flare rehearsal
```

先在 `rollpitch`，再到 `combined / rigid_body_motion`。

每一级都必须检查：

- contact-point position error；
- relative normal/tangential velocity；
- attitude error；
- angular-rate error；
- uncertainty margin；
- terminal constraint margin；
- solver deadline；
- recovery behavior。

必须保留：

```text
P-FULL
A-UQ
A-WIN
A-CP
A-PRED
A-ATT
```

至少在 safe/non-contact 数据上完成 paired ablation。

### 验收条件

- `rollpitch` 多 seed 可重复进入 `TERMINAL_TOUCHDOWN_SAFETY_ENVELOPE.md` 冻结 terminal envelope；
- combined/rigid 至少一个场景多 seed 可重复进入 terminal envelope；
- observed false-safe commit = `0`；
- pre-contact penetration = `0`；
- NMPC constraint violation / nonfinite / unsafe fallback = `0`；
- P-FULL 相对 `A-CP` 或 `A-ATT` 至少在一个预注册 terminal metric 上有 material improvement，且没有 safety regression。

### 解锁

只在通过的运动包络内开放 dynamic physical touchdown。

---

## Phase H — Progressive Dynamic Touchdown

### 目标

完成动态倾斜甲板真实接触，并证明不是通过等待甲板自然变平获得成功。

### 解锁顺序

```text
static touchdown regression
→ constant/heave regression
→ dynamic rollpitch touchdown
→ combined touchdown
→ rigid-body 6DoF touchdown
→ realistic marine proxy touchdown
```

每一级先 `>=3 seeds` smoke；通过后才进入 `>=10 seeds` promotion matrix。

### 必须完成

1. 接触前全程记录 contact-point relative state。
2. 触地时报告 deck pose/twist 与 UAV-deck error。
3. 第一次 terminal failure 作为本轮最终分类，不允许二次尝试覆盖第一次失败。
4. unsafe contact、penetration、tip-over、hard contact、solver failure 分开统计。
5. 若 window close 或 uncertainty invalid，必须 abort/recover，而不是强行继续 terminal descent。
6. baseline 只在其原安全逻辑允许的工况运行；被安全门阻止时标记 `SAFETY_GATED`。

### Promotion 验收条件

- static/constant/heave regression 无 material safety regression；
- dynamic rollpitch `>=10 seeds` nominal promotion success rate `>=80%`；
- 在已解锁 combined/rigid 场景中至少一个达到 `>=80%` nominal success；
- observed unsafe-contact event = `0`；
- observed false-safe commit = `0`；
- unauthorized NAV_LAND/Disarm = `0`；
- touchdown terminal state 全部满足 `TERMINAL_TOUCHDOWN_SAFETY_ENVELOPE.md` 冻结安全 envelope，或失败被正确拒绝/恢复；
- solver deadline miss / nonfinite = `0`。

若达不到 promotion gate，保持在 Phase H 诊断，不进入正式 robustness claim。

---

## Phase I — 正式 Baseline、Ablation、Robustness 与统计实验

### 目标

形成论文主表、消融表和鲁棒性图，不再进行算法结构修改。

### 实验规则

- 所有 methods 使用相同 scene/seed/initial motion phase；
- baseline/proposed 参数在正式矩阵前冻结；
- core main comparison 每组合优先 `20 seeds`；
- ablation 每组合至少 `10 seeds`；
- robustness 每组合至少 `10 seeds`；
- 不做全因子爆炸，采用 one-factor-at-a-time + 少量预注册 combined stress；
- 成功率报告 Wilson 95% CI；
- paired binary result 可报告 McNemar / paired difference；
- 连续指标报告 median/mean、P95 和 paired bootstrap 95% CI；
- 所有失败和 `SAFETY_GATED/NOT_APPLICABLE` 保留。

### Robustness 至少覆盖

```text
visual measurement noise: nominal / medium / high
latency:                  0 / 50 / 100 / 150 ms
frame dropout:            0 / 5 / 10 / 20 %
prediction degradation:   nominal / biased / stale-low-confidence
UAV model mismatch:       mass/inertia/thrust-scale perturbation
wind disturbance:         nominal + qualified horizontal disturbance
```

模型 mismatch 和 wind 的精确数值在 Phase C/H 根据已资格化 UAV capability 预注册，禁止为了制造 proposed 优势设置 baseline 不可能完成的工况。

### 验收条件

- main table、ablation table、robustness table 全部可由统一脚本重建；
- H1/H2/H3 均能由对应直接对照回答；
- 不存在只展示有利 seed/场景的结果选择；
- 失败案例至少包含 prediction failure、window rejection、solver/control failure 和 contact failure；
- evaluator / provenance / parameter snapshot 完整。

### 解锁

解锁 HIL/真实计算平台最终验证和论文结果冻结。

---

## Phase J — HIL / 物理链路验证与论文冻结

### 目标

证明 proposed 方法不仅在离线/SITL 数学上成立，而且能够在目标计算平台与真实 PX4/相机链路上实时运行。

### 最低毕业级配置

```text
actual PX4 / Pixhawk
+ Jetson Orin NX 或最终机载计算平台
+ actual camera
+ actual Planar Board
+ HIL / controlled moving-deck input
```

推荐进一步完成：

```text
real UAV
+ indoor controlled moving platform
+ static / translation / heave / small roll-pitch
```

### 必须报告

- camera→detection latency；
- detection→state/prediction latency；
- window latency；
- NMPC solve time；
- end-to-end command latency；
- CPU/GPU/RAM；
- control frequency / jitter；
- dropped messages / deadline misses；
- 30 min 级稳定运行；
- HIL/physical touchdown 或 terminal rehearsal result。

### 验收条件

- target compute 上 realtime gate PASS；
- no nonfinite / deadline-miss-induced unsafe command；
- HIL baseline/proposed 使用相同 sensor/compute chain；
- 至少完成 static + 两类 dynamic motion 的重复验证；
- 所有论文图表、参数、raw logs、hash、seeds 和 evaluator 可追溯；
- README / SYSTEM_OVERVIEW / OPERATIONS / DATA_PROVENANCE / PAPER_RESULTS 与最终事实同步；
- `NEXT_DEVELOPMENT_PLAN.md` 删除已完成历史，只保留真正剩余工作。

完成后传统方法论文主线才可视为闭合。

---

## 7. 最终论文实验矩阵

### 7.1 方法矩阵

#### 主结果方法

| Method | Landing decision | Terminal control | 用途 |
| --- | --- | --- | --- |
| `BL0` | Reactive | rule-based | 工程最低基线 |
| `BL1` | Reactive | XY Relative MPC / existing terminal path | 传统 MPC 强基线 |
| `BL2` | Reactive | PIRMPC / existing terminal path | prediction-informed tracking baseline |
| `P-DET` | deterministic 6DoF dynamic window | contact-point terminal NMPC | uncertainty 消融主对照 |
| `P-FULL` | uncertainty-aware 6DoF dynamic window | contact-point terminal NMPC | 最终方法 |

`BL3` existing Predictive Window 主要进入 **landing-window decision table**；只有在 Phase D 明确 promotion 后才进入真实 touchdown 主表。

#### 必须的 ablation

```text
A-UQ
A-WIN
A-CP
A-PRED
A-ATT
A-NMPC
```

### 7.2 场景矩阵

| ID | 场景 | 主要目的 | 主表状态 |
| --- | --- | --- | --- |
| `S0` | static | regression / lower bound | 必做 |
| `S1` | constant 0.4 m/s | moving baseline regression | 必做 |
| `S2` | qualified constant 2/4 m/s | speed envelope | 通过独立 high-speed qualification 后纳入 |
| `S3` | sinusoidal XY | acceleration / reversal | 必做 |
| `S4` | heave | vertical tracking/contact | 必做 |
| `S5` | dynamic rollpitch | attitude/rate synchronization | 核心 |
| `S6` | combined | position + heave + attitude | 核心 |
| `S7` | rigid_body_motion | lever-arm + yaw/rotation coupling | 核心 |
| `S8-L/M/H` | realistic marine proxy low/medium/high | final ecological validity | Phase H/I 冻结后必做 |

### 7.3 主结果矩阵

核心论文主比较：

```text
methods:
BL0 / BL1 / BL2 / P-DET / P-FULL

scenarios:
S0 / S1 / S3 / S4 / S5 / S6 / S7 / S8-L / S8-M / S8-H

seeds:
20 paired seeds for P-FULL vs strongest qualified baseline on S5/S6/S7/S8-M
10–20 paired seeds for remaining main-table cells
```

若 baseline 在 S5–S8 因其原始 safety logic 不允许 touchdown：

- 不绕过 safety gate；
- 记录 `SAFETY_GATED`；
- 同时比较其 pre-contact tracking/window metric；
- success-rate denominator 必须在论文中明确说明。

### 7.4 Landing Window 专项矩阵

固定相同 deck prediction inputs，对比：

```text
Reactive Window
Existing Predictive tilt-veto
Deterministic 6DoF Dynamic Window
Uncertainty-aware 6DoF Dynamic Window
```

主要指标：

```text
false-safe
safe-window retention
commit precision
commit lead time
abort/recover
commit-to-touchdown success
```

该矩阵直接回答 H1。

### 7.5 Contact-State / NMPC 专项矩阵

在同一 dynamic window commit 与同一 deck prediction 下对比：

```text
center-relative NMPC      (A-CP)
contact-point NMPC        (P-FULL control formulation)
contact-point no-attitude (A-ATT)
contact-point no-future   (A-PRED)
```

主要指标：

```text
contact-point touchdown error
normal/tangential relative velocity
attitude/rate mismatch
slip
control saturation
solver time
```

该矩阵直接回答 H2/H3。

### 7.6 Robustness 矩阵

不做全部因素笛卡尔积。冻结一个核心动态场景集：

```text
S5 rollpitch
S6 combined
S7 rigid_body_motion
S8-M realistic marine medium
```

对 strongest baseline、`P-DET`、`P-FULL` 分别做 one-factor-at-a-time：

```text
noise
latency
dropout
prediction bias/staleness
model mismatch
wind
```

再预注册 1–2 个 combined stress case，例如：

```text
100 ms latency + 10% dropout
medium noise + model mismatch
```

用于观察 failure boundary，不用于事后挑选漂亮结果。

---

## 8. 论文最终贡献点目标

若后续 Phase B–J 证据成立，传统控制部分建议收敛为三个贡献点：

1. **面向移动海洋甲板的时间对齐 6DoF 相对状态估计、短时预测与 horizon-dependent uncertainty calibration。**
2. **预测不确定性感知的 6DoF 动态着陆窗口：从 current-state threshold/veto 升级为未来 touchdown feasibility 与 commit interval selection。**
3. **面向 UAV/甲板实际接触点相对状态的终端 NMPC：显式处理 lever-arm、相对姿态/角速度与终端接触约束，实现动态倾斜甲板主动同步 touchdown。**

现有 Relative/PIRMPC、Procházka MPC-FAA 和 PX4 低层控制必须明确标注为 baseline、literature reference 或第三方能力，不能写成新方法贡献。

---

## 9. 明确不作为默认研究主线的工作

除非 frozen reference contracts 与后续 Phase B–H 数据明确证明必要，否则不默认加入：

- 为了形式要求重写全部视觉前端；
- CFD / 完整实时船舶水动力；
- 与本研究问题无关的 estimator 无限调参；
- 多套并行 NMPC solver 长期维护；
- 未证明必要的 disturbance observer / integral augmentation；
- 为兼容旧 Relative MPC 而限制新 NMPC 状态/输入；
- 为对齐某篇论文而强制采用其 LMPC/FAA 结构；
- 在传统方法未闭合前把 RL 混入同一个 controller；
- 真实海船作为唯一毕业前置条件。

RL 最终应作为独立方法与完整传统 `P-FULL` 比较，而不是替代本计划中的传统基线闭环。

---

## 10. 历史交接与长期验收清单

> 以下保留原阶段的交接文字与长期验收范围，涉及“当前”“先核”“下一工作”的历史次序均以本文开头的唯一当前入口为准；不授权重启已停止实验。历史事实与证据由SYSTEM和各EVIDENCE_INDEX定位。

**仅继续第一阶段完整离线链路验收。** 运行需要旧恢复cache的完整重放前，先检查build/contact_actual_period_recording_20261016/restore_cache_recovery_plan.json，并按同RUN恢复helper重建所需目录；原canonical和archives不能改写。 先按实际源码与封存核对新的共同三臂、冷预留、观测联合网格和postcapture evaluator；本轮用户明确授权精确本地里程碑提交，覆盖历史不提交措辞；不push、不替换失败输入/放宽任何原门。所有旧FAIL、冻结baseline与dirty保护，SITL、online、真实动态接触、正式采集、实机禁令保持。下一工作：

当前增量状态：Singer连续条件界/窗口适配已在test-only离线模块完成两构建、完整episode重放和独立归档核验；它没有接入runtime完整估计owner、任务状态机、NMPC或plant，粗帧至记录的分段计时也不含图像/上游，不能作为tick272或完整周期时限证明。当前冻结确认结果记录原IMPACT A-PRED COMBINED tick272从54.448765ms降至22.961482ms，原请求、actual previous和有序实际donor保留；按原297周期统计0次超过50ms，但完整任务仍止于RECOVERED_NO_TOUCHDOWN。继续前仍要依证据索引核源码、请求/结果SHA和恢复凭证。五个raw4、四个N1入口/预留矛盾、20个未被原门接受的raw0结果及全部FAIL继续保留；旧TRACKING_ONLY消融继续按移除了部分终端约束解释。新增对照须固定完整共同约束，只改变成本权重，并与旧消融分开报告。

1. 一般窗口和完整时限：按系统总览14.53、CONTACT_REFERENCE_TRANSPORT_COMMON_VALIDATION/EVIDENCE_INDEX与构建核当前源码、原失败/私有历史、父档案和缓存恢复链。将已见域粗恢复/视觉重捕获链接至现有一般终端窗口/owner，补粗恢复连续/执行资格、同域fault组合/错失重选、非对齐跨周期延时与包含观测估计预测的完整周期。补非重叠机会、最小连续窗口和全实际采用轨迹的时限/误差/约束资格。涉及相关源码或模型变更后执行对应冻结回归；回收仅限已真实恢复核SHA的自身副本，不替换失败输入。逐项保留原request/actual previous/私有donor、所有新旧FAIL，补完整新轨迹/误差/39/42/失败分类/全部耗时及独立重放；不以首请求、再次搜索、恢复退出或单次低耗时代替验收。共同约束cost-only与旧inner消融口径保持，不取消外full42。保留当前20端点/两次预算/50ms和所有物理/误差/39/42等门；完成观测/非对齐时延/含上游完整周期与非重叠机会、最小连续窗口、错失重选及同域fault组合，不由已见开发0miss外推。补所需鲁棒单元/全部witness独立资格，保留原始浮点负余量，不能用数值比较预算冒充全域formal或隐藏严格raw失败。所有原6超时/42恢复增量违规、52.46ms旧策略前缀FAIL、首次dense超时、ENOSPC/部分文件和错误读者仍按原版本完整保留。新模型生产者还须解决同步导出反压对实际周期的影响，补包含真实采用/记录的完整计时，保留当前开发导出超50ms样本；在当前同步记录路径上补齐未见/非对齐/完整观测上游的plant+记录时限与长尾失效资格，保留原计时起止/完整输入/全部FAIL，不用已见固定样本或API时限外推。
2. 观测、联合不确定性与可信时域：按新6d150f79…artifact及独立995全重放结果，补新source身份/支持/生产者/连续与全运动及执行合同、必要runtime登记，保持canonical exact-odometry/age0支持域、H≤1及旧source/proof。将此源接一般窗口/四态/NMPC和共同实际执行，完整保留49.232mm>原5mm必要半径门的空鲁棒捕获结果；不得旁路门、以长期WAIT/恢复退出叫修复。还需在原development和完整门下改进可实际采用的精确相对状态/不确定集，另冻结全新cal/test，不回调已看本轮cal/test或再搜索Singer参数。冻结controller保留100seed的完整任务/比较/故障/执行/时限协议后才生成未见controller，不能把500新预测test或两个build复算叫未见controller。补观测像素/检测和完整上游、非对齐与闭环执行残差资格，再完成公平contact。所有旧球/FAIL/门保持；新球/经验coverage不冒充真实安全概率。原统计artifact仍仅finite episode/grid/Synthetic exact-odometry域；在已验证显式仿真消费接口基础上补closed-loop execution时间/状态残差，在原观测逐周期估计/预测/连续球基础上完成一般窗口→四态→NMPC→独立实际评价，并将已实现同源名义用途的实际候选50.026162/50.784741/53.847253/60.474485ms FAIL纳入共同deadline修复；同观测20与名义五原30s任务均止于approach预算，terminal未激活，不能以纯数学名义witness称共同终端已交付。在SYSTEM 14.54已见域粗恢复/视觉续接基础上补连续/执行残差资格，并接至一般终端窗口和owner；仍需到达原.5m TestHeight并实际活化窗口/NMPC，不把粗恢复源标为合格精确forecast。保持原H≤1与39/42，不用source标签/GT/更长预算填失效区间。补尚未纳入的噪声/像素生成检测、装载及真实owner采用计时与新独立controller test；已看五test仅作回归。现位置球大于原5mm gap余量，必须完整保留空robust捕获集与finite WAIT/recovery/abort负结果；后续估计改进仅在development协议选择并锁定独立新cal/test，既有old/new heldout不得回调，不减noise/扩gap或转标known deterministic/真实概率。补齐GNSS粗会合、视觉观测、长失效恢复和全任务公平比较。
3. 公平对照与必要消融：共同三臂已交付的是接触前捕获/恢复轨迹，不能当touchdown收益。完成P-DET/P-FULL、A-WIN/A-NMPC、Reactive/existing tilt-veto/deterministic/uncertainty专项，同共同观测/执行和真实first-touch窗口/impact模型输出完整轨迹、误差、39/42及contact约束、失败分类、完整mean/P95/P99/max/deadline。保留旧TRACKING_ONLY等移除终端约束的inner消融及其全部FAIL，另做三组使用相同完整约束、仅改变成本权重的对照；两类结果分开报告。独立inner消融仍外full42筛选，不偷偷取消外门。保留canonical生成器/旧九raw2/全部历史timing FAIL。
4. 连续恢复与执行域：在已验证known-synthetic两次采用/两Tc/两恢复及四故障输入基础上，补齐观测统计域的恢复后再次COMMIT、非对齐跨周期compute/adoption lag、抖动/异步过期和实际唯一消费者；不能扩大既有同步delay-prefix/真实缓存/20ms资格。保留原native ideal-double5e−5、reset→fresh1e−9、locked WAIT下降、TRANS26 cold、旧N8 MERIT/原protocol及各组deadline FAIL。现几何数值界/采样/解析ZOH不是全域formal SO3/Eigen/libm/ODE误差或真实接口证书。
5. 接触与冲击后评价：在CONTACT_STATIC_ENERGY_DWELL_CERTIFICATE记录的静态后段条件证书之外，补全原5m执行误差/观测误差确实落在假设集合内的资格、参数/模型失配和动态适用域。原±2e−9只是数值重放预算，不得替代观测联合球或宣称真实安全概率；原球大于5mm的空窗结果保持。保留同一原5m/actual previous/history、全部旧门/Tc/39/42、原1s/.1N/100ms/物理/首触窗以及固定中点、前缀、边界、全部失败策略和读者FAIL，不换区间/输入、不重选或投影reset。在当前同步记录路径上补齐完整上游/非对齐/未见域的含实际plant与记录时限资格和系统长尾失效处理；保留旧3次超时及未证明的唯一历史停顿原因，不将已见固定输入的零miss或CPU成本当WCET/完整上游证明。完成五运动/三成本/冻结基线共同输入与执行模型的公平contact矩阵及失配/未见域，全量记录false-safe/window-outside/first-touch/rebound/finite-settle、单点proxy和全过程四足冲量。完整观测→不确定性一般窗口/owner/NMPC→接触、非对齐时延及含上游完整周期仍待验收，不能把局部条件证书称完整物理着陆或生产默认。

续接首先核对 `build/contact_seeded_history_common_20261012` 新48actual/independent/metrics/timing/真实payload封存，与 `build/contact_observed_execution_20261012` 三臂144及 `build/contact_cold_common_execution_20261012` 原FAIL。再读 `build/contact_seeded_history_20261012`、`build/contact_variant_reservation_20261012`、`build/contact_cold_gap_reservation_20261012`（以真实存在名称为准）、`build/terminal_ablation_nominal_step_20261012`、`build/synthetic_joint_trajectory_uncertainty_20261012` 和postcapture专属RUN。另核对build/contact_simulation_joint_consumption_20261013、build/contact_recovery_recommit_20261013和build/contact_observed_common_20261013的actual/independent/全部旧新FAIL/持久封存与实际恢复；另核对build/contact_common_period_recording_20261013的完整结束周期重测/3711物理字节同/6267实际恢复与build/contact_observed_nominal_20261013的新同源用途、五实际任务、两deadline FAIL及相关回归；旧48结束周期计时更正不得遗漏。所有GTest/CTest/colcon PASS归其精确源码snapshot，parent后续变化需单独核对；真实H0、原stats continuous/execution资格未改变，完整离线未ACHIEVED，GOAL保持ACTIVE。

### 因果联合预测源与接触闭环的待验收工作

先核CONTACT_LOSSLESS_PROOF_JOURNAL_VALIDATION/EVIDENCE_INDEX最终交付与修复恢复入口；不得等待/重启已终态数学/GT/冷回归。接着按下一段完成实际193联合连续支持诊断，再处理初始化/完整源时限和真正可采用窗口。任何编码必须无损还原全部原记录/失败并独立复核，不能删日志或只计CPU制造50ms通过。不继续搜索已拒绝的同基逆或单调对偶缓存。保留同一后验、cap/乘积RHS与原预算；p不能用26mm单测量替代，proxy/首模型reference/最近观测reference须区别。不能从原球/旧源身份借资格，也不隐改初始化/prime/所需记录/时限。

当前方向支持工作以本文件开头为唯一入口；旧K6构造和原native/basis/HiGHS发现器均按各自终态保留，不重启。先对150/160ms实际未来方向作必要诊断，不把130ms理想窗或20ms严格增长冒称可采用窗口。所有新连续表示与成本/源接线都在该开发诊断之后另定合同。

还须解决初始化和完整50ms源/上游时限，必要的因果分步初始化另写合同并实际验证；不能删慢帧或把CPU时间替代wall。保留后验乘积原版本及被拒绝对偶缓存快照，旧PID885020和handle11698均终态，不重启，不再搜索对偶缓存开关或Singer参数。实测可达/采用窗口及完整开发门通过后才另冻新cal/test和未见controller协议；然后补联合族类型资格、真实12相对状态的窗口/四态/owner/NMPC到独立plant接触驻留，长失效粗恢复/重捕获、非对齐/失配/上游计时与五场景公平实验，最终全仓构建测试/diff。原[.1,3]/8191/depth15/30s/5mm/Tc/50ms/39/42/baseline/dirty保持；只有真正物理不相容的反例才请求最小用户决定，不能把外包宽度、计算超时或数值失败当物理不可能。

1. 在已通过的派生offline joint源与共享forecast接口基础上，解决原5mm必要预算的可实际采用性，并补执行时间/状态残差与模型失配资格。以已验证连续外集合和状态旋转集合为起点补齐联合参数与源资格，保留原20数值/预算、原static名义球失败及50个导出乘积排除反例。解决计算成本、连续时域、一般6DoF与联合噪声域，实际验证原5mm可用窗口；不能重启旧强制枚举、删剩余区间或增加原预算。不得接受NOTSET、调小旧球或追加cal/test回调选择。旧固定球41.575mm的空集结果不被新开发覆盖；后续模型选择仅使用development，不再搜索Singer参数或回调已看cal/test。保持原noise/支持/39/42/5mm/50ms；新模型有实质改善并补源合同后才另冻独立cal/test，不缩旧球、不重标known、不用长期WAIT或恢复退出代替任务。原30秒/两次粗恢复FAIL保留；完整任务续接须另明示观测时域与统计/执行适用域，不能假定原有限30秒事件自动覆盖延长数据。

2. 将合格观测→6DoF估计预测→不确定性/可信时域接至一般窗口、WAIT/COMMIT/RECOVER/ABORT和冲击约束终端NMPC，补长视觉失效的粗引导恢复、重新捕获与连续精确控制。实际采用的仿真命令必须连续进入first-touch/rebound/finite-settle独立评价，补全原5m全过程误差、执行/模型失配及接触合同；接触前terminal不称着陆成功。
3. 完成未见controller、非对齐跨周期延迟、噪声/像素生成与检测等完整上游至controller/plant/记录的耗时，保留全部原deadline FAIL；完成共同输入/执行模型的冻结baseline、三组共同完整约束的cost-only权重与必要消融，交付全轨迹/误差/39与42维及接触约束/失败分类/全部mean/P95/P99/max/deadline。原Tc、5mm、50ms、GT边界与SITL/在线接管/真实动态接触/正式采集/实机禁令保持，完整离线GOAL ACTIVE。
