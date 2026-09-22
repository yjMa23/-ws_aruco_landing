# 预测不确定性感知 6DoF 动态着陆窗口与接触点终端 NMPC 长期研究计划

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

## 10. 当前授权下一任务

2026-09-22，**Terminal NMPC 离线实现准入包（A：nominal/offline route）已完成并冻结为 `OFFLINE_NMPC_IMPLEMENTATION_READY`**。主 checkout 的 ContactRelativeState、10D COM nominal model、classical RK4、G↔B/contact closure、单等效接触 impact surrogate、CasADi symbolic/generated-C contract、真实 acados C++ solver smoke 与受影响回归均已真实通过；完整证据见 [readiness report](../results/TERMINAL_NMPC_IMPLEMENTATION_READINESS.md)。该结论只解锁 deterministic ROS-free 数值开发，不代表 PX4、真实组合机动力学、预测不确定性或动态接触已资格化。

**当前唯一下一任务：实现 ROS-free、已知合成甲板轨迹驱动的 contact-point impact-aware Terminal NMPC，并进行离线闭环验证。** 直接复用 [冻结 OCP](../reference/TERMINAL_NMPC_PROBLEM_FORMULATION.md)、nominal model、ContactRelativeState、`EXACT_SYNTHETIC_NODES`、stage/terminal residual、constraints、impact surrogate 与已验证 acados backend，组装完整 landing OCP、receding-horizon solve loop、warm start 和 known synthetic deck trajectory closed loop。下一轮仍不启动 PX4 SITL/Gazebo，不接 production controller，不发布 body-rate/thrust，不开展 calibration/held-out capture，也不重新开启 Q0/runtime audit。真实接管、物理系统辨识、正式 prediction uncertainty calibration 与完整 Contact-Feasible Window 不是 nominal ROS-free NMPC 编码前置条件。

独立 C 路线中的后续 calibration 工作（本轮不执行）：参考树首轮正式报告已经冻结 10/10 NOT_CALIBRATED、全部可信时域=0 s；不得再次把这批 held-out 当作新验证或用于救援调参。以下能力在新的独立协议/数据上另行完成，不是当前 nominal NMPC 编码前置：

1. 建立 calibration dataset registry，区分历史 development `seed 1/2/3` 与新的 design/held-out namespace；历史反复使用的数据不得伪装成 pristine held-out。
2. 审计现有 Marine replay 中可直接重建的 deck/contact-point position、orientation/normal、linear velocity、angular velocity truth/residual quantity；缺什么再按 frozen seed policy补 capture。
3. 先实现 offline horizon-residual evaluator，不接 production controller；Ground Truth 只进入 evaluator label。
4. 比较 existing covariance、empirical quantile bound、split-conformal/equivalent representation，并在 design set 冻结超参数。
5. 在 held-out set 报告 horizon-wise coverage、bound width、P50/P90/P95/P99、tail violation、worst episode/scenario，冻结每个 production quantity 的 trusted horizon。
6. 形成 online uncertainty I/O contract：`mean + uncertainty set + trusted horizon + invalid/stale/tail semantics`，但仍不连接 Dynamic Landing Window production path。

A/B/C 准入分离：

```text
A: nominal model + deterministic OCP + codegen/solver + offline regressions
   -> synthetic ROS-free Terminal NMPC implementation and closed loop
B: runtime ownership + active PX4 interface + execution model qualification
C: calibrated uncertainty + closed-loop execution residual + contact-feasible decision
```

A 的 NOMINAL_IDEAL_RATE、synthetic m/I/offset/阈值不是 B 的已辨识执行模型；C 未校准继续阻塞依赖它的真实安全决策，不阻塞确定性已知输入开发。本轮不开展 B/C 的真实实验。

独立 B 路线后续仍聚焦**真实接口证据与受限切换前置设计**，但不是当前唯一下一任务。软件已验证事实归档到 [SYSTEM_OVERVIEW](../reference/SYSTEM_OVERVIEW.md#13-runtime-control-ownership-contract) 与 [验证报告](../results/RUNTIME_CONTROL_OWNERSHIP_VALIDATION.md)。

仍需完成：

1. 冻结 runtime manifest：实际 PX4 executable / installed px4_msgs typesupport / Agent / 有效配置的版本、消息与时钟证据；VehicleStatus/VehicleControlMode 输出存在不等于已消费和配对验证。
2. 证明唯一发布入口及内部 producer 生命周期；exclusive_owner fixture bool 不能代替进程/入口仲裁证据。禁止 position 模式预发 rate。
3. 确定旧 normalized thrust/FRD rate、独立 attitude reference、实际采用时刻的可用来源；当前 DDS 只有低层 setpoint 输入，没有对应下游输出证据，不能以 TrajectorySetpoint、默认 0/hover 或测量姿态代替。
4. 冻结 source/creation/send/receive/adoption 的 clock domain、epoch、offset/reset 和事件顺序；验证请求后真实 flags、首命令连续性与切换空窗/旧缓存处理。
5. 证明独立 position recovery source、人工中止及有限 deadline 的退出能力；请求意图、反馈确认和实际恢复分开验收。

上述 runtime 剩余项解除并另获明确授权前，不启动 Q1，不执行真实 terminal takeover，不新增在线控制接入。这些是 B 的独立准入门，不阻塞已经获准开始的 A-route synthetic ROS-free Terminal NMPC 离线闭环实现；上文长期任务不代表已授权 capture/calibration/held-out 或 safe-altitude smoke。

仍然禁止：

```text
实现或接入 Terminal NMPC production controller
修改 BL0/BL1/BL2 frozen 参数以适配 proposed
把未校准 covariance 称为 safety probability
开放 Dynamic Landing Window COMMIT 到下降状态机
开放 dynamic descent/contact
使用 Ground Truth 生成 online state/window/control command
放宽 TERMINAL_TOUCHDOWN_SAFETY_ENVELOPE.md 的门限来跑通仿真
```

剩余依赖：

```text
OFFLINE_NMPC_IMPLEMENTATION_READY (A)
→ synthetic ROS-free contact-point impact-aware Terminal NMPC + nominal offline closed loop
→ actual PX4 interface / execution-model qualification (B; independently preparable)
→ known-trajectory SITL under separate authorization
→ closed-loop touchdown-time / state residual qualification
→ calibrated uncertainty + Contact-Feasible Window (C; calibration independently preparable)
→ dynamic-contact qualification
→ formal ablations / robustness / statistics
→ HIL / controlled physical evidence / paper freeze

No A/B/C PASS is inferred from another route; U_terminal^qual remains EMPTY until real qualification.
```

任何阶段出现 Ground Truth leakage、false-safe promotion、nonfinite command、deadline-induced unsafe output、未解释的 contact instability 或 safety-threshold post-hoc tuning，立即停止并回退到上一已冻结 contract。
