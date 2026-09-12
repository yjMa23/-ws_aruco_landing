# 不确定性感知的 6DoF Dynamic Landing Window

## 1. 目的与研究问题

本文把 future Landing Window 从当前的：

```text
Reactive Window 已打开
+ future deck tilt veto
```

提升为 future touchdown opportunity selection：

> 给定 UAV 当前状态、未来 deck 6DoF prediction、prediction uncertainty、UAV/control capability 和 terminal contact constraints，判断未来哪些 touchdown time / time interval 可达且安全，并给出可审计的 WAIT / COMMIT / RECOVER / ABORT 决策。

本文只冻结数学问题、输入输出、时间与 uncertainty semantics，不实现在线优化，不授权 dynamic descent/contact。

### 1.1 Assumptions

- future deck motion在有限 trusted horizon 内可由 production-causal predictor输出 mean；不能访问 simulator future state。
- uncertainty 必须从与 final controller evaluation 分离的数据校准；未校准 channel 视为 unknown，而不是零 uncertainty。
- UAV/control reachability只允许使用 Phase C 资格化模型与 control set；Phase A 的空 control set意味着问题可定义但不能 production COMMIT。
- touchdown candidate必须满足整段 approach path与 terminal contact constraints，不采用只检查终点的“瞬移可达”假设。
- orientation采用 SO(3) 语义；不能逐 quaternion component做 safety bound。
- 所有 safety decision均 fail closed：invalid/stale/OOD/超 trusted horizon不能解释为 safe。

## 2. 当前实现与 proposed 问题的区别

现有 `PredictiveLandingWindow`：

- 先要求 Reactive Window 完成 `1.00 s` current-state dwell；
- 只在 frozen `0.70 s` future normal/tilt horizon 内做 veto；
- 不预测 UAV future reachable set；
- 不选择 touchdown time；
- 不检查 contact-point relative pose/twist；
- 不把 uncertainty 作为 calibrated set/probability。

proposed Dynamic Landing Window 必须回答：

```text
WHEN can touchdown happen?
CAN the UAV reach that terminal contact state?
IS the whole approach/contact constraint-safe under prediction uncertainty?
WHAT invalidates/ends the opportunity?
```

因此它是 feasibility/time-selection problem，不是 current threshold + future veto 的别名。

## 3. 时间语义

定义：

```text
t_obs   = last accepted observation/sample time
t0      = prediction origin time
t_eval  = window evaluation/control time
tau     = future time relative to t0
t_touch = t0 + tau_touch
```

必须记录：

```text
observation_age = t_eval - t_obs
prediction_age  = t_eval - t0
```

禁止把 `prediction publish time`、`image sample time` 与 control-loop `now` 混成同一 timestamp。

所有 future trajectory channel 必须明确相对于同一个 `t0`；若不同 channel 有不同 origin，必须先做时间对齐或整组 invalid。

## 4. 输入接口

### 4.1 UAV current state

至少：

```text
p_B^N(t_eval or aligned state time)
v_B^N
R_N^B / q_NB
omega_B^B
state timestamp/freshness/validity
```

contact formulation使用 `CONTACT_POINT_TERMINAL_DYNAMICS.md`。

### 4.2 Deck prediction mean

对 `tau in [0,H]`：

```text
mu_D(tau) = {
  p_D^N(tau),
  v_D^N(tau),
  R_N^D(tau),
  omega_D^N(tau)
}
```

若 predictor 还提供 acceleration/angular acceleration，可作为 model input，但 Phase A 不要求它们必须直接进入 safety decision。

### 4.3 Prediction uncertainty

对每个 future horizon/channel，必须提供显式 uncertainty object：

```text
U_D(tau) = {
  E_p(tau),
  E_R(tau),
  E_v(tau),
  E_omega(tau),
  coverage semantics,
  calibration provenance,
  validity,
  trusted horizon
}
```

不要求所有 channel 共用一个 horizon。

### 4.4 UAV/control capability

输入不是单一 `max_accel`，而是与 chosen terminal interface匹配的：

```text
f_B(x,u)                  nonlinear/qualified prediction model
U_terminal^qual           qualified input set
X_flight^qual             qualified state set
latency / command rate
fallback / recovery set
```

Phase A 时 `U_terminal^qual` 仍为空，因此只定义问题，不允许 production COMMIT。

### 4.5 Terminal safety set

由 `TERMINAL_TOUCHDOWN_SAFETY_ENVELOPE.md` 给出：

```text
X_terminal^safe
X_approach^safe
contact footprint/nonpenetration constraints
relative pose/twist constraints
actuator/control constraints
```

任何 `NOT_AUTHORIZED` quantity 使 dynamic contact feasibility 为 false。

## 5. Prediction mean 与 uncertainty 必须分开

严禁接口只输出：

```text
predicted pose + covariance
```

然后 downstream 默认 covariance 已 calibrated。

本文冻结四层语义：

```text
1. prediction mean
2. uncertainty representation
3. trusted horizon / validity
4. tail-event / OOD / stale behavior
```

这四者必须在 message/API/result 中独立存在。

## 6. 当前 covariance 的边界

现有 DeckMotionEstimator covariance 已被冻结为：

```text
translation covariance = DIAGNOSTIC_ONLY
rotation covariance    = ANGULAR_MOTION_TAIL_ALARM_ONLY
shared calibrated confidence law = NOT_SUPPORTED
```

因此 proposed Dynamic Landing Window 不得写：

```text
"95% confidence interval = mean ± 1.96 sqrt(covariance)"
```

除非 Phase B 先证明 calibration/coverage。

同理，existing horizon analysis：

```text
horizontal position = 0.55 s
vertical position   = 0.90 s
normal / tilt       = 0.70 s
horizontal velocity = NOT_FROZEN
vertical velocity   = 0.25 s
angular velocity    = 0.20 s
```

属于 legacy prediction-quality evidence，不自动构成 proposed uncertainty set。

## 7. Phase B 允许的 uncertainty representation

Phase A 不强制只选一种，但冻结必须满足统一接口。允许：

### 7.1 Empirical residual set

例如 horizon/channel-specific bound：

```text
E_p(tau) = {delta_p: ||W_p(tau) delta_p|| <= 1}
E_v(tau) = ...
```

bound 必须来自独立 calibration residual。

### 7.2 Split-conformal / quantile set

对预注册 score `s`：

```text
q_alpha(tau) = calibrated quantile
E(tau) = {delta: s(delta) <= q_alpha(tau)}
```

必须报告有限样本 calibration size 和 empirical held-out coverage。

### 7.3 Calibrated stochastic distribution

若保留 Gaussian/covariance 表达，必须先通过 calibration test，且 downstream chance constraint要使用实际验证的 coverage，不得只依赖 estimator 内部 covariance 数值。

## 8. Orientation uncertainty

旋转 uncertainty 不能逐 quaternion component 相减。

定义 mean orientation `R_bar_N^D(tau)`，真实 orientation：

```text
R_N^D(tau)
= R_bar_N^D(tau) Exp(delta_theta(tau)^)
```

其中：

```text
delta_theta in E_R(tau) subset R^3
```

orientation error score至少支持：

```text
geodesic angle = ||Log(R_bar^T R_true)||
normal error   = acos(n_bar^T n_true)
```

Landing Window 若约束 deck normal，可以校准 normal error；Terminal NMPC 若需要完整 attitude/yaw，则必须校准 full SO(3) error，不能把 normal-only uncertainty 外推成 yaw uncertainty。

## 9. Contact-point uncertainty propagation

对于 nominal deck touchdown reference：

```text
p_CD = p_D + R_N^D r_Dc^D
v_CD = v_D + omega_D × (R_N^D r_Dc^D)
```

所以 contact-point uncertainty 同时受：

```text
position error
orientation error × lever arm
linear velocity error
angular velocity error × lever arm
```

影响。

Phase B 必须二选一：

1. 直接在 contact-point quantity 上校准 residual；或
2. 使用 center pose/twist uncertainty 做有证明的保守 propagation。

禁止只给 deck-center position bound 就声称 contact velocity 已有同等 confidence。

## 10. Trusted horizon

每个 channel `q` 独立定义：

```text
H_q^trusted
```

候选 touchdown `tau_touch` 只有在其所需的所有安全 channel 满足：

```text
tau_touch <= min_q H_q^trusted
```

且 approach path需要的整个时间段都有 coverage，才可继续 feasibility evaluation。

超出 trusted horizon：

```text
UNKNOWN != SAFE
```

结果必须 fail closed，而不是把 mean 外推为安全。

## 11. Stale / invalid / tail semantics

### 11.1 INVALID

例如：

```text
nonfinite state
invalid quaternion
time regression
prediction origin mismatch
required channel missing
estimator invalid
```

Dynamic Window：不产生 candidate interval。

### 11.2 STALE

当：

```text
prediction_age > calibrated/qualified max age
```

不能通过把 horizon缩短后默认安全，除非该 age-conditioned policy 已单独资格化。

### 11.3 TAIL / OOD

online tail alarm表示“当前 observation/prediction 不属于已校准信任域”时：

```text
TAIL_OR_OOD => no COMMIT
```

若 tail event只能离线识别，则只能用于 held-out miscoverage accounting，不能伪装成 online detector。

## 12. Touchdown feasibility

对一个候选 `tau_c > 0`，定义：

```text
F(tau_c) = true
```

当且仅当存在一条 admissible UAV control trajectory：

```text
u(.) in U_terminal^qual
```

使得从当前 UAV state 出发，在 `[0,tau_c]` 满足：

```text
x_dot = f_B(x,u)
X_approach constraints
input constraints
footprint constraints
non-penetration for tau < tau_c
freshness/trusted-horizon constraints
```

并在 `tau_c` 满足：

```text
contact-point terminal relative position safe
contact-point normal/tangential relative velocity safe
relative attitude safe
relative angular rate safe
deck tilt/angular-motion safe
all uncertainty-aware safety constraints safe
```

## 13. Robust / calibrated feasibility semantics

Phase A 推荐先按 set-based robust semantics定义核心问题：

```text
exists u(.)
such that
for all deck trajectory errors delta(.) in U_D(.),
all path and terminal constraints are satisfied
```

记：

```text
F_robust(tau_c)=true
```

如果 Phase B 证明 set-based bound过于保守，并采用 calibrated chance semantics，则必须显式写成：

```text
P(constraints satisfied at/through tau_c) >= 1-alpha
```

并在论文中报告 `alpha`、calibration 和 held-out violation。不能在实现内部静默从 robust 改成 chance constraint。

## 14. Feasible touchdown time set

定义：

```text
T_feasible = {tau in [tau_min, tau_max] : F(tau)=true}
```

其中：

```text
tau_min >= command/solver/commit latency lower bound
tau_max <= required-channel trusted horizons
```

从 `T_feasible` 提取 maximal connected intervals：

```text
I_k = [tau_k,start, tau_k,end]
```

这些 `I_k` 才是真正 Dynamic Landing Window。

它不是一个单独 bool。

## 15. Interval selection

若存在多个 interval，selected touchdown time：

```text
tau_touch* = argmin J_window(tau)
```

`J_window` 可以使用：

```text
terminal tracking effort
uncertainty margin
control authority margin
interval-center preference
recovery margin
waiting cost
```

但 Phase A 不冻结具体权重。

权重必须在 development/calibration split 上冻结，不能看 final seed 后调。

## 16. Feasibility margin

每个 candidate至少输出 standardized margin vector：

```text
m = [
  footprint_margin,
  nonpenetration_margin,
  horizontal_contact_margin,
  tangential_speed_margin,
  normal_speed_margin,
  attitude_margin,
  angular_rate_margin,
  deck_tilt_margin,
  control_margin,
  trusted_horizon_margin
]
```

scalar score可以后续定义为 normalized minimum：

```text
m_min = min_j normalized(m_j)
```

但必须保留原始各分量，禁止只记录一个不可解释 confidence number。

## 17. Decision output

最低输出：

```text
decision: WAIT | COMMIT | RECOVER | ABORT
selected_touchdown_time_s
selected_interval_start_s
selected_interval_end_s
feasible_interval_count
first_limiting_constraint
margin vector
prediction age
required trusted horizon
uncertainty representation ID
calibration dataset/hash/version
coverage semantics
solver/feasibility status
failure/reject reason bitmask
```

如果没有 feasible interval，touchdown time必须为 invalid/none，不能填 `0` 伪装成“现在触地”。

## 18. State-machine semantics

### WAIT

使用场景：

```text
prediction valid but no qualified feasible interval
candidate interval太短
candidate too close for commit latency
terminal control capability not authorized
```

行为：继续 safe-altitude/approach fallback，不下降进入 contact。

### COMMIT

只在：

```text
non-empty qualified feasible interval
selected tau has positive feasibility margin
all required uncertainty channels calibrated/trusted
Terminal NMPC/control interface qualified
recovery path initialized
```

时允许。

Phase A 状态下 `U_terminal^qual=EMPTY`，所以 production `COMMIT` 永远不授权。

### RECOVER

已 commit 后，如果：

```text
selected interval disappears
margin crosses recovery threshold
prediction becomes invalid/stale
NMPC solver/controller unhealthy
```

且 recovery set仍可达，则离开 touchdown trajectory，回到安全高度/状态。

### ABORT

出现：

```text
hard constraint violation
recovery command/source unavailable
persistent critical state invalid
unsafe contact/penetration
PX4 mode/failsafe conflict
```

进入现有 abort/fallback 逻辑。

## 19. Landing-window hysteresis

Future interval不是每周期随机跳变的 event。

后续实现必须有：

```text
minimum interval duration
minimum commit lead time
commit/recover hysteresis
selected interval continuity / re-selection rule
```

具体数值不能在 Phase A 凭感觉设置，应由：

```text
control/solver latency
prediction calibration
closed-loop qualification
```

共同决定。

## 20. Ground Truth contract

online feasibility solver/function签名中禁止出现：

```text
ground_truth_pose
ground_truth_velocity
simulation phase
true-safe label
future simulator state
```

Ground Truth 仅用于：

```text
prediction calibration
held-out coverage test
false-safe/false-commit evaluation
contact/penetration scoring
post-run error analysis
```

Offline evaluator改变 Ground Truth 不得改变同一 recorded online input 下的 Dynamic Window decision。

## 21. Phase B calibration quantities

必须至少校准：

1. deck center/contact-reference position residual by horizon；
2. deck normal + full orientation residual by horizon；
3. deck linear velocity residual by horizon；
4. deck angular velocity residual by horizon；
5. contact-point normal/tangential velocity propagation error；
6. prediction age/freshness对 coverage 的影响；
7. scenario-conditioned tail behavior是否需要 OOD flag；
8. coverage 在 `static/rollpitch/combined/rigid` 与 realistic marine proxy 上的跨场景稳定性。

不能只报告 average RMSE；至少报告：

```text
coverage
P50/P90/P95/P99 or conformal quantile
worst episode/scenario
sample count
horizon-wise curve
tail failures
```

## 22. Phase B acceptance gate

Phase B 才允许把 uncertainty channel从 `NOT_CALIBRATED` 提升为 `CALIBRATED`。

最低门：

```text
calibration and held-out datasets disjoint
all dataset hashes/provenance fixed before scoring
coverage target pre-registered
held-out empirical coverage >= registered requirement
no Ground Truth enters candidate generation
trusted horizon chosen before controller comparison
failure/tail samples retained, not dropped
```

如果某必需 channel未通过：

```text
Dynamic Window COMMIT remains disabled
```

## 23. Future implementation landing points

建议后续拆成 ROS-free：

```text
prediction_uncertainty.hpp/.cpp
dynamic_landing_window.hpp/.cpp
terminal_feasibility_problem.hpp/.cpp
```

ROS node只适配生产数据，不把 simulator/evaluator code链接进 core。

## 24. Future deterministic tests

实现后至少：

```text
single feasible touchdown instant -> one interval
contiguous feasible samples -> maximal interval extraction
multiple intervals -> deterministic selection
unsafe mean despite narrow uncertainty -> reject
safe mean but uncertainty intersects unsafe -> reject
trusted horizon shorter than touchdown -> reject
stale/invalid prediction -> reject
orientation uncertainty only -> correct attitude/tilt constraint handling
lever-arm velocity makes center-safe/foot-unsafe -> reject
empty U_terminal^qual -> no COMMIT
same online inputs, changed Ground Truth -> identical decision
```

interval extraction/time arithmetic误差目标：

```text
<= one prediction sample period for sampled feasibility grid
```

若后续使用 continuous-time optimization，则时间误差门改由 solver tolerance预注册。

## 25. Phase A 冻结结论

Dynamic Landing Window 被正式定义为：

```text
uncertainty-aware
+ control-reachable
+ contact-point constrained
+ future touchdown time/interval selection
```

而不是 existing Predictive tilt veto 的继续打补丁。

当前 covariance 不能被称为 calibrated uncertainty；Phase B 的首要任务是为 position/orientation/linear/angular/contact-point quantities 提供独立 calibration 与 trusted-horizon evidence。在此之前 proposed Dynamic Window 只能离线/理论存在，production COMMIT 必须保持关闭。
