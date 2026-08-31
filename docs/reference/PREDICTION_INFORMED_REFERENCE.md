# Prediction-informed Landing Reference / Feedforward 理论与构建说明

## 1. 目的

Predictive Landing Window 的 2026-08-31 Marine 4×3 production-shadow 已证明 future-normal veto 可以在不引入 false-safe 的前提下工作，但同时暴露了下一主瓶颈：`combined` 与 `rigid_body_motion` 共 6/6 轮中，Reactive Landing Window 自身没有形成开窗。离线 reject-reason 统计显示主要拒绝来自 current horizontal error 与 horizontal relative speed，而 visual/estimate/prediction/time validity 正常。

因此本阶段不继续调 Landing Window 阈值，而解决：

> 如何把已经验证过的 6-DoF future deck trajectory 转换为可被现有 PX4 Offboard / rule-based / relative-MPC 链路消费的 time-varying landing reference，并降低动态甲板水平相对误差和相对速度。

第一版仍只做 Marine safe-altitude shadow/A-B；不开放 dynamic descent/contact。

## 2. 与现有 `PREDICTED_POSITION_VELOCITY_FF` 的严格区别

当前 production baseline `B0=PREDICTED_POSITION_VELOCITY_FF` 使用两条旧链路：

```text
TargetStateEstimator
→ MotionPredictor
→ predicted_position_xy
```

其中 `MotionPredictor` 使用 target estimate 的常速度模型：

```text
h_old = min(observation_receipt_age + additional_prediction_horizon, max_horizon)
p_old(t+h_old) = p_hat(t_sample) + v_hat(t_sample) h_old
```

默认：

```text
additional_prediction_horizon = 0.10 s
max_prediction_horizon        = 0.50 s
```

速度前馈为：

```text
v_ff = k_ff v_hat_D + k_rel (v_hat_D - v_U)
```

并经过速度幅值和前馈加速度限幅。PX4 内部位置环负责位置误差反馈。

本阶段 proposed reference 不能把这条旧 CV prediction 改名作为新方法。它必须使用独立的 6-DoF `DeckMotionEstimator::predict()` future trajectory，该轨迹已经完成 strict replay provenance 和 quantity-specific horizon 评测，并且包含 future deck position / velocity / orientation / acceleration。

## 3. 坐标、时间与轨迹语义

### 3.1 坐标

- PX4 local frame：`local_ned`，单位 m。
- `DeckMotionEstimator` current translation state：`uav_centered_ned` 中的 `deck-uav` 相对位置。
- prediction trajectory frame：`uav_origin_ned`。
- `uav_origin_ned` 在每次 prediction publish 时冻结为该时刻无人机 local-NED 原点位置。
- deck orientation：`deck_landing_up -> local_ned`。

### 3.2 时间

设当前控制/发布时刻为 `t`，prediction point 的 `relative_time_s=τ`。

prediction point 给出的 `r_D/U0^pred(τ)` 表示 future deck center 相对当前冻结 UAV origin 的 NED 向量。因此 future deck center 的 absolute local-NED position 为：

```text
p_D^pred(t+τ) = p_U(t) + r_D/U0^pred(τ)
```

这里 `p_U(t)` 只能来自 PX4 当前 local position；不能使用 Ground Truth。

Ground Truth 仅允许在离线诊断/评分脚本中使用。

## 4. Landing reference 定义

设 landing point 相对 deck center 的固定 deck-frame offset 为 `r_DL`。一般形式：

```text
p_L^pred(t+τ)
= p_U(t)
+ r_D/U0^pred(τ)
+ R_D^NED(t+τ) r_DL
```

第一版保持现有 deck-center landing 语义：

```text
r_DL = [0, 0, 0]^T
```

因此：

```text
p_ref,xy(t; τ_ref)
= [p_U(t) + r_D/U0^pred(τ_ref)]_xy
```

每个控制周期重新从最新 prediction trajectory 计算，因此即使 `τ_ref` 固定，它也是 receding-horizon time-varying reference，而不是固定世界点。

第一阶段只改变/计算 horizontal reference。vertical descent/reference、Landing Window、touchdown detector、terminal stabilization 全部保持现有路径。

## 5. Reference lookahead 的选择规则

不得根据新 proposed SITL 的结果事后挑一个最好看的 `τ_ref`。先使用当前 2026-08-31 baseline 4×3 Bags 做一次只读 tracking-lag diagnosis。

固定开发诊断集合：

```text
combined seed 1/2/3
rigid_body_motion seed 1/2/3
```

只在已经进入视觉跟踪后的有效区间评分。对每个 episode，用 offline deck Ground Truth 与 PX4 local position 计算：

```text
e_p(t) = p_D,xy^GT(t) - p_U,xy(t)
e_v(t) = v_D,xy^GT(t) - v_U,xy(t)
```

并搜索固定 lag grid：

```text
0.00, 0.05, 0.10, ..., 0.50 s
```

定义 `lag_xy` 为使下式最小的 lag：

```text
RMSE_lag(ell)
= RMS( p_U,xy(t) - p_D,xy^GT(t-ell) )
```

它只用于估计 baseline closed-loop phase lag，不进入在线控制。

全局 candidate `τ_ref` 规则预注册为：

1. 取 6 个 dynamic episode `lag_xy` 的中位数；
2. 四舍五入到 `0.05 s` grid；
3. clamp 到 `[0.10, 0.50] s`；
4. 不允许超过 frozen horizontal-position trusted horizon `0.55 s`；
5. 若 6 个 episode lag 的 P95-P5 spread `>0.25 s`，则不直接固定单一 horizon，先报告 `SINGLE_LOOKAHEAD_NOT_SUPPORTED`，不得靠逐场景 horizon 调参。

static 不参与 horizon 选择，只作为 regression validation。

## 6. 第一版 shadow Reference Adapter

输入：

```text
current UAV local-NED position
DeckMotionPrediction
selected τ_ref
horizontal trusted horizon = 0.55 s
maximum prediction age / freshness gate
```

输出：

```text
reference_valid
reference_xy_ned
selected_relative_time_s
prediction_age_s
fallback_reason
```

行为：

1. prediction missing/nonfinite → invalid；
2. prediction age 非有限或过期 → invalid；
3. trajectory 不从 `τ=0` 开始、时间不单调、coverage 不足 → invalid；
4. 找到最接近 `τ_ref` 的 production sampled point；第一版不额外插值，避免引入另一套数学；
5. `selected τ` 不得超过 frozen horizontal-position trusted horizon `0.55 s`；该 horizon 按既有 evidence 定义为相对 production publish time，prediction age 由独立 freshness gate 约束，不与 `τ` 重复相加；
6. 合成 absolute `reference_xy_ned`；
7. 任一输出非有限 → invalid；
8. invalid 时 production setpoint 完全不变，继续使用 B0。

第一版 Adapter 必须是不依赖 ROS/PX4 的纯 C++ 类。

## 7. Shadow A/B 定义

### B0：当前 production baseline

```text
TargetStateEstimator
+ old MotionPredictor (CV, additional 0.10 s)
+ current deck-velocity feedforward
+ current relative-speed damping
```

B0 继续实际驱动 PX4 setpoint。

### B1-shadow：6-DoF prediction-informed reference

```text
DeckMotionEstimator future trajectory
+ frozen τ_ref
+ deck-center landing offset
→ candidate_reference_xy
```

B1 第一轮只发布 shadow topic，不修改 B0 setpoint。由于 frozen horizon analysis 没有为 future horizontal velocity 建立可用 trusted horizon，第一版**不使用 future velocity/acceleration 做新前馈**；后续 production B1 若获准接入，继续保留 B0 已验证的 current estimated deck-velocity feedforward 与 relative-speed damping，只替换水平 position reference。这样能把“future position 有证据”与“future twist 无证据”严格分开。

至少记录：

```text
candidate reference xy
B0 actual target xy
candidate - B0 target delta
prediction age
selected horizon
candidate valid/fallback reason
current horizontal error
current relative horizontal speed
```

第一版 ROS shadow 接口固定为：

```text
/landing/prediction_informed_reference/candidate_pose
/landing/prediction_informed_reference/status
/landing/prediction_informed_reference/decision
```

`decision` 为同周期 `Float64MultiArray`，schema：

```text
[0] decision sequence
[1] evaluation ROS time [s]
[2] candidate valid {0,1}
[3] reject-reason bitmask
[4] prediction age [s], -1 if unavailable
[5] selected relative lookahead [s]
[6] candidate reference north [m], 0 if invalid
[7] candidate reference east [m], 0 if invalid
[8] B0 target valid {0,1}
[9] B0 target north [m], 0 if invalid
[10] B0 target east [m], 0 if invalid
[11] candidate-B0 horizontal delta [m], 0 if either invalid
[12] current state is WAIT_LANDING_WINDOW {0,1}
[13] selected future deck relative north [m], 0 if invalid
[14] selected future deck relative east [m], 0 if invalid
[15] PX4 UAV origin north used to build candidate [m], 0 if invalid
[16] PX4 UAV origin east used to build candidate [m], 0 if invalid
[17] reserved schema version = 1
```

Primary offline prediction gate 使用 relative geometry：把 `[13:15]` 与 `p_deck^GT(t+τ)-p_uav^GT(t)` 比较。绝对 local-NED candidate 与 Gazebo deck GT 的差异只作为 diagnostic，因为 PX4 local origin 与 Gazebo UAV GT 存在 common-mode estimator/frame offset；不得把该 offset 重复算进 6-DoF future trajectory error。

该 decision 在 B0 `TrajectorySetpoint` 已发布、6-DoF prediction shadow 更新之后发布，只做 evidence/provenance；不能在同一周期或下一周期反向写入 production target。

## 8. Offline / shadow 评价

Ground Truth 只在离线评分中计算：

```text
current horizontal tracking RMSE / P95
current relative horizontal speed RMSE / P95
fraction(error <= 0.15 m)
fraction(relative speed <= 0.15 m/s)
current Reactive readiness fraction
reference lead distance
candidate future-point prediction error
```

注意：仅根据 shadow reference 与 GT 的几何误差不能证明闭环控制改善。shadow 阶段的目的只是在 production 接线前验证：

- candidate reference 的坐标/时间/provenance 正确；
- candidate 在 dynamic phase 中确实形成合理的 ahead-of-deck reference；
- static 下 candidate≈current deck center，不产生漂移；
- invalid/stale 情况能确定性 fallback。

真正的 tracking improvement 必须在随后新的 production B1 SITL 中测量。

## 9. Production 接入许可门

只有 shadow Adapter 同时满足：

```text
unit tests PASS
no Ground Truth dependency
all outputs finite or fail closed
static reference regression negligible
6 dynamic episodes candidate valid coverage >= 95%
selected horizon obeys frozen horizontal trusted horizon
same-cycle provenance / timestamp semantics documented
```

才允许增加新的显式 tracking mode，例如：

```text
PREDICTION_INFORMED_REFERENCE_FF
```

不得静默改变现有 `PREDICTED_POSITION_VELOCITY_FF` 的数学，B0 必须保持可复现。

production B1 invalid/stale 时必须回退 B0，不允许 hold 一个长期陈旧的 future point。

## 10. Production B1 验收顺序

1. pure C++ tests；
2. full workspace regression；
3. Marine `static seed1` safe-altitude smoke；
4. Marine `combined seed1` safe-altitude smoke；
5. Marine `rigid_body_motion seed1` safe-altitude smoke；
6. 若 Safety/Planar 均 PASS，再跑完整 4×3；
7. 对 B0/B1 比较 horizontal tracking error、relative speed、Reactive readiness/open-window coverage。

阶段完成门：至少在 `combined` 或 `rigid_body_motion` 中，一个预注册主要 tracking/readiness 指标明确改善，static 无明显回退，且 Safety Gate 不回退。

## 11. Baseline lag diagnosis 冻结结果

使用 2026-08-31 production-guard baseline 的 `combined/rigid_body_motion × seed 1/2/3` 六个 Bag 按第 5 节规则完成只读诊断。六轮 `WAIT_LANDING_WINDOW` 水平 tracking 结果为：

```text
horizontal error RMSE = 0.408–0.422 m
horizontal error P95  = 0.563–0.651 m
relative speed RMSE   = 0.461–0.472 m/s
relative speed P95    = 0.767–0.817 m/s
error <= 0.15 m fraction          = 5.3%–6.0%
relative speed <= 0.15 m/s fraction = 5.0%–7.2%
```

固定 `0.00:0.05:0.50 s` lag grid 的逐 episode 最优 lag：

```text
combined: 0.45 / 0.40 / 0.45 s
rigid:    0.45 / 0.45 / 0.45 s
```

聚合：

```text
median = 0.45 s
P5     = 0.4125 s
P95    = 0.45 s
P95-P5 = 0.0375 s <= 0.25 s
```

因此预注册规则通过，第一版唯一全局 candidate 冻结为：

```text
τ_ref = 0.45 s
```

它小于 horizontal-position frozen trusted horizon `0.55 s`。不得按 scenario/seed 改写该值。该诊断使用 rosbag receipt-time 在 `0.05 s` lag grid 上估计闭环相位，只用于离线开发选择，不进入在线 controller。可复现脚本为 `scripts/analyze_prediction_informed_reference_lag.py`。

## 12. Shadow 4×3 冻结结果

正式 Marine `static/rollpitch/combined/rigid_body_motion × seeds 1/2/3` shadow 已完成，结果见 [`../results/PREDICTION_INFORMED_REFERENCE_SHADOW_MARINE_4X3_20260831.md`](../results/PREDICTION_INFORMED_REFERENCE_SHADOW_MARINE_4X3_20260831.md)。

冻结结论：

```text
Safety Gate = 12/12 PASS
B1 evaluator = 12/12 PASS
WAIT candidate valid coverage = 100% (all episodes)
sequence gap / invalid time duplicate = 0 / 0
matrix worst B1 relative-future P95 = 0.0966 m < 0.15 m
```

Planar Board episode gate 为 `9/12`；三个例外均只缺 1 个无 header 的 `pose_source` diagnostic pairing，其他 Planar accuracy/coverage/source-route/normal-flip/Safety gate 全部通过，不构成 B1 算法失败。

combined/rigid 的 B0 同一 `0.45 s` future relative target P95 约 `0.36–0.37 m`，B1 为 `0.082–0.097 m`。static B0 本身更优，因此 production B1 必须继续把 static no-regression 作为硬门。

Shadow Adapter 已满足第 9 节 production 接入许可门，允许新增显式 `PREDICTION_INFORMED_REFERENCE_FF` safe-altitude tracking mode；这不授权 dynamic descent/contact。

### 12.1 闭环 lookahead 二次选择规则（2026-08-31）

`τ_ref=0.45 s` 是从旧 B0 的闭环 phase lag 冻结得到的第一版 production lookahead。完成 `PREDICTION_INFORMED_REFERENCE_MPC + velocity_ff_gain=0.25` 的 truth-gated Marine dynamic 6-seed safe-altitude formal 后，使用完全相同的 `scripts/analyze_prediction_informed_reference_lag.py` 重新诊断 residual lag：

```text
combined: 0.10 / 0.10 / 0.10 s
rigid:    0.10 / 0.15 / 0.10 s
median = 0.10 s
P95    = 0.1375 s
```

正 lag 的定义是 `UAV(t)` 更接近 `deck(t-lag)`，因此它表示闭环仍落后甲板，而不是 lookahead 过大。`0.45 s` 已把旧 B0 约 `0.40–0.45 s` 的 lag 压到 `0.10–0.15 s`，但未完全消除。由此只允许一个新的全局单变量候选：

```text
τ_ref_candidate = 0.55 s
```

理由是 `0.45 + residual≈0.10 = 0.55 s`，且 `0.55 s` 恰好等于已经冻结的 horizontal-position trusted horizon 上限；**禁止测试任何 >0.55 s 的 lookahead**，也禁止按 scenario/seed 分别选择值。

该候选的预注册闭环门为：

1. Marine `combined_s1`、`rigid_body_motion_s1` safe-altitude；dynamic descent/contact 仍关闭；
2. Safety、Planar、MPC solved/fallback/deadline 均不得回退；
3. `evaluate_dynamic_landing_window_truth_gate.py` 必须 0 false-open；online open 若出现，必须由 GT 前 1 s 真值历史授权；
4. 两场景 horizontal RMSE 不得比 `τ_ref=0.45 s` 回退 >10%；
5. 两场景 GT relative-speed RMSE/P95 至少一个主要指标同时改善，且 online/GT readiness 最长连续时长必须至少一个场景增长；
6. 若 seed1 通过，才允许跑 held-out seeds 2/3；否则保持 `τ_ref=0.45 s`，不继续 lookahead 调参。

### 12.2 `τ_ref=0.55 s` 闭环否证

按上述规则完成 Marine `combined_s1` 与 `rigid_body_motion_s1` 两轮 safe-altitude A/B。两轮均通过 Safety、Planar、MPC solver 和 dynamic GT false-open gate，但控制性能整体回退：

```text
combined horizontal RMSE: 0.158 -> 0.177 m
combined relative-speed RMSE: 0.264 -> 0.327 m/s
combined relative-speed P95: 0.439 -> 0.527 m/s
combined online max readiness: 0.552 -> 0.148 s

rigid horizontal RMSE: 0.156 -> 0.178 m
rigid relative-speed RMSE: 0.278 -> 0.328 m/s
rigid relative-speed P95: 0.482 -> 0.545 m/s
rigid online max readiness: 0.152 -> 0.100 s
```

两轮 residual best lag 仍为 `0.10 s`，说明 residual lag 不能通过简单增加 lookahead 消除。候选没有通过第 4/5 项预注册门，因此不扩 held-out seeds，冻结结论：

```text
LOOKAHEAD_0P55_NOT_SUPPORTED
production τ_ref remains 0.45 s
```

保留 `--prediction-reference-lookahead` 仅用于可复现实验覆盖，runner 与 launcher 默认均保持 `0.45 s`，并继续硬限制 `<=0.55 s`。

## 13. 安全边界

本阶段禁止：

- Ground Truth 进入 Adapter/controller；
- 修改 Landing Window 0.15/0.25 m、0.15/0.25 m/s 或 5°/8° 阈值来制造开窗；
- 修改 Predictive Landing Window guard 来补 tracking failure；
- dynamic `rollpitch/combined/rigid_body_motion` descent/contact；
- `NAV_LAND`、自动 Disarm；
- 默认实现 NMPC；
- 引入 RL；
- 通过逐 scenario/seed 调 `τ_ref` 提升结果。
