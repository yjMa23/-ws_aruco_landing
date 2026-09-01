# DeckMotionEstimator KF Acceleration Temporal Error Structure Diagnosis Plan

## 1. 目的

已冻结：

```text
QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR
KF_CAUSAL_ACCELERATION_FORECAST_NOT_SUPPORTED
```

K0 current acceleration 明显优于 F0，但固定 0.20 s K0 anchored-jerk forecast 在两个 design episode 都使 forecast RMSE 约恶化到 `1.10×`，且 shared coverage 仅 `13.39%/9.65%`。因此下一步不再直接构造第二个 forecast，而是先回答：

```text
K0 acceleration 的主要误差，是 causal filter lag、幅值衰减、方向错误，
还是无法由稳定低阶时间结构解释？
```

本阶段只做 read-only offline diagnosis，不改 estimator/controller。

## 2. 数据边界

只读取同一两个 frozen clean-design control episode：

```text
combined_s1_control
rigid_body_motion_s1_control
```

复用 exact `ACCEL_SOURCE` replay K0 timeline 与 offline physical Ground Truth。禁止新 SITL、seed2/3、生产参数修改和结果后新增候选。

## 3. 预注册诊断 A：固定 lag profile

对 K0 current acceleration 与 GT acceleration 比较固定 lag 集：

```text
L = {0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30} s
```

定义：

```text
E_lag(L) = || a_K0(t) - a_GT(t-L) ||
```

这只用于解释 K0 当前状态更像多久以前的真实 acceleration，不用于 runtime。

报告每个 L 的 pooled RMSE/P95、best lag、best/zero-lag RMSE ratio。

## 4. 预注册诊断 B：幅值与方向

在 zero-lag 与 best-lag 两种对齐下分别报告：

```text
source norm / truth norm ratio
vector direction cosine
per-axis signed bias
per-axis scalar least-squares gain (diagnostic only)
after-gain residual RMSE
```

gain 只用于判断 amplitude attenuation，不得进入 production。

## 5. 冻结分类

### `KF_ACCELERATION_TEMPORAL_LAG_DOMINANT`

两个 episode 同时满足：

```text
best lag >= 0.05 s
best lag difference <= 0.05 s
best-lag RMSE <= 0.75 * zero-lag RMSE in both episodes
best-lag median direction cosine >= 0.80 in both episodes
```

含义：主要问题是稳定 causal lag。下一阶段允许设计显式 lag-aware acceleration observer/compensator，但仍需 held-out qualification。

### `KF_ACCELERATION_AMPLITUDE_ATTENUATION_DOMINANT`

若不满足 lag-dominant，但两个 episode 在 zero/best-lag 中有一致结果：

```text
after-gain RMSE <= 0.75 * before-gain RMSE
且 median direction cosine >=0.80
```

则说明主要是幅值响应问题；下一阶段研究 estimator process/measurement architecture，不直接做 jerk extrapolation。

### `KF_ACCELERATION_LOW_ORDER_TEMPORAL_STRUCTURE_NOT_SUPPORTED`

若 lag/gain 两类解释均未在两场景一致通过，则冻结该结论；下一步进入 acceleration-state observer redesign，优先比较固定结构模型而不是继续历史外推。

### `KF_ACCELERATION_TEMPORAL_STRUCTURE_MIXED`

若两个场景分类方向不一致，冻结 mixed，不调阈值统一结果。

### `KF_ACCELERATION_TEMPORAL_STRUCTURE_PROVENANCE_FAILURE`

若 `622/622` strict replay、`127/114` cohort 或 K0 zero-lag baseline 无法复现，停止并先修复诊断链。

## 6. Correctness gates

必须继续复现：

```text
full-future cohort = 127 / 114
K0 zero-lag RMSE   = 0.3971665641 / 0.3723672141 m/s²
strict replay      = 622/622 exact per episode
```

所有 lag pairing 只能使用 offline GT；K0 timeline 本身不得读取未来 sample。分类与 lag-grid 必须有 regression tests。

## 7. 禁止事项

- 不改 Kalman process/measurement noise；
- 不改 `kinematic_fit_window_s`；
- 不增加 runtime topic/YAML；
- 不把 diagnostic lag/gain 接 controller；
- 不搜索连续 lag、gain、filter/window；
- 不运行 seed2/3 或新 SITL；
- 不改 Landing Window/readiness/control limits；
- 不启用下降/contact。
