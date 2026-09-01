# DeckMotionEstimator KF Acceleration Causal Forecast Diagnosis Plan

## 1. 目的

上一阶段已冻结：

```text
QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR
```

underlying CA-KF current acceleration `K0` 在两个 design episode 的 RMSE 仅为 production quadratic-fit `F0` 的 `0.41087× / 0.36864×`，current-ZOH shared count 从 `3/1` 提升到 `10/15`。这证明 K0 值得继续诊断，但 `10/127`、`15/114` 仍远不足以直接进入 sequence controller。

本阶段只回答：

```text
基于 K0 的固定、完全因果 0.20 s acceleration-evolution forecast，
能否同时改善短期物理预测误差，并把 actual-vs-forecast shared-control overlap
提升到可进入后续 shadow sequence design 的水平？
```

不改变 production estimator/controller。

## 2. 唯一预注册候选

### KZ0：K0 constant baseline

当前 production query 时刻的 underlying CA-KF horizontal acceleration：

```text
a_K0(t)
```

在 `0/0.05/0.10/0.15 s` 全部保持常值，并在 shared-feasibility 计算中继续 ZOH 到 1.0 s。

KZ0 必须精确复现上一阶段：

```text
full-future INNER cohort = 127 / 114
current acceleration RMSE = 0.3971665641 / 0.3723672141 m/s²
shared count              = 10 / 15
```

### KJ1：K0 anchored causal-jerk forecast

只使用 query 时刻及过去 `0.20 s` 已产生的 replay K0 acceleration history。设当前时刻为 `t0`，历史点 `ti <= t0`：

```text
dt_i = ti - t0 <= 0
Δa_i = a_K0(ti) - a_K0(t0)
```

对 N/E 两轴独立计算固定 through-current-anchor least-squares jerk：

```text
j_hat = Σ(dt_i * Δa_i) / Σ(dt_i²)
```

要求：

```text
history window = 0.20 s
minimum samples = 4
minimum span = 0.15 s
```

没有 gain、clipping、adaptive window 或阈值搜索。

未来 preview 固定为：

```text
a_KJ1(t0 + τ) = a_K0(t0) + j_hat * τ
τ ∈ {0.00, 0.05, 0.10, 0.15} s
```

0.15 s 之后到 1.0 s shared-feasibility horizon 保持最后一个 preview acceleration 常值。

## 3. 数据边界

只读取同一两个 frozen clean-design control Bag：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

禁止：

- 新 SITL；
- seed2/3；
- PRIMARY/held-out 追加筛选；
- 在结果出来后修改 `0.20 s / 4 samples / 0.15 s`；
- Ground Truth 进入 replay/forecast 构造。

## 4. Scoring

在同一 full-future INNER cohort `127/114` 上报告：

```text
KZ0/KJ1 availability
future-published source usage
nonfinite count
preview acceleration vector error by 0/0.05/0.10/0.15 s
pooled mean/RMSE/P95/max
jerk norm mean/P95/max
actual-vs-KZ0 shared count
actual-vs-KJ1 shared count
```

Ground Truth 只在 forecast 已构造后用于 offline scoring 和 shared-set LP。

## 5. 冻结 promotion gate

### `KF_CAUSAL_ACCELERATION_FORECAST_SUPPORTED_FOR_SHADOW_SEQUENCE_DESIGN`

必须两场景同时满足：

```text
provenance PASS
KJ1 availability >= 95%
future-published usage = 0
nonfinite = 0
KJ1 pooled RMSE <= 0.90 * KZ0 pooled RMSE
KJ1 shared count > KZ0 shared count
KJ1 shared/full-future >= 80%
```

只有该结论允许下一阶段设计 default-off、safe-altitude-only sequence-controller shadow；仍不授权 production disturbance source 或下降。

### `KF_CAUSAL_ACCELERATION_FORECAST_NOT_SUPPORTED`

若 provenance PASS，但两个场景都未通过完整 promotion gate，则冻结 negative result。下一步转为 acceleration estimator architecture redesign，不允许在同一 Bag 上继续调 history/gain/clipping。

### `KF_CAUSAL_ACCELERATION_FORECAST_MIXED`

若一个场景通过、另一个未通过，冻结 mixed；禁止为了统一方向调阈值。

### `KF_CAUSAL_ACCELERATION_FORECAST_PROVENANCE_FAILURE`

若 KZ0 baseline、cohort、production replay 或 causal history provenance 无法精确复现，停止并先修复诊断链。

## 6. Correctness gates

- 复用 `ACCEL_SOURCE` read-only replay record，不改 C++ estimator selection；
- KJ1 `τ=0` 必须逐样本 exact equal K0；
- 每个 history point 的 production publish/query time 必须 `<=` 当前 control query time；
- KZ0 current baseline 必须复现上一阶段 RMSE 与 `10/15` shared count；
- full-future cohort exact `127/114`；
- replay strict equivalence 保持 622/622 origins、state error=0；
- parser/causality/anchored-fit/classification regression tests PASS；
- full workspace build/test PASS；
- stage 完成后同步结果/overview/operations/next plan 并提交 clean tree。

## 7. 禁止事项

- 不修改 `DeckMotionEstimator::make_estimate()`；
- 不修改 `kinematic_fit_window_s` 或 Kalman noise；
- 不新增 runtime ROS topic/parameter；
- 不把 K0/KJ1 接 production MPC/Landing Window；
- 不修改 `0.15 m / 0.15 m/s / 1.00 s` readiness gate；
- 不启用 future horizontal twist authority；
- 不启用 relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm。
