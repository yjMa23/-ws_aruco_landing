# DeckMotionEstimator KF Acceleration Causal Forecast Diagnosis

## 1. 冻结结论

本阶段严格复用两个既有 clean-design active-control episode，不运行新 SITL、不读取 seed2/3、不修改 production estimator/controller：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

冻结结论：

```text
KF_CAUSAL_ACCELERATION_FORECAST_NOT_SUPPORTED
```

underlying CA-KF current acceleration `K0` 本身明显优于 production quadratic-fit acceleration，但对 K0 使用固定 0.20 s causal history 的 through-current-anchor least-squares jerk 外推，不能改善 0.20 s forecast，也不能达到 sequence-controller shadow 所需的 shared-control-set overlap。

## 2. Provenance 与 baseline

两个 episode 的 production replay 均：

```text
trajectory origins = 622/622 exact
strict equivalence = PASS
state/sample-time error = 0
full-future INNER cohort = 127 / 114 exact
source pair failure = 0
future source usage = 0
```

KZ0 current-KF-acceleration baseline 精确复现上一阶段：

```text
combined current K0 RMSE = 0.3971665641 m/s²
rigid    current K0 RMSE = 0.3723672141 m/s²
KZ0 shared count         = 10 / 15
```

因此负结论不是 replay/source pairing 失败。

## 3. 唯一预注册候选 KJ1

KJ1 固定使用：

```text
history window  = 0.20 s
minimum samples = 4
minimum span    = 0.15 s
```

对每轴采用 through-current-anchor least-squares jerk：

```text
j_hat = Σ(dt_i * (a_i-a_0)) / Σ(dt_i²)
a(t0+τ) = a_0 + j_hat τ
τ = 0 / 0.05 / 0.10 / 0.15 s
```

之后保持 0.15 s acceleration 到 1 s shared-feasibility horizon。无 gain、clipping、adaptive window、filter 或结果后参数搜索。

两场景均：

```text
KJ1 availability = 100%
future history usage = 0
nonfinite = 0
anchor mismatch = 0
history count ≈ 5
history span ≈ 0.20 s
```

jerk norm P95：

```text
combined = 1.8274 m/s³
rigid    = 1.8615 m/s³
```

## 4. Forecast error

### combined_s1_control

KZ0 pooled 0–0.15 s acceleration-vector error：

```text
RMSE = 0.42540 m/s²
P95  = 0.67945 m/s²
```

KJ1：

```text
RMSE = 0.46753 m/s²
P95  = 0.75450 m/s²
RMSE ratio KJ1/KZ0 = 1.09904
```

### rigid_body_motion_s1_control

KZ0：

```text
RMSE = 0.39863 m/s²
P95  = 0.67937 m/s²
```

KJ1：

```text
RMSE = 0.43718 m/s²
P95  = 0.74607 m/s²
RMSE ratio KJ1/KZ0 = 1.09669
```

预注册要求是两个场景都 `<=0.90×`。实际两个场景均约 `1.10×`，因此 KJ1 明确恶化短期预测。

## 5. Shared-control-set overlap

预注册 promotion 要求：

```text
KJ1 shared count > KZ0
且 shared/full-future >=80%
```

实际：

```text
combined: KZ0 10/127 -> KJ1 17/127 = 13.39%
rigid:    KZ0 15/114 -> KJ1 11/114 =  9.65%
```

combined 虽增加 7 个 shared start，但远低于 80%；rigid 反而减少 4 个。两场景均未通过完整 promotion gate。

## 6. 解释

现有证据形成明确分层：

1. `F0 quadratic-fit acceleration` 是主要 current-source error layer；
2. `K0 CA-KF acceleration` current-state accuracy 明显更好；
3. 但简单把过去 0.20 s K0 acceleration 线性外推成 jerk，并不能恢复未来 0.20 s disturbance evolution；
4. 因而问题不能再通过同一 K0 history 上继续调 window/gain/filter/clipping解决。

下一步必须先诊断 K0 error 的时间结构（相位滞后、幅值衰减、方向误差或非平稳结构），再决定 acceleration estimator architecture redesign，而不是直接实现 sequence controller。

## 7. 安全边界

- Ground Truth 只用于 offline forecast scoring/shared-set LP；
- `DeckMotionEstimator::estimate()/predict()` 未修改；
- K0/KJ1 未接入 runtime controller；
- future horizontal twist authority 仍关闭；
- Landing Window gate 仍为 `0.15 m / 0.15 m/s / 1.00 s`；
- relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm 仍禁止。

## 8. 验证

阶段 scorer：

```text
scripts/diagnose_deck_motion_kf_acceleration_causal_forecast.py
```

分类 regression：

```text
src/aruco_precision_landing_cpp/test/test_deck_motion_kf_acceleration_causal_forecast.py
```

正式命令返回 code 2 是预期 negative-classification 行为，不代表 provenance failure。

Fresh workspace regression：

```text
502 tests, 0 errors, 0 failures, 0 skipped
git diff --check = PASS
```
