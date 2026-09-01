# Dynamic Readiness Online Predictor 0.20 s Acceleration Qualification

## 1. 冻结结论

本阶段严格只读取两个既有 active-control seed1 design Bag，不运行新 SITL、不读取 seed2/3、不修改 production controller 或 DeckMotionEstimator。

冻结结论：

```text
ONLINE_0P20S_ACCELERATION_FORECAST_CONTROL_OVERLAP_NOT_SUPPORTED
```

原因不是 trajectory coverage/causality，而是当前 runtime trajectory 的 horizontal acceleration forecast 本身没有足够物理准确度和 shared-control-set overlap。

## 2. 数据与 causal provenance

唯一输入：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

forecast 唯一来源：

```text
/landing/deck_motion_shadow/trajectory
```

对每个 full-future INNER-feasible start，选择 control 时刻已经发布的最新 trajectory，并按 control query absolute time 取未来 `0/0.05/0.10/0.15 s` acceleration，之后 ZOH 到 1 s。

full-future cohort 精确复现：

```text
combined = 127
rigid    = 114
```

两场景均：

```text
causal forecast availability = 100%
future-published usage        = 0
nonfinite forecast            = 0
invalid trajectory message    = 0
```

trajectory 与 control 基本同周期：

```text
combined bag-age mean/max = 0.154 / 0.413 ms
rigid    bag-age mean/max = 0.116 / 0.431 ms
origin-age                 = 0
```

因此本阶段负结论不能归因于 stale/future pairing。

## 3. production trajectory acceleration semantics

在所有 qualifying start 上：

```text
varying_preview_forecast_count = 0
```

即同一 trajectory 内 `0/0.05/0.10/0.15 s` horizontal acceleration 完全相同；当前 predictor 对 acceleration 使用 constant-acceleration extrapolation，而不是 200 ms 内时变 acceleration forecast。

代码路径与此一致：`DeckMotionEstimator::make_estimate()` 在 `translation_fit_valid_` 时用 `fitted_deck_acceleration_ned_mps2_` 覆盖 KF acceleration state，`predict()` 再把 current acceleration 常值推进整个 trajectory。

当前配置：

```text
deck_motion_shadow.kinematic_fit_window_s = 0.30 s
prediction_sample_period_s                = 0.05 s
maximum_prediction_horizon_s              = 1.00 s
```

## 4. acceleration forecast error

### combined_s1_control

| offset | mean / m/s² | RMSE / m/s² | P95 / m/s² | max / m/s² |
| ---: | ---: | ---: | ---: | ---: |
| 0.00 s | 0.9133 | 0.9667 | 1.2896 | 1.4541 |
| 0.05 s | 0.9252 | 0.9795 | 1.3082 | 1.4736 |
| 0.10 s | 0.9373 | 0.9925 | 1.3277 | 1.4935 |
| 0.15 s | 0.9495 | 1.0056 | 1.3524 | 1.5143 |

pooled：

```text
mean = 0.9313 m/s²
RMSE = 0.9861 m/s²
P95  = 1.3358 m/s²
max  = 1.5143 m/s²
```

### rigid_body_motion_s1_control

| offset | mean / m/s² | RMSE / m/s² | P95 / m/s² | max / m/s² |
| ---: | ---: | ---: | ---: | ---: |
| 0.00 s | 0.9553 | 1.0101 | 1.3748 | 1.4435 |
| 0.05 s | 0.9661 | 1.0213 | 1.3930 | 1.4718 |
| 0.10 s | 0.9770 | 1.0327 | 1.4089 | 1.4998 |
| 0.15 s | 0.9882 | 1.0445 | 1.4323 | 1.5286 |

pooled：

```text
mean = 0.9717 m/s²
RMSE = 1.0272 m/s²
P95  = 1.4089 m/s²
max  = 1.5286 m/s²
```

## 5. actual-vs-online shared-control-set gate

冻结 promotion gate：每个 episode `shared/full-future >=80%`。

实际：

```text
combined = 3/127 = 2.36%
rigid    = 1/114 = 0.88%
```

远低于门限，因此冻结：

```text
ONLINE_0P20S_ACCELERATION_FORECAST_CONTROL_OVERLAP_NOT_SUPPORTED
```

## 6. 与上一阶段的关系

perfect GT 0.20 s prefix 已证明：

```text
combined = 126/127 = 99.21%
rigid    = 114/114 = 100%
SH80=SH90=0.20 s
```

而 production online trajectory 只有 `2.36%/0.88%` shared overlap。这说明 200 ms anticipation 的**时间尺度是足够的**，但当前 acceleration forecast source/structure 不能提供所需信息。

因此下一步不得：

- 增大 preview horizon；
- 直接把当前 trajectory acceleration 接入 readiness controller；
- 放宽 control/readiness limits；
- 通过 seed/rerun 寻找更好结果。

下一步必须先诊断可因果构造的 0.20 s acceleration-evolution source。

## 7. 安全边界

- Ground Truth 只用于 offline scoring/shared-set calculation；
- runtime controller 未修改；
- future horizontal acceleration 仍未获得 production authority；
- relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm 均继续禁止。

## 8. 回归

```text
causality/forecast unit tests = 6/6 PASS
git diff --check            = PASS
full workspace              = 498 tests, 0 errors, 0 failures, 0 skipped
```

