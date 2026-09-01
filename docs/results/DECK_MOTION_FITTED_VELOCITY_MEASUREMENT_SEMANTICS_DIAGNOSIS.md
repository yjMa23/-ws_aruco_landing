# DeckMotion Fitted-Velocity Measurement Semantics Diagnosis Result

## 1. 冻结结论

本阶段严格只读取两个既有 clean-design active-control Bag，不运行新 SITL、不读取 seed2/3、不修改 production estimator/controller。

冻结结论：

```text
FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED
```

同时，reported fitted-velocity covariance 在该 cohort 上表现为明显 over-conservative；但由于 source-quality gate 已失败，不允许据此直接缩放 R，也不再推进 fitted-velocity-assisted acceleration observer。

## 2. Provenance

两个 episode 均：

```text
strict replay              = 622/622 exact
full-future INNER cohort   = 127 / 114 exact
source availability        = 100% / 100%
source pair failure        = 0
future source usage        = 0
invalid variance           = 0
```

因此结果不是 replay/source pairing 伪影。

## 3. Fitted velocity current accuracy

| episode | current RMSE / m/s | P95 / m/s | best lag |
| --- | ---: | ---: | ---: |
| combined_s1_control | 0.24780 | 0.35327 | 0.15 s |
| rigid_body_motion_s1_control | 0.24053 | 0.36223 | 0.10 s |

source-quality 预注册门：

```text
current vector RMSE <= 0.10 m/s
best lag <= 0.15 s
```

best lag 两场景均满足边界，但 current RMSE 均约 0.24 m/s，超过 gate 约 2.4×。因此 fitted velocity 本身不能视为足够准确的 acceleration-observer measurement source。

## 4. Covariance calibration

### combined_s1_control

```text
reported std median       = 0.9860 m/s
2σ coverage N/E           = 100% / 100%
MSE / mean variance N/E   = 0.05559 / 0.00465
```

### rigid_body_motion_s1_control

```text
reported std median       = 0.9860 m/s
2σ coverage N/E           = 100% / 100%
MSE / mean variance N/E   = 0.04817 / 0.00830
```

预注册 over-conservative gate 为：

```text
2σ coverage >=99%
MSE / mean reported variance <=0.25
```

两场景两轴全部满足。因此 fitted covariance 的确对当前 physical velocity error 明显过度保守，这与上一阶段 VA0 极低 NIS 一致。

但 source-quality gate 已失败，所以不能把该结果解释为“只要缩小 R 就能修复 VA0”。offline diagnostic scalar gain 虽能显著降低 fitted velocity RMSE，仍不构成 runtime 授权，也不允许在同一 Bag 上继续拟合 gain/scale。

## 5. 冻结解释

当前证据支持两件事同时成立：

1. quadratic-fit velocity covariance 对实际 error 明显过度保守；
2. quadratic-fit velocity 自身 current error 仍过大，不满足后续 observer source-quality 要求。

因此：

```text
fitted-velocity-assisted acceleration observer route = CLOSED
manual R-scale rescue                                = FORBIDDEN
```

下一步只允许比较 DeckMotionEstimator 内部其他既有 causal velocity source，首先是 underlying 9-state CA-KF velocity，与 fitted velocity 做只读 source-architecture diagnosis。

## 6. 回归

```text
lag/calibration/classification regression = 8/8 PASS
git diff --check                       = PASS
full workspace                         = 505 tests, 0 errors, 0 failures, 0 skipped
```

## 7. 安全边界

- Ground Truth 只用于 offline velocity accuracy/lag/calibration scoring；
- production fitted covariance 未修改；
- production estimator source selection 未修改；
- sequence-controller shadow 未授权；
- Landing Window/state machine 未修改；
- future horizontal twist、relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm 继续禁止。
