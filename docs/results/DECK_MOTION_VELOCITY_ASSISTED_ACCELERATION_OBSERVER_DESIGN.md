# DeckMotion Velocity-Assisted Acceleration Observer Design Result

## 1. 冻结结论

本阶段严格只读取两个既有 clean-design active-control Bag，不运行新 SITL、不读取 seed2/3、不修改 production estimator/controller。

冻结结论：

```text
VELOCITY_ASSISTED_ACCELERATION_OBSERVER_NOT_SUPPORTED
```

VA0 的 causal/provenance contract 全部成立，但它没有降低 acceleration lag 或 current error，也没有形成足够 shared-control-set overlap。

## 2. 数据与实现边界

唯一输入：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

VA0 每个水平轴固定为 `[velocity, acceleration]` 二状态 white-jerk observer，measurement 仅使用 causal quadratic-fit velocity，measurement variance 直接读取 fitted kinematic covariance velocity diagonal。没有 Q/R scale、window、gain、clipping 或参数搜索。

新增 C++ 仅为 read-only fitted velocity / variance diagnostic getter 与 replay-only `KINEMATIC_SOURCE` query；`make_estimate()`、`predict()`、ROS topic、YAML、controller、Landing Window 与 state machine 均未改变。

## 3. Provenance / availability

两个 episode 均：

```text
strict production replay       = 622/622 exact
full-future INNER cohort       = 127 / 114 exact
source pair failure            = 0
sample-time mismatch           = 0
fit-flag mismatch              = 0
future sample usage            = 0
VA0 availability               = 100% / 100%
```

K0 baseline 也精确复现：

```text
K0 current RMSE                = 0.3971666 / 0.3723672 m/s²
K0 current-ZOH shared count    = 10 / 15
```

因此本阶段 negative result 不能归因于 replay pairing 或 availability。

## 4. VA0 current acceleration accuracy

| episode | K0 RMSE / m/s² | VA0 RMSE / m/s² | VA0/K0 | best lag |
| --- | ---: | ---: | ---: | ---: |
| combined_s1_control | 0.39717 | 0.41481 | 1.04442× | 0.30 s |
| rigid_body_motion_s1_control | 0.37237 | 0.38789 | 1.04167× | 0.30 s |

预注册 gate 要求：

```text
VA0 RMSE <= 0.80 * K0
VA0 best lag <= 0.15 s
```

实际两项均失败。VA0 不仅没有把此前至少约 300 ms 的 lag 压缩到 150 ms 内，current RMSE 还比 K0 高约 4%。

## 5. Shared-control-set overlap

| episode | K0 shared | VA0 shared | VA0/full-future |
| --- | ---: | ---: | ---: |
| combined_s1_control | 10 | 11 | 8.66% |
| rigid_body_motion_s1_control | 15 | 8 | 7.02% |

promotion gate 要求 `shared count` 严格提高且 `shared/full-future>=50%`。combined 只有 +1，rigid 反而 -7，两场景都远低于 50%。

## 6. Measurement-confidence diagnostic

fitted velocity variance diagonal 在两个 episode 的 median 均约：

```text
0.972 (m/s)^2
```

而 observer innovation NIS 很低：

```text
combined: N mean NIS=0.0384, E mean NIS=0.00664
rigid:    N mean NIS=0.0425, E mean NIS=0.00776
```

这表明在 VA0 公式中 quadratic-fit velocity measurement 被赋予非常弱的 Kalman update 权重。该现象只作为下一阶段 diagnosis 动机，**不能据此直接缩放 R**；reported covariance 是否真实过度保守，以及 fitted velocity 本身是否有足够 current accuracy，必须独立验证。

## 7. 冻结解释

当前证据支持：

- velocity-assisted 方向不能直接凭现有 fitted covariance 获得 acceleration improvement；
- VA0 固定结构关闭，不允许在同一 Bag 上调 Q/R scale、initialization 或 window；
- 下一步应先区分 `velocity source quality` 与 `reported covariance semantics`，而不是继续 observer 参数搜索。

## 8. 回归

```text
design/parser/math regression = 7/7 PASS
git diff --check              = PASS
full workspace                = 504 tests, 0 errors, 0 failures, 0 skipped
```

## 9. 安全边界

- Ground Truth 只用于 offline accuracy/lag/shared scoring；
- production estimator source selection 未改；
- sequence-controller shadow 未授权；
- future horizontal twist 未授权；
- relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm 继续禁止。
