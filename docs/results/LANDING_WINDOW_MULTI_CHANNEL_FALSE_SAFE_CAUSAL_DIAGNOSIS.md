# Landing Window 多通道 false-safe causal diagnosis

## 1. 结论

本阶段只使用既有 frozen Bag 做离线诊断，不生成新 SITL、不修改 production C++/YAML，也不调节 `0.15 m / 0.15 m/s / 1.00 s` 安全门。冻结结论为：

```text
TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR
```

当前 Landing Window false-safe 不是单一 RelativeSpeed 问题，也不是单一 HorizontalError 问题：

- `RelativeSpeed` false-safe 主要由 TargetStateEstimator deck velocity error 主导；
- `HorizontalError` false-safe 是 deck-position error 与 PX4 UAV-position error 的混合贡献，不能归因到单一端；
- 两通道可以在不同时间独立形成 unsafe authorization：production 原始 false-open 是 velocity false-safe；fixed-lag speed veto 打断该 dwell 后，随后 augmented false-open 由 horizontal-position false-safe 独立产生；
- estimator covariance 不能直接作为 safety confidence gate：position covariance 明显欠校准，且 sigma 与实际 error 的相关性接近 0；velocity covariance 虽 coverage 较好，但同样缺少 error-vs-sigma 单调判别能力。

因此当前不支持直接新增一个统一 uncertainty margin、统一 covariance gate 或将 fixed-lag speed reconstruction 直接扩展成 Landing Window safety veto。下一阶段必须分别资格审查 velocity channel 与 position channel 的 causal safety mechanism。

## 2. Frozen 输入与边界

PRIMARY：

```text
results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/
  rigid_body_motion_s1_baseline/bag
```

OLD reference：

```text
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/
  rigid_body_motion_s1/bag
```

Context：

```text
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

Ground Truth 只用于离线 source attribution / false-safe scoring，不进入 production controller。

## 3. RelativeSpeed 通道

PRIMARY NEW rigid 的 `RelativeSpeed` false-safe cohort：

```text
sample_count                              = 113
TargetStateEstimator deck velocity error median = 0.18695 m/s
PX4 UAV velocity error median                  = 0.04473 m/s
deck error > UAV error fraction                = 100%
source classification                          = DECK
```

按预注册 dominance 规则：

```text
deck median >= 1.5 * UAV median
and
deck error > UAV error in >=70% samples
```

PRIMARY 明确为 deck-dominant。

四个 held-out dynamic context 也全部得到 `DECK` classification；全 WAIT 样本的 `deck velocity error > UAV velocity error` 比例分别约：

```text
combined_s2         89.17%
combined_s3         87.83%
rigid_body_motion_s2 87.33%
rigid_body_motion_s3 89.50%
```

因此 velocity false-safe 不是 NEW rigid 单例，而是 dynamic estimator path 中可复现的 deck-state estimation bottleneck。

PRIMARY velocity false-safe 的最长连续 interval：

```text
0.59993 s
```

实际 production false-open 前 1.00 s 中：

```text
position labels = 20/20 TRUE_SAFE
velocity labels = 10 FALSE_SAFE + 10 TRUE_SAFE
online relative-speed max = 0.13525 m/s
offline physical truth max = 0.20873 m/s
velocity direction cosine mean / median = 0.133 / -0.021
```

这再次确认 production 原 false-open 的直接机制是 relative-velocity false-safe。

## 4. HorizontalError 通道

PRIMARY NEW rigid 的 `HorizontalError` false-safe cohort：

```text
sample_count                      = 250
deck position error median        = 0.09818 m
PX4 UAV position error median     = 0.08354 m
deck > UAV fraction               = 52%
source classification             = MIXED
position direction cosine median  = 0.98584
```

位置 false-safe 主要是相对位置幅值偏差，而不是类似 velocity channel 的严重方向翻转/phase mismatch。

四个 held-out dynamic context 的 position false-safe source classification 也全部为 `MIXED`，最长连续 false-safe interval 为：

```text
combined_s2          1.19997 s
combined_s3          1.44983 s
rigid_body_motion_s2 1.29984 s
rigid_body_motion_s3 1.25020 s
```

PRIMARY NEW rigid 更达到：

```text
3.19988 s
```

因此 HorizontalError 通道本身已经具备超过 frozen `1.00 s` dwell 的独立 unsafe authorization 风险。

fixed-lag speed-veto augmented false-open 正是直接证据：

```text
open_time ~= 1788229560.994 s
position labels = 20/20 FALSE_SAFE
online horizontal error max = 0.13364 m
GT horizontal error max     = 0.20789 m
velocity truth max          = 0.13619 m/s
```

也就是说 speed-veto 解决第一处 velocity dwell 后，position channel 可以独立产生下一次 false-open。

## 5. Covariance calibration

### 5.1 Position covariance

PRIMARY position false-safe cohort：

```text
1-sigma coverage = 3.6%
2-sigma coverage = 18.8%
3-sigma coverage = 45.2%
Pearson(error, sigma)  = -0.0086
Spearman(error, sigma) =  0.0525
normalized-error median ~= 3.11
```

全 WAIT 也类似：

```text
1/2/3 sigma coverage ~= 4.17% / 20.17% / 43.0%
Spearman(error, sigma) ~= 0.00065
```

这不是可直接用于 safety gate 的 calibrated uncertainty。

### 5.2 Velocity covariance

PRIMARY velocity false-safe cohort：

```text
1-sigma coverage = 4.42%
2-sigma coverage = 88.50%
3-sigma coverage = 97.35%
Spearman(error, sigma) = -0.1118
```

coverage 比 position 好，但 sigma 基本不随实际 error 增大而增大，仍不支持简单的 covariance threshold/margin 作为 causal false-safe detector。

## 6. OLD/NEW 与 context 结论

OLD rigid reference 同样存在 position/velocity false-safe 样本，只是没有形成 `1.00 s` online open：

- OLD position false-safe source=`MIXED`；
- OLD velocity false-safe source=`DECK`；
- OLD longest position false-safe interval=`0.750 s`；
- OLD longest velocity false-safe interval=`0.150 s`。

NEW 的 physical closed-loop trajectory/phase 更容易进入 near-ready 区域，使相同 estimator weakness 跨过 `1.00 s` authorization dwell。因此 phase/trajectory difference 是触发条件，但不是 false-safe 机制本身。

static/rollpitch context 则显示：

- static false-safe 数量很少，interval 短；
- rollpitch velocity false-safe 仍为 `DECK`；
- dynamic combined/rigid held-out 中该机制系统性复现。

## 7. Revision / provenance audit

`8992dff -> 9539a7b`：

```text
LandingWindow core changed       = false
TargetStateEstimator core changed = false
```

NEW/OLD detector/scenario snapshot 保持一致；controller snapshot 新增项为 default-off/default-identity 或其它模式参数，没有发现 active Landing Window threshold 放宽。

因此本阶段不归因于 threshold/config regression。

## 8. 工具与测试

新增：

```text
scripts/diagnose_landing_window_multi_channel_false_safe.py
src/aruco_precision_landing_cpp/test/test_landing_window_multi_channel_false_safe.py
```

该 evaluator 固定输出：

- per-channel TRUE_SAFE / TRUE_REJECT / FALSE_SAFE / FALSE_REJECT；
- joint contingency；
- deck-vs-UAV position/velocity source attribution；
- relative-state reconstruction closure；
- estimator timing/status；
- covariance normalized error / coverage / correlation；
- false-safe intervals 与 actual/augmented open overlap；
- OLD/NEW/context comparison；
- 按预注册 dominance rule 的 classification。

阶段完成后的 fresh workspace regression：

```text
486 tests, 0 errors, 0 failures, 0 skipped
```

## 9. 冻结结论与下一授权边界

冻结：

```text
TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR
```

当前只允许下一阶段先保存并提交一个 **split-channel causal safety qualification** 计划：

1. velocity channel 优先围绕 deck-state estimator error / causal innovation-history evidence 设计离线-only candidate；
2. position channel 必须同时考虑 deck position estimate 与 PX4 UAV position contribution，不能只修 TargetStateEstimator；
3. 两通道 candidate 必须分别证明 true-safe retention，再证明组合 gate 不产生新的 false-open；
4. covariance 只可保留诊断，不得直接作为 production safety margin；
5. qualification PASS 之前不得修改 production Landing Window、不得新增 dynamic SITL、不得恢复 dynamic shadow seed1/seed2-3、不得获得 command authority、不得解锁 dynamic descent/contact。
