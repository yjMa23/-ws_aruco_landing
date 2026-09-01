# DeckMotion Velocity Source Architecture Diagnosis Result

## 1. 冻结结论

本阶段严格只读取两个既有 clean-design active-control Bag，不运行新 SITL、不读取 seed2/3、不修改 production estimator/controller。

冻结结论：

```text
UNDERLYING_KF_VELOCITY_NOT_SUPPORTED
```

underlying 9-state CA-KF velocity `Kv` 相比 quadratic-fit velocity `Fv` 有一定改善，但两场景均未通过预注册 dominance gate，因此不能继续把现有 DeckMotionEstimator velocity source 作为下一版 acceleration observer 的基础。

## 2. Provenance

两个 episode 均满足：

```text
strict replay              = 622/622 exact
full-future INNER cohort   = 127 / 114 exact
source availability        = 100% / 100%
source pair failure        = 0
future source usage        = 0
invalid Kv variance        = 0
```

Fv baseline 也精确复现上一阶段：

```text
combined_s1_control          RMSE=0.2478004196 m/s, best lag=0.15 s
rigid_body_motion_s1_control RMSE=0.2405298103 m/s, best lag=0.10 s
```

因此结论不是 replay/source pairing 或 cohort 漂移造成。

## 3. Kv 与 Fv 对比

| episode | Fv RMSE / m/s | Kv RMSE / m/s | Kv/Fv | Kv P95 / m/s | Kv best lag |
| --- | ---: | ---: | ---: | ---: | ---: |
| combined_s1_control | 0.24780 | 0.19697 | 0.79489 | 0.30368 | 0.15 s |
| rigid_body_motion_s1_control | 0.24053 | 0.19519 | 0.81148 | 0.30824 | 0.15 s |

预注册 dominance gate 要求两个 episode 同时满足：

```text
Kv availability >= 95%
Kv RMSE <= 0.75 * Fv RMSE
Kv RMSE <= 0.15 m/s
Kv best lag <= 0.15 s
```

availability 和 lag 满足，但 RMSE ratio 与绝对 RMSE 两项在两个场景都失败。因此不能冻结 `UNDERLYING_KF_VELOCITY_DOMINATES_FITTED_VELOCITY`。

## 4. Kv covariance secondary metrics

Kv reported standard deviation 约 `0.20 m/s`。两个场景 North 轴 MSE/reported-variance ratio 为 `0.8213/0.7843`，East 轴为 `0.1471/0.1674`；2σ coverage 四组均为 `100%`。

这说明 Kv covariance 比 fitted-velocity covariance 更接近实际 North 轴误差量级，但 East 轴仍偏保守。该结果仅作诊断，不授权 covariance rescale 或 runtime source switch。

## 5. 冻结解释

现有内部 Kv 的 current velocity accuracy 虽优于 Fv，但改善幅度只有约 `19–21%`，没有达到预注册的 `25%` dominance 要求，绝对 RMSE 也仍约 `0.195–0.197 m/s`，明显高于 `0.15 m/s` 上限。

因此：

```text
existing DeckMotionEstimator velocity-source reuse route = CLOSED
Kv runtime source switch                                  = FORBIDDEN
Kv-history/innovation acceleration observer               = NOT AUTHORIZED
```

下一步应转向不依赖现有 velocity source 质量的 `position innovation / dedicated acceleration-state observer redesign`，先做离线因果可辨识性与 held-out qualification，再决定是否修改 production estimator。

## 6. 回归

```text
velocity-source parser/classification regression = 8/8 PASS
full workspace                              = 506 tests, 0 errors, 0 failures, 0 skipped
git diff --check                            = PASS
```

## 7. 安全边界

- Ground Truth 只用于 offline velocity accuracy/lag/calibration scoring；
- production estimator source selection 未修改；
- controller/Landing Window/state machine 未修改；
- future horizontal twist、sequence-controller shadow 未授权；
- dynamic relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm 继续禁止。
