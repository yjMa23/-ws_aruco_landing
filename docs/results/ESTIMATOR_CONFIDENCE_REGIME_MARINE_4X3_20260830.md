# Estimator Confidence Regime / Channel Diagnostic — Marine 4×3

日期：2026-08-30

## 1. Frozen evidence

数据集：

```text
results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07
```

固定 provenance：

```text
generation commit = a0399b965addcdab7d1e709c20f5cca95ac8a2a9
freeze commit = c87af87d57ddb0784ac27aeda9c3b2ba3864522a
scenarios = static / rollpitch / combined / rigid_body_motion
seeds = 1 / 2 / 3
episodes = 12
```

本轮没有重新运行 Marine 4×3 SITL，没有换 seed，没有修改 estimator parameter/noise、replay tolerance、primary uncertainty、frozen Bag 或 frozen summary。

开始时 repo-root `sha256sum -c results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07/formal_evidence.sha256` 全部通过。四个关键 frozen SHA256 为：

| 文件 | SHA256 |
| --- | --- |
| `formal_manifest.json` | `4a2fe7b53169ce93e89b7f5dcbfeb3b803d563affe1e66673896297cdf3ff880` |
| `formal_replay_summary.json` | `90c560655e2af11c5775207c4935cbce2ba0f6c23a7dca400ba54815b321ce3d` |
| `future_twist_estimator_replay.json` | `d7d1282f8f0a2474b8db4bc2936c2fb04adfaa692cf62d1977f368864eabacd5` |
| `formal_evidence.sha256` | `bf253976ec9bb9dd42ca488adc6a272b66cd5ad36e637655d05659ccb240d1d6` |

## 2. Read-only diagnostic extension

`DeckMotionEstimator` 仅新增 const `translation_fit_valid()` accessor；`deck_motion_estimator_replay` 增加：

```text
REGIME <trajectory_index>
```

输出当前 estimator sample time、`translation_fit_valid` 和：

```text
KALMAN
QUADRATIC_FIT
```

query 不调用 `update()`，不推进 estimator state，不修改 `Px4RosTimeMapper`，也不改变 production `PREDICT`。正式 replay 再次得到：

```text
strict origins = 7464 / 7464
12/12 timing provenance PASS
12/12 estimator event ordering PASS
12/12 strict equivalence PASS
```

## 3. Formal result

正式目录：

```text
results/deck_motion_estimator_confidence_regime_marine_4x3_20260830_07
```

样本：

```text
total origins = 7464
valid future-scored samples = 7384
future GT boundary exclusion = 80
covariance invalid = 0
strict pairing missing = 0
regime pairing missing = 0
GT interpolation failure = 0
```

正式 evidence SHA256：

| 文件 | SHA256 |
| --- | --- |
| `confidence_regime_validation.json` | `62e9bbc4a6f2db63a8687752ca4977f41a960a5d5bebd6ba0290df5fad613541` |
| `confidence_regime_samples.csv` | `d02baddf6264df722a789b0270b56d589cc98bc26caff955dfc17d6b9a8918d5` |
| `confidence_regime_evidence.sha256` | `a15dca63e3bbed46764f4dbd30537de3eeb6c9c091d429fbb13656731b17f636` |

## 4. Translation

Primary uncertainty 保持：

```text
sqrt(trace(P_a))
P_a = translation_covariance[6:9,6:9]
```

### 4.1 Covariance source

source 分布：

```text
KALMAN        = 37 / 7384 = 0.50%
QUADRATIC_FIT = 7347 / 7384 = 99.50%
```

Translation uncertainty Q5：

```text
KALMAN        = 0 / 1476
QUADRATIC_FIT = 1476 / 1476 = 100%
```

Direct acceleration error：

| Group | Pearson | Spearman | P90 lift | P95 lift |
| --- | ---: | ---: | ---: | ---: |
| pooled | 0.449 | -0.047 | 0.940 | 1.081 |
| KALMAN | 0.058 | 0.071 | 0.000 | 0.000 |
| QUADRATIC_FIT | 0.482 | -0.045 | 0.946 | 1.114 |

因此 pooled Pearson 高不是 source switching 造成；99.5% 样本已经处于 quadratic-fit source，且 source 内 rank / tail sorting 仍然弱。

### 4.2 Observation age

Equal-count age quintile：

```text
A1: 0.008–0.020 s
A2: 0.020–0.028 s
A3: 0.028–0.036 s
A4: 0.036–0.040 s
A5: 0.040–0.168 s
```

Uncertainty 与 observation age：

```text
Pearson  = -0.0135
Spearman = -0.00475
A1..A5 uncertainty median ≈ 13.240 m/s² / 13.240 / 13.240 / 13.240 / 13.240
```

因此 uncertainty 也不是 observation-age/staleness proxy。

### 4.3 Scenario / episode stability

Direct acceleration Spearman：

```text
static            = 0.034
rollpitch         = 0.066
combined          = -0.032
rigid_body_motion = 0.009
```

12 个 episode 的 Spearman 范围为 `-0.055 ... 0.118`，只有 `2/12` 达到 `>=0.10`。只有 `5/12` episode 同时达到 direct P90/P95 tail lift `>=1.1`，没有形成稳定 confidence law。

### 4.4 Secondary per-axis

| Axis | Pearson | Spearman | P90 lift | P95 lift | scenario-stable |
| --- | ---: | ---: | ---: | ---: | --- |
| x | 0.118 | -0.049 | 0.832 | 0.878 | NO |
| y | 0.452 | -0.052 | 0.859 | 0.986 | NO |
| z | 0.266 | 0.047 | 1.326 | 1.568 | NO |

z 轴有 tail signal，但 rank 弱且没有达到 scenario-stable secondary gate，因此不能替换 trace primary，也不能升级为 production confidence。

### 4.5 Future landing-relevant errors

Pooled Spearman / P90 lift：

```text
future horizontal position   = -0.102 / 0.825
future vertical position     =  0.025 / 1.177
future velocity vector       = -0.092 / 0.819
future horizontal velocity   = -0.110 / 0.819
future vertical velocity     =  0.038 / 1.130
```

最终：

```text
Translation = DIAGNOSTIC_ONLY
```

不再继续 estimator confidence diagnostic extension。

## 5. Rotation

Primary uncertainty 保持：

```text
sqrt(trace(P_alpha))
P_alpha = rotation_covariance[6:9,6:9]
```

### 5.1 Channel separation

| Channel | Spearman | P90 lift | P95 lift | dynamic scenarios passing tail gate |
| --- | ---: | ---: | ---: | ---: |
| direct angular acceleration | -0.051 | 1.752 | 2.392 | 3/3 |
| future angular velocity vector | -0.052 | 1.624 | 2.135 | 3/3 |
| future normal | -0.066 | 1.171 | 1.378 | 2/3 |
| future yaw | -0.111 | 0.582 | 0.622 | 1/3 |

Angular-acceleration / angular-velocity 的 Q5 tail signal 在 `rollpitch / combined / rigid_body_motion` 三个 dynamic scenario 中均保持；episode 级同时达到 P90/P95 lift `>=1.1` 的数量分别为：

```text
angular acceleration = 10 / 12
angular velocity     = 9 / 12
```

rank correlation 仍然弱，因此该信号只能解释为 large-error tail alarm，而不是 calibrated confidence。

Normal 的 pooled P90 lift 未达到固定 `1.20` gate，combined 也不稳定；Yaw pooled tail 明显低于随机 Q5 20% baseline，不能因为个别 episode 有高 lift 就外推成 yaw confidence。

### 5.2 Secondary per-axis

| Axis | Pearson | Spearman | P90 lift | P95 lift | scenario-stable |
| --- | ---: | ---: | ---: | ---: | --- |
| x | 0.174 | -0.050 | 1.441 | 1.986 | NO |
| y | 0.281 | -0.062 | 1.570 | 2.162 | NO |
| z | 0.052 | 0.009 | 1.387 | 1.919 | NO |

per-axis covariance 只能保留 secondary diagnostic，不支持 full-rotation confidence。

最终：

```text
Rotation = ANGULAR_MOTION_TAIL_ALARM_ONLY
```

明确不是：

```text
FULL_ROTATION_CONFIDENCE
NORMAL_CONFIDENCE
YAW_CONFIDENCE
```

## 6. Production semantics

```text
Translation confidence = DIAGNOSTIC_ONLY
Rotation confidence = ANGULAR_MOTION_TAIL_ALARM_ONLY
shared translation/rotation confidence law = NOT_SUPPORTED
translation trusted horizon = NOT_FROZEN
rotation trusted horizon = NOT_FROZEN
```

当前只有 `future angular-velocity vector tail alarm` 有资格进入后续 quantity-specific horizon analysis。Translation covariance、rotation normal/yaw confidence 和所有 per-axis scalar 均保持 diagnostic-only。

Confidence regime/channel 阶段已经闭合；下一授权任务是 **Predictive Landing Window**。本轮没有实现该下一阶段。

## 7. Final verification

结束前再次从 repo root 执行 frozen `formal_evidence.sha256` 校验，全部 PASS；四个关键 SHA256 与本页第 1 节开始值完全一致。

Fresh regression：

```text
bash -n scripts/start_sitl.sh                         PASS
python unittest test_deck_motion_shadow              50/50 PASS
colcon build --symlink-install                       PASS
colcon test-result --verbose                         401 tests, 0 errors, 0 failures, 0 skipped
git diff --check                                     PASS
```
