# Estimator covariance / confidence validation — Marine 4×3

## Frozen 输入与分析产物

本验证只读取已经冻结的 replay-observable Marine 正式 4×3：

```text
dataset = results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07
generation commit = a0399b965addcdab7d1e709c20f5cca95ac8a2a9
freeze commit = c87af87d57ddb0784ac27aeda9c3b2ba3864522a
scenarios = static, rollpitch, combined, rigid_body_motion
seeds = 1, 2, 3
episode count = 12
```

正式 confidence analysis 目录为：

```text
results/deck_motion_estimator_confidence_marine_4x3_20260830_07_02
```

该目录不写回 frozen `_07`，且 `results/*` 继续按仓库规则不进入 Git。分析期间 `7464/7464` production trajectory origins 仍全部 strict pairing，12/12 timing provenance、estimator event ordering 与 strict estimator equivalence 均 PASS。相同代码随后写入新的唯一目录 `_03` 做 deterministic reproduction；`confidence_validation.json`、`confidence_samples.csv` 与 `confidence_evidence.sha256` 三个文件均与 `_02` 逐字节一致，下面 SHA256 完全复现。

## 固定定义

Translation primary uncertainty：

```text
P_a = DeckMotionEstimate.translation_covariance[6:9, 6:9]
translation_uncertainty = sqrt(trace(P_a)) [m/s^2]
```

Rotation primary uncertainty：

```text
P_alpha = DeckMotionEstimate.rotation_covariance[6:9, 6:9]
rotation_uncertainty = sqrt(trace(P_alpha)) [rad/s^2]
```

所有 future score 固定使用 production publish time 起 `0.5 s` target。Ground Truth 只进入 offline scoring，不进入 estimator input、covariance generation、controller 或 confidence candidate。统计协议固定为 pooled、dynamic-only、per-scenario、per-episode Pearson/Spearman，equal-count Q1～Q5，以及 Q5 对 P90/P95 error tail 的 capture/lift。

## 样本与排除

```text
production strict origins = 7464
valid confidence samples = 7384
excluded: future Ground Truth out of bounds = 80
excluded: GT interpolation unavailable = 0
excluded: covariance invalid = 0
excluded: strict pairing missing = 0
invalid future trajectory = 0
invalid Ground Truth = 0
numerical negative-zero handling = 0
```

每轮保留 615～616 个 future-scored origins；没有 warm-up trimming、outlier deletion、scenario/seed deletion 或 covariance clamp。

## Translation 结果

Pooled / dynamic-only Pearson、Spearman：

| error target | pooled Pearson | pooled Spearman | dynamic Pearson | dynamic Spearman |
| --- | ---: | ---: | ---: | ---: |
| acceleration error | 0.449005 | -0.047298 | 0.458507 | -0.033087 |
| future horizontal position | 0.064216 | -0.102294 | 0.073689 | -0.082832 |
| future vertical position | 0.132494 | 0.025490 | 0.125312 | 0.015888 |
| future linear velocity vector | 0.235015 | -0.091737 | 0.247838 | -0.077139 |
| future horizontal velocity | 0.228773 | -0.109833 | 0.243611 | -0.087324 |
| future vertical velocity | 0.202994 | 0.038447 | 0.212545 | 0.033308 |

Direct acceleration-error per-scenario Spearman：

```text
static            =  0.034456
rollpitch         =  0.066440
combined          = -0.031562
rigid_body_motion =  0.008721
```

Direct Q1→Q5 median：

| quintile | uncertainty median m/s² | acceleration-error median m/s² | P90 | P95 |
| --- | ---: | ---: | ---: | ---: |
| Q1 | 13.019687 | 0.099430 | 0.287152 | 0.351804 |
| Q2 | 13.216327 | 0.112644 | 0.267931 | 0.345598 |
| Q3 | 13.240175 | 0.101331 | 0.256463 | 0.319528 |
| Q4 | 13.265156 | 0.100411 | 0.277545 | 0.353295 |
| Q5 | 17.338185 | 0.097937 | 0.256789 | 0.360582 |

Direct acceleration error 的 Q5 capture：P90 `18.81% / lift 0.9405`，P95 `21.62% / lift 1.0811`。future horizontal position / horizontal velocity / vector velocity 的 P90 lift 分别为 `0.8254 / 0.8187 / 0.8187`；future vertical position / vertical velocity 的 P95 lift 为 `1.2297 / 1.3514`。

结论：Pearson 对少量幅值变化敏感，但 Spearman 在 pooled、dynamic-only 与 scenario 内部均接近 0，Q5 uncertainty 显著升高却没有 direct median error 上升，多数 landing-relevant horizontal tail capture 接近随机或更差。只有 vertical tail 有局部正证据，不能冻结统一 translation confidence law。

```text
Translation = Diagnostic-Extension-Required
```

## Rotation 结果

Pooled / dynamic-only Pearson、Spearman：

| error target | pooled Pearson | pooled Spearman | dynamic Pearson | dynamic Spearman |
| --- | ---: | ---: | ---: | ---: |
| angular-acceleration error | 0.251955 | -0.051250 | 0.423740 | 0.077887 |
| future normal | 0.092658 | -0.065744 | 0.148303 | 0.019722 |
| future yaw | -0.028487 | -0.110848 | -0.061371 | -0.099622 |
| future angular-velocity vector | 0.098685 | -0.052102 | 0.174346 | 0.068712 |

Direct angular-acceleration-error per-scenario Spearman：

```text
static            = -0.041778
rollpitch         =  0.037628
combined          =  0.074676
rigid_body_motion =  0.145392
```

Direct Q1→Q5 median：

| quintile | uncertainty median rad/s² | angular-accel-error median rad/s² | P90 | P95 |
| --- | ---: | ---: | ---: | ---: |
| Q1 | 0.258918 | 0.027906 | 0.042887 | 0.046646 |
| Q2 | 0.259111 | 0.027729 | 0.042462 | 0.046563 |
| Q3 | 0.259403 | 0.027637 | 0.042587 | 0.046044 |
| Q4 | 0.259864 | 0.024006 | 0.040494 | 0.044574 |
| Q5 | 0.262004 | 0.025328 | 0.051100 | 0.065231 |

Q5 对 direct angular-acceleration error 的 P90/P95 capture 为 `35.05% / 47.84%`，lift `1.7524 / 2.3919`；future angular-velocity vector 的 lift 为 `1.6238 / 2.1351`；future normal 为 `1.1705 / 1.3784`；future yaw 只有 `0.5819 / 0.6216`。

结论：rotation uncertainty 对 angular-acceleration / angular-velocity 大误差尾部具有明显告警能力，但 pooled/dynamic rank correlation 很弱、Q1→Q5 median 不单调，normal 只有弱 tail sorting，yaw 明显比随机 Q5 更差。因此不能把 trace uncertainty 冻结成全 rotation confidence law，也不能与 translation 共用 law。

```text
Rotation = Diagnostic-Extension-Required
```

## 接口冻结状态与下一最小诊断

```text
shared translation/rotation confidence law = NOT FROZEN
translation trusted horizon = NOT FROZEN
rotation trusted horizon = NOT FROZEN
invalid covariance semantics = fail-closed offline diagnostic exclusion
stale semantics = NOT FROZEN
low-confidence semantics = NOT FROZEN
Predictive Landing Window = NOT AUTHORIZED YET
```

下一唯一任务只允许使用同一 frozen `_07` 做最小 confidence regime/channel diagnostic extension，不重新跑 Marine 4×3 SITL，也不调 estimator：

1. replay-only 暴露 translation quadratic-fit 是否有效，使 translation 按 `fitted_kinematic_covariance_` 与 Kalman covariance 两种 production source 分层；同时按既有 observation age 做固定分层，判断高 Pearson / 弱 Spearman 是否来自 source switching 或稀有 tail。
2. 保持 `sqrt(trace(P))` 为 primary，不事后换定义；仅把已记录的 per-axis std 与对应 per-axis acceleration/angular-acceleration error 作为 secondary diagnosis。
3. rotation 分开检查 angular-velocity/normal 与 yaw channel，验证当前 Q5 是否只能作为 angular-motion tail alarm，而不能表示 yaw confidence。
4. 只有 fixed-data extension 能冻结明确的 channel/regime semantics 与 trusted-horizon 使用边界后，才允许重新评估是否进入 Predictive Landing Window。

## Evidence SHA256

正式 `_02` 小型/结构化产物：

| 文件 | SHA256 |
| --- | --- |
| `confidence_validation.json` | `f20268407d831e67efb367f4ac18762a781380371a652c5b46c6a7f0b00d0815` |
| `confidence_samples.csv` | `d53b8a45ecd7150d181e0f81eec441b898cf1c7045bf34580c8dde4e81d36fc8` |
| `confidence_evidence.sha256` | `2ef9fba2de9ee50af84a22b44ce9b88090e46b370b8a5801fa6626cb29ce5538` |

`confidence_evidence.sha256` 本身覆盖 `confidence_validation.json` 与 `confidence_samples.csv`。Git 只跟踪本摘要与实现/测试/文档，不跟踪 `results/` 下的 CSV、JSON 或 Bag DB。
