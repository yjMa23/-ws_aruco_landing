# DeckMotionEstimator KF Acceleration Temporal Error Structure Diagnosis

## 1. 冻结结论

本阶段严格只读取：

```text
combined_s1_control
rigid_body_motion_s1_control
```

不运行新 SITL、不读取 seed2/3、不修改 production estimator/controller。固定 lag grid：

```text
{0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30} s
```

冻结结论：

```text
KF_ACCELERATION_TEMPORAL_LAG_DOMINANT
```

两场景都显示 K0 acceleration 的主要 current-state error 含稳定 temporal lag 成分，而不是简单幅值衰减。

## 2. Provenance

两个 episode 均：

```text
DeckMotionEstimator strict replay = 622/622 origins exact
full-future INNER cohort = 127 / 114 exact
source pair failure = 0
zero-lag K0 RMSE exact reproduction = PASS
```

zero-lag baseline：

```text
combined = 0.3971665641 m/s²
rigid    = 0.3723672141 m/s²
```

因此 lag 结论不是 replay/pairing artifact。

## 3. Fixed lag profile

### combined_s1_control

| lag | RMSE / m/s² | P95 / m/s² |
| ---: | ---: | ---: |
| 0.00 s | 0.39717 | 0.63087 |
| 0.05 s | 0.37824 | 0.59662 |
| 0.10 s | 0.35933 | 0.56268 |
| 0.15 s | 0.34054 | 0.53470 |
| 0.20 s | 0.32161 | 0.50379 |
| 0.25 s | 0.30281 | 0.47370 |
| 0.30 s | 0.28414 | 0.44944 |

best/zero RMSE ratio：

```text
0.71543
```

best-grid-point direction cosine median：

```text
0.92434
```

### rigid_body_motion_s1_control

| lag | RMSE / m/s² | P95 / m/s² |
| ---: | ---: | ---: |
| 0.00 s | 0.37237 | 0.62732 |
| 0.05 s | 0.35498 | 0.59645 |
| 0.10 s | 0.33764 | 0.56555 |
| 0.15 s | 0.32029 | 0.53609 |
| 0.20 s | 0.30305 | 0.50665 |
| 0.25 s | 0.28602 | 0.47721 |
| 0.30 s | 0.26923 | 0.44812 |

best/zero RMSE ratio：

```text
0.72303
```

best-grid-point direction cosine median：

```text
0.94207
```

两个场景 best lag 都落在 `0.30 s`，lag difference=`0`，RMSE ratio 均 `<0.75`，direction cosine median 均 `>0.80`，满足预注册 lag-dominant gate。

## 4. 边界解释

`0.30 s` 是本阶段固定 grid 的**上界**，并且 RMSE 在整个 grid 上单调下降。因此本结果不能证明真实等效 lag 精确等于 `0.30 s`，只能冻结为：

```text
K0 acceleration 含至少约 0.30 s 量级的稳定 lag-dominant 成分；
在当前预注册 grid 内尚未观察到 RMSE minimum 的内部转折点。
```

不得在本阶段事后扩展 grid 来寻找“更优 lag”。如后续 observer architecture 需要精确 delay 参数，必须另立设计/held-out 计划。

## 5. 幅值诊断

zero-lag scalar gain：

```text
combined = 0.64481
rigid    = 0.70004
```

但 after-gain RMSE ratio 仅：

```text
combined = 0.88541
rigid    = 0.90426
```

best-lag 对齐后 diagnostic gain：

```text
combined = 0.76216
rigid    = 0.80428
```

对应 after-gain RMSE ratio：

```text
combined = 0.90041
rigid    = 0.92279
```

均未达到 amplitude-dominant 预注册门 `<=0.75`。因此幅值误差存在，但不是足以解释主要误差的单一低阶机制。

## 6. 与 KJ1 失败的关系

上一阶段 K0 recent-history anchored jerk forecast 会恶化 future RMSE。当前结果解释了为什么“直接对 K0 history 求 jerk”不是可靠修复：K0 自身已经带有显著相位滞后，历史差分是在延迟状态上估计 evolution，不能等价恢复 current/future physical acceleration。

因此下一步不应继续做 K0-history extrapolation，而应从 estimator architecture 本身减少 acceleration-state lag。

## 7. 下一授权方向

只授权进入 **lag-aware acceleration observer architecture design**。优先利用现有 causal position/velocity information 在 observer 内直接降低 acceleration-state phase lag，而不是对已经延迟的 K0 做外推。

这仍不授权：

- production source switch；
- future horizontal twist authority；
- sequence-controller shadow；
- Landing Window hard-threshold change；
- dynamic descent/contact。

## 8. 安全边界

Ground Truth 只用于 offline alignment/scoring；K0 replay timeline 完全由 production causal input 生成。diagnostic lag/gain 不进入 runtime。

Fresh workspace regression：

```text
503 tests, 0 errors, 0 failures, 0 skipped
git diff --check = PASS
```
