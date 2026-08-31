# Predictive Landing Window Marine 4×3 结果

## 1. 目的

本结果用于验收第一版 Predictive Landing Window 的安全高度 shadow A/B。Predictive Window 不驱动状态机、下降参考、触地或控制输出；Ground Truth 只用于离线评分。

本轮验证对应代码基线：

```text
base commit = 968f43dbc3fb3e4e1f9837f83b6408ce8011140a
worktree    = feature/predictive-landing-window 上的未提交 Predictive Window 实现
```

正式 Bag 分场景保存在：

```text
results/predictive_window_guard_marine_4x3_20260831_static
results/predictive_window_guard_marine_4x3_20260831_rollpitch
results/predictive_window_guard_marine_4x3_20260831_combined
results/predictive_window_guard_marine_4x3_20260831_rigid
```

每个场景固定 seeds=`1/2/3`，Marine 环境、约 7 m rendezvous、安全高度 shadow、30 s tracking record。

## 2. 冻结方法

Reactive Window 保持既有生产语义：当前视觉、估计、预测有效，水平误差、相对水平速度、甲板倾角和相对高度均满足进入门后，连续 `1.00 s` 才打开。

Predictive Window 只能在 Reactive Window 已打开后进行 future veto，不允许比 Reactive 更早授权。

当前唯一生产 future quantity 是 deck normal / tilt：

```text
trusted horizon = 0.70 s
physical tilt limit = 5.0 deg
```

直接把预测 tilt 与 `5 deg` 比较在上一轮独立数据上出现过 `1/523` false-safe，因此最终采用由 frozen 4×3 horizon-error evidence 预先导出的时域相关 guard：

```text
margin(tau) = 0.50 deg + 1.50 deg * tau / 0.70 s
```

即 `tau=0` 时 margin=`0.50 deg`，`tau=0.70 s` 时 margin=`2.00 deg`。在线判据为：

```text
predicted_tilt(tau) + margin(tau) <= 5.0 deg
```

该线性 envelope 在 frozen prediction dataset 的 `0.00–0.70 s` 全部 production sampled horizons 上均不低于 12 episode 最大 normal P95。物理安全门本身未放宽。

Future vertical velocity 的 trusted horizon=`0.25 s`、angular velocity=`0.20 s`，两者均继续保持 diagnostic-only，不进入第一版 production Predictive Window。

## 3. 构建与测试

实现完成后的 fresh regression：

```text
426 tests
0 errors
0 failures
0 skipped
```

核心覆盖包括：

- Reactive closed 时 prediction 不能提前打开窗口；
- quantity-specific trusted horizon；
- prediction missing/stale/nonfinite/time-order fail-closed；
- horizon-dependent tilt guard 起点、终点和插值；
- offline false-safe hard gate；
- frozen margin envelope coverage；
- decision sequence/time provenance。

## 4. SITL Safety / Planar Board

12/12 episode 的 Safety Gate 全部 PASS：

```text
descent = 0
contact = 0
penetration = 0
NAV_LAND = 0
Disarm = 0
touchdown confirmation = 0
terminal stabilization = 0
time sync error = 0
nonfinite output = 0
```

Planar Board episode gate 为 `10/12`。两个例外分别为：

```text
combined_s1
rigid_body_motion_s3
```

两轮都只存在 `1` 个无 header `/aruco/*` diagnostic frame 接收时间配对失败；其余 Planar Board gate 全部通过。对应 current normal：

```text
combined_s1:          RMSE 0.242 deg, P95 0.427 deg
rigid_body_motion_s3: RMSE 0.232 deg, P95 0.391 deg
```

因此这两个结果记录为 diagnostic provenance completeness exception，而不是视觉精度或 Safety failure。不得删除该例外，也不得把 Planar Board 结果写成 `12/12`。

## 5. Reactive / Predictive A/B

### 5.1 static

三个 static seed 全部保持无回退：

| episode | true open | false-safe | true veto | missed safe | safe retention |
| --- | ---: | ---: | ---: | ---: | ---: |
| static_s1 | 522 | 0 | 0 | 0 | 100% |
| static_s2 | 523 | 0 | 0 | 0 | 100% |
| static_s3 | 523 | 0 | 0 | 0 | 100% |

因此 static predictive guard 没有制造 landing-window 回退。

### 5.2 rollpitch

| episode | true open | false-safe | true veto | missed safe | unsafe rejection | safe retention |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| rollpitch_s1 | 43 | 0 | 177 | 317 | 100% | 11.94% |
| rollpitch_s2 | 64 | 0 | 175 | 285 | 100% | 18.34% |
| rollpitch_s3 | 50 | 0 | 176 | 296 | 100% | 14.45% |

三个 seed 合计：

```text
true open   = 157
false-safe  = 0
true veto   = 528
missed safe = 898
unsafe-window rejection = 100%
safe-window retention   = 14.88%
```

true-veto 的 Ground Truth unsafe lead：

```text
mean ≈ 0.148–0.150 s
P95  = 0.65 s
max  = 0.70 s
```

因此第一版方法实现了严格的 false-safe=0 和提前 unsafe veto，但仍明显偏保守。该保守性作为后续效率优化项保留，不能通过放宽 `5 deg` 物理门来消除。

### 5.3 static + rollpitch aggregate

可评分的 Reactive-open 样本总计：

```text
true open   = 1725
false-safe  = 0
true veto   = 528
missed safe = 898
```

对应：

```text
predictive-open precision = 100%
unsafe-window rejection   = 100%
safe-window retention     = 65.76%
```

## 6. combined / rigid-body 关键发现

`combined × 3` 和 `rigid_body_motion × 3` 六轮中，Reactive Window 本身均没有打开，因此 Predictive A/B 对这些轮次没有 landing-window opportunity 可评分。

对 `combined_s1` 的 exact production reject-reason 统计显示：

```text
horizontal-error reject count = 549
relative-speed reject count   = 482
deck-tilt reject count        = 133
relative-height reject count  = 116
visual/estimate/prediction/time invalid = 0
maximum satisfied duration = 0 s
```

因此下一阶段的主要阻塞不是 Predictive Window，也不是 visual freshness，而是复杂组合运动下当前水平跟踪误差与相对水平速度无法持续满足 landing-window readiness。

## 7. 阶段结论

Predictive Landing Window 第一版满足当前阶段的核心安全完成门：

```text
prediction input provenance: PASS
Ground Truth leakage: 0
window decision deterministic: PASS
predictive never precedes reactive: PASS
quantity-specific normal horizon: 0.70 s frozen
false-safe: 0
Safety Gate: 12/12 PASS
static regression: 0
```

因此 Predictive Landing Window 可以冻结为：

```text
SHADOW_VALIDATED
NORMAL_TILT_VETO_ONLY
HORIZON_DEPENDENT_GUARD_ENABLED
NOT_CONNECTED_TO_DESCENT
```

它尚不能授权 dynamic touchdown。下一授权工作转为 **prediction-informed reference / feedforward**，目标是先在安全高度降低 `combined/rigid_body_motion` 的水平 tracking error 与 relative horizontal speed，使 Reactive readiness 能形成连续安全窗口，再重新评估是否连接 Predictive Window 到下降状态机。
