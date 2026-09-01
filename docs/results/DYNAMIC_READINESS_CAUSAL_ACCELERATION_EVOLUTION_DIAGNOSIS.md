# Dynamic Readiness Causal Acceleration-Evolution Diagnosis

## 1. 冻结结论

严格按冻结 E1：production trajectory acceleration history 固定 `0.20 s` backward difference，构造 jerk，并线性预测 `0/0.05/0.10/0.15 s`，之后 ZOH。未使用 gain/filter/clipping/window search。

冻结结论：

```text
CAUSAL_0P20S_JERK_FORECAST_NOT_SUPPORTED
```

## 2. Provenance

唯一 Bag：

```text
combined_s1_control
rigid_body_motion_s1_control
```

精确复现：

```text
full-future INNER = 127 / 114
E0 production-ZOH shared = 3 / 1
```

E1 availability：

```text
combined = 126/127 = 99.21%
rigid    = 114/114 = 100%
nonfinite = 0
```

history `Δt`：

```text
combined mean=0.20003 s, max=0.204 s
rigid    mean=0.20000 s
```

因此 negative conclusion 不是 history coverage 或 timing provenance 问题。

## 3. Jerk magnitude

```text
combined jerk norm mean/P95/max = 4.03 / 7.41 / 9.53 m/s³
rigid    jerk norm mean/P95/max = 4.56 / 7.56 / 8.32 m/s³
```

没有做 clipping 或 smoothing；这些数值直接反映 production acceleration history 的 backward difference。

## 4. Acceleration error

### combined

E0 pooled：

```text
RMSE = 0.9861 m/s²
P95  = 1.3358 m/s²
```

E1 pooled：

```text
RMSE = 1.2141 m/s²
P95  = 1.8559 m/s²
RMSE ratio E1/E0 = 1.2311
```

### rigid

E0 pooled：

```text
RMSE = 1.0272 m/s²
P95  = 1.4089 m/s²
```

E1 pooled：

```text
RMSE = 1.3185 m/s²
P95  = 2.0383 m/s²
RMSE ratio E1/E0 = 1.2836
```

误差随 preview offset 增大，说明 acceleration-history difference 主要放大 production acceleration noise/model error，而没有恢复真实 200 ms evolution。

## 5. Shared-control-set overlap

```text
combined E0 = 3/127 = 2.36%
combined E1 = 5/127 = 3.94%

rigid E0 = 1/114 = 0.88%
rigid E1 = 1/114 = 0.88%
```

虽然 combined 多 2 个 shared start，但远低于预注册 `80%`，且两个场景 acceleration RMSE 都显著恶化，因此 E1 mandatory gate FAIL。

## 6. 解释

证据链现在区分得更清楚：

1. perfect 0.20 s disturbance prefix 能达到 `99.21%/100%` shared overlap；
2. production acceleration constant preview 只有 `2.36%/0.88%`；
3. 对 production acceleration 做固定 0.20 s backward-jerk 仍只有 `3.94%/0.88%`，且 RMSE 更差。

因此问题不应再沿“对现有 fitted acceleration 做时间外推”继续调参。下一步必须分离 `DeckMotionEstimator` 内部 CA-KF acceleration 与 0.30 s quadratic-fit override，判断 acceleration 失真来自哪一层 estimator architecture。

## 7. 禁止事项

- 不调 history window；
- 不加 filter/gain/clipping；
- 不修改 production estimator/controller；
- 不运行新 SITL 或 seed2/3；
- future acceleration 继续无 runtime authority；
- dynamic descent/contact 继续禁止。

## 8. 回归

```text
causal-history/jerk unit tests = 6/6 PASS
git diff --check               = PASS
full workspace                 = 499 tests, 0 errors, 0 failures, 0 skipped
```

