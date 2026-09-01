# DeckMotionEstimator KF Acceleration Causal Forecast Diagnosis Theory

## 1. 已知事实

DeckMotionEstimator translation filter 是 9-state constant-acceleration model：

```text
x = [p_N,p_E,p_D,v_N,v_E,v_D,a_N,a_E,a_D]
```

上一阶段 exact production replay 已证明，当前 production `0.30 s` quadratic-fit acceleration `F0` 是主要 current-acceleration error layer，而底层 `K0=x[6:9]` 显著更准确：

```text
combined KF/F0 RMSE ratio = 0.41087
rigid    KF/F0 RMSE ratio = 0.36864
```

但 K0 constant-ZOH 的 actual-vs-source shared-control count 仍只有 `10/127`、`15/114`，所以 current accuracy 改善本身不等价于足够的 future disturbance overlap。

## 2. 为什么仍需要 acceleration evolution

冻结 shared-sequence robustness 证据显示，理想 Ground-Truth disturbance 只需约 `0.20 s` preview 就能达到：

```text
combined = 126/127
rigid    = 114/114
```

因此本阶段不需要 0.55–1.00 s 长期运动预测，只需验证 K0 是否含有足够稳定的短时 acceleration evolution 信息。

## 3. Anchored causal jerk

设当前 production query 时刻为 `t0`，当前 KF acceleration 为 `a0=a_K0(t0)`，只保留 `[t0-0.20,t0]` 内已经发生的 K0 samples。对每个历史点：

```text
dt_i = t_i - t0
y_i  = a_K0(t_i) - a0
```

使用过当前点的固定最小二乘直线：

```text
y_i ≈ j * dt_i
j_hat = (Σ dt_i y_i) / (Σ dt_i²)
```

该形式相对普通带截距线性拟合有一个关键性质：

```text
a_forecast(t0) = a0
```

因此候选不会为了拟合历史而改变已经获得正证据的 K0 current state。未来：

```text
a_forecast(t0+τ) = a0 + j_hat τ
```

只评估 `τ=0/0.05/0.10/0.15 s`，之后保持末值到 1 s LP horizon。

## 4. Causality

forecast source 只能来自 formal replay 中在当前 control query 之前已经存在的 `ACCEL_SOURCE` records。排序与选择使用 recorded production sequence/publish/query provenance，不允许使用 rosbag cross-topic timestamp 推断 callback order。

Ground Truth 完全不参与：

- K0 history selection；
- jerk estimation；
- forecast generation；
- source availability 判定。

Ground Truth 只在 forecast 固定后用于 offline error scoring 和 actual-vs-forecast shared-control-set LP。

## 5. 为什么固定 0.20 s history

`0.20 s` 不是本阶段重新搜索得到的参数，而来自此前已冻结的 shared-sequence minimum robust preview scale：`SH80=SH90=0.20 s`。本阶段直接把同一物理时间尺度作为 causal derivative history，避免在两个 design Bag 上继续 window tuning。

minimum `4` samples 与 minimum span `0.15 s` 只用于避免退化的 slope estimate；不允许在结果后调整。

## 6. 与已失败 production backward-jerk 的区别

此前失败的 `CAUSAL_0P20S_JERK_FORECAST_NOT_SUPPORTED` 使用 production-selected F0 acceleration history；F0 已被下一阶段 diagnosis 证明本身受到 quadratic-fit override 主导误差影响。

本阶段只回答一个新的、严格限定的问题：

```text
在更准确的 underlying K0 source 上，同样完全因果的短时 acceleration trend 是否可用？
```

因此它不是对已失败 F0 history 参数的调优，也不允许回头修改 F0 history window/gain/filter。

## 7. Promotion 语义

KJ1 必须不仅降低 forecast RMSE，还要恢复 actual-vs-forecast **同一 legal control sequence** 的交集。`shared/full-future >=80%` 是进入后续 shadow sequence design 的最低结构门；只降低 RMSE 或只提高少量 shared count 均不构成 runtime-control justification。

即使通过，本阶段仍只说明：

```text
K0 history contains enough causal 0.20 s disturbance information
for a later default-off safe-altitude shadow design.
```

它不说明 production `make_estimate()` 应切换 source，也不说明 dynamic descent 已安全。
