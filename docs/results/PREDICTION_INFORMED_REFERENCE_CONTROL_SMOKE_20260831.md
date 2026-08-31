# Prediction-informed Reference Production B1 Safe-altitude Smoke（2026-08-31）

## 1. 目的

本轮首次让显式 tracking mode：

```text
PREDICTION_INFORMED_REFERENCE_FF
```

真实驱动 PX4 safe-altitude horizontal setpoint，用于回答 shadow 几何正确后，单独替换 position reference 是否足以改善动态甲板闭环 tracking/readiness。

本轮仍禁止 relative/final descent、dynamic contact、`NAV_LAND`、automatic Disarm 和 terminal stabilization。

## 2. Production B1 定义

B1 只替换水平 position reference：

```text
6-DoF DeckMotionEstimator future trajectory
+ frozen τ_ref = 0.45 s
→ horizontal position reference
```

以下 B0 数学保持不变：

```text
current TargetStateEstimator deck velocity feedforward
+ current relative-speed damping
+ existing position-target slew/step limits
+ existing velocity/feedforward acceleration limits
```

B1 candidate missing/stale/invalid 时 controller 自动回退到 B0 `PREDICTED_POSITION_VELOCITY_FF` position reference。

## 3. Smoke 数据

```text
/tmp/pirff_control_smoke_20260831/static_s1
/tmp/pirff_control_smoke_20260831/combined_s1
/tmp/pirff_control_smoke_20260831/rigid_body_motion_s1
```

三轮各记录 30 s safe-altitude tracking。

结果：

```text
Safety Gate = 3/3 PASS
Planar Board Gate = 3/3 PASS
```

所有轮次仍保持 descent/contact/penetration/NAV_LAND/Disarm/terminal stabilization 为 0。

## 4. Closed-loop tracking

与冻结 B0 seed1 baseline 对照：

### combined seed1

```text
B0 horizontal RMSE      = 0.4085 m
B1 horizontal RMSE      = 0.4086 m
B0 horizontal P95       = 0.5943 m
B1 horizontal P95       = 0.6028 m

B0 relative-speed RMSE  = 0.4633 m/s
B1 relative-speed RMSE  = 0.4594 m/s
B0 relative-speed P95   = 0.7675 m/s
B1 relative-speed P95   = 0.7900 m/s

B0 error<=0.15 fraction = 5.37%
B1 error<=0.15 fraction = 3.38%
B0 speed<=0.15 fraction = 5.97%
B1 speed<=0.15 fraction = 7.43%

B0 best tracking lag    = 0.45 s
B1 best tracking lag    = 0.25 s
```

### rigid_body_motion seed1

```text
B0 horizontal RMSE      = 0.4194 m
B1 horizontal RMSE      = 0.3963 m
B0 horizontal P95       = 0.6213 m
B1 horizontal P95       = 0.5969 m

B0 relative-speed RMSE  = 0.4660 m/s
B1 relative-speed RMSE  = 0.4294 m/s
B0 relative-speed P95   = 0.8102 m/s
B1 relative-speed P95   = 0.7063 m/s

B0 error<=0.15 fraction = 5.71%
B1 error<=0.15 fraction = 3.85%
B0 speed<=0.15 fraction = 5.44%
B1 speed<=0.15 fraction = 7.90%

B0 best tracking lag    = 0.45 s
B1 best tracking lag    = 0.25 s
```

B1 明显降低了闭环相位 lag，并在 rigid-body 中改善 relative-speed 和一部分 horizontal tracking，但改善不足以形成 Landing Window readiness。

## 5. Landing Window readiness

```text
static_s1:
  window_true_samples = 534
  max satisfied duration = 27.652 s

combined_s1:
  window_true_samples = 0
  max satisfied duration = 0.0 s

rigid_body_motion_s1:
  window_true_samples = 0
  max satisfied duration = 0.0 s
```

combined / rigid 的主要 reject bitmask 仍为：

```text
48  = horizontal error + relative speed
112 = horizontal error + relative speed + tilt
16  = horizontal error
32  = relative speed
```

因此 position-reference-only B1 仍没有解决真正的 Landing Window bottleneck。

## 6. Position target limiter diagnosis

production B1 Bag 中 shadow candidate 与实际 horizontal target 的差异：

```text
combined_s1 candidate→actual target P95 = 0 m
rigid_s1    candidate→actual target P95 = 0 m
```

只有极少启动/切换样本存在非零差异。因此 `max_position_target_speed / step` 不是主要阻塞；candidate 已真实进入 setpoint。

## 7. 阶段结论

冻结为：

```text
POSITION_REFERENCE_ONLY_NOT_SUFFICIENT
TAU_REF_0P45_REMAINS_FROZEN
DO_NOT_RETUNE_LOOKAHEAD_POST_HOC
DO_NOT_EXPAND_POSITION_ONLY_B1_TO_4X3
```

下一允许工作不是放宽 Landing Window，也不是把 `τ_ref` 事后从 0.45 s 改成 smoke 中新的最佳 lag 0.25 s，而是先验证是否能从同一 frozen future-position trajectory 派生一个有证据的 preview velocity feedforward。
