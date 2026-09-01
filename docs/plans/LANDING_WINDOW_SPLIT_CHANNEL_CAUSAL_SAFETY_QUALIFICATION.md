# Landing Window Split-Channel Causal Safety Qualification Plan

## 1. 目标

在不修改 production Landing Window、不生成新 SITL 的前提下，使用 frozen Bags 对两个只增加拒绝的 causal safety guard 做离线资格审查：

1. velocity persistent disagreement guard；
2. position persistent raw-visual consistency guard。

理论与构建说明已先冻结：

```text
docs/reference/LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_GUARD.md
docs/guides/LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_GUARD_BUILD.md
```

## 2. 输入冻结

### Design

```text
results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
```

### Held-out

```text
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

## 3. 冻结参数

不得修改：

```text
horizontal-error threshold = 0.15 m
relative-speed threshold = 0.15 m/s
Reactive Window dwell = 1.00 s
raw marker max age = 0.20 s
fixed-lag history = 0.40 s
w_recent = 1.0841008128249028
w_old = -0.24123558180605872
```

只允许 design-only 选择：

```text
T_v, T_p ∈ {0.10, 0.15, 0.20, 0.25, 0.30} s
```

选择规则固定为：满足 design hard gates 的最大 dwell。

## 4. 执行步骤

### A. evaluator / unit tests

实现：

```text
scripts/evaluate_landing_window_split_channel_causal_safety_guard.py
src/aruco_precision_landing_cpp/test/test_landing_window_split_channel_causal_safety_guard.py
```

不修改 production source。

### B. NEW rigid mandatory replay

验证 production 原 false-open 与 speed-veto 后 horizontal-position false-open 是否都能被对应 persistent channel evidence 拦截。

### C. historical design replay

在 combined_s1 / rigid_s1 上计算每个 dwell 的：

- channel false-open elimination；
- physically-true-safe false-veto；
- candidate availability。

### D. design-only selection

一次性选择 `T_v/T_p`，JSON 明确记录 held-out 未参与 selection。

### E. held-out static/rollpitch

检查：

- candidate availability；
- GT-valid open retention；
- no-new-false-open；
- true-safe false-veto。

### F. held-out dynamic seed2/3

检查 channel-level 与 combined gates。

### G. conclusion

允许结论：

```text
LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_GUARD_SUPPORTED_FOR_SHADOW_DESIGN
LANDING_WINDOW_VELOCITY_CAUSAL_GUARD_NOT_SUPPORTED
LANDING_WINDOW_POSITION_CAUSAL_GUARD_NOT_SUPPORTED
LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_GUARD_NOT_SUPPORTED
```

## 5. Promotion gates

### 每 channel

```text
held-out candidate availability >=95% each episode
held-out new false-open = 0
true-safe false-veto aggregate <=15%
true-safe false-veto per episode <=25%
```

### Combined

```text
NEW rigid augmented false-open = 0
held-out dynamic augmented false-open = 0
GT-valid production-open retention = 100%
true-safe false-veto aggregate <=20%
true-safe false-veto per episode <=30%
```

## 6. 禁止事项

本阶段禁止：

- 重跑 seed；
- 生成新 SITL；
- 调整 safety thresholds；
- 调 fixed-lag coefficients；
- 用 held-out 选择 dwell；
- 使用 Ground Truth 构造 candidate；
- 修改 production Landing Window；
- 恢复 dynamic shadow expansion；
- command authority / descent / contact。

## 7. 阶段完成门

```text
new evaluator + tests complete
qualification conclusion frozen
full workspace tests PASS
diff-check PASS
SYSTEM_OVERVIEW / NEXT_DEVELOPMENT_PLAN / DATA_PROVENANCE / READMEs / OPERATIONS synchronized
stage result committed
working tree clean
```
