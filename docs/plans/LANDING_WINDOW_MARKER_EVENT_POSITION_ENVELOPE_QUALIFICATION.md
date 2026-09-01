# Landing Window Accepted-Marker Position Envelope Qualification Plan

## 1. 目标

在不修改 production Landing Window、不生成新 SITL 的前提下，资格审查 accepted-marker causal max-envelope position guard，并在它单独通过后与已冻结的 velocity persistent guard 组合做离线 replay。

理论与构建说明：

```text
docs/reference/LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD.md
docs/guides/LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_BUILD.md
```

## 2. 已冻结前提

Velocity channel 不重新设计：

```text
T_v = 0.20 s
history = 0.40 s
w_recent = 1.0841008128249028
w_old = -0.24123558180605872
```

Position channel：

```text
raw marker max age = 0.20 s
causal max-envelope W_env = 0.10 s
horizontal-error threshold = 0.15 m
position persistence T_p ∈ {0.10,0.15,0.20,0.25,0.30} s
Reactive Window dwell = 1.00 s
```

`W_env`、threshold、marker age、velocity guard 参数均禁止在本阶段调整。

## 3. 输入冻结

### Design

```text
results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
```

PRIMARY mandatory target 是 direct speed-veto 后已经冻结的 horizontal-error false-open：

```text
open_time ~= 1788229560.994 s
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

held-out 不得参与 `T_p` 选择。

## 4. 执行顺序

### A. 实现 offline evaluator/tests

新增：

```text
scripts/evaluate_landing_window_marker_event_position_envelope_guard.py
src/aruco_precision_landing_cpp/test/test_landing_window_marker_event_position_envelope_guard.py
```

只复用 existing split-channel replay/score helpers，不修改 production C++/YAML/launch。

### B. PRIMARY mandatory replay

先确认：

- marker event latest-before pairing causal；
- event envelope availability；
- `W_env=0.10 s` 是否桥接此前约 `0.14/0.16 m` 交替；
- position envelope evidence 是否能在 frozen horizontal false-open dwell 内形成至少一个 frozen `T_p` 的 persistent hit。

### C. Design-only dwell selection

对每个：

```text
T_p = 0.10 / 0.15 / 0.20 / 0.25 / 0.30 s
```

计算：

- mandatory false-open hit；
- candidate availability；
- design physically-true-safe false-veto aggregate/per-episode；
- pass/fail。

只保留满足 hard gates 的 dwell，并选择最大值。

### D. Held-out position promotion

固定 selected `T_p` 后，六个 held-out episode 检查：

```text
candidate availability >=95% each
augmented false-open = 0
true-safe false-veto aggregate <=15%
true-safe false-veto per episode <=25%
```

### E. Combined replay

只有 position 单独 PASS 后，使用：

```text
velocity T_v = 0.20 s
position selected T_p
```

检查：

```text
NEW rigid augmented false-open = 0
held-out dynamic augmented false-open = 0
GT-valid production-open retention = 100%
combined true-safe false-veto aggregate <=20%
combined true-safe false-veto per episode <=30%
```

## 5. 允许结论

PASS：

```text
LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_SUPPORTED_FOR_SHADOW_DESIGN
```

FAIL：

```text
LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED
```

若 position 没有 design dwell 通过，combined promotion 直接阻塞。

## 6. 禁止事项

本阶段禁止：

- 新 SITL / 重跑 seed；
- 修改 production Landing Window；
- 改 `0.15 m` / `1.00 s`；
- 调 `W_env=0.10 s`；
- 调 marker max age；
- 改 T_p grid；
- 重调 velocity `T_v=0.20 s` 或 fixed-lag coefficients；
- 用 held-out 选择任何参数；
- 用 Ground Truth 构造 candidate；
- command authority / descent / contact。

## 7. 阶段完成门

```text
qualification conclusion frozen
full workspace regression PASS
git diff --check PASS
SYSTEM_OVERVIEW / NEXT_DEVELOPMENT_PLAN / DATA_PROVENANCE / READMEs / OPERATIONS synchronized
result committed
working tree clean
```
