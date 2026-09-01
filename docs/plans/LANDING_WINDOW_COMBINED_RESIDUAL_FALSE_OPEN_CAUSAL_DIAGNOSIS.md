# Landing Window Combined Residual False-Open Causal Diagnosis Plan

## 1. 目标

只使用现有 frozen PRIMARY NEW rigid Bag，诊断 frozen velocity persistent guard (`T_v=0.20 s`) 与 marker-event position envelope (`W_env=0.10 s`, diagnostic `T_p=0.30 s`) 组合后仍出现的两次 residual false-open。

本阶段不设计新 guard、不调任何阈值或 dwell、不生成新 SITL。

## 2. 输入冻结

唯一 PRIMARY Bag：

```text
results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag
```

已冻结 residual transitions：

```text
~1788229566.494 s : gt_horizontal_error_exceeded
~1788229569.144 s : gt_relative_speed_exceeded
```

已冻结 candidate 语义：

```text
velocity:
  fixed-lag history = 0.40 s
  w_recent = 1.0841008128249028
  w_old = -0.24123558180605872
  T_v = 0.20 s

position:
  marker max age = 0.20 s
  W_env = 0.10 s
  T_p = 0.30 s   # diagnostic selected design dwell only
```

注意：`T_p=0.30 s` 仍没有运行授权；这里只用于复现 residual replay。

## 3. 每个 residual false-open 的固定诊断窗口

对每个 transition 固定分析：

```text
[t_open - 1.25 s, t_open + 0.25 s]
```

核心 1.00 s scoring dwell 仍为：

```text
[t_open - 1.00 s, t_open]
```

不得事后移动窗口。

## 4. 必须对齐的 causal channels

### A. Production decision

- production horizontal error；
- production relative speed；
- reject mask；
- recorded/augmented Landing Window state；
- original non-target rejects。

### B. Position evidence

- accepted raw marker relative-position error；
- `W_env=0.10 s` envelope；
- position disagreement evidence；
- `T_p=0.30 s` persistent flag；
- latest marker age。

### C. Velocity evidence

- fixed-lag reconstructed relative speed；
- baseline relative speed；
- velocity disagreement evidence；
- `T_v=0.20 s` persistent flag；
- history availability/latest age。

### D. Source attribution

分别重建：

```text
position:
  deck estimated position error vs GT
  PX4 UAV position error vs GT

velocity:
  deck estimated velocity error vs GT
  PX4 UAV velocity error vs GT
```

并检查 relative state reconstruction error。

### E. Estimator timing/history

- TargetStateEstimator replay status；
- receipt-sample age；
- latest update age；
- accepted velocity correction history；
- marker event cadence；
- control query cadence。

## 5. 固定问题

必须回答：

1. 两次 residual false-open 是否由同一 TargetStateEstimator phase/state error 驱动？
2. position residual 中 envelope 为什么没有保持 veto：candidate 本身变 safe，还是 persistence 被 evidence dropout 重置？
3. speed residual 中 fixed-lag persistent guard 为什么没有保持 veto：candidate 本身变 safe，还是 history/evidence unavailable？
4. deck-state error 与 PX4 UAV-state error 谁主导每次 failure？
5. residual transition 是否只是“前一 veto 延迟开窗后暴露下一独立 unsafe phase”，而不是同一错误持续迁移？

## 6. 预注册分类

只能冻结以下之一：

```text
COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR
GUARD_EVIDENCE_PERSISTENCE_DROPOUT
ALTERNATING_INDEPENDENT_CHANNEL_FALSE_SAFE
PX4_UAV_STATE_DOMINANT_RESIDUAL
MULTI_FACTOR_RESIDUAL_FALSE_OPEN
ROOT_CAUSE_NOT_IDENTIFIED
```

### COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR

两次 residual 的对应 channel 都满足：

```text
deck state error median >= 1.5 * UAV state error median
and deck error > UAV error in >=70% samples
```

且 guard candidate 与 GT unsafe direction/size mismatch 可由 deck state error解释。

### GUARD_EVIDENCE_PERSISTENCE_DROPOUT

至少一次 residual dwell 中：

```text
candidate would be unsafe in >=70% available samples
but persistent flag is false because evidence repeatedly resets / becomes unavailable
```

### ALTERNATING_INDEPENDENT_CHANNEL_FALSE_SAFE

position residual 与 speed residual 的主导 source/classification 不同，且不存在共同 timing/history reset。

### PX4_UAV_STATE_DOMINANT_RESIDUAL

对应 residual 的 UAV state error 满足同样 `1.5× + 70%` dominance rule。

其他混合情形用 `MULTI_FACTOR_RESIDUAL_FALSE_OPEN`；证据不足用 `ROOT_CAUSE_NOT_IDENTIFIED`。

## 7. 输出

新增：

```text
scripts/diagnose_landing_window_combined_residual_false_open.py
src/aruco_precision_landing_cpp/test/test_landing_window_combined_residual_false_open.py
docs/results/LANDING_WINDOW_COMBINED_RESIDUAL_FALSE_OPEN_CAUSAL_DIAGNOSIS.md
```

输出 JSON 必须包含：

- 两个 residual transition；
- 各自 1 s dwell 的 online/GT/candidate metrics；
- evidence/persistence coverage；
- deck-vs-UAV source attribution；
- timing/history availability；
- frozen classification。

## 8. 禁止事项

本阶段禁止：

- 新 SITL / 重跑 seed；
- 修改 production C++/YAML/launch；
- 改 `0.15 m / 0.15 m/s / 1.00 s`；
- 改 `W_env=0.10 s`；
- 改 diagnostic `T_p=0.30 s`；
- 改 frozen `T_v=0.20 s` 或 fixed-lag coefficients；
- 新增 candidate margin/threshold/filter；
- command authority / descent / contact；
- Ground Truth 进入 candidate construction。

## 9. 阶段完成门

```text
classification frozen
full workspace regression PASS
git diff --check PASS
SYSTEM_OVERVIEW / NEXT_DEVELOPMENT_PLAN / DATA_PROVENANCE / READMEs / OPERATIONS synchronized
result committed
working tree clean
```
