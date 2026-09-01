# Dynamic Readiness Causal Acceleration-Evolution Diagnosis Plan

## 1. 背景与目标

online predictor 0.20 s acceleration qualification 已冻结：

```text
ONLINE_0P20S_ACCELERATION_FORECAST_CONTROL_OVERLAP_NOT_SUPPORTED
```

问题不是 trajectory coverage，而是 production acceleration 在 0.20 s 内保持常值，pooled vector error 约 `0.99–1.03 m/s²`，actual-vs-online shared/full-future 仅 `2.36%/0.88%`；与此同时 perfect 0.20 s GT prefix 可达到 `99.21%/100%`。

本阶段只回答一个最小问题：

```text
仅使用已经在线可得的 production trajectory acceleration 历史，
加入一个固定 0.20 s backward jerk estimate，
能否恢复足够的 0.20 s acceleration evolution 与 shared-control overlap？
```

不运行新 SITL、不修改 production estimator/controller。

## 2. 数据边界

只读取：

```text
combined_s1_control
rigid_body_motion_s1_control
```

主 cohort 必须精确复现：

```text
combined full-future INNER = 127
rigid full-future INNER    = 114
```

禁止读取 seed2/3 或其他 scenario 调参数。

## 3. 冻结 candidate

### E0：production acceleration ZOH

当前 `/landing/deck_motion_shadow/trajectory` 的 current horizontal acceleration，整个 0.20 s 保持常值。必须复现上一阶段：

```text
shared = 3/127, 1/114
```

### E1：0.20 s causal jerk extrapolation

对 control query 时刻 `t`：

1. `a0` = 最新 causal production trajectory 在 `t` 的 horizontal acceleration；
2. `a_prev` = 在 `t-0.20 s` 已 causal 可得的 latest trajectory acceleration；
3. 使用实际 origin/query time 差 `Δt`，要求：

```text
0.17 s <= Δt <= 0.23 s
```

4. 冻结 jerk：

```text
j_hat = (a0 - a_prev) / Δt
```

5. forecast：

```text
a_hat(t+τ) = a0 + j_hat * τ, τ={0,0.05,0.10,0.15}s
```

6. `τ>=0.20 s` 继续 ZOH `τ=0.15 s` 的最后 forecast acceleration，与前一阶段 preview semantics 保持一致。

禁止 clipping、filter、gain、bias correction、jerk limit 或 window search。

## 4. 必报指标

每场景分别报告：

```text
E1 availability
Δt distribution
jerk norm distribution
0/0.05/0.10/0.15 s acceleration vector error RMSE/P95
pooled error RMSE/P95
actual-vs-E1 shared feasible count/fraction
```

并报告 E1 相对 E0：

```text
pooled acceleration RMSE ratio
shared overlap increase
```

## 5. 预注册 gate

provenance 必须：

```text
full-future cohort = exact 127/114
E0 shared = exact 3/1
E1 availability >=95% each episode
future-published history usage = 0
nonfinite = 0
```

### `CAUSAL_0P20S_JERK_FORECAST_SUPPORTED_FOR_SHADOW_SEQUENCE_DESIGN`

必须同时：

```text
E1 shared/full-future >=80% combined
E1 shared/full-future >=80% rigid
E1 pooled acceleration RMSE < E0 pooled RMSE in both episodes
```

### `CAUSAL_0P20S_JERK_FORECAST_NOT_SUPPORTED`

若 provenance PASS 但上述任一 gate 失败，停止该简单 trajectory-history jerk route；不得调 history window、filter、gain 或 clipping 救结果。

### `CAUSAL_0P20S_JERK_FORECAST_PROVENANCE_FAILURE`

若 cohort/E0 baseline/causality/availability 不复现，先修 evaluator，不输出模型结论。

## 6. 禁止事项

- 不运行新 SITL；
- 不修改 `kinematic_fit_window_s=0.30 s`；
- 不修改 production estimator；
- 不调 jerk window；
- 不使用 GT 做 jerk estimate；
- 不改变 `0.15/0.15/1.00` readiness 门；
- 不改变 `1.5/0.25` acceleration/slew limits；
- 不启用 future horizontal acceleration/twist production authority；
- 不启用下降/contact。

## 7. 后续边界

只有 E1 gate PASS，才允许另立 default-off safe-altitude shadow sequence controller 的理论/构建计划。若 FAIL，关闭简单 production-acceleration-history route，下一步回到 deck acceleration estimator architecture，而不是继续窗口调参。
