# DeckMotion Visual First-Derivative CA Observation Qualification Plan

## 1. 目的

上一阶段冻结：

```text
VISUAL_FIRST_DERIVATIVE_DECK_MOTION_CA_NOT_YET_COVERED
```

本阶段只回答一个未覆盖问题：固定复用历史 direct-visual trailing quadratic derivative，是否能构造足够及时的 deck horizontal velocity，并作为同 sample-time `H_v` observation 注入原 9-state DeckMotion CA，从而通过当前 acceleration RMSE / lag / shared gate。

## 2. 数据边界

只读：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

禁止新 SITL、seed2/3、production estimator/controller 修改、window/grid search、R/Q tuning、smoothing、gain、clipping、extrapolation。

## 3. 固定 candidate D0

完全冻结：

```text
window_s                 = 0.20
minimum_samples          = 6
minimum_fit_span_s       = 0.15
velocity_observation_std = 0.10 m/s
```

对每个 formal visual INPUT k，仅使用 `sample_time <= t_k` 的历史 recorded relative-position INPUT：

```text
v_rel,visual(k)  = trailing quadratic derivative of p_deck-uav
v_deck,visual(k) = v_rel,visual(k) + v_uav,recorded(k)
```

production status 为 INITIALIZED / UPDATED / REINITIALIZED 时，先执行原 position update，再在同一 sample time执行 2D deck-velocity Joseph update；rejected position INPUT 不新增 velocity update。

## 4. Provenance gate

必须继续精确保持：

```text
strict production replay = 622/622 each episode
full-future INNER cohort  = 127 / 114
K0 current RMSE           = 0.3971665641 / 0.3723672141 m/s²
K0 shared                 = 10 / 15
ideal V0 RMSE             = 0.082527282 / 0.085869357 m/s²
ideal V0 lag              = 0.15 / 0.15 s
ideal V0 shared           = 63 / 54
```

Ground Truth 只允许用于 candidate 生成完成后的 source / acceleration scoring。

## 5. Source-quality gate

两个 episode 分别必须满足：

```text
visual deck-velocity coverage >= 95%
future sample usage            = 0
current vector RMSE            <= 0.15 m/s
current vector P95             <= 0.25 m/s
best velocity lag              <= 0.15 s
```

该 gate 与最近 raw-source qualification 的 value-quality 量级保持一致，不根据结果修改。

## 6. Acceleration material-recovery gate

D0 两个 episode 均必须满足与 ideal V0 相同的 frozen gate：

```text
candidate availability >= 95%
future source usage      = 0
acceleration RMSE        <= 0.60 * K0
best acceleration lag    <= 0.15 s
current-ZOH shared       >= 2 * K0 shared
```

## 7. 分类

- `VISUAL_FIRST_DERIVATIVE_CA_OBSERVATION_SUPPORTED_FOR_RUNTIME_SHADOW_DESIGN`
- `VISUAL_FIRST_DERIVATIVE_SOURCE_QUALITY_INSUFFICIENT`
- `VISUAL_FIRST_DERIVATIVE_CA_MATERIAL_RECOVERY_NOT_SUPPORTED`
- `VISUAL_FIRST_DERIVATIVE_CA_OBSERVATION_MIXED`
- `VISUAL_FIRST_DERIVATIVE_CA_OBSERVATION_PROVENANCE_FAILURE`

只有两个 episode 同时通过 source-quality 和 acceleration gate 才允许第一种结论。

## 8. 退出

PASS 只允许下一阶段设计 default-off runtime shadow / estimator integration，不授权 production source switch。FAIL 则关闭基于现有 ArUco relative-position polynomial first derivative 的 estimator-local rescue，不得在同一 frozen Bag 上继续搜 window/filter/R/Q。

Landing Window/state machine、future horizontal twist、relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm 均继续禁止。完成后同步全套事实文档并提交 clean checkpoint。
