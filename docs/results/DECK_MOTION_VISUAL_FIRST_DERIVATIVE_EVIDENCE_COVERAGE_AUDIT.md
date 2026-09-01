# DeckMotion Visual First-Derivative Evidence Coverage Audit

## 1. 冻结结论

```text
VISUAL_FIRST_DERIVATIVE_DECK_MOTION_CA_NOT_YET_COVERED
```

仓库已有多条 visual/velocity 相关负结果，但没有一条在 architecture-level 等价验证：

```text
high-rate visual first derivative
-> deck horizontal velocity measurement
-> H_v update into the existing 9-state DeckMotion CA
-> acceleration RMSE / lag-grid / current-ZOH shared gate
```

因此不能把历史 `DIRECT_VISUAL_RELATIVE_VELOCITY_NOT_SUPPORTED`、Fv/Kv、VA0 或 two-bin fixed-lag reconstruction 直接当成当前 V0 velocity-observation architecture 的等价负证据。

本阶段只做只读证据/代码语义审计；未生成新 SITL、未读取 seed2/3 作为新 design 数据、未修改 production code。

## 2. Evidence coverage matrix

| Evidence | Input / output | Timing / history | Injected as 9-state CA `H_v`? | Acc RMSE | lag-grid | current-ZOH shared | Architecture-equivalent? |
|---|---|---|---|---:|---:|---:|---|
| Direct visual relative velocity | trailing quadratic derivative of frame-aligned visual `p_deck-p_uav`; output is **relative velocity** | visual sample time; window grid 0.15–0.60 s, historical best around 0.20 s | **No** | No | No | No | **No** |
| Fitted velocity Fv | DeckMotion quadratic-fit **deck velocity** source | estimator kinematic-history fit | **No**; source was scored directly | No | velocity lag only | No | **No** |
| Underlying CA-KF velocity Kv | velocity state of the existing position-only 9-state CA | production CA posterior | **No independent first-derivative measurement** | No | velocity lag only | No | **No** |
| VA0 | Fv measurement into separate 2-state `[v,a]` observer | causal fitted velocity + reported variance | **No**; separate observer, not original 9-state CA | Yes | Yes | Yes | **No** |
| Two-bin fixed-lag innovation reconstruction | accepted estimator velocity innovations -> reconstructed **relative velocity correction** | 0.40 s accepted-event history, two bins | **No**; only copied MPC current relative-velocity input | No DeckMotion CA acceleration test | No | command-level sequential replay | **No** |
| Ideal V0 | GT deck velocity value at each visual sample | same sample time | **Yes** | Yes | Yes | Yes | **Yes, but oracle-only positive upper bound** |

## 3. Direct visual relative-velocity evidence

`analyze_direct_relative_velocity_estimator.py` explicitly differentiates the already frame-aligned DeckMotion estimator input:

```text
relative_position = p_deck - p_uav
```

with a trailing quadratic fit. The candidate is:

```text
v_rel,visual = d/dt(relative_position_xy)
```

not deck velocity. Historical selection used a window grid:

```text
0.15, 0.20, 0.30, 0.40, 0.50, 0.60 s
```

and evaluated only relative-velocity error/P95 against physical `v_deck-v_uav`. Historical best around 0.20 s had about 98.6% coverage and worst P95 about `0.274 m/s` versus production about `0.278 m/s`, only about 1.3% improvement, producing:

```text
DIRECT_VISUAL_RELATIVE_VELOCITY_NOT_SUPPORTED
```

This is relevant negative evidence about the raw visual derivative quality, but it did not test:

```text
v_deck,visual = v_rel,visual + v_uav,recorded
```

as a velocity observation in the existing 9-state DeckMotion CA. It also did not score DeckMotion acceleration RMSE, acceleration lag-grid or current-ZOH shared feasibility.

## 4. Fv / Kv evidence

### Fv

Frozen result:

```text
FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED
```

combined/rigid current RMSE:

```text
0.24780 / 0.24053 m/s
```

best velocity lag:

```text
0.15 / 0.10 s
```

Fv is a deck-velocity source, but the measurement-semantics stage directly scored the source. It did not inject Fv into the existing 9-state CA as an independent `H_v` measurement.

### Kv

Frozen result:

```text
UNDERLYING_KF_VELOCITY_NOT_SUPPORTED
```

combined/rigid current RMSE:

```text
0.19697 / 0.19519 m/s
```

Kv is the velocity state of the same position-only CA whose acceleration lag is under diagnosis. It is therefore not an independent high-rate first-derivative observation and cannot answer whether adding a new visual derivative measurement breaks the lag.

## 5. VA0 evidence

Frozen result:

```text
VELOCITY_ASSISTED_ACCELERATION_OBSERVER_NOT_SUPPORTED
```

VA0 did score acceleration RMSE, lag and shared-control overlap, but its architecture is:

```text
Fv -> separate [velocity, acceleration] white-jerk observer
```

with the fitted source reported covariance. It is not:

```text
visual first derivative -> H_v update -> original 9-state [p,v,a] CA
```

The distinction is material because ideal V0 subsequently proved that the original 9-state CA has strong acceleration headroom when supplied with a timely velocity observation.

## 6. Two-bin fixed-lag innovation reconstruction

Frozen positive result:

```text
FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN
```

Its model is:

```text
S_recent = sum(accepted velocity innovations), age <=0.20 s
S_old    = sum(accepted velocity innovations), 0.20<age<0.40 s
Delta v  = w_recent*S_recent + w_old*S_old
v_rel,recon = v_rel,production + Delta v
```

The resulting value is used in copied Relative-MPC current relative-velocity input. It never acts as a DeckMotion CA velocity measurement and does not produce a new DeckMotion acceleration source. Therefore it also does not cover the present architecture question.

## 7. Why a new minimal qualification is justified

The evidence now separates three facts:

1. **Information architecture upper bound is positive**: ideal same-sample V0 reduces acceleration RMSE to `0.08253/0.08587 m/s²`, lag to `0.15/0.15 s`, shared to `63/54`.
2. **5 Hz GNSS route is closed**: even ideal-value arrival update and causal OOS replay leave lag at `0.25–0.30 s` / `0.30 s`.
3. **Historical visual derivatives have not been tested in the V0 architecture**: direct visual derivative was evaluated as relative velocity; Fv/Kv/VA0/two-bin use different state/output architectures.

Therefore one additional frozen-data experiment is scientifically non-redundant:

```text
fixed historical visual derivative formula
-> convert to deck velocity with recorded UAV velocity
-> same visual-sample 2D velocity update into production-equivalent 9-state CA
-> evaluate the exact V0 acceleration RMSE/lag/shared gates
```

## 8. Next-stage constraints

The next stage may proceed only after saving independent plan/reference/build docs. To avoid tuning on the current design cohort, it should reuse the previously evaluated direct-visual formula with a **single pre-registered 0.20 s trailing quadratic window** and minimum 6 visual samples; no window grid, smoothing, gain, clipping or R/Q search is allowed.

Ground Truth remains scoring-only. The candidate deck velocity must be formed only from causal recorded inputs:

```text
v_deck,visual = d/dt(p_deck-p_uav)_visual + v_uav,recorded
```

If this source fails the frozen source-quality and V0-style acceleration gate, simple visual polynomial first-derivative rescue should close. If it passes both design episodes, only then may a separately documented default-off runtime shadow be considered.

Dynamic descent/contact, Landing Window hard source changes, future horizontal twist, `NAV_LAND` and automatic Disarm remain forbidden.

## 9. 回归与交付

```text
git diff --check = PASS
full workspace   = 513 tests, 0 errors, 0 failures, 0 skipped
```

本阶段没有新增 runtime code、ROS topic、YAML 参数或 estimator/controller 行为；测试总数保持上一 fixed-lag/OOS 阶段的 513。
