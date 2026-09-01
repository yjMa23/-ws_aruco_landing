# DeckMotion Visual First-Derivative Evidence Coverage Audit Plan

## 1. 目的

当前已冻结：

```text
IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED
RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT
DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_NOT_SUPPORTED
```

说明 DeckMotion CA 需要更及时/更密集的 first-derivative information，而当前5 Hz GNSS route不足。仓库又已有 direct visual relative-velocity、Fv fitted velocity、Kv internal velocity等历史负结果。本阶段先审计这些历史证据是否已经在 architecture-level 等价覆盖：

```text
high-rate visual first derivative -> deck horizontal velocity observation -> 9-state DeckMotion CA acceleration RMSE/lag/shared
```

避免重复实验或在同一数据上重新包装失败方法。

## 2. 审计对象

至少检查：

1. `DIRECT_VISUAL_RELATIVE_VELOCITY_NOT_SUPPORTED` 对应脚本/结果；
2. `FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED`；
3. `UNDERLYING_KF_VELOCITY_NOT_SUPPORTED`；
4. `VELOCITY_ASSISTED_ACCELERATION_OBSERVER_NOT_SUPPORTED`；
5. two-bin fixed-lag innovation reconstruction 的输入/目标语义；
6. 任何 visual finite-difference / polynomial / frame-invariant derivative 实现。

## 3. 每条证据必须回答

- 输入是否仅来自 visual/ArUco + PX4 UAV state？
- 输入是 relative velocity 还是 deck velocity？
- sample time / receipt time / history window语义是什么？
- 是否在 visual event rate产生新 first-derivative measurement？
- 是否作为 `H_v` velocity observation注入 9-state DeckMotion CA？
- 是否只替换 controller/TargetStateEstimator current velocity？
- 是否评价 current acceleration RMSE？
- 是否评价 fixed lag-grid best lag？
- 是否评价 current-ZOH shared/full-future feasibility？
- 是否使用和当前 `combined_s1_control + rigid_body_motion_s1_control` 相同 frozen cohort？

## 4. 分类

若已有证据等价覆盖并失败：

```text
VISUAL_FIRST_DERIVATIVE_DECK_MOTION_CA_ALREADY_NOT_SUPPORTED
```

若历史证据只覆盖 velocity/control层，尚未做 DeckMotion CA observation-level test：

```text
VISUAL_FIRST_DERIVATIVE_DECK_MOTION_CA_NOT_YET_COVERED
```

若证据冲突/无法建立语义对应：

```text
VISUAL_FIRST_DERIVATIVE_EVIDENCE_COVERAGE_AMBIGUOUS
```

## 5. 输出与退出

新增只读审计结果：

```text
docs/results/DECK_MOTION_VISUAL_FIRST_DERIVATIVE_EVIDENCE_COVERAGE_AUDIT.md
```

本阶段不改代码、不跑新 SITL、不读取 seed2/3 作为新 design 数据、不新增算法参数。

若分类为 `NOT_YET_COVERED`，下一阶段才允许先保存独立 plan/reference/build，再实现一个最小 frozen-data visual first-derivative -> DeckMotion CA velocity-observation qualification；若 `ALREADY_NOT_SUPPORTED`，停止 estimator-local visual derivative rescue，转向新的非-GNSS sensing/input architecture。

审计完成后同步 SYSTEM_OVERVIEW/NEXT_DEVELOPMENT_PLAN/README等事实源，提交 clean checkpoint。
