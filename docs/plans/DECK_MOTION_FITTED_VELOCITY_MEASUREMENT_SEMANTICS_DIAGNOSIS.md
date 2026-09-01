# DeckMotion Fitted-Velocity Measurement Semantics Diagnosis Plan

## 1. 目的

上一阶段已经冻结：

```text
VELOCITY_ASSISTED_ACCELERATION_OBSERVER_NOT_SUPPORTED
```

VA0 availability/provenance 为 100%，但 current acceleration RMSE 比 K0 恶化约 4%，best lag 仍为固定 grid 上界 `0.30 s`，shared/full-future 只有 `8.66%/7.02%`。同时 fitted velocity variance diagonal 的 median 约 `0.972 (m/s)^2`，observer NIS 远低于 1。

本阶段只回答一个架构问题：

```text
quadratic-fit fitted velocity 本身是否足够准确且足够低延迟，
而其 reported covariance 是否对真实 velocity error 明显过度保守？
```

该阶段只做 measurement semantics diagnosis，不设计新 observer、不缩放 R。

## 2. 数据边界

只读取同一两个 frozen clean-design control Bag：

```text
combined_s1_control
rigid_body_motion_s1_control
```

禁止：

- seed2/3；
- 新 SITL；
- PRIMARY/其他历史 Bag；
- 事后修改 lag grid 或 calibration threshold；
- Ground Truth 进入 runtime/replay source construction。

## 3. 固定诊断量

对每个 qualifying full-future INNER sample，使用 causal `KINEMATIC_SOURCE` fitted horizontal velocity 与其 reported variance，并与 offline physical deck velocity 对比。

固定报告：

```text
current fitted-velocity vector RMSE/P95/max
fixed lag grid {0,0.05,...,0.30}s velocity RMSE
best lag
per-axis signed bias
reported std median/P95
per-axis normalized squared error = error^2 / variance
1σ / 2σ / 3σ empirical coverage
empirical MSE / mean reported variance ratio
```

不拟合 runtime correction，不输出 tuned covariance scale。

## 4. 预注册分类门

### `FITTED_VELOCITY_SOURCE_ACCURATE_COVARIANCE_OVERCONSERVATIVE`

两个 episode 必须同时：

```text
strict replay provenance PASS
source availability >=95%
future source usage = 0
current velocity vector RMSE <=0.10 m/s
best lag <=0.15 s
2σ per-axis coverage >=99%
empirical MSE / mean reported variance <=0.25 on both horizontal axes
```

该结论只说明：velocity source 本身具备继续 observer-architecture 研究价值，而 reported covariance 对该用途明显过度保守。仍禁止直接使用 Ground-Truth-derived R scale；下一阶段必须设计 online-only measurement-noise semantics。

### `FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED`

若 provenance PASS，且两个 episode 都未满足 source-quality 条件：

```text
current velocity vector RMSE <=0.10 m/s
best lag <=0.15 s
```

则关闭 fitted-velocity-assisted acceleration-observer 路线，转向不依赖该 velocity source 的 acceleration observer redesign。

### `FITTED_VELOCITY_COVARIANCE_NOT_OVERCONSERVATIVE`

若两个 episode source-quality 均通过，但 over-conservative covariance gate 未同时通过，则不允许通过手工缩放 R 救 VA0；转向其他 observer architecture。

### `FITTED_VELOCITY_MEASUREMENT_SEMANTICS_MIXED`

若两个 episode 分类不一致，冻结 mixed，不调门限统一结果。

### `FITTED_VELOCITY_MEASUREMENT_SEMANTICS_PROVENANCE_FAILURE`

若 exact replay、cohort、causal pairing 或 source availability 不成立，先修诊断链。

## 5. Correctness gates

- 复用已有 `KINEMATIC_SOURCE` read-only replay，不新增 production data flow；
- full-future cohort 精确 `127/114`；
- strict replay 保持 `622/622` exact；
- source sample time 不晚于 production query；
- variance finite 且非负；
- lag/calibration/classification regression tests PASS；
- full workspace build/test PASS；
- 完成后同步 result/overview/operations/data provenance/README/next plan 并提交 clean tree。

## 6. 安全边界

- 不修改 fitted covariance 计算；
- 不修改 `kinematic_fit_window_s`；
- 不修改 production estimator/controller；
- 不新增 runtime parameter；
- 不启用 sequence-controller shadow；
- 不修改 Landing Window；
- 不启用 relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm。
