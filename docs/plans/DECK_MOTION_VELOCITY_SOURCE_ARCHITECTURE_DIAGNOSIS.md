# DeckMotion Velocity Source Architecture Diagnosis Plan

## 1. 目的

上一阶段冻结：

```text
FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED
```

quadratic-fit fitted velocity 在两个 design episode 的 current RMSE=`0.24780/0.24053 m/s`，虽 best lag=`0.15/0.10 s`，但远高于 `0.10 m/s` source-quality gate；reported covariance 又明显 over-conservative。fitted-velocity-assisted observer 路线因此关闭。

本阶段只回答：

```text
DeckMotionEstimator underlying 9-state CA-KF velocity state
是否显著优于当前 quadratic-fit velocity source？
```

不设计新 observer、不切 production source。

## 2. 唯一比较

### Fv：当前 quadratic-fit velocity

```text
v_F = fitted_deck_velocity_ned_mps
```

上一阶段 baseline 必须精确复现：

```text
current RMSE = 0.2478004196 / 0.2405298103 m/s
best lag     = 0.15 / 0.10 s
```

### Kv：underlying CA-KF velocity

只新增只读 diagnostic getter：

```text
translation_state_[3:6]
translation_covariance_[3:6,3:6] diagonal
```

不得改变 `make_estimate()` source selection。

## 3. 数据边界

只读取：

```text
combined_s1_control
rigid_body_motion_s1_control
```

禁止：

- seed2/3；
- 新 SITL；
- PRIMARY/其他 Bag；
- 修改 Kalman noise；
- 修改 fit window；
- 任何 runtime source switch。

## 4. Scoring

同一 full-future INNER cohort `127/114` 上报告：

```text
Fv/Kv availability
Fv/Kv current vector RMSE/P95/max
Fv/Kv fixed lag-grid {0,0.05,...,0.30}s best lag
Kv/Fv current RMSE ratio
Kv covariance diagonal summary
Kv per-axis covariance coverage/MSE ratio (diagnostic only)
```

Ground Truth 只用于 offline scoring。

## 5. 预注册分类门

### `UNDERLYING_KF_VELOCITY_DOMINATES_FITTED_VELOCITY`

两个 episode 必须同时：

```text
strict replay provenance PASS
Kv availability >=95%
future usage = 0
Kv current RMSE <=0.75 * Fv current RMSE
Kv current RMSE <=0.15 m/s
Kv best lag <=0.15 s
```

只有该结论允许下一阶段研究“基于 Kv history/innovation 的 acceleration observer”，仍不授权 production source switch。

### `UNDERLYING_KF_VELOCITY_NOT_SUPPORTED`

若 provenance PASS 且两个 episode 均未通过完整 dominance gate，关闭现有 DeckMotionEstimator velocity-source 路线，转向 position-innovation / dedicated acceleration-state observer redesign。

### `VELOCITY_SOURCE_ARCHITECTURE_MIXED`

一场景通过、一场景失败则冻结 mixed，不通过参数调整统一结果。

### `VELOCITY_SOURCE_ARCHITECTURE_PROVENANCE_FAILURE`

若 Fv baseline、cohort、replay/source pairing 不能精确复现，先修诊断链。

## 6. Correctness gates

- 只增加 const read-only Kv velocity/covariance getter；
- replay 新增独立 read-only query，不改变既有 P/C/G/A/K record；
- Fv baseline 精确复现上一阶段结果；
- full-future cohort exact `127/114`；
- strict replay `622/622` exact；
- parser/source/lag/classification regression PASS；
- full workspace build/test PASS；
- 完成后同步结果、overview、operations、data provenance、README 与 next plan，并提交 clean checkpoint。

## 7. 安全边界

- 不修改 production velocity/acceleration source selection；
- 不修改 controller/Landing Window/state machine；
- 不新增 runtime ROS topic/parameter；
- 不启用 sequence-controller shadow；
- 不启用 future horizontal twist；
- 不启用 relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm。
