# DeckMotionEstimator Acceleration Source Architecture Diagnosis

## 1. 冻结结论

本阶段严格按预注册计划，只在既有两个 active-control seed1 design Bag 上增加 read-only estimator/replay diagnostics；未运行新 SITL、未读取 seed2/3、未修改 production `estimate()/predict()`、ROS topic、YAML、controller、Landing Window 或 state machine。

冻结结论：

```text
QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR
```

即当前约 `1 m/s²` 的 horizontal acceleration error 主要由 `0.30 s` quadratic-fit override 引入；underlying 9-state constant-acceleration Kalman state 的 acceleration 在两个场景都显著更准确。该结论只授权下一轮 **K0-based causal forecast diagnosis**，不授权把 KF acceleration 直接切入 production。

## 2. 数据与 replay provenance

唯一输入：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

DeckMotionEstimator replay 对两个 episode 均达到：

```text
production trajectory origins = 622 / 622
paired replay origins         = 622 / 622
strict state equivalence      = PASS
mapped sample-time error      = 0
estimator event-ordering gate = PASS
```

新的 `ACCEL_SOURCE` replay query 只读取：

```text
fit_valid
K0 = translation_state_[6:9]
F0 = fitted_deck_acceleration_ned_mps2
selected = production estimate acceleration
```

在 qualifying cohort 中两场景 source availability=`100%`、fit-valid=`100%`、source/runtime pairing mismatch=`0`、selected-vs-production prediction mismatch=`0`、selected-vs-fitted mismatch=`0`、nonfinite=`0`。

## 3. 冻结 cohort 与 F0 baseline reproduction

full-future INNER cohort 精确复现：

```text
combined_s1_control          = 127
rigid_body_motion_s1_control = 114
```

F0 current-acceleration ZOH shared feasible count 也精确复现上一阶段：

```text
combined = 3 / 127
rigid    = 1 / 114
```

因此本阶段比较建立在同一数据、同一 event ordering、同一 control constraints 上，不存在换 cohort 或 baseline drift。

## 4. Current horizontal acceleration accuracy

### combined_s1_control

| source | mean / m/s² | RMSE / m/s² | P95 / m/s² | max / m/s² |
| --- | ---: | ---: | ---: | ---: |
| F0 quadratic fit / production selected | 0.9133 | 0.9667 | 1.2896 | 1.4541 |
| K0 underlying CA-KF | 0.3636 | 0.3972 | 0.6309 | 0.6867 |

```text
KF_RMSE_ratio = 0.41087
F0 shared     = 3 / 127
K0 shared     = 10 / 127
```

mean direction cosine 也从 F0 `0.4199` 提升到 K0 `0.7008`。

### rigid_body_motion_s1_control

| source | mean / m/s² | RMSE / m/s² | P95 / m/s² | max / m/s² |
| --- | ---: | ---: | ---: | ---: |
| F0 quadratic fit / production selected | 0.9553 | 1.0101 | 1.3748 | 1.4435 |
| K0 underlying CA-KF | 0.3356 | 0.3724 | 0.6273 | 0.6792 |

```text
KF_RMSE_ratio = 0.36864
F0 shared     = 1 / 114
K0 shared     = 15 / 114
```

mean direction cosine从 F0 `0.4489` 提升到 K0 `0.7535`。

## 5. 预注册 gate 判定

冻结 promotion gate 要求两场景同时满足：

```text
KF availability >= 95%
KF_RMSE_ratio <= 0.75
K0 current-ZOH shared count > F0 shared count
```

实际：

```text
availability = 100% / 100%
RMSE ratio   = 0.41087 / 0.36864
shared       = 3 -> 10 / 1 -> 15
```

全部通过，因此冻结：

```text
QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR
```

## 6. 解释与边界

该结果支持以下因果定位：

1. `DeckMotionEstimator` 底层 CA-KF acceleration state 并未表现出与 production selected acceleration 同等级的约 `1 m/s²` error；
2. `0.30 s` quadratic position fit 对 velocity/acceleration 的 production override 是当前 acceleration accuracy 的主要退化层；
3. 但 K0 current-ZOH shared coverage 仍只有 `10/127`、`15/114`，远低于 sequence-controller promotion 所需覆盖，因此**不能直接把 K0 当作 runtime disturbance forecast**；
4. 下一步只能在 replay/offline 中验证 K0 的固定、预注册 causal 0.20 s acceleration-evolution forecast；若仍不能获得足够 actual-vs-forecast shared overlap，则进入 acceleration estimator architecture redesign。

继续禁止：

- 直接改 production `make_estimate()` source selection；
- 改 `kinematic_fit_window_s`、Kalman process/measurement noise 来救结果；
- Ground Truth 进入 runtime；
- future horizontal acceleration/twist production authority；
- 修改 `0.15 m / 0.15 m/s / 1.00 s` Landing Window 门；
- dynamic relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm。

## 7. 可复现命令

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
source install/setup.bash
python3 scripts/diagnose_deck_motion_acceleration_source_architecture.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

该脚本在 promotion 结论成立时返回 `0`；其他冻结分类返回非零，以避免负结论被误当成 promotion。

## 8. 回归

```text
git diff --check = PASS
new Python contract tests = 6/6 PASS
full workspace build = PASS
full workspace test = 501 tests, 0 errors, 0 failures, 0 skipped
```
