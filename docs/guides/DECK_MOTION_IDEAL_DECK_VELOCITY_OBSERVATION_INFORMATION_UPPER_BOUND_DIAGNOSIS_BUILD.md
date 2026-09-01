# DeckMotion Ideal Deck-Velocity Observation Information Upper-Bound Diagnosis — Build & Validation

## 1. 目标

只实现 offline ideal deck-velocity observation scorer，比较 V0/V1/V2 三个固定信息架构候选；不修改 production estimator/controller。

## 2. 输入

仅：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

依赖既有：

```text
scripts/diagnose_deck_motion_uav_origin_input_consistency.py
scripts/diagnose_deck_motion_ideal_relative_position_information.py
scripts/dynamic_physical_truth.py
scripts/diagnose_deck_motion_kf_acceleration_temporal_error_structure.py
```

不新增外部依赖。

## 3. 新 scorer

新增：

```text
scripts/diagnose_deck_motion_ideal_deck_velocity_observation_information.py
```

优先复用：

- production C++ replay；
- Python production-CA replay；
- ideal relative-position / ideal UAV velocity input construction；
- frozen cohort / lag / shared-feasibility scorer；
- U1/U2 cross-stage provenance constants。

## 4. Replay 扩展

新增 offline CA replay helper，只增加 horizontal velocity measurement update：

```text
H_v selects state indices 3,4
R_v = sigma_v^2 I2
```

使用 Joseph-form covariance update。

每个 accepted sample：

```text
position process/update -> velocity update at same sample time
```

`INITIALIZED` / `REINITIALIZED` 后同 sample velocity update；rejected sample不做 velocity update。

不得做额外 propagation。

## 5. Ideal deck velocity

直接读取 physical deck truth velocity，按 header time线性插值到 formal INPUT sample time。

必须：

```text
coverage = 100%
extrapolation = 0
nonfinite = 0
```

## 6. 固定 replay candidates

```text
V0: recorded position + recorded UAV + production position R
    + ideal deck velocity, sigma_v=0.10 m/s

V1: ideal position + ideal UAV + production position R
    + ideal deck velocity, sigma_v=0.10 m/s

V2: ideal position + ideal UAV + production position R
    + ideal deck velocity, sigma_v=1e-6 m/s
```

不得运行其它 sigma_v。

同时重放上一阶段 U1/U2，不加 velocity observation，仅用于 cross-stage provenance。

## 7. Scoring

沿用：

```text
full-future INNER = 127 / 114
lag grid = 0.00,0.05,...,0.30 s
```

material gate：

```text
availability >= 0.95
future usage = 0
current RMSE/K0 <= 0.60
best lag <= 0.15 s
shared >= 20 / 30
```

输出 velocity-update count / nonfinite / NIS summary。

## 8. Regression tests

新增：

```text
src/aruco_precision_landing_cpp/test/test_deck_motion_ideal_deck_velocity_observation_information.py
```

至少覆盖：

1. deck velocity header-time interpolation exact / midpoint；
2. no extrapolation；
3. horizontal velocity measurement H matrix semantics；
4. velocity update不改变 position measurement值；
5. same-sample velocity update不 propagation；
6. Joseph update finite / symmetric；
7. initialized sample可直接 velocity update；
8. rejected sample不 velocity update；
9. V0/V1/V2 sigma固定；
10. classification priority / provenance failure。

接入 CTest。

## 9. Formal run

```bash
python3 src/aruco_precision_landing_cpp/test/test_deck_motion_ideal_deck_velocity_observation_information.py

source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/diagnose_deck_motion_ideal_deck_velocity_observation_information.py \
  --replay-executable install/aruco_precision_landing_cpp/lib/aruco_precision_landing_cpp/deck_motion_estimator_replay \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

## 10. Full regression

结果同步后：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

必须 `0 errors / 0 failures / 0 skipped`。

## 11. 交付

同步：

```text
README.md
docs/README.md
docs/guides/OPERATIONS.md
docs/reference/SYSTEM_OVERVIEW.md
docs/results/DATA_PROVENANCE.md
src/aruco_precision_landing_cpp/README.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
```

新增结果：

```text
docs/results/DECK_MOTION_IDEAL_DECK_VELOCITY_OBSERVATION_INFORMATION_UPPER_BOUND_DIAGNOSIS.md
```

完成后提交 clean checkpoint。任何 PASS只授权下一步 runtime-source qualification，不授权 production source switch或下降。
