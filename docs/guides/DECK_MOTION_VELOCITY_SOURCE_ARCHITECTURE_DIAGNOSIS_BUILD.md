# DeckMotion Velocity Source Architecture Diagnosis Build & Validation

## 1. 输入

只使用：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

不生成新 SITL，不读取 seed2/3。

## 2. 最小代码改动

DeckMotionEstimator 只增加：

```text
translation_filter_velocity_ned_mps_for_diagnostics()
translation_filter_velocity_variance_ned_mps2_for_diagnostics()
```

均为 const read-only getter。

replay 增加独立：

```text
VELOCITY_SOURCE index
```

输出 Kv velocity、Kv variance，以及已有 Fv velocity 用于 baseline cross-check。不得改变 estimator update/predict/source selection。

## 3. Offline scorer

新增：

```text
scripts/diagnose_deck_motion_velocity_source_architecture.py
```

流程：

1. formal replay 并要求 strict equivalence；
2. exact full-future INNER `127/114` cohort；
3. causal pairing Fv/Kv；
4. physical deck velocity 只用于 offline scoring；
5. 复现 Fv baseline current RMSE/best lag；
6. 计算 Kv current RMSE/P95/max；
7. 计算固定 lag grid best lag；
8. 输出 Kv/Fv RMSE ratio 与 covariance secondary metrics；
9. 按预注册 classification 自动结论。

## 4. Regression tests

新增：

```text
src/aruco_precision_landing_cpp/test/test_deck_motion_velocity_source_architecture.py
```

至少覆盖：

- replay velocity-source parser；
- finite/nonnegative covariance contract；
- Kv/Fv baseline/dominance classification；
- mixed/provenance failure；
- fixed lag semantics。

并加入 CMake/CTest。

## 5. 正式命令

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

/usr/bin/python3 scripts/diagnose_deck_motion_velocity_source_architecture.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

## 6. Stage exit

执行：

```bash
git diff --check
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

同步 result/overview/operations/data provenance/README/next plan，并提交 clean checkpoint。任何 Kv runtime source switch 或新 acceleration observer 都必须在下一阶段另行预注册。
