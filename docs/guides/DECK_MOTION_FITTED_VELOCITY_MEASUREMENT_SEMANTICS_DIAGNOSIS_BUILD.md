# DeckMotion Fitted-Velocity Measurement Semantics Diagnosis Build & Validation

## 1. 输入

只使用：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

不生成新 SITL，不读取 seed2/3。

## 2. 数据流

复用上一阶段新增的 replay-only：

```text
PREDICT index time
KINEMATIC_SOURCE index
```

`KINEMATIC_SOURCE` 返回：

```text
sample_time
fit_valid
fitted velocity N/E/D
fitted velocity variance N/E/D
```

production estimator/controller 无修改。

## 3. Offline scorer

新增脚本：

```text
scripts/diagnose_deck_motion_fitted_velocity_measurement_semantics.py
```

步骤：

1. formal replay 两个 episode，要求 strict equivalence；
2. 精确复现 full-future INNER `127/114` cohort；
3. 为每个 control query 选择 causal fitted-velocity source；
4. 读取 offline physical deck velocity；
5. 计算 current vector error；
6. 在固定 lag grid `{0,0.05,...,0.30}s` 计算 velocity alignment；
7. 计算 per-axis reported std、NSE、1/2/3σ coverage、MSE/variance ratio；
8. 按预注册分类门自动输出 conclusion。

Ground Truth 在 source 已选定后才进入评分。

## 4. Regression tests

新增：

```text
src/aruco_precision_landing_cpp/test/test_deck_motion_fitted_velocity_measurement_semantics.py
```

至少覆盖：

- lag lookup 不使用未来 truth；
- normalized squared error / coverage 公式；
- zero/nonfinite variance fail closed；
- source-quality classification；
- over-conservative covariance classification；
- mixed / provenance failure classification。

并加入 CMake/CTest。

## 5. 正式命令

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

/usr/bin/python3 scripts/diagnose_deck_motion_fitted_velocity_measurement_semantics.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

## 6. Stage exit

完成后必须：

```bash
git diff --check
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

同步：

```text
docs/results/
docs/reference/SYSTEM_OVERVIEW.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/guides/OPERATIONS.md
docs/results/DATA_PROVENANCE.md
README.md
src/aruco_precision_landing_cpp/README.md
docs/README.md
```

然后提交 clean checkpoint。任何 covariance scaling 或新 observer 都必须在下一阶段另行预注册，不能混入本 diagnosis commit。
