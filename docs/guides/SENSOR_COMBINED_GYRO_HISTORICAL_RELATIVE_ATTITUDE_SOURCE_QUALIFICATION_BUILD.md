# SensorCombined Gyro Historical-Relative-Attitude Source Qualification — Build & Validation

## 1. Planned artifacts

Only after this plan/reference/build checkpoint is committed may implementation add:

```text
scripts/evaluate_sensor_combined_gyro_historical_relative_attitude.py
src/aruco_precision_landing_cpp/test/test_sensor_combined_gyro_historical_relative_attitude.py
```

Register the test in CTest. No production C++/launch/YAML/controller/estimator/Landing Window file may change.

## 2. Frozen input

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Required topics:

```text
/fmu/out/sensor_combined
/fmu/out/vehicle_odometry
/landing/deck_motion_shadow/replay_provenance/odometry_timing
raw image / camera_info used by existing P0 window generator
```

The CLI must not expose a held-out argument or CA option.

## 3. Reuse boundary

Reuse existing helpers for:

- P0 velocity-assisted runtime-window generation;
- odometry timing provenance parsing;
- frozen camera extrinsic;
- camera-pose replacement preserving camera-relative PnP initialization;
- physical GT camera-pose interpolation;
- SO(3) exponential;
- numeric summaries and relative-rotation metric conventions.

Do not invoke the CA solver in this stage.

## 4. SensorCombined loader

Implement mapped interval records:

```text
MappedGyroInterval(
  start_time_s,
  end_time_s,
  sample_timestamp_us,
  omega_body_frd_radps,
  gyro_integral_dt_s,
  calibration_count,
)
```

Loader steps:

1. collect accepted odometry timing mappings;
2. deserialize SensorCombined records;
3. validate positive timestamp and `gyro_integral_dt`;
4. reject/report nonfinite gyro values;
5. reject/report clipped records;
6. map end timestamp with the latest-prior causal timing anchor;
7. define start time as mapped end minus `gyro_integral_dt`;
8. sort/deduplicate deterministically;
9. report mapped monotonicity, interval durations, coverage gaps and calibration distribution.

The loader must have no GT dependency.

## 5. Interval integration helper

Implement a pure helper that integrates backward between arbitrary query times:

```text
integrate_gyro_history_backward(intervals, start_s, end_s, R_NB_end)
```

Requirements:

- `start_s <= end_s`;
- build a partition from query endpoints plus gyro interval boundaries;
- for each subinterval midpoint, select the unique recorded gyro interval containing it;
- fail if no interval contains the midpoint;
- fail if the selected interval is clipped/invalid (normally already filtered);
- fail if calibration count changes across the query span;
- apply reversed right-multiplicative steps `R <- R Exp(-omega*dt)`;
- return finite rotation only.

No interpolation of gyro values, extrapolation through gaps, bias correction or gain scaling.

## 6. G1 window construction

For each P0 runtime window:

```text
R_NB,k = R_NC,k^P R_BC^T
```

For every historical frame, independently integrate from current `t_k` backward to that frame time. Convert result to camera rotation:

```text
R_NC,i = R_NB,i R_BC
```

Use the existing pose-replacement helper. Reject the whole origin if any historical query is unsupported.

Verify current camera rotation is exactly P0 and all non-attitude channels remain unchanged.

## 7. Source scoring

Complete all P0/G1 runtime construction before loading physical GT.

On the common cohort report:

```text
P0/G1 pooled relative-rotation summary
P0/G1 oldest-frame relative-rotation summary
G1/P0 pooled RMSE ratio
G1/P0 oldest RMSE ratio
G1 P95 <= P0 P95
```

Apply only the frozen source-quality gate. Do not call `solve_runtime_windows()` or `score_branch()` for CA.

## 8. Required regression tests

At minimum cover:

1. runtime loader/construction has no GT dependency;
2. causal PX4 timestamp mapping exact/prior behavior;
3. pre-support mapping failure;
4. positive gyro_integral_dt requirement;
5. zero-rate interval preserves attitude;
6. single constant-axis interval analytic backward solution;
7. partial interval integration;
8. multiple contiguous intervals with right multiplication;
9. noncommuting intervals distinguish right from left multiplication;
10. unsupported gap fails closed;
11. calibration-counter change fails closed;
12. duplicate conflicting interval fails closed;
13. G1 current anchor equals P0;
14. G1 preserves camera position;
15. G1 preserves raw pixels;
16. G1 preserves camera-relative PnP initialization;
17. source gate exact coverage boundary;
18. source gate exact pooled `0.75×` boundary;
19. source gate exact oldest `0.75×` boundary;
20. P95 worsening fails;
21. provenance failure classification precedence;
22. source PASS/FAIL classification;
23. evaluator contains no CA solver invocation;
24. CLI contains no held-out argument/rigid path;
25. no VehicleAttitude/VehicleOdometry angular-rate value enters G1 integration.

## 9. Execution order

```text
A. implement evaluator + test + CTest registration
B. targeted regression + git diff --check
C. execute exactly once on frozen combined_s1
D. freeze one classification
E. synchronize result/provenance/system/operations/README/next-plan docs
F. full workspace build/test + git diff --check
G. commit completed stage
```

## 10. Planned reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_sensor_combined_gyro_historical_relative_attitude.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Output must include source provenance, P0/G1 physical metrics/gates, `ca_solver_accessed=false`, `held_out_accessed=false`, GT-use statement and one conclusion.

## 11. Final validation

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
export RELATIVE_MPC_PREFIX="$HOME/.local/p8b-mpc/osqp-1.0.0-osqpeigen-0.11.2"
export CMAKE_PREFIX_PATH="$RELATIVE_MPC_PREFIX${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$RELATIVE_MPC_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```
