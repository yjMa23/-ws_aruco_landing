# SensorCombined Native-Time Gyro Historical-Relative-Attitude Qualification — Build & Validation

## 1. Planned artifacts

Only after the plan/reference/build checkpoint is committed may implementation add:

```text
scripts/evaluate_sensor_combined_native_time_gyro_relative_attitude.py
src/aruco_precision_landing_cpp/test/test_sensor_combined_native_time_gyro_relative_attitude.py
```

Register the regression in CTest.

No production C++ node, launch file, YAML, controller/estimator source, Landing Window or descent/contact code may change.

## 2. Frozen input

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

The CLI must not expose a held-out option and must not contain the rigid held-out path.

## 3. Reuse boundary

Reuse existing project helpers for:

- P0 runtime window generation;
- timing payload parsing;
- latest-prior mapped-time image-query -> PX4-native mapping;
- camera extrinsic loading;
- camera-relative PnP-seed-preserving `replace_camera_pose()`;
- physical GT camera-pose interpolation only after runtime family generation;
- SO(3) exponential/geodesic helpers where already available.

Do not invoke CA endpoint solve/scoring in this stage.

## 4. Native gyro record

Implement an immutable record carrying:

```text
start_us
end_us
omega_body_frd_radps
integral_dt_us
calibration_count
```

Load only valid finite SensorCombined gyro messages. Preserve raw counts for invalid timestamp, invalid dt, clipping and calibration diagnostics.

## 5. Runtime family construction

For every frozen P0 window:

1. causally map all frame query times to PX4 native timestamps;
2. preserve the production current camera orientation;
3. derive current body orientation with frozen `R_BC`;
4. for each historical frame, integrate body attitude backward from current query to historical query entirely over native gyro intervals;
5. reject the whole origin on any native support gap, calibration change, mapping failure or nonfinite propagation;
6. transport camera-relative PnP initialization with `replace_camera_pose()`;
7. append only common P0/G2 runtime windows.

The common runtime family must be complete before the physical GT loader is called.

## 6. Native integration rule

For a query `[start_us, end_us]`, select native intervals overlapping the query. Walk forward to verify support and record overlapping segments:

```text
segment_dt = min(interval_end, query_end) - max(cursor, interval_start)
```

A gap larger than the frozen `2 us` numerical tolerance fails closed. Do not fill it.

Apply recorded segments in reverse chronological order:

```text
R = R @ Exp(-omega * segment_dt_seconds)
```

Partial first/last intervals use the recorded interval-average gyro over only the overlapping duration.

## 7. Frozen runtime gates

Report/gate:

```text
eligible P0 runtime windows
G2 accepted windows
G2 coverage >= 99%
query mapping coverage >= 99%
native support-gap rejected origins
calibration-change rejected origins
mapping-failure origins
nonfinite propagation origins
current-anchor max mismatch <= 1e-7 rad
camera-position mutation = 0
raw-pixel mutation = 0
camera-relative PnP-init mutation = 0
gyro timestamp validity = 100%
finite gyro = 100%
clipping = 0
invalid integral dt = 0
```

## 8. Frozen physical score

After runtime gates pass, load physical UAV GT and score P0/G2 on the exact common cohort.

Report:

```text
pooled relative-rotation error mean/RMSE/P50/P95/max
oldest-frame relative-rotation error mean/RMSE/P50/P95/max
G2/P0 pooled RMSE ratio
G2/P0 oldest RMSE ratio
GT missing origin count
```

PASS requires:

```text
GT missing = 0
G2 pooled RMSE ratio <= 0.75
G2 pooled P95 <= P0 pooled P95
G2 oldest RMSE ratio <= 0.75
```

## 9. Classification

```text
runtime/provenance/invariant failure
-> SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH

source gate failure
-> SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED

source gate pass
-> SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_FOR_CA_QUALIFICATION
```

## 10. Required regression tests

At minimum cover:

1. image-query native mapping uses latest prior mapped-time anchor;
2. future timing anchor is not used;
3. exact native interval integration;
4. partial first interval;
5. partial last interval;
6. multiple noncommuting intervals use correct right-multiplicative reverse order;
7. zero gyro preserves endpoint orientation;
8. true native gap rejects query;
9. 2 us boundary remains accepted;
10. calibration transition rejects query;
11. missing query mapping rejects origin;
12. current anchor preserved exactly;
13. camera position preserved;
14. raw pixels preserved;
15. camera-relative PnP init preserved;
16. source runtime coverage boundary;
17. pooled RMSE ratio boundary;
18. pooled P95 boundary;
19. oldest RMSE ratio boundary;
20. provenance classification precedence;
21. source-fail classification;
22. source-pass classification;
23. runtime family generator source has no physical GT dependency;
24. evaluator does not call CA solve/scoring;
25. CLI has no held-out argument/path.

## 11. Execution order

```text
A. implement evaluator + regression + CTest registration
B. targeted regression + git diff --check
C. execute exactly once on frozen combined_s1
D. freeze one classification
E. synchronize result/provenance/system/operations/README/next-plan docs
F. full workspace build/test + git diff --check
G. commit completed stage
```

## 12. Planned reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_sensor_combined_native_time_gyro_relative_attitude.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Output must contain:

```text
frozen parameters
runtime gyro/timing provenance
P0/G2 runtime counts/rejection reasons
invariant diagnostics
P0/G2 physical source scores
all gates
CA accessed=false
held_out_accessed=false
one frozen conclusion
```

## 13. Final validation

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
