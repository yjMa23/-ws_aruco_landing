# VehicleAttitude Historical-Relative-Attitude + CA Design Qualification — Build & Validation

## 1. Planned artifacts

Only after this plan/reference/build checkpoint is committed may implementation add:

```text
scripts/evaluate_vehicle_attitude_historical_relative_attitude_ca.py
src/aruco_precision_landing_cpp/test/test_vehicle_attitude_historical_relative_attitude_ca.py
```

Register the regression in CTest.

No production C++ node, launch file, YAML, controller, estimator, Landing Window or state-machine file may change.

## 2. Frozen input

The evaluator accepts exactly one design episode:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

The CLI must not expose a held-out argument and the implementation must not contain a rigid held-out dataset path.

Required topics:

```text
/fmu/out/vehicle_attitude
/fmu/out/vehicle_odometry
/landing/deck_motion_shadow/replay_provenance/odometry_timing
raw image
camera_info
```

Physical GT topics may be opened only after runtime P0/V1 families have been completely generated.

## 3. Reuse boundary

Reuse existing helpers for:

- velocity-assisted P0 runtime-window generation;
- odometry timing provenance parsing;
- raw-image/camera/PnP reconstruction;
- frozen `W=0.15 s` CA solver and branch scorer;
- camera-pose replacement preserving camera-relative PnP initialization;
- physical GT UAV/camera pose interpolation;
- SO(3) exponential/log or equivalent project rotation interpolation primitives;
- numeric summaries and frozen CA gates.

Do not duplicate the raw-image detector or CA optimizer.

## 4. VehicleAttitude loader

Implement a small loader that returns mapped samples:

```text
MappedVehicleAttitudeSample(
  sample_time_s,
  sample_timestamp_us,
  rotation_ned_body,
  quat_reset_counter,
)
```

Loading rules:

1. read all accepted odometry-timing mappings;
2. read `VehicleAttitude` records;
3. validate finite/nonzero normalized quaternion input;
4. convert Hamilton `wxyz` body-FRD -> NED quaternion to a rotation matrix;
5. map each attitude sample with the latest causal timing mapping at or before its PX4 timestamp;
6. reject samples before timing support;
7. deterministic duplicate handling only; conflicting duplicates fail closed;
8. report reset-counter distribution and timing diagnostics.

No GT loader is allowed in this function.

## 5. Causal clock mapping helper

Implement/test a pure helper:

```text
map_px4_sample_time_causally(t_a, timing_pairs)
```

Given sorted `(timestamp_us, sample_time_s)` pairs, select the rightmost pair satisfying `timestamp_us <= t_a` and return:

```text
sample_time_s + (t_a - timestamp_us) * 1e-6
```

Return unavailable before the first mapping.

No future pair, least-squares fit or offset search is allowed.

## 6. Rotation interpolation helper

Implement/test:

```text
interpolate_vehicle_attitude(samples, query_time_s)
```

Requirements:

- exact-sample query returns the exact stored rotation;
- interior query uses SO(3) geodesic interpolation;
- outside-support query fails;
- reset-counter change across the bracket fails;
- duplicate/conflicting timestamp inputs fail closed;
- nonfinite output fails closed.

## 7. V1 runtime construction

Start from the complete existing P0 windows generated from the new capture.

For each origin/window:

1. interpolate VehicleAttitude body rotations at every frame timestamp;
2. apply frozen body->camera extrinsic;
3. compute the VehicleAttitude current camera rotation;
4. construct each historical V1 camera rotation:

```text
R_i^V1 = R_k^P (R_k^V)^T R_i^V
```

5. replace only camera rotation with the existing PnP-seed-preserving helper;
6. reject the whole origin if any frame lacks attitude support or crosses a reset;
7. verify current V1 anchor equals P0 current anchor.

Complete P0/V1 generation before any GT loader call.

## 8. Independent source score

After runtime generation, load physical UAV GT and score P0/V1 historical relative camera rotations on the exact common cohort.

Report pooled and oldest-frame summaries plus:

```text
V1/P0 pooled RMSE ratio
V1/P0 oldest RMSE ratio
V1 pooled P95 <= P0 pooled P95
```

Apply the plan's frozen source gate before any V1 CA solve.

## 9. CA score

Only if the source gate passes:

```text
solve_runtime_windows(V1)
score_branch(...)
```

using the existing frozen CA scorer.

No second window, source branch or SensorCombined branch is permitted.

## 10. Required regression tests

At minimum cover:

1. VehicleAttitude loader/runtime construction has no GT dependency;
2. causal timestamp mapping exact-match behavior;
3. causal timestamp mapping uses latest prior mapping, not future mapping;
4. mapping before first support fails;
5. mapping handles PX4 microsecond delta exactly;
6. exact VehicleAttitude interpolation;
7. SO(3) midpoint interpolation on a single axis;
8. SO(3) interpolation on noncommuting synthetic rotations;
9. outside-support interpolation fails;
10. reset-crossing interpolation fails;
11. conflicting duplicate sample fails;
12. V1 current anchor equals P0 current anchor;
13. V1 relative history equals VehicleAttitude relative history;
14. V1 preserves camera position;
15. V1 preserves raw pixels;
16. V1 preserves camera-relative PnP initialization;
17. source gate exact boundary at coverage `0.99`;
18. source gate exact boundary at `0.75×` pooled RMSE;
19. source gate exact boundary at `0.75×` oldest RMSE;
20. source failure classification stops before CA solve;
21. source PASS + CA FAIL classification;
22. source PASS + CA PASS classification;
23. provenance/construction failure precedence;
24. CLI has no held-out argument/rigid path;
25. SensorCombined is not used by candidate construction.

## 11. Execution order

```text
A. implement evaluator + tests + CTest registration
B. targeted regression + git diff --check
C. execute exactly once on the frozen new combined_s1 design Bag
D. freeze one classification
E. write result/provenance evidence
F. synchronize SYSTEM_OVERVIEW / NEXT_DEVELOPMENT_PLAN / DATA_PROVENANCE /
   OPERATIONS / docs index / root README / package README
G. full workspace build/test + git diff --check
H. commit completed qualification stage
```

## 12. Planned reproduction CLI

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_vehicle_attitude_historical_relative_attitude_ca.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Output must be one JSON object with runtime provenance, source metrics/gates, optional CA metrics/gates, `held_out_accessed=false`, GT-use statement and one conclusion string.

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

The stage is complete only after synchronized documentation and the frozen result are committed.
