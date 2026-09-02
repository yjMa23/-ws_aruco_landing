# Pose-Derived Physical Camera Linear-Velocity Oracle Build Guide

## Scope

Implement one offline evaluator and deterministic regression for the frozen pose-derived physical camera linear-velocity oracle. No production node, topic, YAML, SITL runner, or controller change is allowed.

## Reuse

Reuse existing project code for:

- rosbag2 loading and timestamp extraction;
- UAV Ground Truth pose ENU/FLU -> NED/FRD conversion;
- frozen camera extrinsic loading;
- camera-pose composition;
- visual-origin generation from the committed tracked/instantaneous source;
- numeric summaries, percentile and chronological-block helpers where practical.

Do not duplicate or alter KLT/PnP candidate generation. Visual origins supply only the frozen current-image query timestamps.

## New evaluator

Create:

```text
scripts/evaluate_pose_derived_physical_camera_linear_velocity_oracle.py
```

Required testable functions:

```text
select_five_pose_support(samples, query_time_s)
fit_current_velocity_quadratic(samples, query_time_s)
nearest_bracketing_chord(samples, query_time_s)
qualify_gates(...)
evaluate(episode_root)
```

Recommended immutable sample type:

```text
CameraPoseSample(time_s, position_ned)
```

## Data flow

```text
combined_s1 bag
  -> /simulation/uav/ground_truth_pose
  -> validated UAV pose conversion
  -> frozen T_BC composition
  -> physical camera-position series

committed visual pipeline
  -> 983 frozen visual current-image timestamps

for each timestamp
  -> fixed 5-point support
  -> unregularized quadratic position fit
  -> current derivative v_C^N
  -> fit residuals
  -> optional <=25 ms bracketing chord sanity

all candidates frozen
  -> qualification metrics/gates
```

No VehicleOdometry or VehicleLocalPosition accuracy may be read or scored by this evaluator.

## Deterministic regression

Create:

```text
src/aruco_precision_landing_cpp/test/test_pose_derived_physical_camera_linear_velocity_oracle.py
```

Cover at least:

1. exact constant velocity recovery;
2. exact quadratic trajectory current derivative recovery;
3. unequal sample spacing recovery;
4. insufficient two-sided support fails closed;
5. support span >100 ms fails closed;
6. nearest chord uses one sample on each side and <=25 ms span;
7. nonfinite/rank-deficient data fails closed;
8. qualification gate boundary behavior;
9. held-out path is absent/not accessed in this stage.

Register the regression in package CMake/CTest.

## Formal design input

Only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

The evaluator CLI must not accept a held-out path.

## Qualification output

Report:

```text
visual origin count
qualified oracle count / coverage
support span summary
max query-distance summary
fit position residual summary
finite velocity coverage
chord common count / coverage
quad-vs-chord horizontal error RMSE/P95
5 chronological block RMSE
worst block RMSE
all frozen gate booleans
held_out_accessed=false
conclusion
```

## Conclusions

Pass:

```text
POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_SUPPORTED
```

Fail:

```text
POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_NOT_SUPPORTED
```

## Validation

Before closeout run:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_pose_derived_physical_camera_linear_velocity_oracle.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_pose_derived_physical_camera_linear_velocity_oracle.py \
  results/runtime_attitude_source_capture_20260902/combined_s1

colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

## Documentation closeout

Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root README and package README. Commit the completed qualification and verify a clean workspace before planning any runtime-source comparison.
