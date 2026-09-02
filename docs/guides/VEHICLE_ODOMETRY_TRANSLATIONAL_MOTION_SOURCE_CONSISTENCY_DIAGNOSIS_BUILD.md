# VehicleOdometry Translational-Motion Source Consistency Diagnosis — Build & Validation

## 1. Planned artifacts

Only after this plan/reference/build set is committed may implementation add or modify:

```text
scripts/diagnose_vehicle_odometry_translational_motion_source_consistency.py
src/aruco_precision_landing_cpp/test/test_vehicle_odometry_translational_motion_source_consistency.py
src/aruco_precision_landing_cpp/CMakeLists.txt
```

This is an offline diagnosis. No production C++ source, launch/config, camera extrinsic, estimator/controller parameter, Landing Window logic, state-machine transition, descent/contact path, `NAV_LAND`, or Disarm behavior may change.

## 2. Frozen evidence boundary

Design input only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Do not load:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL run, extra seed, alternate horizon, timing-offset search, smoothing, gain fit, or source blend is allowed.

## 3. Reuse boundary

Reuse existing project helpers and formal provenance semantics:

- `load_corner_frames(...)` for the frozen raw-image eligible-origin timestamps;
- `resolve_bag_uri(...)` and `load_ros_modules(...)` for Bag access;
- `VEHICLE_ODOMETRY_TOPIC` and `ODOMETRY_TIMING_TOPIC` from `replay_deck_motion_estimator.py`;
- odometry-timing payload semantics already used by `load_runtime_support(...)` / formal replay;
- `interpolate_vehicle_odometry(...)` or equivalent pure interpolation semantics for P0 position;
- `load_pose_oracles(...)` and `interpolate_ground_truth_pose(...)` for offline UAV GT scoring;
- `numeric_summary(...)` for scalar summaries.

Do not modify reused helpers to improve the diagnosis result.

## 4. New data structure

Implementation should preserve the raw PX4 translational fields needed by this diagnosis in a local read-only dataclass equivalent to:

```text
MappedVehicleOdometry:
  mapped_sample_time_s
  sample_timestamp_us
  pose_frame
  position_ned[3]
  velocity_frame
  velocity_ned_mps[3]
  velocity_variance[3]
  reset_counter
  quality
```

The loader must also report raw provenance counts for records that are not accepted into the mapped NED velocity trajectory.

## 5. Frozen timestamp mapping semantics

For each `/fmu/out/vehicle_odometry` message:

```text
sample_timestamp_us = timestamp_sample if nonzero else timestamp
```

Use `/landing/deck_motion_shadow/replay_provenance/odometry_timing` to map exactly that sample timestamp to the controller/ROS sample-time basis.

Support both recorded provenance payload formats already used by the project:

```text
legacy 6-field: mapped_sample_time_s = values[3], history_inserted = values[5]
checkpointed 13-field: mapped_sample_time_s = values[4], history_inserted = values[7]
```

Only timing records with `history_inserted=true` may provide the mapping, matching the current raw-image runtime-support reconstruction semantics.

If duplicate valid mappings exist for one sample timestamp, they must agree within `1e-9 s`; otherwise fail the diagnosis rather than choose one silently.

## 6. Frozen record acceptance

A record is eligible for the P0 mapped position trajectory when:

```text
sample_timestamp_us > 0
pose_frame == POSE_FRAME_NED
position finite
valid mapped sample time exists
```

A record is additionally eligible for the V0 velocity trajectory when:

```text
velocity_frame == VELOCITY_FRAME_NED
velocity finite
```

Non-NED/nonfinite velocity records remain in provenance counters and reduce V0 support where they create an unbracketed interval.

`velocity_variance`, `reset_counter`, and `quality` are diagnostics only; they do not filter V0 in V1.

## 7. Frozen source-generation helpers

Keep candidate generation separable from Ground Truth. Expose equivalent pure helpers for:

```text
interpolate_position(...)
interpolate_velocity(...)
integrate_piecewise_linear_velocity(...)
generate_position_interval_average_source(...)
generate_integrated_velocity_interval_average_source(...)
score_vector_source(...)
classify_source_consistency(...)
```

Neither P0 nor V0 generation function may accept Ground Truth.

## 8. Frozen cohort and interval

Use exactly:

```text
image_times = [frame.sample_time_s for frame in load_corner_frames(design)["frames"]]
H = 0.20 s
```

For every image origin `t`, the denominator remains the complete eligible-origin count.

### P0 validity

P0 requires mapped position support bracketing both:

```text
t-H
t
```

and uses linear interpolation at the two endpoints.

### V0 validity

V0 requires mapped NED velocity support bracketing both interval endpoints. Construct an integration knot sequence from:

```text
interpolated velocity at t-H
all accepted mapped velocity samples with t-H < sample_time < t
interpolated velocity at t
```

Then trapezoid-integrate each component over the full interval. Duplicate mapped sample times must be deterministic: exact duplicate timestamps are allowed only when velocity vectors agree within `1e-9 m/s`; conflicting duplicates fail closed.

## 9. GT scoring semantics

Only after the complete P0/V0 runtime source sequences are generated, load GT UAV poses.

For each source candidate at origin `t`, compute:

```text
v_GT_avg(t) = [p_GT(t) - p_GT(t-H)] / H
```

using the same NED GT pose convention already frozen by the camera-motion oracle tooling.

For each source report:

```text
candidate count
coverage
horizontal vector-error RMSE/P50/P95/max
N-axis signed error summary
E-axis signed error summary
```

The horizontal scalar error is:

```text
sqrt((v_source_N-v_GT_N)^2 + (v_source_E-v_GT_E)^2)
```

Also pair origins where both P0 and V0 are available and report runtime-only:

```text
||v_P0_NE - v_V0_NE||
```

## 10. Frozen provenance diagnostics

At minimum report:

```text
raw VehicleOdometry message count
raw odometry_timing record count
mapped sample-timestamp count
mapped accepted P0 record count
mapped accepted V0 record count
unmapped VehicleOdometry count
invalid pose-frame count
nonfinite position count
velocity-frame distribution
invalid/non-NED velocity count
nonfinite velocity count
reset-counter distribution
quality summary
velocity_variance N/E/D summaries
mapped-time monotonicity / duplicate-conflict counts
```

No provenance diagnostic other than the explicitly frozen P0 reproduction/coverage/accuracy gates affects classification.

## 11. Frozen P0 provenance reproduction gate

The P0 horizontal vector RMSE must reproduce the previous camera-motion diagnosis body result:

```text
reference = 0.1158798109535646 m/s
tolerance = 0.0005 m/s
```

Thus:

```text
P0 provenance PASS iff abs(R_P - reference) <= tolerance
```

This gate protects the diagnosis from accidentally changing timing/frame/interpolation semantics.

## 12. Frozen V0 classification

Let:

```text
R_P = P0 horizontal RMSE
R_V = V0 horizontal RMSE
Q_V = V0 horizontal P95
A_V = V0 coverage
rho = R_V / R_P
```

Classify exactly:

```text
VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION
if P0 provenance PASS
and A_V >= 0.99
and R_V <= 0.10 m/s
and Q_V <= 0.20 m/s
and rho <= 0.75

VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_PARTIAL
if P0 provenance PASS
and A_V >= 0.99
and rho <= 0.75
and (R_V > 0.10 m/s or Q_V > 0.20 m/s)

VEHICLE_ODOMETRY_TRANSLATIONAL_SOURCES_BOTH_LIMITED
otherwise
```

No alternate classification or threshold is permitted after design scores are visible.

## 13. Required regression tests

At minimum cover:

1. linear position interpolation at exact and interior timestamps;
2. linear velocity interpolation at exact and interior timestamps;
3. trapezoidal integration recovers constant velocity exactly;
4. trapezoidal integration recovers linear-in-time velocity exactly;
5. P0 interval average equals displacement divided by `H`;
6. V0 interval average equals integrated displacement divided by `H`;
7. missing endpoint bracketing fails source generation;
8. future samples beyond origin `t` are excluded from a V0 interval;
9. duplicate identical mapped velocity samples are deterministic;
10. duplicate conflicting mapped velocity samples fail closed;
11. non-NED velocity is unavailable for V0 but position remains eligible for P0;
12. nonfinite velocity is unavailable for V0;
13. P0/V0 generation signatures contain no Ground Truth argument;
14. GT changes do not alter generated P0/V0 candidates;
15. exact P0 reproduction boundary passes;
16. exact V0 coverage/RMSE/P95/ratio boundaries classify SUPPORTED;
17. material ratio with failed absolute gate classifies PARTIAL;
18. failed ratio or P0 provenance classifies BOTH_LIMITED;
19. runtime-only P0/V0 disagreement pairing uses only common origins;
20. evaluator/CLI accepts only one design episode and has no held-out argument.

Register the test with CTest.

## 14. Mandatory execution order

```text
A. commit plan/reference/build checkpoint
B. implement loader/source generation/scoring + regression + CTest registration
C. targeted regression + git diff --check
D. execute exactly one design diagnosis on combined_s1
E. freeze classification immediately; no alternate H/source blend/filter
F. write result document and synchronize repository docs
G. run full workspace build/test
H. git diff --check
I. commit completed diagnosis stage
```

## 15. Planned CLI

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_vehicle_odometry_translational_motion_source_consistency.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

The CLI accepts only the design episode path. It must expose no held-out path, horizon, smoothing, variance, or threshold tuning arguments.

## 16. Result synchronization

After the frozen design diagnosis, update as applicable:

```text
docs/results/VEHICLE_ODOMETRY_TRANSLATIONAL_MOTION_SOURCE_CONSISTENCY_DIAGNOSIS.md
docs/reference/SYSTEM_OVERVIEW.md
docs/results/DATA_PROVENANCE.md
docs/guides/OPERATIONS.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/README.md
README.md
src/aruco_precision_landing_cpp/README.md
```

A SUPPORTED result only authorizes a separately planned held-out qualification. It does not authorize a production source switch.

## 17. Final regression

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```
