# Runtime Camera-Motion Compensation Consistency Diagnosis — Build & Validation

## 1. Planned artifacts

Only after this plan/reference/build set is committed may implementation add or modify:

```text
scripts/diagnose_runtime_camera_motion_compensation_consistency.py
src/aruco_precision_landing_cpp/test/test_runtime_camera_motion_compensation_consistency.py
src/aruco_precision_landing_cpp/CMakeLists.txt
```

The diagnosis is offline-only. No production C++ source, launch/config, estimator/controller parameter, Landing Window logic, state-machine transition, descent/contact path, `NAV_LAND`, or Disarm behavior may change.

## 2. Frozen evidence boundary

Design input only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Do not load:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL run or extra seed is allowed.

## 3. Reuse boundary

Reuse existing helpers rather than reimplementing frame/timing conventions:

- `load_runtime_support(...)` and `interpolate_vehicle_odometry(...)` for the recorded PX4 sample-time trajectory;
- `load_static_config(...)` for the frozen camera extrinsic;
- `compose_camera_pose(...)` for `T_N_B * T_B_C` propagation;
- `load_corner_frames(...)` only to obtain the already-qualified raw-image/Planar-Board image-time cohort;
- `load_pose_oracles(...)`, `interpolate_ground_truth_pose(...)`, and `ground_truth_camera_pose(...)` for offline GT scoring;
- existing quaternion/rotation conversion helpers.

Do not change any reused helper to improve the diagnosis result.

## 4. New pure/testable helpers

Implementation should expose equivalent helpers for:

```text
rotation_geodesic_error_rad(...)
compose_runtime_body_camera_pose(...)
relative_translation_error(...)
relative_rotation_increment_error_rad(...)
motion_equivalent_horizontal_velocity_error(...)
score_offset(...)
select_offset(...)
classify_timing_result(...)
```

The recorded runtime trajectory for each offset must be generated without Ground Truth arguments. GT enters only the scoring function.

## 5. Frozen constants

```text
offset_grid_s = [-0.100,-0.075,-0.050,-0.025,0.000,+0.025,+0.050,+0.075,+0.100]
motion_window_s = 0.20
material_ratio_gate = 0.70
absolute_motion_equivalent_rmse_gate = 0.10 m/s
minimum_material_offset = 0.025 s
```

No hidden finer grid, optimizer, continuous offset fit, post-hoc interpolation search, or alternate horizon may be added.

## 6. Cohort and coverage

Use `load_corner_frames(design)["frames"]` to define the common eligible image-time origin cohort. Deduplicate image timestamps only if exact duplicate timestamps exist; otherwise preserve the frozen order.

For every offset and image origin `t`, a relative-motion sample is valid only if all are available:

```text
recorded odometry at t + offset
recorded odometry at t - H + offset
GT UAV pose at t
GT UAV pose at t - H
```

Report:

```text
common origin count
valid absolute-pose count
valid relative-motion count
absolute-pose coverage
relative-motion coverage
```

Missing shifted support remains visible and is not dropped from the denominator.

## 7. Required metrics per offset

Absolute body metrics:

```text
body position error norm [m]
body orientation geodesic error [rad]
```

Absolute camera metrics:

```text
camera position error norm [m]
camera orientation geodesic error [rad]
```

Short-window body and camera motion metrics over `H=0.20 s`:

```text
horizontal relative-displacement error [m]
3-D relative-displacement error [m]
relative-rotation increment error [rad]
horizontal motion-equivalent velocity error [m/s]
```

At minimum report count/mean/RMSE/P50/P95/max for scalar error channels.

## 8. Frozen offset selection and classification

Primary selection score:

```text
camera horizontal motion-equivalent velocity RMSE
```

Choose the minimum score. Exact tie order:

1. smaller `abs(offset)`;
2. negative offset.

Let:

```text
E0 = score at 0.000 s
Ebest = selected score
ratio = Ebest/E0
```

Classification must be exactly:

```text
TIMING_OFFSET_MATERIAL
if abs(best_offset) >= 0.025
and Ebest <= 0.10
and ratio <= 0.70

TIMING_OFFSET_PARTIAL
if abs(best_offset) >= 0.025
and Ebest > 0.10
and ratio <= 0.70

TIMING_NOT_DOMINANT
otherwise
```

No classification threshold may depend on observed design values.

## 9. Required regression tests

At minimum cover:

1. rotation geodesic error is zero for identical rotations;
2. known 90-degree rotation gives `pi/2`;
3. body-to-camera composition reproduces expected lever-arm translation;
4. identical recorded/GT trajectories give zero absolute and relative errors;
5. constant absolute pose bias cancels from relative translation when appropriate;
6. synthetic fixed timing offset is selected from the frozen grid;
7. tie selection prefers smaller absolute offset;
8. exact equal-absolute tie prefers negative offset;
9. `TIMING_OFFSET_MATERIAL` exact boundaries pass;
10. `TIMING_OFFSET_PARTIAL` requires the relative improvement but fails absolute gate;
11. insufficient improvement returns `TIMING_NOT_DOMINANT`;
12. motion-equivalent velocity equals horizontal displacement error divided by `0.20 s`;
13. missing shifted runtime support reduces coverage instead of disappearing;
14. Ground Truth values do not alter generated recorded trajectory samples;
15. offset grid is exactly the frozen nine values;
16. held-out path is absent from evaluator inputs/CLI.

Register the Python test with CTest.

## 10. Mandatory execution order

```text
A. commit plan/reference/build checkpoint
B. implement diagnosis + regression test + CTest registration
C. targeted regression + git diff --check
D. execute exactly one design diagnosis on combined_s1
E. freeze classification immediately; no second offset grid or horizon
F. write result document and synchronize repository docs
G. run full workspace build/test
H. git diff --check
I. commit completed diagnosis stage
```

## 11. Planned CLI

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_runtime_camera_motion_compensation_consistency.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

The CLI accepts only the design episode path. It must not accept a held-out path or tuning flags for offset grid, horizon, or classification gates.

## 12. Result synchronization

After the frozen diagnosis, update as applicable:

```text
docs/results/RUNTIME_CAMERA_MOTION_COMPENSATION_CONSISTENCY_DIAGNOSIS.md
docs/reference/SYSTEM_OVERVIEW.md
docs/results/DATA_PROVENANCE.md
docs/guides/OPERATIONS.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/README.md
README.md
src/aruco_precision_landing_cpp/README.md
```

The next task must follow the frozen diagnosis. Do not jump directly to production timing correction or held-out qualification.

## 13. Final regression

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```
