# VehicleOdometry Velocity-Assisted Camera-Motion Held-Out Qualification — Build & Validation

## 1. Planned artifacts

Only after this plan/reference/build set is committed may implementation add or modify:

```text
scripts/evaluate_vehicle_odometry_velocity_assisted_camera_motion.py
src/aruco_precision_landing_cpp/test/test_vehicle_odometry_velocity_assisted_camera_motion.py
src/aruco_precision_landing_cpp/CMakeLists.txt
```

The evaluator is offline-only. No production C++ source, launch/config, estimator/controller parameter, camera extrinsic, Landing Window logic, state-machine transition, descent/contact path, `NAV_LAND`, or Disarm behavior may change.

## 2. Frozen data split

Design:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Held-out:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

Held-out access must be structurally impossible until the design motion layer and design image-space selection both pass.

No new SITL run is allowed.

## 3. Reuse boundary

Reuse the frozen helpers from existing diagnostics/evaluators:

- `load_corner_frames(...)` for raw-corner observations and production camera poses;
- `load_runtime_support(...)` for mapped production body position/orientation trajectory;
- `load_mapped_velocity_support(...)`, `integrate_piecewise_linear_velocity(...)` from the VehicleOdometry source diagnosis;
- `load_static_config(...)` for camera extrinsic;
- `compose_camera_pose(...)`, `camera_relative_init(...)` / equivalent transform helpers;
- `load_pose_oracles(...)`, `interpolate_ground_truth_pose(...)`, `ground_truth_camera_pose(...)` for scoring only;
- all constant-acceleration joint image-space math/settings from `evaluate_constant_acceleration_joint_image_space_endpoint_velocity.py`.

Do not modify the frozen predecessor scripts to improve this qualification.

## 4. New pure/testable helpers

Implementation should expose equivalent helpers for:

```text
reconstruct_assisted_body_position(...)
reconstruct_assisted_camera_pose(...)
replace_frame_camera_pose_preserving_relative_init(...)
build_assisted_causal_window(...)
score_camera_motion_layer(...)
motion_layer_gates(...)
select_design_window(...)
```

Candidate-generation helpers must have no Ground Truth argument.

## 5. Frozen runtime trajectory construction

For each image-space origin `t_k`:

1. interpolate production body pose at `t_k`;
2. for every historical raw-corner frame `t_i <= t_k`, integrate mapped NED velocity over `[t_i,t_k]`;
3. set historical body position to endpoint anchor minus integrated displacement;
4. retain production interpolated body attitude at `t_i`;
5. compose camera pose using the saved frozen extrinsic;
6. preserve each frame's camera-relative PnP initialization while substituting the assisted camera pose.

If velocity support does not bracket `[t_i,t_k]`, that historical frame/window is unavailable and fails closed.

No forward accumulated global velocity trajectory is created.

## 6. Motion-layer implementation

For the primary `H=0.20 s` motion metric, each image origin `t` requires:

```text
production body/camera pose at t and t-H
mapped velocity support across [t-H,t]
GT UAV pose at t and t-H only during scoring
```

Generate both production and assisted camera displacements before GT scoring.

Report:

```text
eligible origin count
production candidate count / coverage
assisted candidate count / coverage
nonfinite count
production horizontal motion-equivalent error RMSE/P50/P95/max
assisted horizontal motion-equivalent error RMSE/P50/P95/max
assisted/production RMSE ratio
relative-rotation increment error diagnostics
```

The assisted attitude path is identical to production, so relative rotation is diagnostic/provenance only.

## 7. Frozen design motion gate

On combined design:

```text
production provenance:
abs(R_prod - 0.11596116988765744) <= 0.0005 m/s

assisted:
coverage >= 0.99
nonfinite = 0
RMSE <= 0.10 m/s
P95 <= 0.20 m/s
RMSE_assist/RMSE_prod <= 0.75
```

If design motion fails, return NOT_SUPPORTED before CA evaluation and before held-out access.

## 8. Frozen CA image-space settings

Reuse exactly:

```text
windows_s = [0.15, 0.20]
minimum_frames = 4
minimum_span_s = 0.10
minimum_corner_observations = 32
least_squares.method = trf
least_squares.loss = linear
least_squares.max_nfev = 80
least_squares.xtol/ftol/gtol = 1e-8
same 15-D parameter bounds
lag_grid_s = [0.00,0.05,0.10,0.15,0.20,0.25,0.30]
```

The constant-twist helper used for initialization must receive the same velocity-assisted camera frames; it is not allowed to use production camera translation while CA uses assisted translation.

## 9. Frozen design CA gate

For each W on combined design report:

```text
eligible origin count
candidate count
coverage
insufficient-history count
camera-trajectory unavailable count
solver failure count
nonfinite count
reprojection RMSE/P95
horizontal endpoint-velocity RMSE/P95
best lag / lag-grid RMSE
acceleration diagnostics
solver nfev diagnostics
```

PASS exactly when:

```text
coverage >= 0.90
nonfinite = 0
RMSE <= 0.10 m/s
P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

Select lowest passing design RMSE; exact tie selects shorter W.

If no W passes, freeze design-supported-motion / CA-not-supported and do not load held-out.

## 10. Held-out gate

Only after design motion PASS and design CA W selection:

1. load rigid held-out exactly once;
2. evaluate the frozen `H=0.20 s` motion layer;
3. require identical motion absolute/material gates;
4. evaluate exactly the design-selected CA W;
5. require identical CA absolute gates.

No alternate W, offset, integration rule, or fallback source may be evaluated on held-out.

## 11. Required regression tests

At minimum cover:

1. assisted body position at origin equals production endpoint anchor exactly;
2. constant velocity reconstructs historical position exactly;
3. linear-in-time velocity trapezoidal integration reconstructs expected historical displacement;
4. historical reconstruction uses no samples after origin;
5. missing velocity bracketing fails closed;
6. body attitude remains production attitude;
7. camera lever-arm composition is preserved;
8. replacing camera pose preserves the original camera-relative PnP initialization;
9. zero interval gives current production camera pose;
10. motion-layer production baseline reproduces exact synthetic displacement semantics;
11. assisted motion exact synthetic case gives zero error;
12. exact design motion gate boundaries pass;
13. failed design motion prevents CA/held-out loader invocation;
14. only frozen CA windows `{0.15,0.20}` are exposed;
15. assisted CA residual is zero for an exact synthetic CA deck trajectory and assisted camera trajectory;
16. CA candidate generation has no GT argument;
17. exact CA gate boundaries pass;
18. design window selection uses lowest passing RMSE and shorter exact tie;
19. design CA failure prevents held-out loader invocation;
20. held-out scorer receives exactly the design-selected W;
21. held-out motion failure prevents held-out CA promotion;
22. evaluator has no tunable CLI flags for H/W/gain/bias/smoothing.

Register the Python test with CTest.

## 12. Mandatory execution order

```text
A. commit plan/reference/build checkpoint
B. implement evaluator + regression + CTest registration
C. targeted regression + git diff --check
D. run design motion layer on combined_s1
E. if D PASS, run design assisted CA W={0.15,0.20}
F. freeze selected W; if none PASS stop before held-out
G. only then open rigid held-out and score frozen motion + selected W
H. freeze outcome; no retry/tuning
I. synchronize all result/reference/plan/README docs
J. full workspace build/test + git diff --check
K. commit completed stage
```

## 13. Planned CLI

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_vehicle_odometry_velocity_assisted_camera_motion.py \
  --design results/raw_visual_safe_altitude_capture_20260901/combined_s1 \
  --held-out results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

The CLI exposes only the two frozen episode paths. It must not expose H, windows, thresholds, gain, bias, smoothing, or timing-offset options.

## 14. Result synchronization

After qualification update as applicable:

```text
docs/results/VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_HELDOUT_QUALIFICATION.md
docs/reference/SYSTEM_OVERVIEW.md
docs/results/DATA_PROVENANCE.md
docs/guides/OPERATIONS.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/README.md
README.md
src/aruco_precision_landing_cpp/README.md
```

## 15. Final regression

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```
