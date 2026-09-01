# Joint Image-Space Planar Board Pose/Twist — Build & Validation

## 1. Planned artifacts

Only after this document is committed may implementation add:

```text
scripts/evaluate_joint_image_space_planar_board_pose_twist.py
src/aruco_precision_landing_cpp/test/test_joint_image_space_planar_board_pose_twist.py
```

No production C++ source/config is modified in this qualification.

## 2. Reuse boundary

Reuse existing raw-image qualification helpers for:

- saved config loading;
- camera_info parsing;
- VehicleOdometry + mapped sample-time reconstruction;
- raw image decoding;
- ArUco detection;
- Board corner metric geometry;
- current-frame Planar Board PnP initialization;
- quaternion/rotation/transform helpers;
- GT scoring helpers.

Do not change the frozen result or thresholds of `evaluate_raw_image_multiframe_planar_board_twist.py` to make this candidate pass.

## 3. New pure helpers

Keep joint math separable/testable:

```text
so3_exp(...)
compose_camera_pose(...)
predict_board_corner_pixels(...)
joint_reprojection_residual(...)
solve_joint_pose_twist(...)
collect_causal_corner_window(...)
source_quality_gates(...)
```

Candidate generation function has no Ground Truth argument.

## 4. Frozen candidate settings

```text
windows_s = [0.10, 0.15, 0.20]
minimum_frames = 3
minimum_span_s = 0.06
minimum_corner_observations = 24
least_squares.method = trf
least_squares.loss = linear
least_squares.max_nfev = 50
least_squares.xtol = 1e-8
least_squares.ftol = 1e-8
least_squares.gtol = 1e-8
lag_grid_s = [0.00,0.05,0.10,0.15,0.20,0.25,0.30]
```

No hidden candidate window or retry configuration may exist.

## 5. Design gate

On `combined_s1`, each W must report:

```text
eligible origin count
valid joint solve count
coverage
solver failure count
nonfinite count
final reprojection RMSE/P95
horizontal velocity RMSE/P95
best lag
```

PASS requires:

```text
coverage >= 0.90
nonfinite = 0
velocity RMSE <= 0.10 m/s
velocity P95 <= 0.20 m/s
best lag <= 0.10 s
reprojection P95 <= 2.0 px
```

Select lowest design velocity RMSE among passing candidates; exact ties choose shorter W.

If none pass, CLI must stop before loading held-out GT/corners and return `JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED`.

## 6. Held-out gate

Only if design selects W, use exactly that W on:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

Apply identical absolute gates. No alternate W or changed solver settings are permitted.

## 7. Regression requirements

At minimum cover:

1. SO(3) exponential zero/small-angle behavior;
2. known camera/deck projection geometry;
3. camera motion compensation with stationary deck;
4. synthetic constant deck translation recovery;
5. synthetic constant deck angular-rate recovery;
6. causal window excludes future frames;
7. minimum frame/span/corner gates fail closed;
8. joint residual is zero for exact synthetic state;
9. changing synthetic Ground Truth does not alter candidate solve;
10. nonpositive predicted depth fails candidate;
11. solver failure/nonfinite output fails closed;
12. design selection ignores held-out metrics;
13. exact gate boundaries pass;
14. design failure prevents held-out loader invocation.

Register in CTest.

## 8. Execution order

Mandatory sequence:

```text
A. targeted regression + git diff --check
B. design raw-corner generation on combined_s1
C. score W=0.10/0.15/0.20 on design
D. apply frozen design gate
E. only if D passes, generate/score selected W on rigid held-out
F. freeze result; no retry/tuning
G. full workspace build/test
H. synchronize docs and commit
```

## 9. Reproduction CLI

Planned CLI:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_joint_image_space_planar_board_pose_twist.py \
  --design results/raw_visual_safe_altitude_capture_20260901/combined_s1 \
  --held-out results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

## 10. Final regression

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

Then synchronize system overview, provenance, operations, docs index, root/package README, and next-development plan before committing.
