# Constant-Acceleration Joint Image-Space Endpoint-Velocity — Build & Validation

## 1. Planned artifacts

Only after this plan/reference/build set is committed may implementation add or modify:

```text
scripts/evaluate_constant_acceleration_joint_image_space_endpoint_velocity.py
src/aruco_precision_landing_cpp/test/test_constant_acceleration_joint_image_space_endpoint_velocity.py
src/aruco_precision_landing_cpp/CMakeLists.txt
```

The evaluator is offline-only. No production C++ source, launch file, controller parameter, estimator parameter, Landing Window logic, or PX4 command path may be modified in this qualification.

## 2. Reuse boundary

Reuse the frozen raw-image and joint-image helpers for:

- saved detector/controller config loading;
- camera_info parsing;
- raw image decoding and ArUco detection;
- Planar Board metric corner geometry;
- production-style current-frame Planar Board PnP initialization;
- VehicleOdometry loading and mapped sample-time interpolation;
- camera extrinsic composition;
- quaternion/SO(3) transforms;
- Ground Truth loading/interpolation used only by scoring;
- numeric summary and percentile helpers.

Reuse the existing constant-twist joint solver only for `v0/omega0` initialization. Do not change its frozen implementation, gates, output label, or historical result.

Do not change `evaluate_joint_image_space_planar_board_pose_twist.py` or the constant-twist endpoint-time diagnostic merely to make this candidate pass.

## 3. New pure/testable helpers

Keep candidate math independent of Ground Truth. The implementation should expose equivalent pure helpers for:

```text
predict_board_corner_pixels_ca(...)
joint_ca_reprojection_residual(...)
solve_joint_pose_velocity_acceleration(...)
collect_causal_corner_window(...)
window_has_minimum_evidence(...)
source_quality_gates(...)
select_design_candidate(...)
```

A candidate-generation function must have no Ground Truth argument and must be callable before any GT loader is invoked.

## 4. Frozen candidate settings

```text
windows_s = [0.15, 0.20]
minimum_frames = 4
minimum_span_s = 0.10
minimum_corner_observations = 32
lag_grid_s = [0.00,0.05,0.10,0.15,0.20,0.25,0.30]
```

Optimizer:

```text
least_squares.method = trf
least_squares.loss = linear
least_squares.max_nfev = 80
least_squares.xtol = 1e-8
least_squares.ftol = 1e-8
least_squares.gtol = 1e-8
```

Bounds:

```text
delta_p component       = [-1.0,+1.0] m
delta_theta component   = [-0.8,+0.8] rad
linear velocity         = [-2.0,+2.0] m/s
linear acceleration     = [-3.0,+3.0] m/s^2
angular velocity        = [-2.0,+2.0] rad/s
```

No hidden retry window, robust-loss branch, acceleration regularizer, smoothing, gain correction, GT-derived initialization, clipping, or post-hoc bias correction may exist.

## 5. Candidate state and initialization

Optimization vector:

```text
[delta_p0(3), delta_theta0(3), v0(3), a0(3), omega0(3)]
```

For every eligible origin:

```text
current pose init = production-style current-frame Planar Board PnP
v0 init           = same-window frozen constant-twist joint solve if available, else 0
a0 init           = 0
omega0 init       = same-window frozen constant-twist joint solve if available, else 0
pose perturbation = 0
```

The translational historical model must be exactly:

```text
p(tau) = p0 + v0*tau + 0.5*a0*tau^2
```

and the rotational model exactly:

```text
R(tau) = Exp(omega0*tau) R0
```

where `tau <= 0` and `tau=0` is the newest frame.

## 6. Design execution and gate

Design episode only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

For both `W=0.15` and `W=0.20`, generate all candidates first without Ground Truth, then score them.

Each candidate family must report at least:

```text
eligible origin count
candidate count
coverage
insufficient-history count
solver failure count
nonfinite count
final reprojection RMSE/P95
horizontal endpoint-velocity RMSE/P95
best lag and lag-grid RMSEs
horizontal acceleration magnitude summary
3-D acceleration magnitude summary
solver nfev summary
```

PASS requires all:

```text
coverage >= 0.90
nonfinite = 0
endpoint-velocity RMSE <= 0.10 m/s
endpoint-velocity P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

If multiple candidates pass, select lowest design endpoint-velocity RMSE; exact ties select shorter `W`.

If none pass, output:

```text
CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_NOT_SUPPORTED
```

and terminate before any held-out raw corner, camera motion, or GT data is loaded.

## 7. Held-out promotion gate

Only after design selection may the evaluator load exactly:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

Score exactly the selected design window with unchanged state dimension, initialization, bounds, solver settings, and absolute gates.

No alternate held-out window or retuning path is permitted.

Held-out PASS freezes:

```text
CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_SUPPORTED_FOR_CA_OBSERVATION_QUALIFICATION
```

Held-out failure freezes NOT_SUPPORTED and ends this route.

## 8. Required regression tests

At minimum cover:

1. exact synthetic constant-acceleration translation recovers endpoint velocity and acceleration;
2. synthetic zero acceleration reduces to constant-velocity motion;
3. synthetic constant angular-rate motion remains recoverable with the CA translational state present;
4. endpoint velocity corresponds to derivative at newest frame, not midpoint velocity;
5. camera-motion compensation recovers a stationary deck under moving camera;
6. causal window excludes future frames;
7. only frozen windows `{0.15,0.20}` are exposed;
8. minimum frame/span/corner evidence gates fail closed;
9. exact synthetic state gives near-zero reprojection residual;
10. nonpositive predicted depth produces invalid residual/fails closed;
11. solver failure and nonfinite output reduce coverage and cannot pass;
12. optimization bounds are applied exactly to all 15 state components;
13. candidate generation is unchanged when synthetic GT scoring data is changed;
14. exact design gate boundaries pass;
15. design selection chooses lowest RMSE and shorter window only on exact tie;
16. design failure prevents held-out loader invocation;
17. held-out scoring receives only the design-selected window;
18. acceleration/nfev diagnostics do not affect selection or promotion gates.

Register the new Python regression with CTest.

## 9. Mandatory execution order

```text
A. implement evaluator + tests only after plan/reference/build commit
B. run targeted regression and git diff --check
C. run design candidate generation for W=0.15 and W=0.20 on combined_s1
D. score design and apply frozen gate
E. if and only if design PASS, load/score selected W on rigid_body_motion_s1
F. freeze result immediately; no retry/tuning
G. add result document and synchronize all affected docs
H. run full workspace build/test
I. git diff --check and commit completed stage
```

No new SITL run is authorized by this stage.

## 10. Planned reproduction CLI

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_constant_acceleration_joint_image_space_endpoint_velocity.py \
  --design results/raw_visual_safe_altitude_capture_20260901/combined_s1 \
  --held-out results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

The CLI may accept an output path for result JSON/Markdown, but must not expose unregistered tuning flags for windows, thresholds, optimizer configuration, or bounds.

## 11. Stage result synchronization

After the frozen outcome, update as applicable:

```text
docs/results/CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_QUALIFICATION.md
docs/reference/SYSTEM_OVERVIEW.md
docs/results/DATA_PROVENANCE.md
docs/guides/OPERATIONS.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/README.md
README.md
src/aruco_precision_landing_cpp/README.md
```

`SYSTEM_OVERVIEW` must state only verified facts. `NEXT_DEVELOPMENT_PLAN` must remove this task once completed and identify the next admissible task based on the frozen outcome.

## 12. Final regression

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

Dynamic descent/contact, Landing Window production decisions, `NAV_LAND`, and automatic Disarm remain forbidden after this stage regardless of the result.
