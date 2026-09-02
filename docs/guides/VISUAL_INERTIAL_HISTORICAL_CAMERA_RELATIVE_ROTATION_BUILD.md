# Visual-Inertial Historical Camera Relative-Rotation Build and Validation Guide

## 1. Scope

Implement and validate the offline design candidate defined by:

- `docs/plans/VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION.md`
- `docs/reference/VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION.md`

The stage reads only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

and must not modify production flight-control code or create a new SITL Bag.

## 2. Required environment

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
```

Python dependencies are already used by existing repository evaluators:

```text
numpy
scipy
opencv-python / cv2
rosbag2_py
px4_msgs and ROS 2 message type support from sourced workspaces
```

No new external dependency is permitted for this stage.

## 3. Implementation files

Add:

```text
scripts/evaluate_visual_inertial_historical_camera_relative_rotation.py
src/aruco_precision_landing_cpp/test/test_visual_inertial_historical_camera_relative_rotation.py
```

Register the test in:

```text
src/aruco_precision_landing_cpp/CMakeLists.txt
```

No production node, YAML or launch file should change.

## 4. Required reuse points

Use existing implementations instead of reimplementing topic decoding or CA math:

```text
scripts/evaluate_sensor_combined_native_time_gyro_relative_attitude.py
  runtime_families(...)
  -> frozen P0/G2 runtime windows and native-time support semantics

scripts/diagnose_velocity_assisted_ca_endpoint_residual_error_source_oracle.py
  RuntimeWindow
  clone_frame(...)
  solve_runtime_windows(...)
  -> unchanged downstream CA solver path

scripts/evaluate_joint_image_space_planar_board_pose_twist.py
  so3_exp(...)
  CornerFrame semantics

scripts/evaluate_vehicle_attitude_historical_relative_attitude_ca.py
  rotation_geodesic(...)

existing Ground Truth utilities
  load_pose_oracles(...)
  ground_truth_camera_pose(...)
  interpolate_ground_truth_pose(...)
```

If an SO(3) logarithm helper is absent, add one locally to the new offline evaluator and unit-test its small-angle and noncommuting behavior. Do not create a new shared abstraction solely for this stage.

## 5. Runtime construction sequence

The evaluator must perform runtime construction in this order:

1. Call the existing SensorCombined native-time `runtime_families()` on the design episode.
2. Verify predecessor provenance before constructing VI0:
   - eligible runtime window count matches the frozen family;
   - G2 coverage is at least `0.99`;
   - query mapping coverage is exactly `1.0`;
   - no future-use path is introduced.
3. For every paired P0/G2 window:
   - require identical origin time and frame count;
   - recover per-frame `R_CD` from the P0 frame using `R_NC^T R_ND_init`;
   - derive G2 relative camera rotations to the current frame;
   - derive deck relative-rotation observations;
   - solve one constant deck angular-rate vector with ordinary least squares;
   - reconstruct VI0 historical relative rotations;
   - anchor the current camera rotation exactly to P0;
   - clone only `rotation_ned_camera` into a VI0 window.
4. Freeze VI0 origin/rejection counts and all runtime diagnostics.
5. Only after step 4 may the evaluator load physical Ground Truth.

The evaluator must expose a helper that constructs VI0 runtime windows without accepting any Ground Truth argument so anti-leakage is structurally testable.

## 6. Recommended internal helpers

Keep implementation minimal and local. The following function decomposition is sufficient:

```text
so3_log(rotation)
recover_visual_board_rotation(frame)
relative_rotation(rotation_i, rotation_k)
fit_constant_deck_angular_rate(p0_window, g2_window)
build_vi0_window(p0_window, g2_window)
build_runtime_families(episode_root)
score_relative_attitude(...)
source_gates(...)
score_ca_endpoint_if_supported(...)
classify(...)
evaluate(...)
```

Do not add a reusable factor-graph framework.

## 7. Least-squares implementation

Use `scipy.optimize.least_squares` with one 3-vector state:

```text
x = omega_D [rad/s]
initial x = [0,0,0]
method = trf
loss = linear
```

The residual for each historical frame is the SO(3) log vector of:

```text
Exp(omega_D * dt_i)^T D_i^obs
```

The current frame may be omitted from optimization because its residual is identically zero.

Do not tune solver weights or robust loss after seeing the result. Use strict finite/success checks and reject the origin when the solve fails.

## 8. Rotation validity checks

Every input/output rotation used by VI0 must satisfy finite proper-rotation checks. A practical numerical contract is:

```text
all entries finite
||R^T R - I||_F <= 1e-6
abs(det(R) - 1) <= 1e-6
```

Tests must include invalid matrices that fail each condition.

## 9. Runtime diagnostics

Machine-readable output must include at least:

```text
eligible_runtime_window_count
paired_p0_g2_window_count
vi0_origin_count
vi0_origin_coverage
frame_query_mapping_coverage
support_gap_rejected_origin_count
visual_rotation_invalid_origin_count
optimizer_failure_origin_count
nonfinite_rejected_origin_count
other_rejected_origin_count
fit_residual_rad summary
current_anchor_error_rad summary
camera_position_mutation_count
raw_pixel_mutation_count
relative_init_mutation_count
```

Also mirror the existing P0/G2 provenance summary so the result can be compared directly with the prior qualification.

## 10. Ground Truth scoring

After runtime construction, load only the physical scoring source already used by the existing historical relative-attitude evaluators.

For P0/G2/VI0, report:

```text
pooled_relative_rotation_error_rad
oldest_frame_relative_rotation_error_rad
```

with count/mean/RMSE/P50/P95/max.

The result must state explicitly whether the GT loader was called before or after runtime family construction; tests should guarantee construction itself has no GT parameter/path.

## 11. Source gate

Apply exactly:

```text
VI0 coverage >= 0.99
query mapping coverage = 1.00
current-anchor max <= 1e-12 rad
camera-position/raw-pixel/relative-init mutation counts = 0
VI0 pooled RMSE <= 0.75 * P0 pooled RMSE
VI0 pooled P95 <= P0 pooled P95
VI0 oldest RMSE <= 0.75 * P0 oldest RMSE
```

Do not use fit residual to tune or select a different candidate. It is diagnostic only.

## 12. Conditional CA endpoint evaluation

Only when the source gate passes:

1. Feed VI0 windows to the existing velocity-assisted CA solver.
2. Score against the same physical deck motion used by existing endpoint evaluators.
3. Report candidate coverage, solver failures, horizontal endpoint velocity RMSE/P95, best lag and reprojection P95.
4. Apply:

```text
coverage >= 0.90
solver failure = 0
nonfinite = 0
RMSE <= 0.10 m/s
P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

When source gate fails, output:

```text
ca_solver_accessed = false
ca_endpoint_score = null
```

and return the source-failure classification without touching any held-out path.

## 13. Unit-test requirements

The new test file must cover the plan's required cases. Synthetic geometry should use fixed deterministic rotations and no random seed unless a deterministic array is explicitly fixed.

Required tests:

```text
SO(3) log/exp round trip
noncommuting multiplication convention
static exact recovery
constant deck-rate exact recovery
simultaneous camera/deck rotation exact recovery
current-anchor identity
R_CD absolute-attitude cancellation
invalid/improper rotation rejection
insufficient history rejection
optimizer failure fail-closed
0.75x source gate boundary
classification precedence
no held-out access in evaluator
CA skip when source fails
```

## 14. Targeted validation

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_visual_inertial_historical_camera_relative_rotation.py
```

All tests must pass before formal design scoring.

## 15. Formal design scoring

Run exactly once for the frozen design decision after the implementation is committed/ready for the stage result:

```bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_visual_inertial_historical_camera_relative_rotation.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Do not change `W`, fit structure, gate or source after observing the design result.

## 16. Full regression

After result/document synchronization:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

Expected delivery condition:

```text
all packages build
all tests pass
0 errors / 0 failures / 0 skipped
git diff --check PASS
```

## 17. Documentation synchronization

When the stage result is known, update in the same implementation/result commit:

- `docs/results/...` with the frozen conclusion and statistics;
- `docs/reference/SYSTEM_OVERVIEW.md` with implemented/validated facts only;
- `docs/plans/NEXT_DEVELOPMENT_PLAN.md` by removing this unfinished task and replacing it with the next evidence-driven task;
- `docs/results/DATA_PROVENANCE.md` with design input/output provenance;
- root/package README and `docs/README.md` when their current-status text changes;
- `docs/guides/OPERATIONS.md` with the reproduction command if the evaluator becomes part of the supported evidence workflow.

## 18. Stop rules

If VI0 source gate fails:

- do not run CA endpoint qualification;
- do not change fit weights/loss/window/timing;
- do not try VehicleAngularVelocity as a rescue source;
- do not open a held-out episode;
- freeze the negative architecture result and plan the next structural diagnosis.

If source PASS but CA fails, freeze the separation between source accuracy and endpoint usefulness before any new control work.

If source and CA both PASS, the only newly authorized action is a separately committed held-out capture/qualification plan with the same raw visual + SensorCombined recording contract.
