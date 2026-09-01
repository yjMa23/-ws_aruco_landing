# Joint Visual-Twist Error-Source Oracle Decomposition — Build & Validation

## 1. Planned artifacts

Only after this plan/reference/build set is committed may implementation add:

```text
scripts/diagnose_joint_visual_twist_error_source_oracle.py
src/aruco_precision_landing_cpp/test/test_joint_visual_twist_error_source_oracle.py
```

No production C++ node, YAML parameter or launch/runtime path is modified.

## 2. Reuse boundary

Reuse existing joint/raw-image helpers for:

- raw image/camera_info decoding;
- ArUco/Planar-Board corner extraction;
- saved static config;
- recorded mapped-sample-time PX4 odometry;
- camera extrinsic composition;
- joint `W=0.20 s` solver;
- deck GT scoring and lag metrics.

The oracle evaluator may add only GT UAV-pose loading/interpolation and ideal corner projection helpers.

## 3. Frozen variants

Implement exactly:

```text
B0 = real corners + recorded PX4 camera trajectory
O1 = real corners + GT UAV/camera trajectory
O2 = ideal GT-consistent corners + recorded PX4 camera trajectory
O3 = ideal GT-consistent corners + GT UAV/camera trajectory
```

Use the same origin timestamps, Board IDs/geometry, intrinsics, distortion, camera extrinsic, `W=0.20 s` and joint solver settings in all four variants.

## 4. GT loading requirements

Use existing simulator GT topics already present in `combined_s1`:

```text
/simulation/deck/ground_truth
/world/aruco/model/x500_mono_cam_down_0/pose
```

If the exact UAV GT topic/child frame differs, resolve it from the same existing evaluator constants rather than inventing a new source.

Validate finite position/quaternion and perform established ENU/FLU -> NED/FRD conversion. Interpolate position linearly and quaternion by normalized shortest-path interpolation at image sample time. Fail closed outside GT support.

## 5. Ideal corner generation

For every real board-observation frame retained in the B0 cohort:

1. preserve the exact observed marker IDs / object-point set;
2. obtain GT deck pose and GT camera pose at that frame time;
3. project those same deck object points through recorded camera intrinsics/distortion;
4. reject nonpositive depth/nonfinite projections;
5. store the resulting pixel set as the O2/O3 ideal observation.

Do not change visible marker identity using GT.

## 6. Required regressions

At minimum cover:

1. ENU position -> NED conversion;
2. FLU orientation -> FRD/NED conversion;
3. GT pose interpolation position;
4. GT quaternion shortest-path interpolation;
5. ideal corner generation exact projection;
6. O1 changes only camera pose, not real image points;
7. O2 changes only image points, not recorded PX4 camera pose;
8. O3 ideal self-consistency on synthetic constant twist;
9. B0 reproduction classification within tolerance;
10. O3 numerical sanity gate boundaries;
11. four-way classification truth table;
12. no rigid held-out loader/path is referenced by the CLI.

Register the test in CTest.

## 7. Execution order

```text
A. targeted regression + git diff --check
B. load combined_s1 only
C. construct common B0/O1/O2/O3 cohort
D. solve all four frozen variants at W=0.20 s
E. score against deck GT
F. apply O3 numerical sanity gate
G. apply frozen O1/O2 classification table
H. write result and stop
I. full workspace regression
J. synchronize docs and commit
```

No held-out episode is used in this stage.

## 8. Reproduction CLI

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_joint_visual_twist_error_source_oracle.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

The output must be one JSON object with frozen parameters, B0/O1/O2/O3 metrics, sanity gates, classification booleans and one conclusion string.

## 9. Final regression

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

Then synchronize `SYSTEM_OVERVIEW`, `NEXT_DEVELOPMENT_PLAN`, `DATA_PROVENANCE`, `OPERATIONS`, docs index, root README and package README before committing the diagnosis stage.
