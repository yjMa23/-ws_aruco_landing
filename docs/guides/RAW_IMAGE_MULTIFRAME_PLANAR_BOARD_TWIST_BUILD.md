# Raw-Image Multi-Frame Planar Board Twist — Build & Validation

## 1. Planned artifacts

After this document is committed, implementation may add:

```text
scripts/evaluate_raw_image_multiframe_planar_board_twist.py
src/aruco_precision_landing_cpp/test/test_raw_image_multiframe_planar_board_twist.py
```

No production node source/config is modified in this qualification stage.

## 2. CLI

The evaluator must accept explicit design and held-out episode roots, for example:

```bash
python3 scripts/evaluate_raw_image_multiframe_planar_board_twist.py \
  --design results/raw_visual_safe_altitude_capture_20260901/combined_s1 \
  --held-out results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

The evaluator must emit one JSON object containing provenance, source-generation metrics for all frozen design windows, the selected design-only window (if any), held-out result only after selection, gate booleans and a frozen conclusion.

## 3. Implementation modules

Keep the following helpers testable without rosbag execution where possible:

```text
board_marker_object_corners(...)
select_planar_ippe_pose(...)
transform_deck_pose_to_local_ned(...)
interpolate_vehicle_odometry(...)
fit_trailing_linear_velocity(...)
score_velocity_source(...)
select_design_window(...)
classify_held_out(...)
```

OpenCV/rosbag decoding stays in the outer adapter.

## 4. Detector semantics

Load each episode's `detector_config.yaml` and `controller_config.yaml`; do not silently substitute current working-tree constants when snapshots exist.

Use saved:

```text
dictionary
far_board marker IDs / lengths / deck poses
far_board max reprojection RMSE
camera_extrinsic translation/quaternion
```

The image/camera_info topic names come from the frozen raw sensor-input contract. Raw images must be decoded losslessly from the recorded `sensor_msgs/Image` encoding.

## 5. Ground Truth isolation

Implement source generation and scoring as separate passes/data structures:

```text
raw bag -> candidate source records
candidate source records + GT -> score
```

The source generator function must have no Ground Truth argument and must not subscribe/read GT topics.

Regression must verify that candidate output is unchanged when synthetic scoring GT is changed.

## 6. Design selection

The code must hard-code or otherwise freeze exactly:

```text
windows = [0.08, 0.12, 0.16, 0.20]
minimum_samples = 3
minimum_span_s = 0.06
lag_grid_s = [0.00,0.05,0.10,0.15,0.20,0.25,0.30]
coverage_gate = 0.95
velocity_rmse_gate_mps = 0.10
velocity_p95_gate_mps = 0.20
best_lag_gate_s = 0.10
```

Selection reads design scores only. Held-out loading/scoring must occur only after a design window is selected. If no design candidate passes, the evaluator exits with the NOT_SUPPORTED conclusion without using held-out for promotion.

## 7. Required regression

At minimum test:

1. board marker corner geometry/order;
2. physical plane shift is restored to deck origin;
3. illegal/negative-depth or wrong-normal IPPE candidate rejection;
4. causal previous-pose score selection;
5. trailing linear velocity exact recovery on constant velocity;
6. no future sample enters a trailing window;
7. min samples and min span fail closed;
8. transform composition for a synthetic known camera/body/NED case;
9. vehicle position interpolation;
10. quaternion interpolation normalization/shortest path;
11. fixed lag scorer recovers a synthetic known delay;
12. design selection ignores held-out metrics;
13. frozen source-quality boundary conditions;
14. changing scoring Ground Truth cannot alter generated candidate records.

Register the test in CTest.

## 8. Design/held-out execution order

Execution order is mandatory:

```text
A. run tests and git diff --check
B. generate + score all four candidates on combined_s1 only
C. apply frozen design gate and select W
D. only if C succeeds, score exactly that W on rigid_body_motion_s1
E. freeze PASS/FAIL; do not tune or retry
```

No new SITL is run.

## 9. Full regression and documentation

After qualification:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

Then synchronize:

```text
docs/reference/SYSTEM_OVERVIEW.md
docs/results/DATA_PROVENANCE.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/guides/OPERATIONS.md
docs/README.md
README.md
src/aruco_precision_landing_cpp/README.md
```

and commit the completed stage before starting any CA observation qualification or runtime work.
