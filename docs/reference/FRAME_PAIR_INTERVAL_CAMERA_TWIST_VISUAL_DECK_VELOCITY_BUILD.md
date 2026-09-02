# Frame-Pair Interval Camera-Twist Visual Deck-Velocity Build

## Scope

Implement only an offline evaluator, deterministic Python regression, and CTest registration. Reuse the committed instantaneous camera-twist source for current Board geometry, KLT correspondences, image receipts, VehicleOdometry timing/release mapping, camera extrinsic and scoring. Do not modify production C++/YAML/controller/state-machine code.

## Runtime data flow

```text
adjacent raw images
  -> frozen same-corner KLT/current PnP origin cohort

VehicleOdometry + odometry timing provenance
  -> released-by-current-image motion records
  -> interval support [t_prev,t_cur]
  -> boundary interpolation / latest-prior hold
  -> per-knot camera twist in NED
  -> trapezoidal interval-average camera twist

current Board metric geometry + normalized KLT flow + average camera angular velocity
  -> unchanged 6-state linear image-motion solve
  -> average relative deck velocity in current camera frame
  -> add average camera linear velocity
  -> deck velocity in NED
```

## Module landing point

Add:

```text
scripts/evaluate_frame_pair_interval_camera_twist_visual_deck_velocity.py
src/aruco_precision_landing_cpp/test/test_frame_pair_interval_camera_twist_visual_deck_velocity.py
```

Register the regression in `src/aruco_precision_landing_cpp/CMakeLists.txt`.

## Reuse requirements

Prefer importing/reusing from committed modules rather than copying:

- instantaneous source `MotionSample`, release/timing loader, camera-twist conversion and image-motion solve;
- tracked optical-flow oracle origin generator;
- baseline velocity scoring/gates helpers;
- project quaternion slerp/rotation helpers.

The new code should only add interval support construction and averaging plus candidate assembly.

## Interval support implementation

For each origin:

1. identify current image receipt;
2. filter VehicleOdometry records to `release<=current image receipt` and `sample_time<=t_cur`;
3. reject invalid frame/quaternion/velocity/angular rate;
4. build one reset-consistent support interval;
5. synthesize `t_prev` boundary by interpolation between already-released bracketing samples;
6. synthesize `t_cur` boundary by latest-prior hold only;
7. enforce every support gap and current hold age `<=0.024 s`;
8. convert each knot to camera linear/angular velocity in NED;
9. trapezoid-integrate and divide by frame-pair `dt`.

No sample with sample time after `t_cur` may be read as an endpoint value even if it was recorded in the Bag.

## Deterministic tests

Tests must cover at least:

- constant body translation averages exactly;
- constant body angular rate and nonzero camera lever arm produce the expected average camera linear velocity;
- changing body attitude maps angular velocity to a common NED frame before averaging;
- start-boundary interpolation uses only samples released by current image;
- current boundary uses latest-prior hold and never a future sample;
- >24 ms gap fails closed;
- reset crossing fails closed;
- midpoint measurement/current release timestamp semantics;
- synthetic static-deck translation/rotation combination recovers zero deck velocity;
- design failure leaves held-out inaccessible.

The test must fail before the evaluator exists, then pass after implementation.

## Frozen design run

Run only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Candidate generation must complete before any GT loader. Score with the frozen gates in the theory document. If any mandatory gate fails, return `FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED` and do not access reserved rigid held-out.

If all gates pass, return only `FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_SUPPORTED_FOR_HELDOUT`; held-out promotion still requires a separately saved and committed plan.

## Validation

Before stage closeout:

```bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 src/aruco_precision_landing_cpp/test/test_frame_pair_interval_camera_twist_visual_deck_velocity.py
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 src/aruco_precision_landing_cpp/test/test_instantaneous_camera_twist_visual_deck_velocity.py
git diff --check

source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root README and package README before the implementation-stage commit.
