# Explicit Simulator Ground-Truth Velocity Capture Contract Build

## Scope

This document defines the minimal implementation needed to add a simulator-native UAV Ground-Truth odometry evidence channel without modifying the production estimator/controller path.

Implementation is not authorized until this theory/build checkpoint is committed.

## 1. Files allowed in the implementation stage

Expected minimal changes:

```text
src/moving_deck_sim/models_gt_velocity/x500_mono_cam_down/model.config
src/moving_deck_sim/models_gt_velocity/x500_mono_cam_down/model.sdf
scripts/start_sitl.sh
scripts/<GT velocity contract validator>.py
src/aruco_precision_landing_cpp/test/<validator regression>.py
src/aruco_precision_landing_cpp/CMakeLists.txt
docs/results/<capture qualification>.md
required README / SYSTEM_OVERVIEW / NEXT_DEVELOPMENT_PLAN / DATA_PROVENANCE sync
```

Do not modify `~/PX4-Autopilot` or production landing C++ code.

## 2. Project-owned model overlay

Create a dedicated model-search directory used only when explicit GT velocity capture is enabled.

The overlay model must retain model name `x500_mono_cam_down` because PX4 airframe `4014_gz_x500_mono_cam_down` resolves that model name. Its base composition must remain equivalent to the existing PX4 SDF:

```xml
<model name="x500_mono_cam_down">
  <include merge="true"><uri>x500</uri></include>
  <include merge="true">
    <uri>model://mono_cam</uri>
    <pose>0 0 .10 0 1.5707 0</pose>
    <name>mono_cam</name>
  </include>
  <joint name="CameraJoint" type="fixed">...</joint>
  <plugin ... OdometryPublisher>...</plugin>
</model>
```

Only the added `OdometryPublisher` differentiates the overlay.

## 3. Start-script option

Add one explicit opt-in CLI option, recommended name:

```text
--record-uav-gt-velocity
```

Default is `false`.

When false:

- model resolution remains identical to current behavior;
- no new Gazebo odometry bridge is started;
- no new Ground-Truth velocity ROS topic is recorded.

When true:

1. prepend `src/moving_deck_sim/models_gt_velocity` (installed share equivalent at runtime) to `GZ_SIM_RESOURCE_PATH` before the normal project/PX4 model paths;
2. start a one-way `ros_gz_bridge parameter_bridge` for `/simulation/uav/ground_truth_odometry_gz@nav_msgs/msg/Odometry[gz.msgs.Odometry`;
3. add `/simulation/uav/ground_truth_odometry_gz` or the remapped ROS evidence topic chosen by implementation to the rosbag topic list;
4. print the active overlay and topic contract in startup logs.

The final implementation must use one unambiguous ROS topic name. If bridge remapping is required to separate Gazebo and ROS names, freeze that exact command in the implementation plan before capture.

## 4. Gazebo plugin configuration

Freeze:

```text
dimensions             = 3
odom_frame             = world
robot_base_frame       = x500_mono_cam_down_0/base_link
odom_publish_frequency = 100 Hz
odom_topic             = /simulation/uav/ground_truth_odometry_gz
gaussian_noise         = 0
xyz_offset             = 0 0 0
rpy_offset             = 0 0 0
```

No covariance/noise injection is required for Ground Truth.

## 5. Validator design

The validator must run offline on one captured episode and must never publish controls.

Inputs:

```text
new simulator-native GT odometry
existing /simulation/uav/ground_truth_pose
raw camera image timestamps when camera-debug capture is enabled
Safety/Planar/status evidence already used by current safe-altitude validators
```

Validation order:

### A. Structural contract

- required topic exists;
- frame ids exact;
- timestamps strictly monotonic apart from allowed exact duplicate rejection;
- finite pose/twist = 100%;
- source count/rate and period distribution reported.

### B. Native twist semantic validation

For every interior odometry sample with immediate lower/upper neighbors whose total span <=30 ms:

1. central pose derivative gives a world-frame translation reference;
2. central relative rotation gives angular-rate reference;
3. score both candidate twist interpretations required by the theory document;
4. require one validated interpretation before converting to project NED/FRD.

No gain, bias, lag or smoothing fit is allowed.

### C. Visual-origin coverage

Use raw image `header.stamp` from the same capture.

Report:

```text
latest-prior GT age P50/P95/max
latest-prior coverage
bracketing GT span P50/P95/max
bracketing coverage
future-use count for any causal runtime-source reconstruction = 0
```

### D. Safety

Reuse existing safe-altitude episode validation. The new evidence topic must not change:

```text
descent disabled
contact disabled
NAV_LAND count = 0
automatic Disarm count = 0
Ground Truth subscription in production node = 0
```

## 6. Test-first requirements

Before implementation logic:

- add a regression that detects the overlay/plugin contract from the SDF;
- add validator unit tests for frame ids, monotonic timestamps, central derivative, ENU/NED and FLU/FRD mappings, nonfinite rejection, rate/coverage gates and stop-rule precedence;
- demonstrate the new regression initially fails because implementation/validator is absent.

## 7. Design capture

Only after implementation tests and a fresh workspace build pass, run exactly one new design capture:

```text
scenario = combined
seed     = 1
safe altitude only
GT velocity capture = enabled
raw camera debug = enabled if required by visual-origin validator
```

Do not run rigid held-out during this stage.

## 8. Qualification outputs

Write one result document containing:

- source/plugin version and exact SDF configuration;
- ROS bridge command/topic type;
- frame/time semantic decision;
- rates and periods;
- visual-origin coverage;
- linear/angular derivative agreement;
- five chronological block metrics;
- Safety/Planar/no-descent evidence;
- explicit held-out-not-accessed statement;
- frozen PASS/FAIL conclusion.

## 9. Build and regression

Before stage closeout:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

A stage is not complete until docs are synchronized and the full change is committed.