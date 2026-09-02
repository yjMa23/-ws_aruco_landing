# Explicit Simulator Ground-Truth Velocity Capture Contract

## 1. Purpose

Provide an offline-only, physically native UAV Ground-Truth odometry stream for safe-altitude design captures. The stream exists only to validate runtime-observable UAV/camera velocity sources and must never enter the controller, estimator, Landing Window, state machine, or command path.

Frozen architecture conclusion:

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_READY_FOR_IMPLEMENTATION
```

## 2. Source selection

The selected source is Gazebo Sim 8 `gz::sim::systems::OdometryPublisher` attached to the spawned `x500_mono_cam_down` model.

Reasons:

- the installed Gazebo Harmonic stack contains `libgz-sim8-odometry-publisher-system.so`;
- Gazebo Sim 8 documents the system as a native 2D/3D `gz.msgs.Odometry` publisher;
- the installed multicopter example uses the same plugin with `<dimensions>3</dimensions>`;
- Gazebo integration tests verify message header timestamps, frame identifiers, pose, linear velocity and angular velocity;
- ROS 2 Humble `ros_gz_bridge` already supports `gz.msgs.Odometry <-> nav_msgs/msg/Odometry`, so no custom message is required.

The existing `/simulation/uav/ground_truth_pose` remains a pose-only historical evidence topic. Its publisher in `moving_deck_controller.cpp::on_world_pose()` subscribes to `/world/<world>/pose/info` and fills only `nav_msgs/Odometry.pose`; its zero twist fields are therefore not a physical velocity source.

## 3. Model overlay boundary

Do not modify files under `~/PX4-Autopilot`.

Implementation must add a project-owned, opt-in model overlay for the existing PX4 model name `x500_mono_cam_down`. The overlay reproduces the existing PX4 model composition and adds only the Gazebo `OdometryPublisher` plugin. `scripts/start_sitl.sh` may prepend the overlay model directory to `GZ_SIM_RESOURCE_PATH` only when the explicit GT-velocity capture option is enabled.

Normal runs must continue resolving the unchanged PX4 model and must not publish the new Ground-Truth velocity topic.

## 4. Frozen Gazebo plugin configuration

Use:

```xml
<plugin filename="gz-sim-odometry-publisher-system"
        name="gz::sim::systems::OdometryPublisher">
  <dimensions>3</dimensions>
  <odom_frame>world</odom_frame>
  <robot_base_frame>x500_mono_cam_down_0/base_link</robot_base_frame>
  <odom_publish_frequency>100</odom_publish_frequency>
  <odom_topic>/simulation/uav/ground_truth_odometry_gz</odom_topic>
  <gaussian_noise>0</gaussian_noise>
</plugin>
```

The selected publication rate is 100 Hz, above the >=50 Hz qualification floor and comfortably faster than the approximately 30 Hz raw image stream. It is a capture-contract choice, not a controller rate.

`xyz_offset` and `rpy_offset` remain zero. The existing fixed camera extrinsic is applied offline when camera-center velocity is needed.

## 5. ROS evidence surface

Bridge exactly one direction, Gazebo to ROS:

```text
/simulation/uav/ground_truth_odometry_gz
  gz.msgs.Odometry
    ->
/simulation/uav/ground_truth_odometry
  nav_msgs/msg/Odometry
```

The ROS topic is recorded only when the explicit GT-velocity capture option is enabled.

The bridge must preserve the Gazebo header stamp and the configured frame identifiers. The contract requires:

```text
header.frame_id = world
child_frame_id  = x500_mono_cam_down_0/base_link
pose            = simulator-native model odometry pose
twist           = simulator-native odometry twist
units           = m, m/s, rad/s
```

## 6. Frame semantics

Gazebo world is ENU. The production PX4/controller local frame is NED, and the UAV body convention used by this project is FRD.

The capture validator must not assume the `nav_msgs/Odometry.twist` coordinate convention solely from message type. It must empirically determine and validate the native twist frame before using the channel as physical truth:

1. compare reported linear twist against central finite differences of the same GT odometry pose under both world-ENU and child-body hypotheses;
2. compare reported angular twist against central relative-rotation derivatives under the corresponding hypotheses;
3. require one hypothesis to pass the frozen accuracy gates and be materially better than the alternative where the alternatives differ;
4. freeze the validated mapping in the result document before any runtime-source score is produced.

After validation, conversion to project coordinates is deterministic:

```text
world ENU vector -> local NED: [x_E, y_N, z_U] -> [y_N, x_E, -z_U]
body FLU vector  -> body FRD:  [x_F, y_L, z_U] -> [x_F, -y_L, -z_U]
```

Camera-center linear velocity is derived from the validated body twist and the frozen body-to-camera translation only after the frame hypothesis passes.

## 7. Time contract

The Gazebo OdometryPublisher header stamp is the simulator publication time. The ROS bridge must preserve it as `header.stamp`.

For visual-origin qualification:

- compare each raw image sample time against GT odometry `header.stamp`;
- no receipt-time substitution is allowed;
- latest-prior and bracketing coverage are reported separately;
- no GT sample after an image may be used by a causal runtime-source candidate, but offline derivative validation may use bracketing GT because it is truth-only evidence.

## 8. Frozen design-capture validator

The first capture is safe-altitude `combined seed1` only. It must satisfy all of:

```text
raw GT odometry finite pose/twist                   = 100%
non-degenerate moving-scenario GT linear velocity   > 0
non-degenerate moving-scenario GT angular velocity  > 0 when attitude motion is present
GT source rate                                      >= 50 Hz
sample period P95                                   <= 25 ms
visual-origin latest-prior GT coverage              >= 99%
visual-origin bracketing GT coverage                 >= 99%
header.frame_id / child_frame_id                    exact
bridge stamp monotonicity                           PASS
linear twist vs pose derivative RMSE/P95            <= 0.05 / 0.10 m/s
angular twist vs relative rotation RMSE/P95          <= 0.05 / 0.10 rad/s
five chronological linear-error blocks              = 5/5
worst-block linear RMSE                              <= 0.08 m/s
Safety / Planar / GT false-open gates               PASS
NAV_LAND / automatic Disarm                         0 / 0
descent/contact                                     disabled
```

Derivative validation is frozen as nearest central bracketing samples around each interior GT odometry sample, with full span <=30 ms for the 100 Hz stream. If the actual scheduler yields a wider P95 period than expected, the capture fails rather than changing this gate after observation.

## 9. Stop rules

If the design capture fails any mandatory GT contract gate:

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_NOT_SUPPORTED
```

Do not score VehicleOdometry/VLP accuracy, do not open rigid held-out, and do not tune visual velocity gates.

If all mandatory gates pass:

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING
```

This only authorizes a new, separately planned offline runtime-source scoring stage. It does not authorize production Ground Truth use or a production source switch.

## 10. Safety boundary

The Ground-Truth topic is offline-only evidence. Production code must have no subscription to it. Dynamic descent, contact, `NAV_LAND`, and automatic Disarm remain disabled throughout this architecture and its first capture.