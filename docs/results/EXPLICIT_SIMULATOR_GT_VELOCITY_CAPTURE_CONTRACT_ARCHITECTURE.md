# Explicit Simulator Ground-Truth Velocity Capture Contract Architecture Result

## Conclusion

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_READY_FOR_IMPLEMENTATION
```

## Audit findings

- `/simulation/uav/ground_truth_pose` is published by `moving_deck_controller.cpp::on_world_pose()` from Gazebo `/world/<world>/pose/info`.
- That publisher intentionally fills only `nav_msgs/msg/Odometry.pose`; twist is never assigned, which explains the previously observed `2362/2362` zero linear/angular twist records.
- The installed Gazebo Sim 8 stack provides `gz::sim::systems::OdometryPublisher` (`libgz-sim8-odometry-publisher-system.so`).
- The installed Gazebo multicopter example attaches this native publisher to a vehicle with `<dimensions>3</dimensions>`.
- Gazebo documentation defines configurable `odom_frame`, `robot_base_frame`, `odom_publish_frequency`, `odom_topic`, offsets and noise; default frequency is 50 Hz.
- Gazebo integration tests verify header timestamps, frame identifiers, pose, linear velocity and angular velocity from the native odometry message.
- ROS 2 Humble `ros_gz_bridge` includes direct `gz.msgs.Odometry <-> nav_msgs/msg/Odometry` support, so no custom ROS message is needed.
- The PX4 `x500_mono_cam_down` SDF currently has no OdometryPublisher plugin.

## Frozen architecture

Use a project-owned opt-in overlay of `x500_mono_cam_down`, never modify `~/PX4-Autopilot` directly. The overlay adds only:

```text
Gazebo Sim 8 OdometryPublisher
dimensions=3
odom_frame=world
robot_base_frame=x500_mono_cam_down_0/base_link
odom_publish_frequency=100 Hz
odom_topic=/simulation/uav/ground_truth_odometry_gz
gaussian_noise=0
```

Bridge the native odometry one-way into ROS standard `nav_msgs/msg/Odometry`, record it only under an explicit GT-velocity capture option, and prohibit any production subscriber.

## Frame/time policy

The plugin's world-fixed and robot-base frame identifiers are explicit. However, the exact twist coordinate interpretation used after ROS bridging is not promoted solely from message convention. The first design capture must empirically validate native linear twist against central pose derivatives and native angular twist against central relative-rotation derivatives under the pre-registered frame hypotheses.

The native Gazebo header stamp is the sample time and must be preserved by the bridge. Receipt time must not replace it.

## Frozen design gates

```text
finite GT pose/twist                       100%
source rate                               >=50 Hz
period P95                                <=25 ms
visual-origin latest-prior coverage       >=99%
visual-origin bracketing coverage         >=99%
frame/time semantic validator             PASS
linear derivative agreement RMSE/P95      <=0.05/0.10 m/s
angular derivative agreement RMSE/P95     <=0.05/0.10 rad/s
five chronological blocks                 5/5
worst-block linear RMSE                    <=0.08 m/s
Safety/Planar/GT false-open                PASS
NAV_LAND / auto Disarm                     0 / 0
descent/contact                            disabled
```

Central derivative validation uses immediate lower/upper native odometry neighbors with total span `<=30 ms`; this value is frozen before any new capture.

## Safety and held-out boundary

This architecture is Ground-Truth evidence only. It does not authorize production GT use, VehicleOdometry/VLP source switching, Landing Window changes, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.

The first capture is `combined seed1` only. Reserved rigid held-out remains inaccessible until a later separately committed plan after this design contract passes.