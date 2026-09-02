# VehicleAngularVelocity Minimal DDS Export and Recorder Contract Implementation

## 1. Frozen implementation checkpoint

The acquisition-only implementation required before a clean `VehicleAngularVelocity` design capture is complete.

PX4 uXRCE-DDS commit:

```text
2ba5840a19ab00f92ce66ee5c09060745d3c6725
feat(uxrce_dds): export vehicle angular velocity
```

Baseline plan checkpoint:

```text
76d1d7a plan vehicle angular velocity source qualification
```

No design capture or physical source qualification is included in this checkpoint.

## 2. PX4 change

In `/home/j/PX4-Autopilot`, exactly the existing commented uXRCE-DDS publication was enabled:

```text
/fmu/out/vehicle_angular_velocity
px4_msgs::msg::VehicleAngularVelocity
```

Only the tracked file below was committed:

```text
src/modules/uxrce_dds_client/dds_topics.yaml
```

The four pre-existing dirty submodule entries were not staged, reset or changed by this work.

## 3. PX4 build validation

The generated uXRCE-DDS bridge and PX4 SITL binary were rebuilt successfully:

```text
cmake --build build/px4_sitl_default --target modules__uxrce_dds_client -j2   PASS
cmake --build build/px4_sitl_default --target px4 -j2                        PASS
```

Generated `dds_topics.h` contains the `vehicle_angular_velocity` uORB include, size assertion, serializer and `/fmu/out/vehicle_angular_velocity` publication entry.

## 4. Baseline recorder change

The static rosbag topic contract in:

```text
scripts/start_sitl.sh
```

now records:

```text
/fmu/out/vehicle_odometry
/fmu/out/vehicle_attitude
/fmu/out/vehicle_angular_velocity
/fmu/out/sensor_combined
```

This is acquisition-only. No `VehicleAngularVelocity` production subscription, estimator input, controller input, parameter or state-machine dependency was added.

## 5. Safety dry-run

The frozen `combined seed1` safe-altitude command was regenerated with:

```text
environment                  = marine
scenario                     = combined
seed                         = 1
tracking_mode                = PREDICTION_INFORMED_REFERENCE_MPC
gnss_profile                 = ideal
rendezvous altitude          = 7.0 m
velocity feedforward gain    = 0.25
prediction lookahead         = 0.45 s
record_camera_debug          = true
record duration              = 30 s
```

Dry-run command inspection confirms:

```text
fixed-lag MPC shadow         disabled
fixed-lag control authority  disabled
relative descent             disabled
final descent                disabled
terminal contact             disabled
```

No `NAV_LAND` or automatic Disarm path is introduced by the recorder change.

## 6. Targeted validation

```text
runtime attitude-source recorder contract = 8/8 PASS
dry-run command generation                = PASS
git diff --check                          = PASS
```

Fresh full-workspace validation before the baseline implementation commit:

```text
colcon build                       PASS
colcon test-result                 534 tests, 0 errors, 0 failures, 0 skipped
git diff --check                   PASS
```

## 7. Next authorized action

After this baseline checkpoint is committed and the baseline repository is clean, the next action is exactly one pre-registered:

```text
results/vehicle_angular_velocity_source_capture_20260902/combined_s1
```

safe-altitude design capture using `--require-clean-git`.

No source accuracy claim, CA solve, rigid held-out access, production source switch, Landing Window change, dynamic descent or contact is authorized by this implementation checkpoint.
