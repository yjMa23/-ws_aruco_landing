# Explicit Simulator Ground-Truth Velocity Capture Contract Architecture Plan

## Goal

Define a reproducible simulator Ground-Truth velocity capture contract that provides physical UAV body/camera linear velocity with known frame/time semantics and >=99% coverage at visual-origin times.

This stage begins with source/publisher audit and theory/build. No recorder or simulator modification is authorized until the exact source contract and validator are documented and committed.

## Motivation

Two frozen offline truth paths are insufficient for formal runtime-source scoring:

```text
CURRENT_CAMERA_LINEAR_VELOCITY_PHYSICAL_ORACLE_INSUFFICIENT
POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_NOT_SUPPORTED
```

The existing `/simulation/uav/ground_truth_pose` supplies valid ~50 Hz pose but all Odometry twist fields are zero. The fixed pose-derived quadratic derivative is numerically strong but fails the pre-registered independent <=25 ms chord common-coverage gate (`79.5524% <95%`).

A new explicit physical velocity evidence channel is therefore required before VehicleOdometry/VLP accuracy can be compared.

## Stage A: publisher/source audit

After this plan is committed, inspect only committed project/simulator configuration and current `combined_s1` metadata to determine:

1. where `/simulation/uav/ground_truth_pose` is published;
2. why its twist fields are zero;
3. whether Gazebo Harmonic already exposes a native model/link odometry or linear/angular velocity source for `x500_mono_cam_down_0`;
4. whether an existing ROS/GZ bridge type can preserve native velocity without adding a custom message;
5. exact frame, child frame, units, timestamp source and update rate of each admissible native candidate.

Do not generate a new Bag during Stage A.

## Preferred source order

Use the first source that is both physically native and has explicit semantics:

1. existing Gazebo model/link Odometry carrying pose + twist;
2. existing Gazebo model/link linear/angular velocity topics with timestamp;
3. a minimal simulator-side Ground Truth publisher reading native link world pose + world linear/angular velocity in the same update callback;
4. pose finite-difference is last resort and cannot be reintroduced without a new plan.

No controller/PX4 estimate may be labeled Ground Truth.

## Frozen target ROS contract

The preferred ROS evidence surface is standard:

```text
nav_msgs/msg/Odometry
```

with one dedicated Ground Truth topic. Theory/build must freeze before implementation:

```text
header.stamp source
header.frame_id
child_frame_id
pose frame
linear velocity frame
angular velocity frame
ENU/NED and FLU/FRD conversion
units
publisher/update rate
validity/nonfinite behavior
```

If standard Odometry cannot truthfully express the native source without ambiguity, stop and document the required standard alternative; do not invent a custom message in this stage.

## Frozen capture qualification goals

Before implementation, theory/build must pre-register at least:

```text
raw GT velocity sample validity                = 100%
non-degenerate moving-scenario velocity        > 0 when physical motion is present
visual-origin latest/bracketed coverage        >= 99%
GT source rate                                  >= 50 Hz
sample period P95                              <= 25 ms
frame/time semantic validator                  PASS
linear velocity vs physical pose derivative    RMSE <= 0.05 m/s, P95 <= 0.10 m/s
angular velocity vs physical relative rotation RMSE <= 0.05 rad/s, P95 <= 0.10 rad/s
5 chronological blocks                         = 5/5
worst-block linear RMSE                         <= 0.08 m/s
```

Exact validation derivative/window and pairing tolerance must be frozen in theory/build before any new capture is generated.

## Safe capture boundary

Any future design capture created under this contract must remain safe-altitude only:

```text
descent disabled
final descent disabled
contact disabled
NAV_LAND disabled
automatic Disarm disabled
```

The first new capture is design-only `combined seed1`. Reserved rigid held-out remains forbidden until the GT velocity contract itself passes design qualification and a separate held-out plan is committed.

## Anti-leakage

The Ground Truth velocity topic may be recorded and consumed only by offline validators/evaluators. It must not be subscribed by production estimator/controller/Landing Window/state machine.

## Stage sequence

1. Save and commit this plan.
2. Audit current publisher and native Gazebo source inventory.
3. Freeze exact source + frame/time contract in theory/build/reference docs and commit.
4. Save/commit separate implementation/capture/qualification plan.
5. Test-first implement only the minimal publisher/bridge/recorder/validator changes required.
6. Run safe-altitude design capture only if implementation prerequisites pass.
7. Validate contract; sync docs; full regression; commit.
8. Only after a clean PASS may a separate runtime-source scoring plan be created.

## Safety

No rigid held-out, production velocity source switch, Landing Window change, dynamic descent/contact, `NAV_LAND`, or automatic Disarm is authorized by this plan.
