# Runtime Attitude Source Recording Contract and Design Capture Reference

## 1. Why a new capture is required

The existing raw-visual `combined_s1` Bag is sufficient for image-space reconstruction but records only `VehicleOdometry` as a PX4 rotational source. Offline oracle decomposition has already shown that historical relative camera attitude is the material endpoint-velocity error channel, while the current absolute attitude anchor is not. The existing `VehicleOdometry.angular_velocity` reconstruction failed its source-quality gate.

Therefore another offline algorithm cannot be honestly evaluated from the existing Bag. New evidence is required, but the acquisition change should be smaller than a production estimator change.

## 2. Why VehicleAttitude is primary

The locally installed `px4_msgs/msg/VehicleAttitude` contract provides:

```text
timestamp_sample
q(w,x,y,z)
FRD body -> NED earth-frame quaternion
quat_reset_counter
```

A timestamped attitude stream allows direct historical relative rotations:

```text
DeltaR(t_i,t_k) = R_NB(t_i)^T R_NB(t_k)
```

without integrating angular rate. This directly matches the physical quantity that passed in the H1 oracle.

## 3. Why SensorCombined is diagnostic only

`SensorCombined.gyro_rad` provides high-rate FRD body angular velocity, but it is a lower-level gyro-class measurement and would require an integration/bias model for attitude history. Because a higher-level direct attitude stream is available from the same PX4 DDS bridge, the new capture records SensorCombined only to preserve diagnostic optionality.

It cannot become the preferred candidate after seeing the new capture unless a separate plan pre-registers that comparison.

## 4. Why VehicleAngularVelocity is not required

The local PX4 `dds_topics.yaml` contains a `VehicleAngularVelocity` entry that is currently commented out, while `VehicleAttitude`, `SensorCombined`, and `VehicleOdometry` are exported. Requiring a non-exported topic would turn this evidence stage into a PX4 middleware-configuration change, which is outside the minimum recorder-only scope.

Therefore this stage does not change PX4 DDS publication configuration.

## 5. Acquisition-only isolation

Adding a topic to `ros2 bag record` does not create a controller subscription. The safety invariant is:

```text
PX4 publishes -> DDS bridge -> rosbag recorder only
```

with no new edge into:

```text
aruco_precision_landing_cpp controller
TargetStateEstimator
DeckMotionEstimator
Landing Window
state machine
setpoint generation
```

Static regression must verify that no production source file gains `VehicleAttitude` or `SensorCombined` subscription code as part of this change.

## 6. Clean-commit provenance

The experiment runner already supports `--require-clean-git` and writes commit/dirty provenance into each episode manifest. A new source-quality study must not mix implementation edits with dirty-generation data.

The required sequence is:

```text
plan commit
-> recorder implementation/docs commit
-> clean workspace
-> one combined seed1 capture
-> validate capture
-> document result
```

## 7. Existing raw sensor-input contract remains authoritative

The project intentionally separated the raw sensor-input contract from the older debug-image pairing contract. The new rotational source capture must continue to satisfy the raw image/camera_info/VehicleOdometry/config/Safety/Planar/GT-false-open/no-descent contract.

Adding `VehicleAttitude` does not weaken or replace those requirements.

## 8. VehicleAttitude technical sufficiency

A later source-quality qualification needs historical attitude at image times. Before accuracy scoring, the source must demonstrate:

```text
sample timestamps are present and monotonic
quaternions are finite and nonzero
rate is high enough relative to camera sampling
reset semantics are observable
frame convention is explicit
```

The stage uses a `20 Hz` minimum so a 0.15 s image-history window has at least practical temporal support without introducing a new sparse-source model.

## 9. Safety meaning

A passing capture means only:

```text
VehicleAttitude evidence is now available for an offline design qualification.
```

It does not mean VehicleAttitude is more accurate, does not authorize a production source switch, and does not unlock dynamic descent/contact.
