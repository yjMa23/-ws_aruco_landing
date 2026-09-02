# Runtime Historical Relative-Attitude Source Inventory Audit Result

## 1. Frozen conclusion

The pre-registered design audit freezes:

```text
RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ALTERNATE_SOURCE_NOT_RECORDED
```

The frozen raw-visual `combined_s1` Bag contains only the already-evaluated `VehicleOdometry` rotational source family. No independent `VehicleAttitude`, `VehicleAngularVelocity`, `SensorCombined`, or other PX4-output attitude/gyro stream is recorded, so the existing Bag cannot support another honest runtime historical-relative-attitude qualification.

## 2. Evidence boundary

Plan/reference/build checkpoint:

```text
95d33bf plan runtime relative attitude source inventory audit
```

Read only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

The reserved rigid held-out Bag was not opened. Ground Truth was not loaded or scored.

## 3. Recorder contract

The current static Bag topic list in `scripts/start_sitl.sh` contains:

```text
/fmu/out/vehicle_odometry
```

but does not contain:

```text
/fmu/out/vehicle_attitude
/fmu/out/vehicle_angular_velocity
/fmu/out/sensor_combined
```

Therefore the absence in the frozen Bag is explained by the recorder contract rather than a post-hoc topic-filtering decision.

## 4. Frozen Bag inventory

The Bag contains `115` topics. The complete deterministic rotational-source discovery found exactly:

```text
/fmu/out/vehicle_odometry    px4_msgs/msg/VehicleOdometry
```

and no independent alternate rotational source.

Recorder/Bag provenance:

```text
configured rotational topics        = [/fmu/out/vehicle_odometry]
actual rotational topics            = [/fmu/out/vehicle_odometry]
configured-but-missing              = []
Bag-only rotational topics          = []
provenance_ok                        = true
```

## 5. VehicleOdometry baseline diagnostics

The already-tested baseline family is technically well recorded:

```text
message count                        = 4679
valid sample timestamps              = 4679 / 4679 = 100%
nonpositive sample timestamps        = 0
sample-time monotonicity violations  = 0
sample period P50/P95                = 0.008 / 0.016 s
approximate source rate              = 125 Hz
nonfinite rotational payload         = 0
invalid quaternion                   = 0
reset counter distribution           = {12: 4679}
```

Local message semantics are explicit:

```text
q                 : FRD body -> NED/pose-frame Hamilton quaternion
angular_velocity  : body-fixed FRD rad/s
```

All technical availability gates pass for `VehicleOdometry`; however it is explicitly excluded from alternate-source promotion because its quaternion/angular-rate family has already been evaluated.

## 6. Missing candidate streams

The locally installed `px4_msgs` contracts show the following potentially useful independent sources:

```text
VehicleAttitude
  timestamp_sample
  q: FRD body -> NED earth frame

VehicleAngularVelocity
  timestamp_sample
  xyz: bias-corrected FRD body angular velocity [rad/s]

SensorCombined
  timestamp
  gyro_rad: FRD body angular velocity [rad/s]
```

None is present in the frozen Bag. Consequently:

```text
eligible_independent_sources = []
```

No physical source-quality or CA endpoint scoring is authorized from this dataset.

## 7. Interpretation

The prior oracle result `VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT` remains the active causal direction, but the existing evidence package lacks an independent runtime stream with which to test it. The correct next action is a separately committed recorder-contract extension and a new safe-altitude design capture, preferably recording `VehicleAttitude` because it directly supplies historical attitude and avoids another angular-rate integration model. Recording the filtered-rate and gyro streams may be added as diagnostics, but they cannot replace the direct-attitude priority without a new plan.

The failed `VehicleOdometry.angular_velocity` route must not be retuned on the same data.

## 8. Safety boundary

This audit changed no production topic subscriptions, estimator, controller, Landing Window, state machine or descent behavior. It generated no new SITL data and used no Ground Truth.

Dynamic descent/contact, future horizontal twist production use, `NAV_LAND` and automatic Disarm remain unauthorized.

## 9. Regression validation

```text
targeted regression                 20/20 PASS
colcon build                         PASS
colcon test-result                   528 tests, 0 errors, 0 failures, 0 skipped
git diff --check                     PASS
```

## 10. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/audit_runtime_historical_relative_attitude_sources.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Expected conclusion:

```text
RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ALTERNATE_SOURCE_NOT_RECORDED
```
