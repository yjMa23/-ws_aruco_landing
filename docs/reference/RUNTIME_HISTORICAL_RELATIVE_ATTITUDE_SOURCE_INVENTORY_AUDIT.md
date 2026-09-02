# Runtime Historical Relative-Attitude Source Inventory Audit Reference

## 1. Motivation

The current endpoint-velocity bottleneck is no longer ambiguous. Offline oracle decomposition has shown that the useful camera-attitude correction is historical relative rotation through the trailing image window, while the current absolute attitude anchor contributes little. The first runtime attempt based on `VehicleOdometry.angular_velocity` failed its physical relative-rotation source gate.

Before designing another estimator, the project must determine what rotational evidence is already present in the frozen raw capture. This avoids inventing an algorithm around a source that was never recorded or whose sample-time semantics cannot support causal reconstruction.

## 2. Source categories

Three source categories are relevant:

### Orientation source

A timestamped quaternion representing vehicle/body attitude. A separately recorded PX4 `VehicleAttitude`-class stream would permit historical relative rotations to be computed directly without integrating angular velocity.

### Filtered angular-rate source

A timestamped body-frame angular-velocity stream such as `VehicleAngularVelocity`. This remains an integration-based candidate, but it may differ in filtering, latency and estimator coupling from `VehicleOdometry.angular_velocity`.

### Raw/IMU gyro source

A timestamped gyro-class stream such as `SensorCombined`. It is lower level and may have higher rate, but requires explicit frame, calibration and bias semantics before it can be considered for integration.

`VehicleOdometry.q/angular_velocity` is the already-tested family and serves only as the audit baseline, not as an alternate candidate.

## 3. Why sample timestamps matter

Historical relative attitude is a short-window motion quantity. Bag receipt/write time can differ from estimator sample time and must not be substituted for the physical sample timestamp.

For a source to be causally useful at image origin `t_k`, every sample used to reconstruct history must have a physical sample timestamp that can be mapped into the same ROS/image time domain without using future samples.

This audit does not yet perform that cross-domain map for a new source. It first requires the source to expose a usable sample timestamp and checks whether its own sample-time sequence is valid and sufficiently dense.

## 4. Rate requirement

The raw camera stream is approximately 27–30 Hz. A rotational source below 20 Hz would provide too few samples to justify immediate historical-relative-attitude qualification on a `0.15 s` image window without introducing an additional interpolation/model assumption.

Therefore the audit uses a pre-registered technical-eligibility floor:

```text
source rate >= 20 Hz
```

This is not an accuracy gate; it only decides whether a source is worth a separately planned physical source-quality test.

## 5. Validity requirements

Orientation source:

```text
finite quaternion
nonzero norm
sample timestamp valid
frame/attitude convention explicit
```

Angular-rate/gyro source:

```text
finite 3-vector
sample timestamp valid
body/sensor frame semantics explicit
```

When the message contains reset counters, calibration flags, clipping flags or device identifiers, the audit reports them but does not invent a new quality model.

## 6. Recorder vs Bag provenance

Two independent facts are required:

1. what the current project recorder is configured to record;
2. what the frozen Bag actually contains.

The Bag is the authoritative evidence for the existing experiment. The current script is used only to explain why a source may be absent and to determine whether a future recapture would require an explicit recorder-contract change.

## 7. Interpretation of outcomes

If a separate orientation stream is already present and causally eligible, it is preferred for the next qualification because it directly supplies historical relative rotation and avoids another angular-rate integration model.

If only a separate rate/gyro stream is present, a future qualification may test exactly one pre-registered integration candidate.

If only `VehicleOdometry` rotational fields were recorded, no alternate runtime source can be honestly qualified from the existing Bag. The correct next action is then a separately planned recorder-contract extension and clean design recapture, not post-hoc retuning of the failed source.

## 8. Safety meaning

This audit has no control authority and no Ground Truth dependency. It cannot authorize changes to the estimator, controller, Landing Window, descent state machine, `NAV_LAND` or Disarm behavior.
