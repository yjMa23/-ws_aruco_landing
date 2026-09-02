# Runtime Historical Relative-Attitude Source Inventory Audit Plan

## 1. Goal

Determine whether the existing frozen raw-visual design capture already contains any causal rotational source, independent of `VehicleOdometry.q/angular_velocity`, that can support the next historical-relative-attitude qualification.

This stage follows the frozen conclusions:

```text
VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT
VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SOURCE_NOT_SUPPORTED
```

It is an evidence/source audit only. It does not implement a new attitude estimator and does not authorize held-out access or production source switching.

## 2. Frozen evidence boundary

Read only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Do not read:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL run is part of this audit.

## 3. Candidate source classes

Audit the Bag topic/type inventory and current recorder contract for at least these PX4 rotational source classes when present:

```text
VehicleAttitude / attitude quaternion
VehicleAngularVelocity / filtered body angular velocity
SensorCombined / gyro-class IMU angular velocity
VehicleOdometry.q / VehicleOdometry.angular_velocity
```

Do not assume a source exists because its PX4 message type exists locally. A source is considered recorded only if the frozen Bag contains the corresponding topic with messages.

Also discover any other PX4-output topic whose message type contains an attitude quaternion or angular-velocity/gyro payload and report it explicitly rather than silently ignoring it.

## 4. Recorder-provenance audit

Read the current `scripts/start_sitl.sh` Bag topic list and compare it with the frozen Bag inventory.

Report:

```text
configured PX4 rotational topics
actual Bag rotational topics
configured-but-missing topics
Bag-only rotational topics
```

The audit must distinguish:

- source unavailable because it was never recorded;
- source recorded but message/timing semantics are unsuitable;
- source recorded and technically eligible for a later source-quality qualification.

## 5. Causal eligibility checks

For every recorded candidate source, report:

```text
topic name
ROS message type
message count
first/last sample timestamp
sample-time monotonicity violations
nonpositive sample-timestamp count
nonfinite rotational-payload count
invalid quaternion count, if orientation source
reset/discontinuity field and distribution, if available
median/P50/P95 sample period
approximate source rate
frame semantics from the locally installed message contract
```

A candidate is technically eligible for a later qualification only if all applicable checks hold:

```text
message count > 0
valid sample timestamp coverage >= 0.99
sample-time monotonicity violations = 0
finite rotational payload coverage = 1.00
quaternion validity coverage = 1.00 for orientation source
source rate >= 20 Hz
frame semantics are explicit from the local message definition
```

This gate is only about data availability/causality, not physical accuracy.

## 6. Independence rule

`VehicleOdometry.q` and `VehicleOdometry.angular_velocity` are the already-evaluated production source family and do not count as an alternate source.

A later qualification candidate must come from a separately recorded PX4 topic/message stream or a lower-level IMU/attitude stream with its own sample timestamp provenance.

## 7. Frozen classification

Apply in order:

```text
Bag/recorder provenance cannot be reconstructed
-> RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_AUDIT_PROVENANCE_MISMATCH

at least one independent orientation source passes causal eligibility
-> RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ORIENTATION_SOURCE_AVAILABLE_FOR_QUALIFICATION

no independent orientation source passes, but an independent angular-rate/gyro source passes
-> RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_RATE_SOURCE_AVAILABLE_FOR_QUALIFICATION

independent rotational topic exists but none passes causal eligibility
-> RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_PRESENT_BUT_NOT_CAUSALLY_QUALIFIED

only VehicleOdometry rotational fields are recorded
-> RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ALTERNATE_SOURCE_NOT_RECORDED
```

No physical-GT accuracy scoring is performed in this stage.

## 8. Required output

Produce one machine-readable JSON result containing:

```text
frozen episode
recorder rotational-topic contract
all Bag rotational-topic candidates
per-source timing/rate/validity/frame diagnostics
eligible independent source list
held_out_accessed=false
one frozen conclusion
```

## 9. Safety and leakage boundary

Forbidden:

- rigid held-out access;
- Ground Truth scoring;
- new SITL capture;
- adding recording topics during this stage;
- attitude/rate gain or bias fitting;
- timing-offset search;
- production estimator/source changes;
- Landing Window/state-machine changes;
- future horizontal twist production use;
- dynamic descent/contact;
- `NAV_LAND`;
- automatic Disarm.

## 10. Stage completion

Before implementation, commit this plan together with matching reference and build/validation documentation.

After exactly one `combined_s1` audit:

1. freeze one classification;
2. synchronize result/provenance/system/operations/README/next-plan docs;
3. run targeted regression, full workspace build/test and `git diff --check`;
4. commit the completed audit stage.
