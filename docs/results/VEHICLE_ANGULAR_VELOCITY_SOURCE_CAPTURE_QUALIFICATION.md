# VehicleAngularVelocity Clean Capture and Historical Relative-Attitude Source Qualification Result

## 1. Frozen conclusion

The pre-registered design qualification freezes:

```text
VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_SOURCE_CONTRACT_FAILED
```

The clean safe-altitude episode itself passed all required baseline gates and `VehicleAngularVelocity` was recorded at nominal `250 Hz` with valid monotonic timestamps and finite rate values. However, the recorded source stream contains multiple large native sample gaps, including a maximum `1.016 s` gap, violating the frozen acquisition contract:

```text
sample-period max <= 0.020 s
```

Therefore physical Ground Truth relative-attitude scoring was not run. No CA endpoint solver or held-out data was accessed.

Per the pre-registered stop rule, existing PX4 rotational-topic enumeration is now closed. The next research task must move to a higher-level historical attitude / visual-inertial relative-rotation architecture rather than trying another topic or relaxing this source gate.

## 2. Plan and implementation checkpoints

Primary plan/reference/build checkpoint:

```text
76d1d7a plan vehicle angular velocity source qualification
```

PX4 acquisition commit:

```text
2ba5840a19ab00f92ce66ee5c09060745d3c6725
feat(uxrce_dds): export vehicle angular velocity
```

Baseline recorder implementation commit:

```text
fc077bbbe83861d187931a666b97daa44049e451
record vehicle angular velocity source
```

Storage-recovery plan checkpoints:

```text
41c36bb plan vehicle angular velocity capture storage recovery
63e43a8 revise vehicle angular velocity capture storage recovery
```

## 3. First capture attempt: infrastructure failure only

The first clean capture attempt used the original frozen project output path and baseline commit `fc077bb`.

It did not complete because `/home` reached ENOSPC during rosbag SQLite writing:

```text
rosbag2_storage_plugins::SqliteException
SQLite error (13): database or disk is full
```

At diagnosis:

```text
/home free space              = 2.7 MB
failed partial capture size   = 5.1 GB
```

This attempt never produced a completed episode and was never scored. Its `manifest.json`, `run.log` and configs were retained as compact failure evidence; the unscorable partial `bag_0.db3` payload was zeroed to release disk space.

The storage recovery was separately pre-registered before retry. No experiment parameter, source parameter or acceptance threshold changed.

## 4. Infrastructure retry evidence

Because `/tmp` is on the root filesystem with about `81 GB` free, the single authorized infrastructure retry wrote to:

```text
/tmp/vehicle_angular_velocity_source_capture_20260902/combined_s1
```

The experiment arguments remained frozen:

```text
environment                  = marine
scenario                     = combined
seed                         = 1
gnss_profile                 = ideal
tracking_mode                = PREDICTION_INFORMED_REFERENCE_MPC
rendezvous altitude          = 7.0 m
velocity feedforward gain    = 0.25
prediction lookahead         = 0.45 s
record_camera_debug          = true
record duration              = 30 s
fixed-lag MPC shadow         = disabled
fixed-lag control authority  = disabled
relative/final descent       = disabled
terminal contact             = disabled
```

Retry baseline Git provenance:

```text
git_commit = 63e43a87c87270c5addc918370738454149848fd
git_dirty  = false
```

## 5. Retry episode baseline gates

The completed retry episode reports:

```text
episode success                         PASS
evaluation                              PASS
Safety Gate                             PASS
Planar Board Gate                       PASS
dynamic GT false-open gate              PASS
raw sensor-input contract               PASS
manifest git clean                      PASS
fixed-lag shadow disabled               PASS
fixed-lag control authority disabled    PASS
relative/final descent                  0
contact                                 0
NAV_LAND                                0
automatic Disarm                        0
```

Raw sensor-input evidence:

```text
raw images                    = 1387
raw image rate                = 30.2171 Hz
camera_info                   = 1397
camera_info rate              = 29.6870 Hz
image -> camera_info pairing  = 1387/1387 = 100%
```

The runner top-level exit remained `1` only because one episode observed multi-marker counts `{2,4}` rather than the matrix aggregate target `{2,3,4}`. This is the same known matrix-level condition as the preceding design capture and does not override the episode-level baseline/source gates.

## 6. VehicleAngularVelocity acquisition evidence

The Bag contains:

```text
VehicleAngularVelocity messages         = 11426
valid timestamp_sample coverage         = 100%
finite xyz coverage                     = 100%
finite xyz_derivative coverage          = 100%
timestamp monotonic violations          = 0
P50 sample period                       = 0.004 s
P95 sample period                       = 0.004 s
approximate rate                        = 250 Hz
max sample period                       = 1.016 s
```

Pre-registered acquisition gates:

```text
messages present                        PASS
timestamp coverage = 1.00              PASS
timestamp monotonic                    PASS
finite xyz = 1.00                      PASS
rate >= 100 Hz                         PASS
P95 period <= 0.010 s                  PASS
max period <= 0.020 s                  FAIL
```

The largest observed gaps were:

```text
1.016 s
0.176 s
0.072 s
0.016 s
0.012 s
```

Counts:

```text
gaps > 20 ms = 3
gaps > 10 ms = 5
```

The `1.016 s` gap spans native timestamps:

```text
1788347133212416 us
-> 1788347134228416 us
```

This is not a marginal numerical tolerance issue and cannot be waived under the frozen source contract.

## 7. Runtime construction diagnostics

Before any physical GT loader call, the evaluator constructed the complete runtime-only P0/candidate family:

```text
eligible P0 runtime windows          = 939
candidate accepted windows           = 938
candidate coverage                   = 938/939 = 99.8935%
frame queries                        = 4694
query -> PX4 native mapping          = 4694/4694 = 100%
mapping failure origins             = 0
support-gap rejected origins        = 1
nonfinite rejected origins          = 0
nonmonotonic rejected origins       = 0
other rejected origins              = 0
```

Although runtime-window coverage exceeds the separate frozen `>=99%` threshold, the capture-level max-gap source contract has higher precedence and failed. The evaluator therefore stopped before physical source scoring exactly as planned.

## 8. Physical score access boundary

```text
physical relative-attitude GT score = NOT RUN
CA endpoint solver                   = NOT RUN
rigid held-out                       = NOT ACCESSED
production source switch             = NOT PERFORMED
```

No pooled/oldest RMSE ratio exists for this source because source-contract failure occurs before the GT scoring stage.

## 9. Targeted implementation validation

New evaluator regression:

```text
19/19 PASS
```

The tests cover ZOH integration, partial segments, reverse noncommuting SO(3) multiplication, gap rejection, current-anchor/non-attitude invariants, frozen gate boundaries, classification precedence and anti-leakage/no-held-out/no-CA structure.

Fresh full-workspace validation after documentation synchronization:

```text
colcon build                       PASS
colcon test-result                 535 tests, 0 errors, 0 failures, 0 skipped
git diff --check                   PASS
```

## 10. Stop rule and next direction

The plan explicitly declared this the last pre-registered existing PX4 rotational-topic candidate.

Because the result is not:

```text
VEHICLE_ANGULAR_VELOCITY_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_FOR_CA_QUALIFICATION
```

all of the following are now forbidden as rescue actions:

```text
another PX4 rotational topic search
changing gyro filters
refitting gyro bias/gain
timing-offset search
changing W
changing seed
relaxing max-gap or 0.75x material gates
opening rigid held-out data
```

The next highest-value task is a separately planned higher-level historical attitude estimator / visual-inertial relative-rotation architecture using the already recorded raw visual and inertial evidence, while preserving the current production and descent safety boundary.
