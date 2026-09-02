# Causal Current-Image Camera Linear-Velocity Source Audit

## Conclusion

```text
CURRENT_CAMERA_LINEAR_VELOCITY_PHYSICAL_ORACLE_INSUFFICIENT
```

The frozen `combined_s1` audit stops at the physical-oracle gate. The recorded UAV Ground Truth topic is pose-capable but its Odometry twist fields are degenerate: all usable records carry zero linear and zero angular twist. Therefore neither VehicleOdometry nor VehicleLocalPosition accuracy is scored against that twist, and no runtime linear-velocity source is promoted.

## Provenance

Plan:

```text
1c08655 plan current camera linear velocity source audit
40cab23 freeze current linear velocity audit mapping
```

Design input only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Reserved rigid held-out was not accessed. No new SITL/Bag or production/config change was made.

## Physical Ground Truth audit

Recorded topic:

```text
/simulation/uav/ground_truth_pose
nav_msgs/msg/Odometry
header.frame_id = world
child_frame_id = x500_mono_cam_down_0/base_link
```

Observed:

```text
raw GT records                    = 2362
invalid GT records                = 0
sample rate                       ~= 50 Hz
sample period P50/P95/max         = 20.0 / 20.0 / 24.0 ms
zero linear twist records         = 2362 / 2362
zero angular twist records        = 2362 / 2362
visual-origin pose coverage       = 983 / 983 = 100%
```

The pre-registered twist-frame validation compares the recorded twist against central finite differences of the recorded GT pose. Both candidate linear-twist hypotheses collapse to the same zero signal and fail strongly:

```text
body-hypothesis horizontal RMSE   = 0.913642 m/s
world-hypothesis horizontal RMSE  = 0.913642 m/s
body/world RMSE ratio             = 1.0000
body angular RMSE                 = 0.402708 rad/s
central-difference span P95/max   = 40 / 44 ms
```

Frozen gates were:

```text
validated body linear RMSE        <= 0.05 m/s
body/world RMSE ratio             <= 0.50
validated body angular RMSE       <= 0.05 rad/s
physical visual-origin coverage   >= 99%
```

Coverage passes, but frame/twist validity fails. Hence this topic cannot act as a physical current camera-linear-velocity oracle.

## Runtime source inventory

The audit still records source availability/provenance, but the formal run now stops before source accuracy scoring once the physical oracle fails.

### VehicleOdometry

```text
mapped motion samples             = existing instantaneous-source support
approx source rate                = 123.37 Hz
source period P50/P95/max         = 8.11 / 15.90 / 15.96 ms
formal accuracy score             = NOT RUN
```

### VehicleLocalPosition

Message contract confirms `vx/vy/vz` are local NED velocities with `v_xy_valid`, `v_z_valid`, and velocity reset counters.

Frozen causal mapping:

```text
sample_time_s
= VLP.timestamp_sample * 1e-6
+ latest prior already-published odometry_timing filtered_offset_s
```

Observed:

```text
raw VLP records                   = 2347
valid horizontal velocity        = 2347
mapped VLP records                = 2310
mapper coverage                   = 98.4235%
approx mapped source rate         = 60.49 Hz
source period P50/P95/max         = 16.53 / 24.01 / 24.13 ms
formal accuracy score             = NOT RUN
```

The mapper-coverage gate is `>=99%`, so this is an additional runtime-contract limitation, but it is secondary to the physical-oracle failure and is not used to compare source accuracy.

## Stop-rule behavior

The final evaluator explicitly reports:

```text
runtime_source_accuracy_scored    = false
runtime_source_accuracy_stop_reason
= physical oracle validation failed
VehicleOdometry score             = null
VehicleLocalPosition score        = null
```

This avoids treating error against all-zero GT twist as real source error.

## Implication

The next admissible step is not to tune or switch runtime velocity sources. First establish a high-coverage physical current camera-linear-velocity oracle from recorded physical pose evidence, or define a new Ground Truth velocity capture contract. A pose-derived oracle must itself have a separately committed plan and pre-registered derivative/time/support/sanity gates before it can be used to score VehicleOdometry or VLP.

## Validation

```text
targeted audit regression         = 9/9 PASS
predecessor ablation regression   = 8/8 PASS
fresh workspace regression        = 550 tests, 0 errors, 0 failures, 0 skipped
git diff --check                  = PASS
```

## Safety boundary

```text
reserved rigid held-out access    = 0
production source switch          = forbidden
Ground Truth runtime use          = forbidden
new SITL in this audit            = forbidden
Landing Window change             = forbidden
dynamic descent/contact           = disabled
NAV_LAND                          = forbidden
automatic Disarm                  = forbidden
```
