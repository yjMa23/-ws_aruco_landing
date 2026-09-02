# VehicleOdometry Translational-Motion Source Consistency Diagnosis Plan

## 1. Goal

Determine whether the PX4 `VehicleOdometry.velocity` field contains materially better runtime-observable horizontal translational-motion information than the `VehicleOdometry.position` difference currently used to reconstruct image-sample-time camera motion.

This is an offline design diagnosis only. It does not authorize a runtime source switch or production code change.

## 2. Frozen evidence boundary

Design episode only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Reserved held-out:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

must not be opened in this stage.

No new SITL run, seed, offset search, estimator tuning, or camera-extrinsic change is allowed.

## 3. Motivation

The immediately preceding diagnosis froze:

```text
TIMING_NOT_DOMINANT
```

with `H=0.20 s`:

```text
body position-derived motion-equivalent RMSE = 0.115880 m/s
camera motion-equivalent RMSE                = 0.115961 m/s
```

and only `3.24%` improvement from the best fixed timing offset. Body/camera errors were effectively identical, so the next question is whether the recorded PX4 velocity state is a better translational-motion source than position differencing.

## 4. Runtime inputs

Read the same `/fmu/out/vehicle_odometry` records and `/landing/deck_motion_shadow/replay_provenance/odometry_timing` mapping used by the raw-image reconstruction.

For each accepted PX4 record preserve:

```text
timestamp_sample (or timestamp fallback)
mapped controller/ROS sample time
pose_frame
position[3]
velocity_frame
velocity[3]
velocity_variance[3]
reset_counter
quality
```

Only records satisfying:

```text
pose_frame = POSE_FRAME_NED
velocity_frame = VELOCITY_FRAME_NED
finite position
finite velocity
mapped timing provenance valid
```

may contribute to V0.

Invalid/non-NED velocity records are counted and fail closed for availability.

## 5. Frozen image-time cohort and horizon

Use the same eligible raw-image Planar-Board origin timestamps from:

```text
load_corner_frames(combined_s1)["frames"]
```

with fixed trailing horizon:

```text
H = 0.20 s
```

No alternate horizon is evaluated.

## 6. Frozen motion sources

### P0 — position-derived interval-average body velocity

Using mapped `VehicleOdometry.position` with the same linear interpolation as the current camera-motion path:

```text
v_P0(t) = [p_rec(t) - p_rec(t-H)] / H
```

Score against GT UAV interval-average horizontal velocity:

```text
v_GT_avg(t) = [p_GT(t) - p_GT(t-H)] / H
```

P0 must reproduce the previous body motion-equivalent result within `5e-4 m/s` RMSE.

### V0 — integrated VehicleOdometry.velocity interval-average

Build a piecewise-linear velocity trajectory in mapped controller/ROS time. For every eligible `[t-H,t]`, insert interpolated velocity endpoints and trapezoid-integrate all mapped NED velocity samples inside the interval:

```text
delta_p_V0 = integral_{t-H}^{t} v_rec(tau) d tau
v_V0_avg = delta_p_V0 / H
```

Score `v_V0_avg` against exactly the same `v_GT_avg`.

The integration uses only already-recorded runtime velocity fields. Ground Truth is scoring-only.

## 7. Frozen diagnostics

For P0 and V0 report:

```text
candidate count
coverage
horizontal vector-error RMSE/P50/P95/max
N-axis error summary
E-axis error summary
```

Also report runtime-only P0-vs-V0 disagreement:

```text
||v_P0_NE - v_V0_NE||
```

and velocity provenance:

```text
pose-frame distribution
velocity-frame distribution
mapped/unmapped record counts
nonfinite velocity count
reset-counter distribution
quality summary
velocity-variance summary
```

Velocity variance/quality are diagnostics only in V1 and do not create a confidence gate.

## 8. Frozen classification gates

Let:

```text
R_P = P0 horizontal vector RMSE
R_V = V0 horizontal vector RMSE
Q_V = V0 horizontal vector P95
A_V = V0 coverage
rho = R_V / R_P
```

P0 provenance must reproduce the prior body motion-equivalent RMSE within:

```text
abs(R_P - 0.1158798109535646) <= 0.0005 m/s
```

Classification:

```text
VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION
if P0 provenance PASS
and A_V >= 0.99
and R_V <= 0.10 m/s
and Q_V <= 0.20 m/s
and rho <= 0.75

VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_PARTIAL
if P0 provenance PASS
and A_V >= 0.99
and rho <= 0.75
but either R_V > 0.10 or Q_V > 0.20

VEHICLE_ODOMETRY_TRANSLATIONAL_SOURCES_BOTH_LIMITED
otherwise
```

No threshold may be changed after reading GT scores.

## 9. Causality and leakage

V0 source generation takes only mapped recorded `VehicleOdometry.velocity` records and image timestamps. GT UAV pose is loaded only after P0/V0 candidate vectors are complete.

Forbidden:

- GT-derived gain, offset, bias, scale, variance, or filtering;
- held-out access;
- changing `H`;
- smoothing or clipping V0;
- combining P0 and V0;
- runtime source switch;
- production estimator/controller/Landing Window changes;
- dynamic descent/contact;
- `NAV_LAND` or automatic Disarm.

## 10. Stage completion

Before implementation, commit this plan plus matching theory/reference and build/validation docs.

After one frozen design run:

1. freeze one classification;
2. synchronize result/provenance/system/operations/README/next-plan docs;
3. run full workspace regression;
4. commit the completed stage.

Only `SUPPORTED_FOR_HELDOUT_QUALIFICATION` authorizes a later separately planned held-out qualification of a runtime-observable velocity-based camera-motion candidate.
