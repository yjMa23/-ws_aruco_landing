# Causal Current-Image Camera Linear-Velocity Source Audit Plan

## Goal

Identify whether the existing frozen `combined_s1` Bag already contains a higher-quality causal current-image UAV/camera linear-velocity source that can close the remaining instantaneous visual deck-velocity RMSE gap without changing the current angular-rate treatment.

This stage is **audit/diagnosis only**. It does not implement a new production estimator or visual source.

## Motivation

The committed instantaneous camera-twist source reaches horizontal deck-velocity RMSE/P95 `0.105894/0.190690 m/s`, while the current-vs-interval ablation freezes `CURRENT_INTERVAL_CAMERA_TWIST_ANGULAR_AVERAGING_DOMINANT`: interval angular averaging is strongly harmful, whereas timestamp, rotation anchor and linear averaging are not material degradations.

The earlier physical linear-twist-only oracle reached `0.070974/0.141744 m/s` on its supported subset, indicating material headroom may remain in the camera **linear** velocity channel. That oracle was coverage-limited because it differentiated bracketing GT camera poses.

## Frozen data boundary

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Reserved rigid held-out is forbidden.

No new SITL/Bag, no production source switch, no Landing Window/state-machine change, no descent/contact.

## Frozen audit questions

### A. Physical oracle availability

Inspect `/simulation/uav/ground_truth_pose` (`nav_msgs/msg/Odometry`) for:

- usable pose timestamp coverage/rate;
- finite `twist.twist.linear` and `twist.twist.angular` coverage;
- whether twist is numerically non-degenerate;
- `header.frame_id` / `child_frame_id` consistency;
- empirical frame semantics of linear twist.

Before using GT twist as a physical camera-linear-velocity oracle, validate its frame/sign against central finite differences of GT pose. Test both hypotheses explicitly: (1) twist linear already expressed in world ENU; (2) twist linear expressed in child `base_link` FLU and rotated through the recorded pose. Accept the child/body hypothesis only if horizontal linear RMSE `<=0.05 m/s` and `<=0.50x` the world-hypothesis RMSE. Validate body angular twist against central relative-rotation finite difference with RMSE `<=0.05 rad/s`. No frame convention may be assumed solely from message type.

### B. Runtime-observable source inventory

Audit at least the already recorded PX4 sources relevant to current horizontal body velocity:

```text
/fmu/out/vehicle_odometry
/fmu/out/vehicle_local_position_v1
```

For each candidate record:

- timestamp/sample-time semantics;
- receipt causality relative to raw current image;
- frame declaration/validity flags;
- finite horizontal velocity coverage;
- source rate / P50 / P95 / max period;
- current-image latest-prior age distribution;
- reset/discontinuity indicators where available.

Do not blend body-linear velocity sources in this audit. Camera lever-arm correction for both runtime candidates must retain the same latest-prior VehicleOdometry attitude/angular-rate treatment so the comparison changes only the body-linear velocity source.

### C. VLP time mapping

`VehicleLocalPosition.timestamp_sample` shares the PX4 boot-time clock used by VehicleOdometry. Map each VLP sample causally using the latest already-published `odometry_timing` mapper state at or before the VLP Bag receipt:

```text
sample_time_s = VLP.timestamp_sample * 1e-6 + latest_prior_filtered_offset_s
```

No future mapper state may be used. Require mapper coverage `>=99%`; report filtered-offset variation and mapped sample-age distribution. This mapping is audit-only and does not authorize a production VLP subscription/source switch.

## Physical camera velocity construction

If and only if GT twist frame semantics are validated, derive physical current camera linear velocity using the same frozen camera lever arm:

```text
v_C^N = v_B^N + R_NB (omega_B^B x t_BC^B)
```

If GT linear/angular twist is expressed in another frame, transform it only according to the validated empirical/message contract and document the exact mapping.

## Runtime source scoring

For every runtime source with causal current-image coverage >=99%, compare its camera linear velocity against the validated physical camera velocity on the common image-origin cohort.

Pre-register source-quality reporting:

```text
horizontal camera-velocity RMSE
horizontal camera-velocity P95
best lag on existing fixed lag grid
5 chronological block RMSE
worst block RMSE
coverage
current-image source age P50/P95/max
future receipt/sample usage
```

This audit is diagnostic; no source is promoted merely by being best among recorded alternatives.

## Decision rules

1. If GT twist cannot be validated or physical camera-linear coverage <99%, freeze `CURRENT_CAMERA_LINEAR_VELOCITY_PHYSICAL_ORACLE_INSUFFICIENT` and stop before proposing a source implementation.
2. If no runtime-observable candidate has >=99% causal coverage, freeze `CURRENT_CAMERA_LINEAR_VELOCITY_RUNTIME_SOURCE_NOT_AVAILABLE`.
3. If `VehicleLocalPosition` or another already recorded independent source materially improves over `VehicleOdometry.velocity`, freeze a source-specific architecture direction for a separate theory/build stage.
4. If all recorded runtime sources are similarly limited, freeze `CURRENT_CAMERA_LINEAR_VELOCITY_RECORDED_SOURCES_LIMITED` and require a new source architecture/recorder plan rather than tuning the existing visual estimator.

For diagnostic material improvement against the current VehicleOdometry camera-linear source, require both:

```text
RMSE ratio <= 0.80
absolute RMSE decrease >= 0.02 m/s
```

These thresholds are frozen before data scoring.

## Safety / anti-tuning rules

Do not:

- change current angular-rate compensation;
- average angular rate over the frame pair;
- tune gain/bias/time offset;
- smooth or fuse velocity sources;
- change KLT/PnP/rank/condition gates;
- access rigid held-out;
- modify production code/config;
- run new SITL;
- enable dynamic descent/contact, `NAV_LAND`, or automatic Disarm.

## Closeout

Write a result document, synchronize `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md` and `DATA_PROVENANCE.md`, run deterministic/static validation if code is added, Git commit, and verify clean status. Any subsequent source architecture must begin with a new committed theory/build plan.
