# Instantaneous Visual Deck-Velocity Sample-Time-Coherent Native-GT Linear Oracle Plan

## Goal

Test whether the negative current-image GTL0 result was caused by mixing a current-image-time native-GT body-linear velocity with a latest-prior runtime VehicleOdometry attitude/angular state from an older sample.

This stage changes only the **native-GT query time**. It does not add a new runtime source, tune a lag, change angular treatment, access held-out data, generate a Bag, or modify production code.

## Frozen predecessor

Committed current-image GTL0 result:

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_NOT_DOMINANT
B0 RMSE/P95          = 0.1057151 / 0.2099790 m/s
B0 best lag          = -0.05 s
B0 worst block       = 0.1240036 m/s
current-image GTL0   = 0.1321663 / 0.2141585 m/s
GTL0 best lag        = 0.00 s
GTL0 worst block     = 0.1497994 m/s
GTL0/B0 RMSE ratio   = 1.250212
```

Current-image GTL0 used:

```text
v_B,GT^N(image_time)
+ R_NB,runtime(sample_time)
  (omega_B,runtime(sample_time) × t_BC)
```

while the B0 runtime motion sample age reached about `14 ms`.

## Frozen design data

Read only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

Reserved `rigid_body_motion` remains forbidden.

## Branches

### B0

Exact replay of the existing instantaneous camera-twist visual deck-velocity evaluator on the same episode.

Require unchanged provenance:

```text
origin identity exact
per-origin time mismatch       = 0 within 1e-9 s
per-origin velocity mismatch   = 0 within 1e-9 m/s
aggregate RMSE/P95/best-lag mismatch <= 1e-9
```

### ST0 — sample-time-coherent native-GT body linear

For every B0 origin:

1. select the exact same latest-prior VehicleOdometry motion sample used by B0;
2. let its mapped physical sample time be `t_m`;
3. interpolate native-GT body-linear velocity at `t_m`, **not** at image time `t_i`;
4. retain that same runtime motion record's attitude and angular rate;
5. build camera linear velocity as:

```text
v_C,ST0^N
= v_B,GT^N(t_m)
+ R_NB,runtime(t_m)
  (omega_B,runtime^B(t_m) × t_BC^B)
```

6. keep B0 camera angular velocity, raw KLT flow, Board geometry, image-motion solve and output measurement timestamp unchanged.

Thus body linear, attitude and angular rate are coherent to the same runtime sample time while the visual measurement remains scored at the existing B0 image time.

## Native-GT support

Reuse the qualified native GT topic:

```text
/simulation/uav/ground_truth_odometry
```

Reuse the existing body-FLU -> local-NED conversion and independent empirical frame validation.

For every ST0 motion sample time:

```text
native-GT interpolation coverage >= 99%
finite GT body-linear            = 100%
GT bracket span max              <= 25 ms
```

No unsupported extrapolation.

Report the frozen B0 motion age distribution:

```text
image_time - selected_motion_sample_time
```

but do not use age to select/tune subsets.

## Frozen quality gates

Absolute deck-velocity gates remain:

```text
horizontal RMSE          <= 0.10 m/s
horizontal P95           <= 0.20 m/s
abs(best lag)            <= 0.05 s
chronological blocks     = 5/5
worst-block RMSE         <= 0.12 m/s
```

Material recovery versus B0 remains:

```text
ST0/B0 RMSE ratio        <= 0.80
B0 - ST0 RMSE            >= 0.02 m/s
```

## Mixed-time penalty gate

To claim that sample-time coherence materially explains the **current-image GTL0 worsening**, ST0 must improve over the committed current-image GTL0 by both:

```text
ST0/current-image-GTL0 RMSE ratio <= 0.80
current-image-GTL0 RMSE - ST0 RMSE >= 0.02 m/s
```

The committed current-image GTL0 RMSE is frozen at:

```text
0.13216629319096282 m/s
```

No current-image GTL0 rerun or threshold change is authorized.

## Decision rules

1. B0 replay mismatch ->

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_LINEAR_ORACLE_PROVENANCE_MISMATCH
```

2. Native-GT support failure ->

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_LINEAR_ORACLE_SOURCE_INSUFFICIENT
```

3. ST0 passes absolute gates and material recovery versus B0 ->

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENT_LINEAR_HEADROOM_SUPPORTED
```

This is strong evidence that body-linear value quality matters when timestamp coherence is preserved, but still does not authorize production changes.

4. ST0 does **not** materially recover versus B0, but passes the mixed-time penalty gate relative to current-image GTL0 ->

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_MIXED_TIME_PENALTY_SUPPORTED_LINEAR_HEADROOM_NOT_SUPPORTED
```

This means current-image GTL0 was harmed by mixed-time camera-twist construction, while correcting the body-linear value alone still does not improve the original B0 enough. The next route becomes full current-camera-twist interaction decomposition rather than a body-linear replacement architecture.

5. ST0 fails both B0 material recovery and mixed-time penalty gates ->

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENCE_NOT_MATERIAL
```

Proceed to full camera-twist interaction decomposition.

## Implementation sequence

1. Commit this plan before code/scoring changes.
2. Reuse the committed native-GT current-image oracle module; do not duplicate conversion/gate logic unnecessarily.
3. Add tests first for:
   - GT query uses `motion.sample_time_s` rather than image time;
   - same runtime attitude/angular lever arm remains unchanged;
   - mixed-time penalty gate exact boundaries;
   - classification precedence.
4. Preserve the expected initial test failure.
5. Implement only the new sample-time-coherent offline diagnostic.
6. Run one formal design scoring invocation on the frozen `combined_s1`.
7. Never access reserved held-out data in this stage.
8. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README.
9. Run fresh full workspace regression + `git diff --check`.
10. Commit and verify clean.

## Safety boundary

This stage does not authorize:

- GT in production/controller/estimator;
- VehicleOdometry/VLP source switch;
- lag/gain/bias/smoothing tuning;
- angular-rate treatment changes;
- KLT/PnP/rank/condition changes;
- new SITL/Bag;
- held-out access;
- Landing Window authority;
- dynamic descent/contact;
- `NAV_LAND`;
- automatic Disarm.
