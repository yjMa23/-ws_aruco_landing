# Instantaneous Visual Deck-Velocity Native-GT Linear-Motion Oracle Plan

## Goal

Determine whether the shared PX4 body-linear velocity error identified by the qualified native-GT source scoring is sufficient to explain and close the remaining instantaneous camera-twist visual deck-velocity error.

This stage is an offline causal-channel diagnosis only. It must not modify production C++/YAML, generate a new Bag, access reserved `rigid_body_motion`, tune any gain/bias/lag/smoothing, or enable Landing Window/descent/contact authority.

## Frozen evidence entering this stage

The clean native-GT design episode is:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

Its native GT contract is already qualified:

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING
```

The immediately preceding runtime-source scoring freezes:

```text
CURRENT_CAMERA_LINEAR_VELOCITY_RECORDED_SOURCES_LIMITED
```

with:

```text
VehicleOdometry camera-linear RMSE/P95 = 0.13044 / 0.20163 m/s
VehicleLocalPosition RMSE/P95           = 0.13059 / 0.20305 m/s
both causal coverage                    = 100%
both best lag                           = 0.00 s
VLP material rescue                     = FAIL
```

Therefore this stage does not test another recorded PX4 source. It tests the causal headroom of correcting only the shared **body-linear motion** term.

## Baseline under test

Use the already committed instantaneous camera-twist visual deck-velocity evaluator on the same new `combined_s1` capture.

The diagnostic implementation must reconstruct a `B0` branch that is an exact replay of the existing evaluator for the same eligible origins, with:

```text
candidate/origin identity exact
measurement timestamps exact
horizontal velocity max mismatch <= 1e-9 m/s
aggregate RMSE/P95/best-lag mismatch <= 1e-9
```

If B0 provenance cannot be matched, stop before interpreting the oracle branch.

## Oracle branch: GTL0

Change exactly one physical quantity relative to B0:

```text
runtime VehicleOdometry body-origin linear velocity v_B^N
→ native-GT body-origin linear velocity v_B,GT^N at the current image time
```

Everything else remains exactly B0:

- same raw same-corner KLT correspondence;
- same current Board PnP/geometry;
- same image sample/release time;
- same current VehicleOdometry attitude endpoint `R_NB`;
- same current VehicleOdometry body angular rate `omega_B^B`;
- same camera extrinsic `t_BC`, `R_BC`;
- same image-motion linear solve;
- same rank/condition/pixel-residual handling;
- same deck-velocity scoring and lag grid.

The camera linear velocity used by GTL0 must therefore be constructed as:

```text
v_C,GTL0^N
= v_B,GT^N
+ R_NB,runtime (omega_B,runtime^B × t_BC^B)
```

This deliberately retains the runtime angular-rate/attitude lever-arm contribution so the branch isolates only the shared PX4 **body-linear** source quality.

Do not replace runtime angular rate with GT angular rate in this stage.

## Native-GT body-linear mapping

Read only:

```text
/simulation/uav/ground_truth_odometry
```

Reuse the already validated empirical contract:

```text
header.frame_id = world
child_frame_id  = x500_mono_cam_down_0/base_link
linear twist    = child/body FLU
```

Convert body-FLU linear twist through the GT pose to local NED exactly as in the committed runtime-source scoring audit.

For each image time, obtain the physical GT body-linear value by interpolation between the nearest valid GT samples bracketing that image time. GT is offline evaluation evidence, so this interpolation is an oracle operation and does not imply production availability.

Mandatory GT support:

```text
GTL0 origin coverage >= 99%
finite GT values       = 100%
maximum bracket span   <= 25 ms
```

No extrapolation across unsupported image times.

## Frozen diagnosis gates

### Baseline provenance

```text
B0 origin/count identity                         exact
B0 per-origin horizontal velocity max mismatch  <= 1e-9 m/s
B0 aggregate RMSE/P95/best-lag mismatch          <= 1e-9
```

### GTL0 source support

```text
coverage                  >= 99%
finite candidate ratio    = 100%
GT bracket span max       <= 25 ms
```

### Deck-velocity absolute quality

Reuse the existing source-quality gates unchanged:

```text
horizontal RMSE          <= 0.10 m/s
horizontal P95           <= 0.20 m/s
abs(best lag)            <= 0.05 s
chronological blocks     = 5/5
worst-block RMSE         <= 0.12 m/s
```

### Material recovery relative to B0

Require both:

```text
GTL0/B0 RMSE ratio       <= 0.80
absolute RMSE decrease   >= 0.02 m/s
```

No threshold may be changed after seeing GTL0.

## Decision rules

1. B0 mismatch ->

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_ORACLE_PROVENANCE_MISMATCH
```

2. Native-GT support <99%, nonfinite, or bracket span violation ->

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_ORACLE_SOURCE_INSUFFICIENT
```

3. GTL0 passes all absolute deck-velocity gates **and** material recovery ->

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_HEADROOM_SUPPORTED
```

This supports a later separately planned runtime linear-motion replacement architecture, but not a production switch.

4. GTL0 is materially better but still fails one or more absolute deck-velocity gates ->

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_PARTIAL_HEADROOM_ONLY
```

The body-linear channel contributes materially but is insufficient alone.

5. GTL0 fails material recovery ->

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_NOT_DOMINANT
```

Do not develop a new body-linear source as the primary next route from this evidence alone.

## Implementation / validation sequence

1. Save and commit this plan before code changes or GTL0 scoring.
2. Reuse existing instantaneous evaluator helpers and the committed native-GT body-linear conversion; do not duplicate the production visual solve.
3. Add deterministic tests first for:
   - native-GT body-FLU -> NED conversion reuse;
   - strict bracket interpolation/25 ms support;
   - runtime angular/attitude lever-arm term remains unchanged when only body-linear input changes;
   - exact decision-gate boundaries.
4. Run the new tests once before implementation and preserve the expected failure.
5. Implement the smallest offline diagnostic script/test registration needed.
6. Run exactly one formal design scoring invocation on the frozen new `combined_s1`.
7. Do not open `rigid_body_motion` regardless of result.
8. Write the result, synchronize `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md` and relevant README text.
9. Run fresh full workspace regression and `git diff --check`.
10. Commit the completed stage and verify clean status.

## Safety boundary

This stage does not authorize:

- simulator GT entering production/controller/state estimator;
- VehicleOdometry/VLP source tuning or switching;
- changing current angular-rate compensation;
- changing KLT/PnP/rank/condition gates;
- new SITL or Bag generation;
- reserved rigid held-out access;
- Predictive Landing Window authority;
- dynamic descent/contact;
- `NAV_LAND`;
- automatic Disarm.
