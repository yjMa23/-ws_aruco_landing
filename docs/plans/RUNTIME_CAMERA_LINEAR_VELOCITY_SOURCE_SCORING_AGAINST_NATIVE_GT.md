# Runtime Camera Linear-Velocity Source Scoring Against Qualified Native GT

## Goal

Use the newly qualified simulator-native GT odometry channel to finally score the already-recorded causal runtime horizontal camera-linear-velocity sources that the earlier `CAUSAL_CURRENT_CAMERA_LINEAR_VELOCITY_SOURCE_AUDIT` could not score because legacy GT twist was zero.

This stage is offline design scoring only. It must not access reserved `rigid_body_motion`, run new SITL, modify production C++/YAML, change camera angular-rate treatment, or enable Landing Window/descent/contact authority.

## Frozen design data

Use only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

Qualified reference:

```text
/simulation/uav/ground_truth_odometry
Count = 3959
source rate = 83.33 Hz
period P95 = 12 ms
body-frame linear RMSE/P95 vs central pose derivative = 0.03234/0.05469 m/s
body-frame angular RMSE/P95 vs central rotation derivative = 0.04151/0.07865 rad/s
visual-origin latest/bracket coverage = 99.9306%
```

The source contract is frozen by `58e61a9` as:

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING
```

## Runtime candidates

Score exactly the two already recorded runtime-observable body-linear sources from the prior audit:

```text
/fmu/out/vehicle_odometry
/fmu/out/vehicle_local_position_v1
```

For both candidates, retain the same current-image causal cohort and the same latest-prior `VehicleOdometry` attitude/angular-rate camera lever-arm term:

```text
v_C^N = v_B^N + R_NB (omega_B^B x t_BC^B)
```

Only the body-linear source changes between VehicleOdometry and VehicleLocalPosition.

## Time / causality contract

### VehicleOdometry

Reuse the existing mapped motion-release support. For each current image origin select only a sample satisfying:

```text
sample_time <= image_time
release_time <= image_receipt
```

No future receipt/sample is allowed.

### VehicleLocalPosition

Reuse the existing causal mapper exactly:

```text
sample_time_s = VLP.timestamp_sample * 1e-6
              + latest_prior_odometry_timing_offset_at_or_before_VLP_receipt
```

Require mapper coverage `>=99%`. Do not use a future mapper state.

## GT loading change

The prior audit script currently hard-codes legacy:

```text
/simulation/uav/ground_truth_pose
```

whose twist is zero. Make the smallest test-first change needed to allow the audit evaluator to select the qualified native GT topic while preserving the legacy default for historical reproducibility.

Preferred interface:

```text
--gt-topic /simulation/uav/ground_truth_odometry
```

or an equivalent explicit function argument. Do not silently change the historical default topic.

The existing empirical body/world frame validation must still run on the selected GT topic; the evaluator may not trust the new topic solely because the capture validator passed.

## Frozen source-quality gates

For each causal camera-linear candidate, report and pre-register:

```text
coverage                         >= 99%
horizontal camera velocity RMSE  <= 0.10 m/s
horizontal camera velocity P95   <= 0.20 m/s
abs(best lag)                    <= 0.05 s
chronological blocks             = 5/5
worst-block RMSE                 <= 0.12 m/s
future receipt/sample use        = 0
```

Use the existing fixed lag grid and existing 5-block scoring implementation; do not add a new lag search or smoothing.

VehicleLocalPosition is considered a material rescue over VehicleOdometry only if it also satisfies the prior frozen diagnostic improvement thresholds:

```text
RMSE ratio <= 0.80
absolute RMSE decrease >= 0.02 m/s
```

No gain/bias/lag correction may be fit.

## Decision rules

1. If selected native GT fails the existing empirical frame/coverage validation in this evaluator, stop and diagnose evaluator/reference inconsistency; do not score runtime sources.
2. If VehicleOdometry causal coverage <99%, freeze runtime source unavailable and stop before considering VLP promotion.
3. If VehicleOdometry passes all absolute source-quality gates, record that the current runtime linear source itself is adequate at the current-image measurement time.
4. VLP may become a new architecture direction only if mapper/runtime coverage and all absolute gates pass **and** it materially improves VehicleOdometry by the frozen ratio + absolute-drop rule.
5. If VehicleOdometry passes and VLP is not a material rescue, freeze:

```text
VEHICLE_ODOMETRY_CURRENT_CAMERA_LINEAR_VELOCITY_SOURCE_SUPPORTED_NO_VLP_RESCUE
```

6. If VehicleOdometry fails and VLP does not satisfy both absolute + material gates, freeze:

```text
CURRENT_CAMERA_LINEAR_VELOCITY_RECORDED_SOURCES_LIMITED
```

No source is switched into production in this stage.

## Test-first / validation sequence

1. Add a regression that requests the native GT topic and initially fails because topic selection is not supported.
2. Implement only the explicit GT-topic selection path in the existing audit evaluator.
3. Run audit unit regression and historical-default regression.
4. Run the evaluator exactly once on the frozen new `combined_s1` with native GT.
5. Do not access rigid held-out regardless of result.
6. Write result/provenance, sync `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md` and relevant README text.
7. Run fresh full workspace regression + `git diff --check`, commit, verify clean.

## Safety boundary

This stage does not authorize:

- production subscription/source switch;
- tuning VehicleOdometry/VLP gain, bias, lag or smoothing;
- changing angular-rate compensation;
- new SITL/Bag generation;
- rigid held-out access;
- Predictive Landing Window authority;
- dynamic descent/contact;
- `NAV_LAND`;
- automatic Disarm.
