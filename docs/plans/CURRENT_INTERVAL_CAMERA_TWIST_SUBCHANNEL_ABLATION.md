# Current-vs-Interval Camera-Twist Runtime Subchannel Ablation Plan

## Goal

Identify why the committed frame-pair interval camera-twist source degrades from the instantaneous source RMSE `0.105894 m/s` to `0.219169 m/s` without tuning either source.

This stage is offline diagnosis only. It reads the existing `combined_s1` design Bag and does not access reserved rigid held-out.

## Frozen runtime cohort

Use exactly the committed instantaneous/interval origin cohort:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
expected origins = 983
```

All KLT tracks, current PnP geometry, image-motion matrix/rank/condition, camera extrinsic, VehicleOdometry causality/support rules and solver remain unchanged.

Generate all runtime candidate families before loading Ground Truth.

## Frozen branches

Because the interval architecture changed both camera-twist temporal construction and output measurement timestamp, include a timestamp-only control.

```text
B0 = current linear + current angular, latest-prior odometry camera-rotation anchor, sample time=current image
T0 = B0 values/anchor, sample time=frame midpoint
R1 = current linear + current angular physical vectors, current-image runtime camera-rotation anchor, sample time=frame midpoint
L1 = interval-average linear + current angular physical vector, current-image runtime anchor, sample time=frame midpoint
A1 = current linear + interval-average angular physical vector, current-image runtime anchor, sample time=frame midpoint
I1 = interval-average linear + interval-average angular, current-image runtime anchor, sample time=frame midpoint
```

Release time is always the current image. `R1` is required because the committed instantaneous and interval implementations use different camera-rotation anchors for expressing angular velocity and mapping relative deck velocity back to NED; omitting it would confound anchor error with averaging error.

`B0` must reproduce the committed instantaneous source; `I1` must reproduce the committed frame-pair interval source.

## Frozen provenance checks

Before classification require:

```text
B0 candidate count = 983
I1 candidate count = 983
all six branches candidate count = 983
all runtime/branch failure counts = 0
B0 RMSE/P95 = 0.10589398982189309 / 0.1906898839081743 m/s
B0 best lag = 0.00 s
I1 RMSE/P95 = 0.21916857005467524 / 0.3649865518145685 m/s
I1 best lag = 0.00 s
absolute reproduction tolerance = 1e-9
future receipt/sample usage = 0
held-out access = 0
```

### Single-I/O provenance amendment

The first formal invocation exceeded the 300 s tool limit before producing any score because it independently executed the committed instantaneous evaluator, the committed interval evaluator, and then a third reconstruction pass over the same large Bag. No branch score from that invocation is admissible.

To preserve the frozen formulas without redundant Bag I/O, the diagnostic must now read the common runtime origin/support cohort only once and reconstruct B0/I1 directly with the already committed instantaneous/interval helper functions. Provenance is accepted only when the reconstructed B0 and I1 each contain all `983` origins with zero runtime/branch failures and reproduce the committed authoritative RMSE/P95/best-lag scalars above within `1e-9`. This amendment changes only I/O strategy; branch formulas, timestamps, source support, gates and classification are unchanged.

Any mismatch freezes `CURRENT_INTERVAL_CAMERA_TWIST_ABLATION_PROVENANCE_MISMATCH`.

## Frozen degradation classification

Define a branch as a **material degradation** relative to its direct baseline when:

```text
RMSE ratio >= 1.25
and RMSE increase >= 0.02 m/s
```

Evaluate:

```text
timestamp material = T0 / B0
anchor material    = R1 / T0
linear material    = L1 / R1
angular material   = A1 / R1
full material      = I1 / T0
```

Classification precedence after provenance PASS:

1. if full material is false -> `CURRENT_INTERVAL_CAMERA_TWIST_FULL_DEGRADATION_NOT_REPRODUCED`;
2. if timestamp, anchor, linear and angular are all false -> `CURRENT_INTERVAL_CAMERA_TWIST_INTERACTION_DOMINANT`;
3. if exactly one of timestamp/anchor/linear/angular is material -> corresponding `..._TIMESTAMP_DOMINANT`, `..._ROTATION_ANCHOR_DOMINANT`, `..._LINEAR_AVERAGING_DOMINANT`, or `..._ANGULAR_AVERAGING_DOMINANT`;
4. if multiple single factors are material -> `CURRENT_INTERVAL_CAMERA_TWIST_MULTICHANNEL_DEGRADATION`.

The classification is diagnostic only; it does not authorize a new runtime source.

## Stop rules

Do not:

- change the 24 ms support/hold gate;
- change interval interpolation/integration;
- tune gains, offsets, KLT/PnP/rank/condition or smoothing;
- access rigid held-out;
- change production source, DeckMotion, Landing Window or state machine;
- run new SITL;
- enable dynamic descent/contact, `NAV_LAND`, or automatic Disarm.

## Closeout

Add one offline diagnostic script and deterministic regression, register CTest, write result documentation, synchronize `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md` and READMEs, run targeted/full regression, commit, and verify clean status.
