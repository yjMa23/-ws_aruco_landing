# Instantaneous Camera-Twist Visual Deck-Velocity Implementation + Qualification Plan

## Goal

Implement exactly the frozen architecture from commit `2d952f9` and qualify it on the single design episode. No parameter search or historical camera-pose reconstruction is allowed.

## Allowed files

- one offline evaluator under `scripts/`;
- one deterministic Python regression under the package test directory;
- CTest registration;
- result/document synchronization.

Production C++/YAML/runtime source selection is forbidden.

## Frozen design data

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Reserved rigid held-out is forbidden unless a later stage is explicitly planned after complete design PASS.

## Frozen implementation

Reuse committed KLT/current-PnP geometry. Select one latest-prior VehicleOdometry record with sample and receipt no later than current image, age<=24 ms, NED pose/velocity frames and finite attitude/velocity/angular rate.

Use the same record for:

```text
R_NC
omega_C^C
v_C^N including body-to-camera lever arm
```

Solve the frozen current-camera-frame equation once with unregularized least squares. Candidate sample/release time=current image.

No smoothing, gain, bias, alternate timestamp, midpoint interpolation, robust loss, source blending or retuned track/condition threshold.

## Test-first requirements

Before implementation, create regression covering stationary/moving/rotating camera cases, camera lever arm, combined camera motion, stale/future/invalid source rejection, rank failure and held-out lock.

The initial test must fail because the evaluator module does not yet exist.

## Frozen design gates

```text
coverage >= 99%
future receipt/sample-time usage = 0
all motion sample age <= 0.024 s
horizontal RMSE <= 0.10 m/s
horizontal P95 <= 0.20 m/s
abs(best lag) <= 0.05 s
pixel residual P95 <= 2 px equivalent
5/5 chronological blocks
worst-block RMSE <= 0.12 m/s
```

Design failure freezes:

```text
INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED
```

and stops before held-out access.

Design success freezes only:

```text
INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_SUPPORTED_FOR_HELDOUT
```

and still requires a separate held-out plan.

## Completion

Run targeted predecessor regression, register CTest, run fresh full workspace build/test, `git diff --check`, synchronize documentation, then commit the stage.
