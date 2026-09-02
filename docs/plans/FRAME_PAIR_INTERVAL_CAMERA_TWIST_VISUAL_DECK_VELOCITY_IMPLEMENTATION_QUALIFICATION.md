# Frame-Pair Interval Camera-Twist Visual Deck-Velocity Implementation and Qualification Plan

## Scope

Implement the committed architecture from `d24835c` as an offline-only evaluator and deterministic regression. No production node/YAML/controller/estimator/state-machine changes.

## Frozen input

Design reads only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Reserved rigid held-out must remain unopened unless every frozen design gate passes. Even if design passes, held-out execution requires a new separately committed plan.

## Test-first order

1. Add `test_frame_pair_interval_camera_twist_visual_deck_velocity.py` before the evaluator exists; initial import must fail.
2. Cover interval support/interpolation/latest-prior hold, reset/gap/future fail-closed, NED camera-twist averaging, lever-arm coupling, midpoint timestamp semantics, synthetic zero-deck recovery and held-out isolation.
3. Implement the minimum offline evaluator.
4. Run targeted regression plus instantaneous predecessor regression.

## Candidate construction

Reuse committed KLT/PnP oracle origins and VehicleOdometry release/timing loader. For each image pair:

- filter to records released by current image and sample time <= current image;
- build `[t_prev,t_cur]` support with start interpolation and current latest-prior hold;
- enforce one reset epoch, max support gap and current hold age <=24 ms;
- convert each motion knot to same-record `v_C^N/omega_C^N` using frozen lever arm;
- trapezoid-average both in NED;
- express average angular velocity in current camera frame;
- run the unchanged 6-state image-motion solve;
- recover interval-average deck velocity in NED;
- set measurement time to frame midpoint and release time to current image.

GT loading is forbidden until the complete runtime candidate sequence is frozen.

## Frozen design gates

```text
candidate coverage                       >= 99%
future receipt/sample-time usage         = 0
max support gap                          <= 0.024 s
max current latest-prior hold age        <= 0.024 s
horizontal velocity RMSE                 <= 0.10 m/s
horizontal velocity P95                  <= 0.20 m/s
abs(best lag)                            <= 0.05 s
pixel-equivalent residual P95            <= 2 px
chronological blocks                     = 5/5
worst-block RMSE                         <= 0.12 m/s
```

No threshold/gain/bias/time-offset/KLT/PnP/rank/condition/smoothing change is allowed after scoring.

## Stop rule

Any design gate failure freezes:

```text
FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED
```

and `held_out_accessed_for_promotion=false`.

All gates passing freezes only:

```text
FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_SUPPORTED_FOR_HELDOUT
```

## Closeout

Register CTest, write the result document, synchronize `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README, run targeted and fresh full regression, `git diff --check`, commit, and verify clean status.

Dynamic descent/contact, `NAV_LAND`, automatic Disarm and new SITL remain forbidden.
