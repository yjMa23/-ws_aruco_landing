# Raw-Image Multi-Frame Planar Board Twist Qualification Plan

## 1. Goal

Use the newly frozen raw sensor-input evidence to test whether 27–30 Hz raw ArUco/Planar-Board observations can provide a materially more timely deck first-derivative observation than the previously rejected 15 Hz derived-pose polynomial route.

The target of this stage is **offline source qualification only**. It does not modify the production ArUco detector, DeckMotionEstimator, Relative MPC, Landing Window, state machine, or PX4 commands.

## 2. Frozen data split

Design episode, and the only episode allowed for candidate-window selection:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Held-out episode, not readable for parameter selection:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

Both already pass `RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS`. No new SITL, seed, threshold, sensor-noise change, or rerun is allowed in this stage.

## 3. Frozen raw reconstruction path

For each raw image in chronological header-time order:

1. deserialize raw image and nearest valid camera_info;
2. detect ArUco markers with the saved detector dictionary/parameters;
3. retain Marine far-board IDs `4/5/6/7` and their saved metric geometry;
4. when at least two unique valid far-board markers are visible, reconstruct deck pose using the same physical semantics as production Planar Board:
   - all visible board corners;
   - temporary common-plane shift to OpenCV `z=0`;
   - `SOLVEPNP_IPPE` candidate generation;
   - positive-depth and deck-normal-facing-camera checks;
   - `5 px` reprojection hard gate;
   - previous accepted pose only as a causal soft continuity score;
   - `solvePnPRefineLM` refinement accepted only when physical checks remain valid and RMSE does not worsen;
5. combine reconstructed camera-frame deck pose with saved camera-to-body extrinsic and PX4 vehicle odometry interpolated to the image header time to obtain deck pose in local NED.

Ground Truth is forbidden in steps 1–5.

## 4. Frozen multi-frame velocity family

Candidate `V_raw(W)` is a causal trailing **local linear least-squares** derivative of reconstructed deck-origin position in local NED.

The only design candidate windows are:

```text
W ∈ {0.08, 0.12, 0.16, 0.20} s
```

For each origin at time `t_k`, use accepted reconstructed poses with timestamps in `[t_k-W, t_k]` and require:

```text
minimum samples = 3
minimum time span = 0.06 s
```

For each N/E/D position component independently fit:

```text
p(t) = a + v * (t - t_k)
```

with ordinary unweighted least squares. The slope `v` is the candidate deck velocity at `t_k`.

No Huber tuning, smoothing, gain scaling, clipping, future sample, centered window, Ground-Truth correction, or post-hoc bias fit is allowed in V1.

The same accepted pose history may additionally produce an angular-velocity diagnostic by fitting causal rotation-log increments, but angular velocity is diagnostic-only in this stage and cannot rescue a horizontal-velocity failure.

## 5. Design-only candidate selection

Ground Truth may be read **only after each candidate source has been fully generated** and only for scoring.

For each frozen `W`, report on the design episode:

```text
candidate coverage
horizontal velocity vector RMSE
horizontal velocity vector P95 error
best temporal lag on fixed lag grid
```

Fixed lag grid:

```text
lag ∈ {0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30} s
```

A candidate is design-qualified only if all hold:

```text
coverage >= 95%
horizontal velocity RMSE <= 0.10 m/s
horizontal velocity P95 <= 0.20 m/s
best lag <= 0.10 s
```

If more than one candidate qualifies, choose the one with the lowest design RMSE; exact ties choose the shorter window. If none qualifies, freeze `RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED` and do not score held-out for promotion.

## 6. Held-out promotion gate

The selected design window is frozen before reading the held-out result. On `rigid_body_motion_s1`, promotion requires the same four source-quality gates:

```text
coverage >= 95%
horizontal velocity RMSE <= 0.10 m/s
horizontal velocity P95 <= 0.20 m/s
best lag <= 0.10 s
```

No held-out retuning is allowed.

If this gate passes, freeze:

```text
RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_SUPPORTED_FOR_CA_OBSERVATION_QUALIFICATION
```

If it fails, freeze:

```text
RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED
```

and stop this route without trying other windows/filters on the held-out Bag.

## 7. Optional second gate after source promotion

Only if the held-out source-quality gate passes may a subsequent, separately documented stage inject the frozen velocity source into the existing 9-state CA replay with fixed `sigma_v=0.10 m/s` and test acceleration lag/control-overlap consequences.

That CA observation stage is not part of this first source qualification and must not be used to select `W`.

## 8. Safety and anti-leakage boundary

Forbidden in this stage:

- Ground Truth in candidate construction;
- future images or centered filtering;
- held-out parameter selection;
- production source switching;
- Landing Window hard-threshold changes;
- controller/shadow changes;
- new SITL or additional seed;
- dynamic descent/contact;
- `NAV_LAND` or automatic Disarm.

## 9. Stage completion

Before implementation, this plan plus the exact theory/reference and build/validation instructions must be committed. After implementation/qualification, synchronize `SYSTEM_OVERVIEW`, `DATA_PROVENANCE`, `OPERATIONS`, README/package README, docs index and `NEXT_DEVELOPMENT_PLAN`, then commit the stage result.
