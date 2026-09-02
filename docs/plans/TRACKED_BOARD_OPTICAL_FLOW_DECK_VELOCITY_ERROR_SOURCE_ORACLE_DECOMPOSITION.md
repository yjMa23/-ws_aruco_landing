# Tracked Board Optical-Flow Deck-Velocity Error-Source Oracle Decomposition Plan

## 1. Goal

The frozen tracked Board optical-flow source is highly available and numerically well-conditioned but fails velocity accuracy/timing:

```text
B0 design RMSE/P95             = 0.172329 / 0.299951 m/s
B0 best lag                    = +0.10 s
B0 worst 5-block RMSE          = 0.185425 m/s
candidate coverage             = 99.8984%
pixel residual P95             = 0.223192 px
```

This stage must identify which physical channel dominates that residual before any new production architecture is proposed.

## 2. Data boundary

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Reserved rigid held-out is forbidden.

No new SITL, seed, Bag, parameter tuning, production code, YAML, topic, Landing Window, state-machine, descent, contact, `NAV_LAND`, or Disarm change is authorized.

## 3. Frozen baseline replay gate

First reproduce B0 from the committed evaluator `09c9a8d` on exactly the same scoreable candidate cohort.

Required replay tolerance:

```text
candidate origin count                 = 983
horizontal RMSE abs error              <= 1e-9 m/s
horizontal P95 abs error               <= 1e-9 m/s
best lag                               = +0.10 s
```

If B0 cannot be reproduced, classify `TRACKED_BOARD_OPTICAL_FLOW_ORACLE_PROVENANCE_MISMATCH` and stop.

## 4. Frozen oracle branches

All oracle inputs are offline-only and may be constructed only after the complete B0 runtime candidate/input provenance is frozen.

### T0 — ideal physical corner correspondence / image-motion branch

Replace tracked previous pixel coordinates with the exact previous-frame projection of the **same physical Board points** represented by the B0 current metric points, using physical deck and camera Ground Truth at the two frame times. Preserve:

- B0 current-frame PnP metric point/plane construction;
- B0 runtime camera pose in the twist equation;
- B0 first-order midpoint rigid-twist solve;
- B0 accepted origin/track identity.

This branch asks whether raw KLT/corner correspondence error materially dominates.

### C0 — ideal camera-motion compensation branch

Preserve B0 raw tracked pixel correspondences and B0 current PnP metric points, but replace previous/current runtime camera poses in ego-motion compensation with physical Ground-Truth camera poses at the same image times.

This branch asks whether PX4 camera-motion compensation dominates.

### P0 — ideal current metric Board geometry branch

Preserve B0 raw KLT correspondence and B0 runtime camera motion, but replace the current-frame PnP-derived metric point/Board origin with physical Ground-Truth Board pose at the current image time while retaining the same tracked Board corner identities.

This branch asks whether current PnP plane/depth/scale error dominates the velocity solve.

### M0 — exact two-sample physical rigid-motion positive control

Use physical Ground-Truth deck pose and physical Ground-Truth camera pose at the same previous/current B0 image times to generate exact previous/current Board-corner image coordinates for the same B0 track identities, then feed those exact image observations through the unchanged B0 first-order midpoint linear twist solve.

This is a model/time-semantics sanity branch. It isolates finite-interval first-order rigid-twist approximation and midpoint measurement semantics from sensor/runtime input error.

M0 is not a production candidate and cannot be used as a correction.

## 5. Scoring

All branches use the same B0 origin/track identity cohort and the same Ground-Truth horizontal velocity score at the B0 midpoint timestamp.

Report for every branch:

```text
origin count
horizontal velocity RMSE/P95
branch/B0 RMSE ratio
best lag on {-0.10,-0.05,0,+0.05,+0.10} s
5 chronological block RMSE
worst block RMSE
construction failure count
nonfinite count
```

## 6. Frozen material-recovery gates

A single-channel oracle branch is material only if all hold:

```text
origin coverage vs B0 >= 99%
RMSE / B0 RMSE <= 0.70
P95 <= B0 P95
abs(best lag) <= 0.05 s
worst block RMSE <= 0.12 m/s
```

M0 positive-control sanity additionally requires:

```text
RMSE <= 0.03 m/s
P95 <= 0.06 m/s
abs(best lag) <= 0.05 s
```

These gates are frozen before oracle scores are observed.

## 7. Classification

Use strict precedence:

```text
B0 provenance mismatch
-> TRACKED_BOARD_OPTICAL_FLOW_ORACLE_PROVENANCE_MISMATCH

M0 sanity FAIL
-> TRACKED_BOARD_OPTICAL_FLOW_ORACLE_MODEL_INCONSISTENT

exactly one of T0/C0/P0 material
-> corresponding *_DOMINANT

multiple T0/C0/P0 material
-> TRACKED_BOARD_OPTICAL_FLOW_MULTICHANNEL_INPUT_ERROR

none material, M0 PASS
-> TRACKED_BOARD_OPTICAL_FLOW_NO_SINGLE_INPUT_CHANNEL_DOMINANT
```

No classification may be changed by inspecting held-out data or adding thresholds after scoring.

## 8. Allowed implementation

Only an offline diagnostic script, deterministic regression test, CTest registration, result document, and required documentation synchronization.

Prefer reuse of committed evaluator functions. Do not fork candidate constants or modify B0 implementation.

## 9. Stop rule

This stage ends after classification, targeted/full regression, documentation synchronization, and Git commit. It does not authorize a new estimator implementation in the same stage.
