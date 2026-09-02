# Instantaneous Camera-Twist Visual Velocity Residual Oracle Decomposition Plan

## Goal

Diagnose the remaining error of the frozen instantaneous camera-twist visual deck-velocity source without retuning the design candidate.

Frozen B0 design reference on `combined_s1`:

```text
origin count                 = 983
horizontal RMSE/P95         = 0.1058939898 / 0.1906898839 m/s
best lag                    = 0.00 s
worst 5-block RMSE          = 0.1211397821 m/s
```

## Data boundary

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Reserved rigid held-out is forbidden. No new SITL/seed/Bag, production source, YAML, Landing Window, state-machine, descent/contact, `NAV_LAND`, or Disarm change is authorized.

Ground Truth may enter only after the complete B0 runtime candidate/origin/track/motion provenance has been frozen and exact B0 replay has passed.

## B0 provenance gate

Required before any oracle score:

```text
origin count                      = 983
RMSE abs error                    <= 1e-9 m/s
P95 abs error                     <= 1e-9 m/s
best lag                          = 0.00 s
runtime candidate value max error <= 1e-9 m/s
```

Failure freezes `INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_ORACLE_PROVENANCE_MISMATCH` and stops.

## Frozen oracle branches

All branches preserve the same B0 origin/track cohort, current PnP metric Board geometry, current-time measurement semantics, KLT/rank/condition policy, and instantaneous solver structure.

### L0 — physical camera linear twist only

Replace B0 runtime camera linear velocity `v_C^N` with the physical instantaneous camera linear velocity at the current image time. Preserve B0 runtime camera angular velocity, visual flow, current Board geometry, current runtime camera attitude and solver.

This isolates body translational velocity plus camera lever-arm linear-velocity error.

### A0 — physical camera angular twist only

Replace B0 runtime camera angular velocity with physical instantaneous camera angular velocity at the current image time. Preserve B0 runtime camera linear velocity, visual flow, Board geometry, current runtime camera attitude and solver.

This isolates angular-rate compensation error.

### F0 — physical same-corner image-flow only

Replace the measured previous/current same-corner normalized displacement with the exact physical same-corner displacement over the identical previous/current frame times. Preserve B0 runtime camera linear/angular twist, current metric Board geometry and solver.

This isolates KLT/corner-flow plus finite-difference visual relative-flow error while retaining the runtime motion compensation.

### I0 — all-ideal positive control

Use physical camera linear twist + physical camera angular twist + physical same-corner image flow while keeping the unchanged instantaneous first-order solver/current-time output semantics. This tests whether the remaining model/time semantics have enough headroom.

I0 is offline-only and cannot become a runtime correction.

## Scoring

For B0/L0/A0/F0/I0 report:

```text
candidate/origin count
coverage vs B0
horizontal velocity RMSE/P95
RMSE ratio vs B0
best lag on {-0.10,-0.05,0,+0.05,+0.10}s
5 chronological block RMSE
worst block RMSE
construction/nonfinite/solve failures
```

## Frozen material gate

A single-channel L0/A0/F0 branch is material only if all hold:

```text
coverage vs B0 >= 99%
RMSE/B0 <= 0.80
horizontal RMSE <= 0.09 m/s
horizontal P95 <= 0.18 m/s
abs(best lag) <= 0.05 s
worst-block RMSE <= 0.11 m/s
```

I0 positive-control sanity requires:

```text
coverage vs B0 >= 99%
RMSE <= 0.03 m/s
P95 <= 0.06 m/s
abs(best lag) <= 0.05 s
worst-block RMSE <= 0.05 m/s
```

These thresholds are frozen before oracle scores are observed.

## Classification precedence

```text
B0 mismatch
-> INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_ORACLE_PROVENANCE_MISMATCH

I0 sanity FAIL
-> INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_ORACLE_MODEL_INCONSISTENT

exactly one of L0/A0/F0 material
-> corresponding *_ERROR_DOMINANT

multiple L0/A0/F0 material
-> INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_MULTICHANNEL_ERROR

none material, I0 PASS
-> INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_NO_SINGLE_CHANNEL_DOMINANT
```

No threshold may be changed after scoring.

## Allowed implementation

Only one offline diagnostic script, deterministic regression, CTest registration, result document and documentation synchronization. Prefer reuse of committed instantaneous evaluator/oracle helpers. Do not modify B0 candidate generation.

## Stop rule

End after classification, regression, docs sync and Git commit. Do not implement the next measurement architecture in this same stage.
