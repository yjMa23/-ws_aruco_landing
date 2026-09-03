# Instantaneous Visual Deck-Velocity Visual-Flow Endpoint Decomposition Plan

## Goal

Determine which endpoint of the hybrid normalized visual-flow construction dominates the remaining instantaneous visual deck-velocity error: the previous tracked/KLT endpoint, the current runtime PnP/projected endpoint, or their interaction.

This is an offline diagnosis only. It does not modify production perception or tracking.

## Frozen predecessor

On the qualified clean `combined_s1`, under coherent physical C0 camera twist and runtime current Board geometry:

```text
C0 measured/hybrid flow:
RMSE/P95/worst = 0.128241 / 0.202311 / 0.145435 m/s

F0 full physical flow:
RMSE/P95/worst = 0.073224 / 0.120831 / 0.087870 m/s
F0/C0         = 0.570984
C0-F0 decrease= 0.055018 m/s
```

F0 passes all absolute and material gates, while physical current geometry alone does not. Therefore this stage changes only the two normalized-flow endpoints and keeps C0 camera twist + runtime current geometry frozen.

## Frozen data boundary

Read only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

Reserved `rigid_body_motion` remains forbidden.

## Endpoint semantics

For each origin the current instantaneous source uses:

```text
previous endpoint = origin.b0_previous_normalized
current endpoint  = rich.current_normalized
```

where the previous endpoint comes from the tracked prior-frame corner and the current endpoint is the normalized projection of the runtime current Board/PnP geometry.

Physical endpoints are constructed from the same physical Board corner identity and native-GT camera/deck poses at the exact previous/current image times.

## Provenance gates

Re-use the committed physical-camera visual-interaction implementation and require exact replay of both:

```text
C0 candidate count = 982
F0 candidate count = 982
C0 RMSE/P95/lag within 1e-9 of committed result
F0 RMSE/P95/lag within 1e-9 of committed result
per-origin custom-solver replay mismatch <=1e-9
```

Stop before endpoint interpretation on replay failure.

## Branch definitions

All branches retain:

```text
camera twist      = coherent physical C0
current geometry  = runtime current PnP Board points/origin
track identities  = frozen
solver/gates      = frozen
```

Only normalized previous/current endpoints differ.

### C0 — measured previous + runtime current

Committed predecessor:

```text
previous = measured tracked previous endpoint
current  = runtime current PnP/projected endpoint
```

### P0 — physical previous + runtime current

```text
previous = physical previous same-corner projection
current  = runtime current endpoint
```

This isolates error in the previous tracked endpoint.

### Q0 — measured previous + physical current

```text
previous = measured tracked previous endpoint
current  = physical current same-corner projection
```

This isolates error in the current runtime PnP/projected endpoint.

### F0 — physical previous + physical current

Committed full physical-flow recovery branch.

F0 is the positive control and must replay the committed predecessor.

## Frozen quality gates

Report C0/P0/Q0/F0:

```text
coverage
horizontal RMSE/P95
best lag
5 chronological blocks
worst-block RMSE
```

Absolute gates remain:

```text
RMSE             <=0.10 m/s
P95              <=0.20 m/s
abs(best lag)    <=0.05 s
blocks           =5/5
worst-block RMSE <=0.12 m/s
```

Material recovery relative to C0 remains:

```text
branch/C0 RMSE ratio <=0.80
C0 - branch RMSE     >=0.02 m/s
```

F0 must remain absolute PASS + material PASS before P0/Q0 interpretation.

## Classification precedence

1. C0/F0 provenance mismatch:

```text
INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_PROVENANCE_MISMATCH
```

2. Physical endpoint support failure:

```text
INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_SOURCE_INSUFFICIENT
```

3. F0 positive control fails:

```text
INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_POSITIVE_CONTROL_FAILED
```

4. P0 material PASS, Q0 material FAIL:

```text
INSTANTANEOUS_VISUAL_FLOW_PREVIOUS_ENDPOINT_DOMINANT
```

5. Q0 material PASS, P0 material FAIL:

```text
INSTANTANEOUS_VISUAL_FLOW_CURRENT_ENDPOINT_DOMINANT
```

6. P0 and Q0 both material PASS:

```text
INSTANTANEOUS_VISUAL_FLOW_BOTH_ENDPOINTS_INDEPENDENTLY_RECOVER
```

7. Neither single endpoint passes but F0 material PASS:

```text
INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_INTERACTION_SUPPORTED
```

## Test-first implementation

1. Commit this plan before code/scoring.
2. Add unit tests first for exact C0/P0/Q0/F0 endpoint selection and classification precedence.
3. Preserve initial module-missing failure.
4. Reuse physical-camera visual-interaction helpers; do not duplicate a new C0 convention.
5. Add one offline diagnostic + CTest only.
6. Run one formal scoring invocation on the frozen `combined_s1`.
7. Do not access held-out regardless of result.
8. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README.
9. Run fresh full workspace regression + `git diff --check`.
10. Commit the completed stage and verify clean.

## Decision boundary after this stage

- If P0 dominates, next work must inspect/replace the previous tracked endpoint construction while preserving current runtime geometry.
- If Q0 dominates, next work must inspect/replace the current PnP/projected endpoint construction.
- If interaction dominates, do not tune individual endpoint parameters; investigate endpoint consistency or construct a same-measurement two-frame flow source.

No production visual-source implementation is authorized in this diagnosis stage.

## Safety boundary

No Ground Truth in production, no KLT/PnP tuning, no new SITL/Bag, no held-out access, no Landing Window authority, no dynamic descent/contact, no `NAV_LAND`, no automatic Disarm.
