# Instantaneous Visual-Flow Endpoint Semantics and Differential-Error Diagnosis Plan

## Goal

Correctly identify the runtime endpoint semantics behind the frozen endpoint-interaction result and determine whether the P0/Q0 blow-up reflects an actual previous/current endpoint defect or merely the invalid mixing of endpoints with different absolute projection offsets.

This stage is offline diagnosis only. It does not modify production perception, estimation, tracking or control.

## Triggering fact

A read-only audit after the previous stage found that, for the frozen `combined_s1`, the runtime current normalized endpoint is already the current KLT measurement to machine precision:

```text
origins                         = 982
current endpoint pairs          = 15536
missing current undistort       = 0
max normalized difference       = 1.1443916996e-16
RMS normalized difference       = 1.3977604155e-17
```

The compared quantities were:

```text
normalized_projection(origin.current_points_camera)
vs
undistort_pixel(track.current_pixel_px, origin.current_info)
```

Therefore the predecessor description `measured previous + PnP-projected current endpoint` must not be carried forward as a runtime semantic assumption. `current_points_camera` uses the current KLT ray intersected with the current PnP Board plane; re-projecting that 3D point returns the measured current KLT normalized ray.

## Frozen predecessor

Previous formal conclusion:

```text
INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_INTERACTION_SUPPORTED
```

Frozen scores:

```text
C0 measured pair:
RMSE/P95/worst = 0.128241 / 0.202311 / 0.145435 m/s

P0 physical previous + measured current:
RMSE/P95/worst = 1.004684 / 1.671591 / 1.092368 m/s

Q0 measured previous + physical current:
RMSE/P95/worst = 0.917682 / 1.531797 / 1.053002 m/s

F0 physical pair:
RMSE/P95/worst = 0.073224 / 0.120831 / 0.087870 m/s
```

The new stage must preserve these formal scores exactly. It does not invalidate the numerical endpoint-interaction result; it refines its semantic interpretation.

## Frozen data boundary

Read only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

Reserved `rigid_body_motion` remains forbidden. No new SITL/Bag is allowed.

## Semantic provenance gates

For every accepted origin/track, explicitly reconstruct:

```text
measured_previous = undistort(previous KLT pixel, previous camera info)
measured_current  = undistort(current KLT pixel, current camera info)
runtime_previous  = origin.b0_previous_normalized
runtime_current   = normalized_projection(origin.current_points_camera)
```

Mandatory exact-equivalence gates:

```text
previous pair count = 15536
current pair count  = 15536
missing undistort   = 0
max |runtime_previous - measured_previous| <= 1e-12
max |runtime_current  - measured_current|  <= 1e-12
```

If either endpoint fails, stop before differential interpretation with:

```text
INSTANTANEOUS_VISUAL_FLOW_RUNTIME_ENDPOINT_SEMANTICS_MISMATCH
```

## Physical endpoint construction

For the same marker/corner identity and exact previous/current image times, construct physical normalized endpoints from native-GT UAV/deck poses and the frozen camera extrinsic, reusing the predecessor physical-camera visual-interaction helpers.

Require:

```text
physical endpoint coverage >=99%
finite coverage            =100%
physical geometry failure  =0
physical projection failure=0
```

Otherwise stop with:

```text
INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_SOURCE_INSUFFICIENT
```

## Differential quantities

For each track define:

```text
e_prev = measured_previous - physical_previous
e_cur  = measured_current  - physical_current

dq_measured = measured_current - measured_previous
dq_physical = physical_current - physical_previous

dq_error = dq_measured - dq_physical
         = e_cur - e_prev
```

Report pooled RMS/P95/max for:

```text
|e_prev|
|e_cur|
|dq_error|
```

in normalized coordinates and pixel-equivalent units using the corresponding camera intrinsics.

Also report:

```text
endpoint offset cosine similarity between e_prev and e_cur
endpoint offset magnitude ratio current/previous
common-mode magnitude = |0.5 * (e_prev + e_cur)|
differential magnitude = |e_cur - e_prev|
differential/common-mode RMS ratio
```

These metrics are descriptive only; no threshold is tuned from them.

## Anchor-invariance branches

The instantaneous solver uses endpoint values only through:

```text
q_dot = (q_current - q_previous) / dt
```

Therefore construct two anchor-preserving physical-flow branches to test whether the previous P0/Q0 explosion was caused by mixing absolute endpoint offsets rather than by a separable endpoint defect.

### C0 — measured KLT pair

Exact predecessor C0:

```text
previous = measured_previous
current  = measured_current
```

### F0 — physical pair

Exact predecessor F0:

```text
previous = physical_previous
current  = physical_current
```

### Acur — physical differential flow anchored at measured current

```text
current  = measured_current
previous = measured_current - (physical_current - physical_previous)
```

This preserves the measured current absolute anchor while injecting only physical differential flow.

### Aprev — physical differential flow anchored at measured previous

```text
previous = measured_previous
current  = measured_previous + (physical_current - physical_previous)
```

This preserves the measured previous absolute anchor while injecting only physical differential flow.

Because all other geometry/camera-twist/solver inputs are frozen, Acur and Aprev must replay F0 if absolute endpoint offsets are mathematically irrelevant to this solver.

Mandatory anchor-invariance gate:

```text
Acur/F0 candidate count equal
Aprev/F0 candidate count equal
max per-origin time mismatch <=1e-12 s
max per-origin velocity mismatch <=1e-9 m/s
aggregate RMSE/P95/best-lag mismatch <=1e-9
```

Failure classification:

```text
INSTANTANEOUS_VISUAL_FLOW_ANCHOR_INVARIANCE_FAILED
```

## Frozen quality gates

C0/F0 must still exactly replay the committed predecessor:

```text
candidate count =982
C0 RMSE/P95 = 0.12824142073211642 / 0.20231136769148192 m/s
F0 RMSE/P95 = 0.07322382042964068 / 0.12083053957385854 m/s
best lag =0 s for both
```

F0 must remain:

```text
absolute quality PASS
material recovery PASS
```

No gate, threshold, lag search range, KLT/PnP parameter, solver condition threshold or smoothing setting may change.

## Classification precedence

1. Runtime endpoint semantic mismatch:

```text
INSTANTANEOUS_VISUAL_FLOW_RUNTIME_ENDPOINT_SEMANTICS_MISMATCH
```

2. Physical support failure:

```text
INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_SOURCE_INSUFFICIENT
```

3. C0/F0 replay or F0 positive-control failure:

```text
INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_PROVENANCE_MISMATCH
```

4. Anchor-invariance failure:

```text
INSTANTANEOUS_VISUAL_FLOW_ANCHOR_INVARIANCE_FAILED
```

5. All gates pass:

```text
INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_ERROR_CONFIRMED
```

This final classification means:

- runtime C0 already uses a coherent measured KLT endpoint pair;
- P0/Q0 are not valid independent endpoint-causality probes because they inject one physical absolute endpoint into a measured absolute-coordinate pair;
- only the differential flow error `dq_measured - dq_physical` is relevant to the solver;
- the next architecture/diagnosis must target differential visual-flow quality or a coherent joint visual/camera-motion measurement, not a replacement of one absolute endpoint.

## Test-first implementation

1. Commit this plan before code/scoring.
2. Add unit tests first for runtime endpoint semantic equivalence helpers, differential-error algebra, anchor-preserving branch construction and classification precedence.
3. Reuse predecessor origin/physical-endpoint helpers; do not duplicate Bag readers or GT conventions.
4. Add one offline diagnostic and one CTest registration only.
5. Run one formal invocation on frozen `combined_s1`.
6. Do not access held-out regardless of result.
7. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README; correct the predecessor endpoint semantic wording where needed without changing its numerical conclusion.
8. Run targeted regression, fresh full workspace build/test and `git diff --check`.
9. Commit the completed stage and verify a clean worktree.

## Decision boundary after this stage

If differential error is confirmed, the next highest-value task must compare runtime-admissible **differential** flow constructions under a coherent camera-motion contract. Candidate work may include a PnP-pose-induced same-corner differential flow or a joint relative-motion construction, but only after a new theory/build or diagnosis plan. Do not return to independent absolute endpoint substitution.

## Safety boundary

No Ground Truth enters production. No new SITL/Bag, no held-out access, no KLT/PnP tuning, no production source switch, no Landing Window authority, no dynamic descent/contact, no `NAV_LAND`, no automatic Disarm.
