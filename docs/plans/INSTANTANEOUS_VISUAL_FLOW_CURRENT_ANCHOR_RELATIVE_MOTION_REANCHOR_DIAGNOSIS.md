# Instantaneous Visual-Flow Current-Anchor Relative-Motion Re-anchoring Diagnosis Plan

## Goal

Determine whether the remaining measured-vs-physical differential-flow error is materially contaminated by absolute alignment bias in the physical projection oracle.

Instead of projecting the calibrated Board corner independently from native-GT camera/deck poses at both image times, construct a current-anchor relative-motion oracle:

```text
current measured KLT/PnP point in current camera frame
+ native-GT relative deck/camera motion over [t_prev, t_cur]
→ predicted previous camera-frame point
→ predicted previous normalized endpoint
```

This preserves the runtime current visual/metric anchor exactly and imports only physical frame-pair relative motion.

This stage is offline diagnosis only. It does not modify production perception, estimation, tracking or control.

## Frozen predecessor

The previous stages established:

```text
INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_ERROR_CONFIRMED
INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_NOT_MATERIAL
```

On qualified `combined_s1` under coherent physical C0 camera twist + runtime current geometry:

```text
C0 measured seed-to-KLT:
RMSE/P95/worst = 0.128241 / 0.202311 / 0.145435 m/s

F0 absolute physical same-corner flow:
RMSE/P95/worst = 0.073224 / 0.120831 / 0.087870 m/s
```

Measured-vs-absolute-physical differential error:

```text
RMS/P95/max = 0.499946 / 0.773099 / 1.402578 px
```

However the absolute physical endpoint error is approximately `7.5 px RMS` and is strongly common-mode:

```text
previous absolute endpoint RMS = 7.52409 px
current absolute endpoint RMS  = 7.50128 px
common-mode RMS                 = 7.50853 px
endpoint error cosine mean      = 0.99364
```

The detector-vs-KLT stage showed that replacing current KLT with current detector worsens the differential error to `0.56038 px RMS`, so KLT propagation is not the main explanation.

The next unresolved question is whether the `0.49995 px` measured-vs-physical differential itself partly reflects viewpoint-dependent absolute oracle alignment error.

## Frozen data boundary

Read only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag. Reserved `rigid_body_motion` remains forbidden.

## Current-anchor relative-motion construction

For each accepted track at current image time `t1`:

```text
P_C1_runtime = origin.current_points_camera[i]
q_C1_measured = normalized_projection(P_C1_runtime)
```

The point is the current KLT ray intersected with the runtime current PnP Board plane and is therefore the exact current metric anchor already used by C0.

From native GT construct camera and deck poses at `t0=t_prev` and `t1=t_cur`:

```text
T_N_C0, T_N_C1
T_N_D0, T_N_D1
```

with the existing frozen camera extrinsic and deck pose oracle.

Define GT deck-to-camera transforms:

```text
T_C0_D0 = inverse(T_N_C0) * T_N_D0
T_C1_D1 = inverse(T_N_C1) * T_N_D1
```

The physical mapping of a deck-attached point from current camera coordinates to previous camera coordinates is:

```text
T_C0_C1^(deck-relative)
= T_C0_D0 * inverse(T_C1_D1)
```

Apply this mapping to the runtime current point:

```text
P_C0_reanchor = T_C0_C1^(deck-relative) * P_C1_runtime
q_C0_reanchor = normalized_projection(P_C0_reanchor)
```

The re-anchored physical differential is then:

```text
dq_R0 = q_C1_measured - q_C0_reanchor
```

The current endpoint is preserved exactly by construction. No absolute native-GT current projection is used as an endpoint anchor.

## Required provenance replay

Before interpretation require exact replay of:

```text
origin count = 982
C0 count/RMSE/P95/best-lag within 1e-9 of committed predecessor
F0 count/RMSE/P95/best-lag within 1e-9 of committed predecessor
measured-vs-F0 differential RMS/P95 within 1e-9 px of 0.4999460087 / 0.7730988860
```

Also require current runtime endpoint equivalence:

```text
normalized_projection(P_C1_runtime)
== undistort(current KLT pixel)
max normalized mismatch <=1e-12
```

Failure classification:

```text
INSTANTANEOUS_VISUAL_FLOW_REANCHOR_PROVENANCE_MISMATCH
```

## Frozen support gate

For all C0 origins require native-GT camera/deck support at both image times.

Report:

```text
native-GT support coverage
nonfinite transform count
invalid relative-transform count
reanchored previous point behind-camera count
projection failure count
R0 solve failure count
```

Mandatory gate:

```text
R0 candidate coverage >=99% of C0
nonfinite/invalid transform =0
projection failure =0
```

If this fails:

```text
INSTANTANEOUS_VISUAL_FLOW_REANCHOR_SOURCE_INSUFFICIENT
```

Do not relax support after scoring.

## Frozen branches

All branches keep:

```text
camera twist      = coherent physical C0
current geometry  = runtime current KLT/PnP geometry
solver/gates      = frozen
track identities  = frozen
measurement time  = current image time
```

### C0 — measured differential

```text
previous = previous detector/KLT seed
current  = current KLT
```

Exact predecessor.

### F0 — absolute physical same-corner differential

```text
previous = absolute native-GT projection of calibrated Board corner at t_prev
current  = absolute native-GT projection of same corner at t_cur
```

Exact predecessor positive control.

### R0 — current-anchor relative-motion physical differential

```text
current  = current measured KLT endpoint
previous = GT-relative-motion prediction from current runtime KLT/PnP 3D anchor
```

Only the frame-pair relative deck/camera motion comes from native GT.

## Differential-flow diagnostics

For each common track define:

```text
dq_C0 = q_measured_current - q_measured_previous
dq_F0 = q_physical_current - q_physical_previous
dq_R0 = q_measured_current - q_reanchored_previous
```

and:

```text
e_F0 = dq_C0 - dq_F0
e_R0 = dq_C0 - dq_R0
```

Report RMS/P95/max in normalized and pixel-equivalent units.

Also report:

```text
R0-vs-F0 differential disagreement
reanchored previous endpoint vs measured previous endpoint error
current anchor mismatch
```

The current-anchor mismatch must be `<=1e-12` normalized by construction.

## Frozen deck-velocity quality gates

Score C0/F0/R0:

```text
candidate coverage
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

F0 must retain absolute + material PASS before R0 interpretation.

## Re-anchoring material gate

To classify absolute physical alignment bias as material, R0 must satisfy both:

### 1. R0 remains a valid physical positive branch

```text
R0 absolute quality PASS
R0 material recovery vs C0 PASS
```

### 2. Measured-vs-physical differential discrepancy decreases materially

Relative to the frozen F0 differential discrepancy:

```text
R0 differential-error RMS / F0 differential-error RMS <=0.80
F0 differential-error RMS - R0 differential-error RMS >=0.10 px
```

The `0.10 px` minimum is frozen before scoring and matches the predecessor detector-vs-KLT diagnostic's nontrivial differential-change threshold.

## Classification precedence

1. C0/F0/current-endpoint replay failure:

```text
INSTANTANEOUS_VISUAL_FLOW_REANCHOR_PROVENANCE_MISMATCH
```

2. Native-GT/current-anchor relative-motion support failure:

```text
INSTANTANEOUS_VISUAL_FLOW_REANCHOR_SOURCE_INSUFFICIENT
```

3. F0 predecessor positive control fails:

```text
INSTANTANEOUS_VISUAL_FLOW_REANCHOR_ABSOLUTE_POSITIVE_CONTROL_FAILED
```

4. R0 cannot retain absolute/material deck-velocity quality:

```text
INSTANTANEOUS_VISUAL_FLOW_REANCHOR_RELATIVE_MOTION_MODEL_FAILED
```

5. R0 deck quality passes and differential discrepancy materially decreases:

```text
INSTANTANEOUS_VISUAL_FLOW_ABSOLUTE_ORACLE_ALIGNMENT_BIAS_MATERIAL
```

6. R0 deck quality passes but differential discrepancy does not materially decrease:

```text
INSTANTANEOUS_VISUAL_FLOW_ABSOLUTE_ORACLE_ALIGNMENT_BIAS_NOT_MATERIAL
```

No alternate threshold rescue is allowed.

## Test-first implementation

1. Commit this plan before code/scoring.
2. Add unit tests first for rigid-transform composition/inversion, current-anchor preservation, relative deck-camera mapping, R0 endpoint selection, material-gate logic and classification precedence.
3. Preserve the initial module-missing failure.
4. Reuse existing native-GT camera pose, deck pose interpolation, runtime origin and coherent-C0 helpers. Do not add a second Bag reader or GT convention.
5. Add one offline diagnostic + one CTest registration only.
6. Run one formal scoring invocation on frozen `combined_s1`.
7. Do not access held-out regardless of result.
8. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README.
9. Run targeted regression, fresh full workspace build/test and `git diff --check`.
10. Commit completed stage and verify clean.

## Decision boundary after this stage

- If `ABSOLUTE_ORACLE_ALIGNMENT_BIAS_MATERIAL`, the next task must diagnose/calibrate the offline camera/deck/Board absolute projection oracle before using absolute physical endpoints to choose a runtime architecture. This does not authorize production GT or calibration tuning.
- If `ABSOLUTE_ORACLE_ALIGNMENT_BIAS_NOT_MATERIAL`, the measured differential-flow mismatch remains real after removing absolute alignment, so the next route should target image-motion/model consistency rather than oracle alignment.
- If `REANCHOR_RELATIVE_MOTION_MODEL_FAILED`, inspect the relative-transform/frame convention only; do not tune KLT/PnP or relax quality gates.

## Safety boundary

No Ground Truth in production, no held-out, no new SITL/Bag, no camera-extrinsic/Board-calibration tuning, no KLT/ArUco/PnP tuning, no production source switch, no Landing Window authority, no dynamic descent/contact, no `NAV_LAND`, no automatic Disarm.
