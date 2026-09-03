# Absolute Projection Deck-Camera Relative-Pose Decomposition Plan

## Goal

Localize the material absolute physical projection alignment bias to the deck-to-camera relative-pose components that actually determine image projection.

The absolute projection of a calibrated Board corner depends on:

```text
T_C_D = inverse(T_N_C) * T_N_D
```

rather than on camera and deck absolute poses independently. Therefore this stage compares the native-GT-derived `T_C_D` against the runtime PnP `T_C_D` and decomposes their rotation/translation contributions before attempting any camera-extrinsic or Board/deck calibration repair.

This is offline diagnosis only. It does not tune calibration or modify production perception/control.

## Frozen predecessor

The immediately preceding stage froze:

```text
INSTANTANEOUS_VISUAL_FLOW_ABSOLUTE_ORACLE_ALIGNMENT_BIAS_MATERIAL
```

on qualified `combined_s1`.

Absolute physical endpoint alignment showed approximately:

```text
previous endpoint RMS = 7.52409 px
current endpoint RMS  = 7.50128 px
common-mode RMS       = 7.50853 px
```

while current-anchor relative-motion re-anchoring reduced the differential discrepancy:

```text
F0 absolute physical discrepancy = 0.499946 px RMS
R0 current-anchor discrepancy    = 0.392912 px RMS
ratio                            = 0.785909
absolute decrease                = 0.107034 px
```

R0 deck-velocity RMSE/P95=`0.063610/0.108392 m/s` and remains a strong positive branch.

Therefore the next task is to diagnose the absolute `T_C_D` alignment itself.

## Frozen data boundary

Read only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag. Reserved `rigid_body_motion` remains forbidden.

## Observation cohort

Use the same 982 accepted runtime origins.

For each current image and accepted `(marker_id, corner_index)` track:

- current KLT endpoint remains available for descriptive comparison;
- current-frame ArUco `CORNER_REFINE_SUBPIX` detector corner is the primary absolute-alignment observation because runtime current PnP was fitted to that same detector frame;
- calibrated Board corner identity is unchanged.

Require exact current detector identity matching as in the committed detector-vs-KLT diagnosis.

Expected cohort:

```text
origins = 982
accepted identities = 15536
current detector match = 15536/15536
```

## Relative-pose sources

### Native-GT relative pose

Using the frozen native-GT UAV pose, camera extrinsic and deck pose:

```text
T_C_D^G = inverse(T_N_C^GT) * T_N_D^GT
```

### Runtime PnP relative pose

From `origin.current_pose`:

```text
T_C_D^P = [R_C_D^PnP, t_C_D^PnP]
```

No optimization or re-estimation is allowed in this stage.

## Required provenance gates

Before decomposition require:

```text
origin count = 982
current detector support = 100%
current KLT/runtime endpoint semantic max mismatch <=1e-12 normalized
native-GT empirical frame validation = PASS
```

Also replay the frozen current absolute physical endpoint error against KLT within `1e-9 px`:

```text
RMS = 7.5012799095 px
```

Failure:

```text
ABSOLUTE_PROJECTION_RELATIVE_POSE_PROVENANCE_MISMATCH
```

## Frozen branch definitions

For every calibrated Board corner `P_D`, project through four deck-to-camera transforms.

### G0 — native-GT rotation + native-GT translation

Exact absolute physical projection predecessor:

```text
R = R_C_D^G
t = t_C_D^G
```

### R0 — runtime PnP rotation + native-GT translation

```text
R = R_C_D^P
t = t_C_D^G
```

This isolates whether the relative-rotation component is responsible for the projection bias.

### T0 — native-GT rotation + runtime PnP translation

```text
R = R_C_D^G
t = t_C_D^P
```

This isolates whether the relative-translation component is responsible.

### P0 — runtime PnP rotation + runtime PnP translation

```text
R = R_C_D^P
t = t_C_D^P
```

This is the mandatory runtime relative-pose positive control and should project calibrated Board corners close to the current detector observations from which PnP was estimated.

## Pixel-alignment metrics

Primary scoring uses current detector corners.

For G0/R0/T0/P0 report:

```text
pooled RMS/P95/max pixel error
5 chronological blocks
worst-block RMS
per-marker RMS
```

Also report KLT-current versions descriptively to preserve continuity with the `7.50128 px RMS` predecessor.

Report relative-pose differences:

```text
rotation error angle between R_C_D^G and R_C_D^P
translation difference norm |t_C_D^G - t_C_D^P|
component-wise translation difference
```

RMS/P95/max over origins.

## Frozen positive-control gate

P0 must satisfy:

```text
candidate identity coverage =100%
RMS pixel error <=1.0 px
P95 pixel error <=2.0 px
5/5 blocks
worst-block RMS <=1.5 px
```

These thresholds are frozen before scoring and remain comfortably above the predecessor current detector-vs-KLT disagreement (`0.25464 px RMS / 0.47181 px P95`) while requiring a credible PnP projection replay.

Failure:

```text
ABSOLUTE_PROJECTION_RUNTIME_PNP_POSITIVE_CONTROL_FAILED
```

## Frozen material recovery gate

A single-component hybrid materially recovers G0 only if both:

```text
branch detector-RMS / G0 detector-RMS <=0.80
G0 detector-RMS - branch detector-RMS >=1.0 px
```

The `1.0 px` decrease is fixed before scoring against an expected approximately `7.5 px` baseline and prevents trivial subpixel differences from driving classification.

P0 is not evaluated by this material gate; it is the positive control.

## Classification precedence

1. Provenance/source mismatch:

```text
ABSOLUTE_PROJECTION_RELATIVE_POSE_PROVENANCE_MISMATCH
```

2. P0 positive control fails:

```text
ABSOLUTE_PROJECTION_RUNTIME_PNP_POSITIVE_CONTROL_FAILED
```

3. R0 material PASS, T0 material FAIL:

```text
ABSOLUTE_PROJECTION_RELATIVE_ROTATION_DOMINANT
```

4. T0 material PASS, R0 material FAIL:

```text
ABSOLUTE_PROJECTION_RELATIVE_TRANSLATION_DOMINANT
```

5. R0 and T0 both material PASS:

```text
ABSOLUTE_PROJECTION_ROTATION_TRANSLATION_INDEPENDENT_RECOVERY
```

6. Neither single component passes while P0 positive control passes:

```text
ABSOLUTE_PROJECTION_RELATIVE_POSE_INTERACTION_SUPPORTED
```

This final case means rotation/translation are jointly inconsistent or the remaining source lies in a shared frame/calibration convention that cannot be separated by one-component substitution.

## Test-first implementation

1. Commit this plan before code/scoring.
2. Add unit tests first for runtime PnP transform extraction, GT relative transform construction, branch rotation/translation selection, calibrated-corner projection, material gate and classification precedence.
3. Preserve initial module-missing failure.
4. Reuse current detector seeds already retained in offline `OracleOrigin`; do not add a second detector or Bag reader.
5. Reuse the current-anchor re-anchor rigid-transform helpers and existing Board calibration corner helper.
6. Add one offline diagnostic + one CTest registration only.
7. Run one formal invocation on frozen `combined_s1`.
8. Do not access held-out regardless of result.
9. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README.
10. Run targeted regression, fresh full workspace build/test and `git diff --check`.
11. Commit completed stage and verify clean.

## Decision boundary after this stage

- If relative rotation dominates, next diagnosis must distinguish camera-extrinsic rotation from deck/Board frame rotation convention without tuning either value.
- If relative translation dominates, next diagnosis must distinguish camera lever-arm/origin from deck/Board origin convention.
- If both independently recover, both relative-pose components require upstream provenance audit before repair.
- If interaction is supported, next task must audit the shared camera/deck/Board frame convention and model geometry rather than tuning individual components.

No calibration repair is authorized by this decomposition alone.

## Safety boundary

No Ground Truth in production, no held-out, no new SITL/Bag, no camera-extrinsic or Board-calibration tuning, no runtime PnP/KLT/ArUco tuning, no production source switch, no Landing Window authority, no dynamic descent/contact, no `NAV_LAND`, no automatic Disarm.
