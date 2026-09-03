# Instantaneous Visual-Flow Detector-vs-KLT Differential-Flow Diagnosis Plan

## Goal

Determine whether the remaining runtime-admissible visual differential-flow error is dominated by KLT propagation from the previous ArUco detector seed to the current frame, by comparing the frozen seed-to-KLT differential against an identity-matched ArUco detector-to-detector differential under the same coherent physical C0 camera twist and runtime current Board geometry.

This is an offline diagnosis only. It does not modify production perception, tracking, estimation or control.

## Frozen predecessor

The immediately preceding stage froze:

```text
INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_ERROR_CONFIRMED
```

on the qualified `combined_s1`.

Runtime endpoint semantics are now established exactly:

```text
previous endpoint = previous-frame ArUco subpixel detector corner used as KLT seed
current endpoint  = current KLT observation
```

with 15536 endpoint pairs and runtime/current-KLT normalized max mismatch `1.14e-16`.

Under coherent physical C0 camera twist + runtime current Board geometry:

```text
C0 measured KLT pair:
RMSE/P95/worst = 0.128241 / 0.202311 / 0.145435 m/s

F0 physical differential pair:
RMSE/P95/worst = 0.073224 / 0.120831 / 0.087870 m/s
```

Measured-vs-physical differential-flow error is:

```text
RMS/P95/max = 0.499946 / 0.773099 / 1.402578 px
```

while the approximately `7.5 px RMS` absolute endpoint offset is common-mode and is not the target of this stage.

## Frozen data boundary

Read only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag. Reserved `rigid_body_motion` remains forbidden.

## Runtime observation sources

The existing raw-image generator already performs on each frame:

```text
ArUco detection
+ CORNER_REFINE_SUBPIX
+ calibrated marker/corner identity assignment
+ current Board PnP
```

and for each adjacent pair:

```text
previous detector corner seed
→ KLT forward/backward track
→ current KLT observation
```

The new diagnostic must retain the current frame's calibrated ArUco detector seeds long enough to identity-match them to accepted KLT tracks. No detector threshold, dictionary, corner-refinement mode or KLT setting may change.

## Required provenance replay

Before interpreting a detector branch, require exact replay of the committed runtime origin and coherent-C0 predecessor:

```text
origin count = 982
C0 candidate count = 982
C0 RMSE/P95/best-lag within 1e-9 of committed result
F0 candidate count = 982
F0 RMSE/P95/best-lag within 1e-9 of committed result
```

Also require previous detector seed identity to replay the accepted KLT previous endpoint:

```text
track.previous_pixel_px == matched previous calibrated detector seed
max pixel mismatch <=1e-9 px
```

Any failure stops with:

```text
INSTANTANEOUS_VISUAL_FLOW_DETECTOR_KLT_PROVENANCE_MISMATCH
```

## Identity matching

For every accepted KLT `TrackObservation(marker_id, corner_index, ...)`, search the current frame's `TrackSeed` set for the exact pair:

```text
(marker_id, corner_index)
```

Duplicate identities are invalid. Do not use nearest-neighbor pixel matching.

For an origin to support the detector branch, the common identity set must still satisfy the frozen tracked-board evidence contract:

```text
accepted tracks >= existing MIN_TRACKS
accepted markers >= existing MIN_MARKERS
```

The branch is scored only on these identity-matched common tracks.

## Frozen detector-source support gate

Report:

```text
origin detector-match coverage
pooled accepted identity ratio
missing current marker/corner identity count
duplicate identity count
origin insufficient-track count
origin insufficient-marker count
undistort failure count
```

Mandatory gate:

```text
detector branch candidate coverage >=99% of C0 candidate count
duplicate identity count =0
undistort failure count =0
```

If this gate fails, stop before causal interpretation with:

```text
INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_SOURCE_INSUFFICIENT
```

Do not relax coverage after observing the result.

## Frozen branch definitions

All branches keep:

```text
camera twist      = coherent physical C0
current geometry  = runtime current KLT/PnP Board geometry
solver/gates      = frozen
measurement time  = current image time
```

### C0 — seed-to-KLT measured differential

Exact predecessor:

```text
previous = previous detector seed / KLT previous endpoint
current  = current KLT observation
```

### D0 — detector-to-detector measured differential

For the identity-matched common track set:

```text
previous = previous detector seed
current  = current-frame ArUco subpixel detector corner
```

Current metric Board geometry remains the frozen runtime C0 geometry for the same common track identities. D0 therefore isolates the differential observation source and does not combine this stage with a geometry-source change.

### F0 — physical differential positive control

For the same identity-matched common track set:

```text
previous = physical previous same-corner projection
current  = physical current same-corner projection
```

F0 must retain absolute/material PASS on the detector-common cohort before D0 interpretation.

## Differential-flow diagnostics

For each identity-matched common track report:

```text
dq_klt      = q_klt_current - q_detector_previous
dq_detector = q_detector_current - q_detector_previous
dq_physical = q_physical_current - q_physical_previous
```

and errors:

```text
e_klt      = dq_klt - dq_physical
e_detector = dq_detector - dq_physical
e_dk       = dq_detector - dq_klt
```

Report RMS/P95/max in normalized coordinates and pixel-equivalent units.

Also report detector-vs-KLT current disagreement:

```text
current detector - current KLT
```

RMS/P95/max in pixels.

These descriptive metrics do not define new tunable thresholds.

## Frozen deck-velocity quality gates

Report C0/D0/F0 on the common candidate cohort:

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

Material recovery of D0 relative to common-cohort C0 remains:

```text
D0/C0 RMSE ratio <=0.80
C0 - D0 RMSE     >=0.02 m/s
```

F0 must be absolute PASS + material PASS before D0 interpretation.

## Differential-source material gate

To classify KLT propagation as dominant, D0 must satisfy both the deck-velocity material gate above and a pre-registered differential-error reduction:

```text
detector differential RMS / KLT differential RMS <=0.80
KLT differential RMS - detector differential RMS >=0.10 px
```

The `0.10 px` minimum is fixed before scoring and is well below the predecessor `0.499946 px RMS` error while still requiring a nontrivial reduction.

## Classification precedence

1. C0/F0/origin provenance failure:

```text
INSTANTANEOUS_VISUAL_FLOW_DETECTOR_KLT_PROVENANCE_MISMATCH
```

2. Detector identity/support gate failure:

```text
INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_SOURCE_INSUFFICIENT
```

3. F0 positive-control failure on common cohort:

```text
INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_POSITIVE_CONTROL_FAILED
```

4. D0 absolute PASS + deck material PASS + differential material PASS:

```text
INSTANTANEOUS_VISUAL_FLOW_KLT_PROPAGATION_ERROR_DOMINANT
```

5. D0 does not clear all material gates:

```text
INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_NOT_MATERIAL
```

No alternate threshold rescue is allowed.

## Test-first implementation

1. Commit this plan before code/scoring.
2. Add unit tests first for exact identity matching, duplicate rejection, common-track filtering, detector branch endpoint selection, differential-error statistics and classification precedence.
3. Preserve the initial module-missing failure.
4. Reuse existing raw-image detector/KLT/PnP functions and the physical endpoint/coherent-C0 helpers. Do not create a second detector implementation or duplicate a Bag reader unnecessarily.
5. Add one offline diagnostic + one CTest registration only.
6. Run one formal scoring invocation on the frozen `combined_s1`.
7. Do not access held-out regardless of result.
8. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README.
9. Run targeted regression, fresh full workspace build/test and `git diff --check`.
10. Commit the completed stage and verify a clean worktree.

## Decision boundary after this stage

- If `KLT_PROPAGATION_ERROR_DOMINANT`, next work must first document/build a runtime detector-pair or detector-corrected differential-flow architecture; no direct production switch is authorized by this diagnosis alone.
- If detector support is insufficient, do not lower marker/track coverage. Investigate a coherent multi-frame identity/measurement architecture instead.
- If D0 is supported but not material, KLT propagation is not the dominant differential error and the next diagnosis must separate detector localization error from camera-motion/current-geometry linearization interaction.

## Safety boundary

No Ground Truth in production, no held-out, no new SITL/Bag, no KLT/ArUco/PnP tuning, no production source switch, no Landing Window authority, no dynamic descent/contact, no `NAV_LAND`, no automatic Disarm.
