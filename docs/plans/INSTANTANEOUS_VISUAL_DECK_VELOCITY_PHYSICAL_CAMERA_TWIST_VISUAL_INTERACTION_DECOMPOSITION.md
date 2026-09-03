# Instantaneous Visual Deck-Velocity Physical-Camera-Twist Visual Interaction Decomposition Plan

## Goal

Determine whether the remaining instantaneous visual deck-velocity error under a coherent physical current camera twist is caused primarily by measured same-corner optical flow, runtime current Board geometry, their interaction, or a deeper inconsistency in the first-order image-motion model.

This stage is offline diagnosis only. It does not modify production perception, estimation, control, state-machine logic or safety authority.

## Frozen predecessor

On:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

the committed camera-twist interaction decomposition freezes:

```text
B0 RMSE/P95/worst = 0.105715 / 0.209979 / 0.124004 m/s
C0 RMSE/P95/worst = 0.128241 / 0.202311 / 0.145435 m/s
C0/B0 ratio       = 1.213085
```

C0 uses native-GT body linear/angular/attitude but retains measured same-corner flow and runtime current Board geometry. Since C0 is worse than B0, camera-motion-only correction is insufficient.

## Frozen data boundary

Read only the same qualified `combined_s1` Bag. Reserved `rigid_body_motion` is forbidden.

Native GT remains:

```text
/simulation/uav/ground_truth_odometry
```

Use existing deck Ground Truth only after the runtime C0 cohort is exactly replayed, and only for offline branch construction/scoring.

## Provenance gates

### B0

Require the existing authoritative instantaneous source to replay exactly:

```text
origin count exact
per-origin measurement-time mismatch <= 1e-9 s
per-origin velocity mismatch <= 1e-9 m/s
aggregate RMSE/P95/best-lag mismatch <= 1e-9
```

### C0

Reconstruct the committed coherent native-GT camera-twist C0 using the exact implementation from `diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition.py` and require per-origin candidate time/velocity agreement against that branch implementation to `<=1e-9`.

No new branch may be interpreted if B0 or C0 replay fails.

## Physical visual primitives

At each frozen current-image origin, construct from deck/UAV Ground Truth and frozen Board calibration/extrinsic:

1. physical previous same-corner normalized coordinates;
2. physical current same-corner normalized coordinates;
3. physical current corner positions in current camera coordinates;
4. physical current Board origin in current camera coordinates.

Use strict interpolation only inside available Ground-Truth support. Require:

```text
visual primitive coverage >=99%
finite ratio             =100%
```

No corner identity, Board calibration, camera intrinsics or extrinsic may be changed.

## Branch definitions

All branches use the same coherent physical current camera twist C0:

```text
native-GT body linear
native-GT body angular
native-GT attitude
frozen camera extrinsic
```

Only visual-flow/current-geometry inputs vary.

### C0 — measured flow + runtime geometry

Committed predecessor branch:

```text
flow     = measured same-corner KLT normalized flow
geometry = runtime current PnP Board points/origin
```

### F0 — physical flow + runtime geometry

```text
flow     = physical GT same-corner previous/current normalized coordinates
geometry = runtime current PnP Board points/origin
```

This isolates measured optical-flow error while preserving runtime current geometry.

### G0 — measured flow + physical current geometry

```text
flow     = measured same-corner KLT normalized flow
geometry = physical current GT Board corner positions/origin in current physical camera frame
```

This isolates current Board geometry/PnP error while preserving measured flow.

### FG0 — physical flow + physical current geometry

```text
flow     = physical GT same-corner normalized flow
geometry = physical current GT Board geometry
```

with coherent physical C0 camera twist.

FG0 is the mandatory positive-control branch for the first-order formulation. It is not a production candidate.

## Frozen quality gates

Report for C0/F0/G0/FG0:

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

Material recovery relative to C0 requires both:

```text
branch/C0 RMSE ratio <=0.80
C0 - branch RMSE     >=0.02 m/s
```

FG0 sanity additionally requires the same absolute gates. No new post-hoc threshold is allowed.

## Classification precedence

1. B0/C0 provenance mismatch:

```text
INSTANTANEOUS_PHYSICAL_CAMERA_VISUAL_INTERACTION_PROVENANCE_MISMATCH
```

2. Physical visual primitive support failure:

```text
INSTANTANEOUS_PHYSICAL_CAMERA_VISUAL_INTERACTION_SOURCE_INSUFFICIENT
```

3. FG0 absolute sanity FAIL:

```text
INSTANTANEOUS_FIRST_ORDER_IMAGE_MOTION_MODEL_INCONSISTENT
```

This stops the instantaneous first-order route; no F0/G0 dominance claim is allowed when the full physical positive control fails.

4. FG0 sanity PASS and F0 material PASS, G0 material FAIL:

```text
INSTANTANEOUS_MEASURED_VISUAL_FLOW_ERROR_DOMINANT
```

5. FG0 sanity PASS and G0 material PASS, F0 material FAIL:

```text
INSTANTANEOUS_CURRENT_BOARD_GEOMETRY_ERROR_DOMINANT
```

6. FG0 sanity PASS and both F0/G0 material PASS:

```text
INSTANTANEOUS_VISUAL_FLOW_AND_GEOMETRY_BOTH_RECOVER
```

7. Neither F0 nor G0 materially recovers, but FG0 material PASS:

```text
INSTANTANEOUS_VISUAL_FLOW_GEOMETRY_INTERACTION_SUPPORTED
```

8. FG0 sanity PASS but no material recovery versus C0:

```text
INSTANTANEOUS_PHYSICAL_VISUAL_SUBSTITUTION_NOT_MATERIAL
```

## Test-first implementation sequence

1. Commit this plan before implementation/scoring.
2. Add tests first for:
   - physical current Board geometry construction;
   - custom-geometry branch solve uses the provided geometry rather than `origin.current_points_camera`;
   - F0 changes flow only;
   - G0 changes geometry only;
   - FG0 changes both;
   - classification precedence and FG0-positive-control precedence.
3. Preserve the expected initial failure.
4. Implement one offline diagnostic and CTest registration only.
5. Reuse committed C0 native-GT camera twist construction; do not duplicate a different motion convention.
6. Run one formal scoring invocation on the frozen `combined_s1`.
7. Never access held-out regardless of result.
8. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README.
9. Run fresh full workspace regression + `git diff --check`.
10. Commit the completed stage and verify a clean tree.

## Safety boundary

This stage does not authorize:

- Ground Truth in production;
- visual source replacement in production;
- gain/bias/lag/smoothing tuning;
- KLT/PnP/rank/condition changes;
- new SITL/Bag;
- held-out access;
- Landing Window authority;
- dynamic descent/contact;
- `NAV_LAND`;
- automatic Disarm.
