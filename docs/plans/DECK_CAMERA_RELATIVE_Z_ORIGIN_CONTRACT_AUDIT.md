# Deck-Camera Relative-Z Origin Contract Audit Plan

## Goal

Explain the approximately `0.246 m` native-GT-vs-runtime-PnP deck-camera relative-z discrepancy without tuning any calibration value.

The preceding decomposition froze:

```text
ABSOLUTE_PROJECTION_RELATIVE_TRANSLATION_DOMINANT
```

with GT-vs-PnP deck-camera relative translation RMS:

```text
norm = 0.245844 m
x    = 0.005243 m
y    = 0.004853 m
z    = 0.245740 m
```

This stage audits which frame/origin contract supplies that z discrepancy: native simulator UAV odometry pose semantics, legacy project UAV GT body-offset conversion, camera optical lever arm, or deck/Board z-origin convention.

This is read-only/offline diagnosis. No production or simulator configuration is changed.

## Frozen data and code boundary

Read only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

and committed source/config/model files at the plan checkpoint.

Available recorded pose sources include:

```text
/simulation/uav/ground_truth_odometry
/simulation/uav/ground_truth_pose
/simulation/deck/ground_truth
```

`/simulation/deck/ground_truth_raw` is not present in this Bag and must not be synthesized from an unrecorded runtime stream.

No new SITL/Bag and no held-out access.

## Frozen static contracts to audit

### Camera/body contract

Production configuration:

```text
camera_extrinsic.translation_frd_m = [0, 0, 0.14] m
```

The documented PX4/Gazebo model geometry states model-frame z approximately:

```text
base_link z   = 0.24 m
camera_link z = 0.10 m
```

which corresponds to a `0.14 m` body-FRD-down camera lever arm.

### Legacy project UAV GT contract

`moving_deck_controller.cpp` publishes `/simulation/uav/ground_truth_pose` from the Gazebo model pose after applying:

```text
uav_body_offset_model = [0, 0, 0.24] m
child_frame_id = <uav_model>/base_link
```

### Native GT odometry contract

The opt-in Gazebo `OdometryPublisher` is configured with:

```text
robot_base_frame = x500_mono_cam_down_0/base_link
```

The actual numeric relation between this native pose and the project legacy body-offset pose must be measured from the same Bag; do not assume that `robot_base_frame` changes pose-origin semantics.

### Deck/Board contract

Marine `/simulation/deck/ground_truth` is documented and implemented as landing-deck center after applying:

```text
vessel_body -> landing_deck = [0, 0, 1.8] m
```

Board marker centers are relative to `landing_deck` with far-board plane:

```text
z = 0.002 m
```

The `1.8 m` transform is much larger than the observed discrepancy and must be checked for provenance consistency, not tuned.

## Cohort

Use the same 982 accepted current-image origins from the committed absolute-projection decomposition.

At each current image time require causal/interpolated support from:

```text
native UAV GT odometry
legacy UAV GT pose
deck GT
runtime PnP deck pose
```

Expected support >=99%; otherwise stop before interpretation.

## Required provenance replay

Replay the committed native-GT/PnP relative-z discrepancy on the same origins:

```text
relative translation z RMS = 0.2457403324 m
```

within `1e-9 m` aggregate tolerance, together with:

```text
origin count = 982
current detector/PnP support = 100%
native-GT frame validation = PASS
```

Failure:

```text
DECK_CAMERA_RELATIVE_Z_PROVENANCE_MISMATCH
```

## Origin comparisons

For every origin compute the following in local NED / FRD-consistent coordinates.

### U0 — native-vs-legacy UAV body-origin difference

Compare interpolated UAV body positions:

```text
p_NB_native - p_NB_legacy
```

Report component RMS/P95/max and orientation difference.

A stable approximately `0.24 m` z-axis difference is the primary signature of a body/model-origin contract mismatch.

### C0 — camera-origin consequence

Compose the same frozen production camera extrinsic onto native and legacy UAV poses:

```text
p_NC_native
p_NC_legacy
```

Report camera-position difference and resulting deck-camera relative translation difference.

### ZN — native-camera relative-z error vs PnP

Exact predecessor:

```text
t_C_D(native UAV + deck GT).z - t_C_D(PnP).z
```

### ZL — legacy-camera relative-z error vs PnP

Use the legacy project UAV GT body pose with the same camera extrinsic and deck GT:

```text
t_C_D(legacy UAV + deck GT).z - t_C_D(PnP).z
```

This is a diagnostic branch only; legacy GT is not authorized for production.

### ZB — Board plane contribution

Quantify the fixed Board plane z=`0.002 m` contribution separately in camera coordinates. It is descriptive only and must not be fitted.

## Frozen material attribution gates

### UAV-origin attribution

Classify UAV body-origin semantics as material only if all hold:

```text
native-vs-legacy body-position z RMS >=0.20 m
legacy-camera |relative-z error| RMS / native-camera |relative-z error| RMS <=0.25
native-camera |relative-z error| RMS - legacy-camera |relative-z error| RMS >=0.15 m
```

These gates are fixed before scoring against the observed `0.24574 m` predecessor.

### Board-plane attribution

Board plane z can only be material if its camera-relative contribution is at least:

```text
>=0.05 m RMS
```

Given the committed `0.002 m` calibration, this is expected to fail unless a frame convention multiplies the offset unexpectedly.

### Deck-origin contradiction

Because `/simulation/deck/ground_truth_raw` is absent, this stage cannot numerically reconstruct raw `vessel_body` pose from the Bag. Instead source/config/model provenance must establish that the published deck GT path applies the committed `+1.8 m` landing-deck transform. If source/config/model disagree, classify provenance mismatch rather than guessing a deck correction.

## Classification precedence

1. Predecessor/source/config/model replay fails:

```text
DECK_CAMERA_RELATIVE_Z_PROVENANCE_MISMATCH
```

2. Cohort support fails:

```text
DECK_CAMERA_RELATIVE_Z_SOURCE_INSUFFICIENT
```

3. UAV-origin attribution material:

```text
DECK_CAMERA_RELATIVE_Z_UAV_BODY_ORIGIN_MISMATCH_DOMINANT
```

4. Board-plane attribution material while UAV-origin attribution fails:

```text
DECK_CAMERA_RELATIVE_Z_BOARD_PLANE_ORIGIN_DOMINANT
```

5. Neither numeric source explains the discrepancy while deck contract is internally consistent:

```text
DECK_CAMERA_RELATIVE_Z_ORIGIN_SOURCE_UNRESOLVED
```

No post-hoc constant offset fitting is allowed.

## Test-first implementation

1. Commit this plan before code/scoring.
2. Add unit tests first for pose-source interpolation, native-vs-legacy body/camera-origin difference, relative-z calculation, material gates and classification precedence.
3. Preserve initial module-missing failure.
4. Reuse existing Bag/GT loaders; do not create a second raw image/detector path.
5. Parse committed source/config/model text only for exact frozen constants/contract assertions; no write to simulator/PX4 files.
6. Run one formal scoring invocation on `combined_s1`.
7. Do not access held-out regardless of result.
8. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README.
9. Run targeted regression, fresh full workspace build/test and `git diff --check`.
10. Commit completed stage and verify clean.

## Decision boundary after this stage

- If UAV body-origin mismatch dominates, next work must first document a corrected offline GT pose-origin contract and re-qualify the oracle; no production calibration change is implied.
- If Board plane dominates, audit Board/deck frame construction before any calibration repair.
- If unresolved, audit native Gazebo OdometryPublisher pose-origin semantics against model/link pose directly with a separately planned capture or simulator query; do not infer a correction from `0.246 m` alone.

## Safety boundary

No Ground Truth in production, no held-out, no new SITL/Bag, no camera-extrinsic or Board/deck calibration tuning, no production source switch, no Landing Window authority, no dynamic descent/contact, no `NAV_LAND`, no automatic Disarm.
