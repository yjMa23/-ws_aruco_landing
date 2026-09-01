# Joint Visual-Twist Error-Source Oracle Decomposition Plan

## 1. Goal

Explain the approximately `0.15 m/s` horizontal deck-velocity error floor shared by both frozen raw-image routes:

```text
RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED
JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED
```

This stage is diagnosis only. It must determine whether the dominant error is caused by raw image / Planar-Board observation quality, PX4 sample-time UAV/camera pose compensation, or both. It does not propose or promote a new production source.

## 2. Frozen input and no-held-out rule

Only the existing design episode may be read:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

The rigid episode remains untouched in this diagnosis:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL, seed, sensor-noise setting, detector threshold, optimization window or controller parameter may be introduced.

## 3. Frozen estimator settings

Reuse the already-qualified joint image-space evaluator without changing its optimizer semantics. Fix the diagnostic window to the previously best design candidate:

```text
W = 0.20 s
minimum frames = 3
minimum span = 0.06 s
minimum corner observations = 24
least_squares.method = trf
least_squares.loss = linear
least_squares.max_nfev = 50
xtol = ftol = gtol = 1e-8
```

Do not re-search `W`, loss, regularization, robust cost, solver tolerances or gains in this diagnosis.

## 4. Four pre-registered variants

All variants use the same design origin cohort and the same joint constant-SE(3)-twist solver.

### B0 — recorded runtime baseline

```text
recorded raw corners
+ recorded PX4 mapped sample-time camera pose
```

This must reproduce the previous joint `W=0.20 s` result within numerical tolerance.

### O1 — GT UAV/camera-motion oracle

```text
recorded raw corners
+ Ground-Truth UAV pose converted to local-NED/body-FRD
+ saved camera extrinsic
```

Deck Ground Truth is not used inside the candidate solver. O1 removes PX4 UAV/camera pose compensation error while preserving the real image/Board observations.

### O2 — ideal-image / recorded-camera oracle

Construct ideal, noiseless board-corner pixels from:

```text
Ground-Truth deck pose
+ Ground-Truth UAV/camera pose
+ recorded camera intrinsics/distortion
+ saved Board geometry
```

Then solve those ideal observations using the **recorded PX4 mapped sample-time camera pose**. O2 isolates the velocity error introduced by the recorded PX4 camera-motion compensation path when image/Board observations are perfect.

### O3 — ideal numerical upper bound

Use the same ideal GT-consistent corner pixels as O2, but solve with Ground-Truth UAV/camera poses. O3 checks the constant-twist solver / interpolation / coordinate implementation itself.

## 5. Ground-Truth boundary

Ground Truth is permitted only because O1/O2/O3 are explicitly offline oracle diagnostics.

These oracle outputs:

- cannot enter production code;
- cannot be used by Landing Window or MPC;
- cannot authorize descent;
- cannot be treated as runtime-observable candidates.

B0 remains the only runtime-observable variant.

## 6. Frozen metrics

For B0/O1/O2/O3 report:

```text
eligible origin count
valid solve count
coverage
solver failure count
nonfinite count
horizontal velocity RMSE
horizontal velocity P95
best lag on {0,0.05,...,0.30} s
reprojection P95
```

O3 must additionally report maximum synthetic-corner generation / solve residual consistency.

## 7. Frozen classification

First require O3 numerical sanity:

```text
O3 coverage >= 90%
O3 nonfinite = 0
O3 horizontal velocity RMSE <= 0.02 m/s
O3 horizontal velocity P95 <= 0.04 m/s
O3 best lag <= 0.05 s
```

If O3 fails, freeze:

```text
JOINT_VISUAL_TWIST_ORACLE_DECOMPOSITION_MODEL_INCONSISTENT
```

Otherwise classify using the same source-quality boundary as the failed runtime source:

```text
quality_pass := RMSE <= 0.10 m/s and P95 <= 0.20 m/s and best_lag <= 0.10 s
```

Then:

```text
O1 pass, O2 fail  -> UAV_CAMERA_MOTION_DOMINANT
O1 fail, O2 pass  -> IMAGE_BOARD_OBSERVATION_DOMINANT
O1 fail, O2 fail  -> MIXED_IMAGE_AND_CAMERA_MOTION_LIMITED
O1 pass, O2 pass  -> INTERACTION_OR_BASELINE_COMBINATION_DOMINANT
```

Also report RMSE ratios `O1/B0` and `O2/B0`; these ratios are diagnostic only and do not override the absolute classification.

## 8. Stop rule

After classification, stop. Do not implement the next production/runtime-observable architecture in the same stage.

The classification may only authorize writing a new plan for the specifically implicated layer.

## 9. Safety boundary

Forbidden:

- modifying production detector/controller/estimator;
- changing Landing Window thresholds;
- using GT outside this evaluator;
- reading rigid held-out for parameter selection;
- new SITL or additional seeds;
- dynamic descent/contact;
- `NAV_LAND` or automatic Disarm.
