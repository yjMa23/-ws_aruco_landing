# Framewise Board Orientation Provenance Numeric-Tolerance Correction Plan

## 1. Purpose

The already committed framewise Board-orientation runtime-quality diagnosis plan (`27cbe2e`) requires historical raw-frame de-duplication before any Ground Truth label is loaded.

The first implementation attempt correctly stopped at the provenance gate because duplicate occurrences of the same historical frame were compared with bitwise equality for every recovered camera-relative PnP field.

A read-only mismatch audit found:

```text
historical occurrences                  = 3907
unique sample times                     = 982
duplicate occurrences                   = 2925
duplicate mismatch under bitwise check  = 283
```

The mismatch decomposition showed:

```text
camera matrix max difference            = 0
camera distortion max difference        = 0
object points max difference            = 0
raw image points max difference         = 0
camera-relative Board rotation diff     = 0
camera-relative PnP position max diff   = 1.7763568394002505e-15 m
```

The only difference is floating-point reconstruction roundoff in `camera_relative_init(...)` position. It is not a raw sensor/PnP evidence difference.

This correction must be committed before changing the implementation. It does not change the cohort, features, tail threshold, AUC gates, held-out policy, or any production behavior.

## 2. Existing invariant contract to reuse

Do not create a threshold from the observed `1.776e-15 m` result.

Reuse the already-established invariant contract in:

```text
scripts/evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition.py
```

That scorer already treats camera-relative PnP initialization as unchanged when:

```text
position norm difference <= 1.0e-12 m
rotation geodesic difference <= 1.0e-7 rad
```

These tolerances predate this diagnosis and are already used to protect the same `camera_relative_init(...)` invariant in the immediately preceding visual-inertial oracle chain.

## 3. Corrected duplicate-frame provenance rule

Frames de-duplicated at the same sample time (`<= 1e-12 s`) must satisfy:

Exact equality:

```text
camera_matrix
distortion
object_points_deck
image_points_px
```

Existing numerical invariant tolerance:

```text
||p_init_a - p_init_b|| <= 1.0e-12 m
rotation_geodesic(R_init_a, R_init_b) <= 1.0e-7 rad
```

No comparison of reconstructed absolute historical camera position or absolute camera attitude is added, because those fields belong to per-window camera-history reconstruction rather than the raw Board/PnP evidence being de-duplicated.

Any violation still causes:

```text
FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_PROVENANCE_MISMATCH
```

before Ground Truth is loaded.

## 4. Frozen items that do not change

The following remain exactly as pre-registered in `FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_DISCRIMINATION_DIAGNOSIS.md`:

```text
input episode                results/runtime_attitude_source_capture_20260902/combined_s1
history window               0.15 s
historical occurrences       3907
error-tail threshold         0.007280286890194448 rad
features                     F0..F4 only
feature coverage gate        >= 99%
pooled AUC gate              >= 0.80
chronological blocks         exactly 5
worst-block AUC gate         >= 0.75
feature precedence           F0,F1,F2,F3,F4
held-out access              forbidden
CA endpoint                  forbidden
production changes           forbidden
```

No feature threshold, reject threshold, downweight law, smoothing/filter parameter or new feature may be selected in this correction.

## 5. Implementation change

Only update duplicate-frame invariant checking in:

```text
scripts/diagnose_framewise_board_orientation_runtime_quality.py
```

Add named constants matching the inherited invariant contract:

```text
RELATIVE_INIT_POSITION_TOLERANCE_M = 1.0e-12
RELATIVE_INIT_ROTATION_TOLERANCE_RAD = 1.0e-7
```

Use the existing rotation geodesic helper rather than elementwise matrix tolerance.

Update targeted tests to cover:

1. position difference exactly at `1e-12 m` passes;
2. position difference above `1e-12 m` fails;
3. rotation difference exactly/within `1e-7 rad` passes;
4. rotation difference above `1e-7 rad` fails;
5. any raw image-point/object/intrinsic mismatch still fails;
6. provenance failure still stops before GT load.

## 6. Validation

After the correction:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_framewise_board_orientation_runtime_quality.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_framewise_board_orientation_runtime_quality.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Then, if provenance passes, complete the already-pre-registered F0-F4 diagnosis, synchronize `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md` and a formal result document, run full workspace regression and commit the completed stage.

## 7. Safety boundary

This correction is offline-only and changes no runtime node, detector, estimator, controller or state machine. Ground Truth remains forbidden from runtime feature generation. Dynamic descent/contact, `NAV_LAND` and automatic Disarm remain locked.
