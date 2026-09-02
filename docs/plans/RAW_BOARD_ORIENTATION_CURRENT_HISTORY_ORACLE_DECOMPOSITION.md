# Raw Board Orientation Current-vs-History Oracle Decomposition Plan

## 1. Goal

The immediately preceding frozen diagnosis concluded:

```text
VISUAL_INERTIAL_RAW_BOARD_ORIENTATION_ERROR_DOMINANT
```

with the key evidence:

```text
B0 failed VI0 pooled/oldest RMSE = 0.00423212 / 0.00406114 rad
G0 GT-camera-motion only         = 0.00384310 / 0.00311681 rad, material FAIL
V0 ideal Board-orientation only  = 0.00177374 / 0.00258874 rad, material PASS
M0 ideal-input model headroom    = 6.8449e-05 / 8.0229e-05 rad, PASS
S0 exact geometry                = 0 rad, PASS
```

The remaining ambiguity is inside the raw Board-orientation channel itself. VI0 uses raw Planar-Board orientation at both:

1. every historical frame `R_CD(t_i)`;
2. the current endpoint frame `R_CD(t_k)` shared by all reconstructed historical relative rotations.

This stage determines whether the dominant damage is caused by the current orientation anchor, the historical orientation samples, or their interaction.

It is offline oracle diagnosis only. It does not select a smoothing/filter/fusion architecture and does not authorize any production source switch.

## 2. Frozen evidence boundary

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Do not access:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL run, Bag, seed, history window, timing offset, gyro gain/bias, smoothing kernel, filter gain, fusion weight, robust loss or source threshold is allowed.

Reuse exactly:

```text
W = 0.15 s
SensorCombined PX4-native G2 relative camera propagation
single constant deck angular-rate ordinary-least-squares fit
production current camera-attitude endpoint anchor
```

## 3. Frozen predecessor

The runtime family must reproduce the failed VI0 predecessor before any oracle classification:

```text
eligible windows            = 981
B0 origins                  = 977
query mapping               = 100%
B0 pooled RMSE              = 0.004232124566851986 rad
B0 oldest-frame RMSE        = 0.004061139059675878 rad
```

The all-ideal visual positive-control branch must reproduce the preceding V0 result:

```text
A0 pooled RMSE              = 0.0017737367211176584 rad
A0 oldest-frame RMSE        = 0.00258873682234802 rad
```

Use `1e-10 rad` reproduction tolerance.

## 4. Branch definitions

For every frozen G2-supported origin, use the same raw P0 frames and G2 relative camera-motion factors.

Let:

```text
R_i^raw = raw Planar-Board R_CD(t_i)
R_i^gt  = physical ideal R_CD^GT(t_i)
G_i     = frozen G2 relative camera motion
```

All branches use the same constant deck-rate fit and the same historical camera-relative reconstruction.

### B0 — failed VI0 baseline

```text
historical Board orientation = raw
current Board orientation    = raw
```

### C0 — current-frame orientation oracle

```text
historical Board orientation = raw
current Board orientation    = ideal GT
```

Only `R_CD(t_k)` is idealized. Historical visual orientations remain raw.

### H0 — historical-orientation oracle

```text
historical Board orientation = ideal GT
current Board orientation    = raw
```

Only historical `R_CD(t_i)` values are idealized. The current endpoint visual orientation remains raw.

### A0 — all-Board-orientation oracle positive control

```text
historical Board orientation = ideal GT
current Board orientation    = ideal GT
```

A0 must reproduce the preceding V0 all-ideal-visual result on the same cohort.

## 5. Ground-Truth boundary

Runtime P0/G2/VI0 families must be generated completely before the GT loader is called.

GT is used only to construct the explicitly named C0/H0/A0 visual-orientation oracle factors and to score physical relative camera rotation.

GT must not alter timing support, G2 construction, runtime window membership, current production camera-attitude anchor or any non-attitude input.

## 6. Invariants

Every candidate output window must preserve:

```text
current production camera-attitude endpoint anchor exactly
camera positions
raw pixels
camera-relative PnP initialization stored in output frames
window/origin membership, except fail-closed missing GT support
```

The ideal visual orientation is an offline factor passed into the oracle fit; it must not mutate stored raw pixels or PnP initialization in the candidate output.

## 7. Metrics

For B0/C0/H0/A0 report:

- valid origin count / GT support failures;
- pooled historical relative-rotation mean / RMSE / P50 / P95 / max;
- oldest-frame mean / RMSE / P50 / P95 / max;
- current-anchor mismatch;
- camera-position/raw-pixel/PnP-init mutation counts;
- constant deck-rate fit residual RMSE/P95/max for C0/H0/A0.

Report diagnostic ratios:

```text
C0/B0 pooled and oldest RMSE
H0/B0 pooled and oldest RMSE
A0/B0 pooled and oldest RMSE
```

No CA endpoint solver is run.

## 8. Positive-control gate

Before current-vs-history classification require A0 to reproduce the prior V0 result and remain materially better than B0:

```text
abs(A0 pooled RMSE - 0.0017737367211176584) <= 1e-10 rad
abs(A0 oldest RMSE - 0.00258873682234802) <= 1e-10 rad
A0 pooled RMSE <= 0.75 * B0 pooled RMSE
A0 oldest RMSE <= 0.75 * B0 oldest RMSE
A0 pooled P95 <= B0 pooled P95
```

If predecessor or A0 reproduction fails, freeze:

```text
RAW_BOARD_ORIENTATION_CURRENT_HISTORY_ORACLE_PROVENANCE_MISMATCH
```

and stop.

## 9. Material-recovery gates

Use the same inherited `0.75×B0` material threshold:

```text
C0_material :=
  C0 pooled RMSE <= 0.75 * B0 pooled RMSE
  and C0 oldest RMSE <= 0.75 * B0 oldest RMSE
  and C0 pooled P95 <= B0 pooled P95

H0_material :=
  H0 pooled RMSE <= 0.75 * B0 pooled RMSE
  and H0 oldest RMSE <= 0.75 * B0 oldest RMSE
  and H0 pooled P95 <= B0 pooled P95
```

These are diagnosis gates only.

## 10. Frozen classification

Apply after predecessor/A0 positive-control PASS:

```text
C0_material = true,  H0_material = false
-> RAW_BOARD_ORIENTATION_CURRENT_FRAME_ERROR_DOMINANT

C0_material = false, H0_material = true
-> RAW_BOARD_ORIENTATION_HISTORICAL_SAMPLE_ERROR_DOMINANT

C0_material = true,  H0_material = true
-> RAW_BOARD_ORIENTATION_CURRENT_AND_HISTORY_BOTH_MATERIAL

C0_material = false, H0_material = false
-> RAW_BOARD_ORIENTATION_CURRENT_HISTORY_INTERACTION_LIMITED
```

Continuous ratios remain diagnostic and cannot override the frozen classification.

## 11. Stop rule

After classification, stop.

Do not in this stage:

- select a low-pass/smoothing/filter method;
- search a smoothing horizon;
- tune visual/inertial fusion weights;
- modify VI0 production/runtime code;
- run CA endpoint scoring;
- access held-out;
- change Landing Window/state machine;
- enable relative/final descent or contact.

The classification may authorize only a separately committed design plan targeting the implicated visual-orientation component.

## 12. Implementation landing

Add only:

```text
scripts/evaluate_raw_board_orientation_current_history_oracle_decomposition.py
src/aruco_precision_landing_cpp/test/test_raw_board_orientation_current_history_oracle_decomposition.py
```

Register the new Python test in CMake.

Reuse:

- `evaluate_visual_inertial_historical_camera_relative_rotation.py` runtime families and frozen VI0 score;
- `evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition.py` branch builder, GT rotation factors and generic scorer;
- existing raw Board orientation recovery and G2 relative motion helpers.

No duplicated Bag reader, raw-image decoder, timing map or G2 integrator is allowed.

## 13. Required regression tests

At minimum cover:

1. C0 changes only the current visual factor;
2. H0 changes only historical visual factors;
3. A0 changes both and reproduces the all-ideal branch on synthetic data;
4. current production camera-attitude endpoint remains exact;
5. non-attitude output invariants;
6. improper/nonfinite visual factor fails closed;
7. missing GT support fails closed;
8. A0 positive-control boundary;
9. C0 material boundary;
10. H0 material boundary;
11. classification precedence and all four material combinations;
12. runtime predecessor failure stops before GT;
13. no held-out path;
14. no CA solver dependency.

## 14. Validation before completion

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_raw_board_orientation_current_history_oracle_decomposition.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_raw_board_orientation_current_history_oracle_decomposition.py \
  results/runtime_attitude_source_capture_20260902/combined_s1

colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

## 15. Safety boundary

This remains offline and safe-altitude only. Ground Truth is forbidden in production estimator/controller logic. Production source switching, Landing Window changes, dynamic descent, touchdown/contact, `NAV_LAND` and automatic Disarm remain forbidden.
