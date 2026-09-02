# Visual-Inertial Relative-Rotation Error-Source Oracle Decomposition Plan

## 1. Goal

The frozen design qualification:

```text
VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_SOURCE_NOT_SUPPORTED
```

showed that the exact `VI0` structure had complete runtime support but degraded physical historical camera relative rotation:

```text
P0 pooled RMSE             = 0.00208063 rad
VI0 pooled RMSE            = 0.00423212 rad
VI0 / P0 pooled ratio      = 2.03406
P0 oldest-frame RMSE       = 0.00301092 rad
VI0 oldest-frame RMSE      = 0.00406114 rad
VI0 / P0 oldest ratio      = 1.34880
VI0 runtime coverage       = 977/981 = 99.5923%
query mapping              = 100%
construction failures      = 0
```

The failed architecture contains three coupled information layers:

1. SensorCombined native-time G2 relative camera propagation;
2. raw per-frame Planar-Board orientation `R_CD`;
3. the single constant deck angular-rate model fitted over the frozen `W=0.15 s` history.

This stage is diagnosis only. It must determine which layer, or which interaction between layers, materially explains the VI0 error before any new runtime estimator is proposed.

It does not authorize a new production source, source blend, parameter search, Landing Window change, descent or contact.

## 2. Frozen evidence boundary

Read only the existing clean design episode:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Do not read or score the historical rigid raw-image held-out episode:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL run, seed, Bag, detector setting, camera extrinsic, gyro gain/bias, timing offset, history window, robust loss, visual/inertial weight, deck-model order or source threshold may be introduced.

The frozen history remains:

```text
W = 0.15 s
```

and all P0/G2/VI0 runtime support/timing rules remain unchanged.

## 3. Coordinate and rotation definitions

Use the same rotation convention as the VI0 qualification:

```text
R_NC : camera optical coordinates -> local NED
R_ND : deck coordinates           -> local NED
R_CD = R_NC^T R_ND : deck -> camera optical
```

For historical frame `i` and current frame `k`:

```text
G_i = R_NC(t_i)^T R_NC(t_k)
D_i = R_ND(t_i)^T R_ND(t_k)
```

With exact quantities:

```text
D_i = R_CD(t_i)^T G_i R_CD(t_k)
G_i = R_CD(t_i) D_i R_CD(t_k)^T
```

The production endpoint anchor remains frozen:

```text
R_NC^candidate(t_k) = R_NC^P0(t_k)
```

Every oracle branch reconstructs only historical relative camera rotation. Absolute endpoint attitude and all non-attitude inputs remain unchanged.

## 4. Ground-Truth usage boundary

Ground Truth is allowed only inside explicitly named offline oracle branches and only after the complete runtime P0/G2/VI0 family has been generated.

Ground Truth may provide:

- physical camera relative rotation `G_i^GT`;
- physical deck relative rotation `D_i^GT`;
- ideal Board orientation `R_CD^GT(t_i) = R_NC^GT(t_i)^T R_ND^GT(t_i)`.

Ground Truth must not:

- alter runtime support or timing decisions;
- enter P0/G2/VI0 candidate generation;
- enter production code, estimator, controller, Landing Window or state machine;
- authorize held-out promotion or descent.

The evaluator must make this ordering testable: the physical GT loader cannot be called while runtime families are being generated.

## 5. Frozen branches

All branches use exactly the same `977` G2-supported VI0 design origins whenever GT support exists. A missing physical GT sample reduces only oracle scoring support and must fail closed.

### B0 — frozen VI0 baseline

Reproduce the already-qualified candidate exactly:

```text
G_i = G2 runtime propagation
R_CD(t_i) = raw Planar-Board orientation
D_i^obs = R_CD(t_i)^T G_i R_CD(t_k)
fit one constant deck angular-rate vector
reconstruct historical camera relative rotation
```

B0 must reproduce the frozen VI0 metrics to numerical tolerance before any classification is allowed.

### G0 — inertial-factor oracle

Replace only the G2 relative camera propagation with physical GT camera relative rotation:

```text
G_i = G_i^GT
R_CD(t_i) = raw Planar-Board orientation
same constant deck-rate fit
same reconstruction
```

G0 removes the residual G2 inertial relative-motion error while preserving real visual orientation noise and the same constant-rate deck model.

### V0 — visual-orientation oracle

Replace only the raw Board orientation with ideal physical Board orientation:

```text
G_i = G2 runtime propagation
R_CD(t_i) = R_CD^GT(t_i)
same constant deck-rate fit
same reconstruction
```

V0 removes raw per-frame Planar-Board orientation error while preserving G2 propagation error and the same constant-rate deck model.

### M0 — constant-rate model headroom oracle

Use exact physical camera motion and ideal physical Board orientation as the observations to the unchanged constant-rate fit:

```text
G_i = G_i^GT
R_CD(t_i) = R_CD^GT(t_i)
D_i^obs = R_CD^GT(t_i)^T G_i^GT R_CD^GT(t_k)
same single constant deck-rate fit
same reconstruction
```

Because the two observation factors are ideal, any remaining historical relative-camera-rotation error in M0 is attributable to the frozen single constant deck angular-rate model plus numerical implementation.

### S0 — exact-trajectory numerical sanity

Bypass the constant-rate approximation only for the sanity branch:

```text
R_CD(t_i) = R_CD^GT(t_i)
D_i = D_i^GT
V_i = R_CD^GT(t_i) D_i^GT R_CD^GT(t_k)^T
```

S0 must reproduce physical GT camera relative rotation to numerical precision. S0 is not a candidate estimator and cannot be used for source-quality promotion.

## 6. Invariants

For B0/G0/V0/M0/S0:

```text
current production camera-attitude anchor mutation = 0
camera-position mutation                           = 0
raw-pixel mutation                                 = 0
camera-relative PnP-init mutation                  = 0
window/origin cohort mutation                      = 0, except fail-closed GT support
nonfinite output                                   = 0
```

The evaluator must also report per-branch GT support count and any rejected origins.

## 7. Frozen metrics

For B0/G0/V0/M0/S0 report:

- pooled historical-frame count / mean / RMSE / P50 / P95 / max;
- oldest-frame count / mean / RMSE / P50 / P95 / max;
- current-anchor mismatch;
- non-attitude mutation counts;
- valid origin count / coverage;
- nonfinite / GT-support / construction failure counts.

For B0/G0/V0/M0 additionally report the fitted deck-rate residual RMSE/P95/max.

Report these diagnostic ratios:

```text
G0/B0 pooled RMSE
G0/B0 oldest RMSE
V0/B0 pooled RMSE
V0/B0 oldest RMSE
M0/P0 pooled RMSE
M0/P0 oldest RMSE
```

No downstream CA endpoint solver is run in this diagnosis.

## 8. Predecessor reproduction gate

Before classification require:

```text
B0 origin coverage                  = 977/981 within exact integer match
B0 query mapping coverage           = 1.00
abs(B0 pooled RMSE - 0.004232124566851986) <= 1e-10 rad
abs(B0 oldest RMSE - 0.004061139059675878) <= 1e-10 rad
P0 pooled RMSE                      matches 0.002080626340916066 within 1e-10 rad
P0 oldest RMSE                      matches 0.0030109228373392813 within 1e-10 rad
```

Any mismatch freezes:

```text
VISUAL_INERTIAL_ORACLE_DECOMPOSITION_PROVENANCE_MISMATCH
```

and stops before factor classification.

## 9. S0 numerical sanity gate

Require:

```text
S0 origin coverage >= 0.99 of B0 origins
S0 pooled relative-rotation RMSE <= 1e-8 rad
S0 pooled P95 <= 1e-8 rad
S0 oldest-frame RMSE <= 1e-8 rad
S0 nonfinite = 0
```

If S0 fails, freeze:

```text
VISUAL_INERTIAL_ORACLE_DECOMPOSITION_GEOMETRY_INCONSISTENT
```

No error-source classification is allowed.

## 10. Constant-rate model headroom gate

After S0 passes, require M0 to show that the frozen constant-rate model has enough physical headroom to beat the current production historical rotation:

```text
M0 pooled RMSE <= 0.75 * P0 pooled RMSE
M0 pooled P95 <= P0 pooled P95
M0 oldest-frame RMSE <= 0.75 * P0 oldest-frame RMSE
```

If any M0 gate fails, freeze:

```text
VISUAL_INERTIAL_CONSTANT_DECK_RATE_MODEL_LIMITED
```

This classification takes precedence over G2-vs-visual attribution because an inadequate model would confound both one-factor branches.

## 11. One-factor material-recovery gates

Only if M0 passes, define a one-factor removal as materially explanatory when both RMSE metrics recover by the same inherited `0.75×` material threshold relative to the failed VI0 baseline and pooled P95 does not regress:

```text
G0_material :=
  G0 pooled RMSE <= 0.75 * B0 pooled RMSE
  and G0 oldest RMSE <= 0.75 * B0 oldest RMSE
  and G0 pooled P95 <= B0 pooled P95

V0_material :=
  V0 pooled RMSE <= 0.75 * B0 pooled RMSE
  and V0 oldest RMSE <= 0.75 * B0 oldest RMSE
  and V0 pooled P95 <= B0 pooled P95
```

These are diagnosis gates only. Passing G0 or V0 does not mean the corresponding runtime source is production-qualified.

## 12. Frozen classification precedence

Apply exactly in this order:

```text
predecessor reproduction/provenance mismatch
-> VISUAL_INERTIAL_ORACLE_DECOMPOSITION_PROVENANCE_MISMATCH

S0 numerical sanity fail
-> VISUAL_INERTIAL_ORACLE_DECOMPOSITION_GEOMETRY_INCONSISTENT

M0 constant-rate model headroom fail
-> VISUAL_INERTIAL_CONSTANT_DECK_RATE_MODEL_LIMITED

G0_material = true,  V0_material = false
-> VISUAL_INERTIAL_G2_RELATIVE_MOTION_ERROR_DOMINANT

G0_material = false, V0_material = true
-> VISUAL_INERTIAL_RAW_BOARD_ORIENTATION_ERROR_DOMINANT

G0_material = true,  V0_material = true
-> VISUAL_INERTIAL_G2_AND_RAW_BOARD_ERRORS_BOTH_MATERIAL

G0_material = false, V0_material = false
-> VISUAL_INERTIAL_INPUT_INTERACTION_OR_DISTRIBUTED_ERROR_LIMITED
```

Also report continuous recovery ratios so a later plan can distinguish near-threshold cases without changing this frozen classification.

## 13. Stop rule

After the first valid classification, stop.

Do not in this stage:

- add a second-order/higher-order deck model;
- tune VI0 weights, losses, windows or timing;
- fit gyro bias/gain;
- smooth or filter `R_CD`;
- blend P0/G2/VI0;
- run CA endpoint scoring;
- access held-out data;
- change production code/configuration.

The classification may authorize only a new separately committed plan targeting the implicated layer.

## 14. Implementation landing

Add only offline evaluator code and regression tests:

```text
scripts/evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition.py
src/aruco_precision_landing_cpp/test/test_visual_inertial_relative_rotation_error_source_oracle_decomposition.py
```

Register the new Python test in the existing package CMake test list.

Reuse existing helpers from:

- `evaluate_visual_inertial_historical_camera_relative_rotation.py`;
- SensorCombined native-time G2 qualification utilities;
- existing physical Ground Truth camera/deck pose loaders;
- existing SO(3) exponential/logarithm and relative-rotation scoring helpers.

Do not duplicate raw-image decoding, Board geometry, timing-map or G2 integration code.

## 15. Required regression tests

At minimum cover:

1. exact predecessor B0 reproduction on synthetic deterministic inputs;
2. exact S0 identity for simultaneous camera/deck rotation;
3. G0 removes only inertial-factor perturbation;
4. V0 removes only visual-orientation perturbation;
5. M0 isolates a deliberately non-constant deck-rate model mismatch;
6. current-anchor identity for every branch;
7. non-attitude invariants for every branch;
8. nonfinite/improper rotation fail-closed behavior;
9. missing GT support fail-closed behavior;
10. predecessor-provenance classification precedence;
11. S0 geometry-sanity classification precedence;
12. M0 model-headroom classification precedence;
13. four G0/V0 material-recovery classification combinations;
14. anti-leakage: GT loader unavailable during runtime B0/G2/VI0 family generation;
15. anti-held-out: evaluator exposes no automatic held-out path;
16. anti-CA: evaluator never invokes downstream CA endpoint solver.

## 16. Validation before completion

Run:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_visual_inertial_relative_rotation_error_source_oracle_decomposition.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition.py \
  results/runtime_attitude_source_capture_20260902/combined_s1

colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

## 17. Safety boundary

This stage remains offline and safe-altitude only. The following remain forbidden:

```text
Ground Truth in production runtime estimator/controller
production attitude/source switch
Landing Window/state-machine modification
future horizontal twist production use
sequence-controller authority
relative descent
final descent
touchdown/contact
NAV_LAND
automatic Disarm
```
