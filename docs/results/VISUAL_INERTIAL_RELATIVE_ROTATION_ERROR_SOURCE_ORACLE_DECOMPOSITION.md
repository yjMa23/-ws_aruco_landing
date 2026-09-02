# Visual-Inertial Relative-Rotation Error-Source Oracle Decomposition Result

## 1. Frozen conclusion

The pre-registered offline oracle decomposition freezes:

```text
VISUAL_INERTIAL_RAW_BOARD_ORIENTATION_ERROR_DOMINANT
```

The failed VI0 predecessor reproduced exactly. Exact-trajectory geometry sanity passed, the frozen single constant deck-rate model showed large physical headroom, replacing only G2 relative camera motion did not materially recover VI0, while replacing only raw Planar-Board orientation did.

Therefore the dominant information layer behind the VI0 degradation is the raw per-frame Board orientation factor, not the SensorCombined G2 factor and not the constant deck-rate model.

This result is diagnosis only. It does not authorize a production source switch, source blend, Landing Window modification, dynamic descent or contact.

## 2. Plan checkpoint and frozen evidence

Plan-only checkpoint:

```text
f49de2a plan visual inertial rotation oracle decomposition
```

Formal input only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

No new SITL run, Bag, seed, window, robust loss, timing offset, gyro gain/bias or source threshold was introduced.

The historical rigid raw-image held-out episode was not accessed.

## 3. Frozen branch definitions

```text
B0 = frozen failed VI0
G0 = GT camera relative motion + raw Board orientation + unchanged constant deck-rate fit
V0 = G2 relative motion + ideal GT Board orientation + unchanged constant deck-rate fit
M0 = GT camera relative motion + ideal GT Board orientation + unchanged constant deck-rate fit
S0 = ideal GT Board orientation + exact GT deck relative trajectory
```

All runtime P0/G2/VI0 histories were completed before physical Ground Truth was loaded.

Every oracle branch preserved the production current camera-attitude endpoint anchor, camera positions, raw pixels and camera-relative PnP initialization in the output candidate windows.

## 4. Targeted regression

The new evaluator regression passed:

```text
16/16 PASS
```

Coverage includes:

- exact constant-rate fit;
- exact fitted-branch recovery;
- exact S0 geometry identity;
- inertial-factor perturbation removal;
- visual-orientation perturbation removal;
- non-constant deck-rate residual detection;
- current-anchor and non-attitude invariants;
- improper-rotation fail closed;
- S0 / M0 / material-recovery gate boundaries;
- classification precedence;
- missing GT support fail closed;
- anti-GT-before-runtime behavior;
- anti-held-out path;
- anti-CA dependency.

## 5. Predecessor reproduction

The design predecessor reproduced exactly:

```text
eligible runtime windows               = 981
VI0 origins                            = 977
VI0 coverage                           = 99.5923%
query mapping                          = 100%
P0 pooled RMSE                         = 0.00208062634 rad
B0/VI0 pooled RMSE                     = 0.00423212457 rad
P0 oldest-frame RMSE                   = 0.00301092284 rad
B0/VI0 oldest-frame RMSE               = 0.00406113906 rad
```

The frozen reproduction tolerance was `1e-10 rad`; all predecessor gates passed.

## 6. Oracle construction support

All `977` frozen origins had physical GT support and all oracle branches constructed successfully:

```text
GT-support rejected origins            = 0
construction rejected origins          = 0
current-anchor mismatch max            = 0 rad
camera-position mutations              = 0
raw-pixel mutations                    = 0
camera-relative PnP-init mutations     = 0
```

No branch ran the downstream CA endpoint solver.

## 7. Branch scores

### 7.1 B0 — failed VI0 baseline

```text
pooled RMSE                             = 0.00423212457 rad
pooled P95                              = 0.00757332420 rad
oldest-frame RMSE                       = 0.00406113906 rad
```

### 7.2 G0 — perfect camera relative motion, real Board orientation

```text
pooled RMSE                             = 0.00384310081 rad
pooled P95                              = 0.00697011602 rad
oldest-frame RMSE                       = 0.00311680612 rad
G0/B0 pooled RMSE                       = 0.908078
G0/B0 oldest RMSE                       = 0.767471
material recovery                       = FAIL
```

Replacing only G2 improves the result, but not by the pre-registered `0.75×B0` material gate.

### 7.3 V0 — real G2, ideal Board orientation

```text
pooled RMSE                             = 0.00177373672 rad
pooled P95                              = 0.00348390655 rad
oldest-frame RMSE                       = 0.00258873682 rad
V0/B0 pooled RMSE                       = 0.419113
V0/B0 oldest RMSE                       = 0.637441
material recovery                       = PASS
```

Replacing only raw Board orientation recovers most of the VI0 error and returns the relative-rotation score to approximately the already-known G2 level.

### 7.4 M0 — constant deck-rate model headroom

```text
pooled RMSE                             = 0.0000684491 rad
pooled P95                              = 0.0001056973 rad
oldest-frame RMSE                       = 0.0000802287 rad
M0/P0 pooled RMSE                       = 0.0328983
M0/P0 oldest RMSE                       = 0.0266459
model-headroom gate                     = PASS
```

Thus the frozen single constant deck angular-rate model is not the dominant limitation over the `0.15 s` design window when its input factors are physically correct.

### 7.5 S0 — exact-trajectory numerical sanity

```text
pooled RMSE                             = 0 rad
pooled P95                              = 0 rad
oldest-frame RMSE                       = 0 rad
geometry sanity                         = PASS
```

The coordinate/reconstruction identity is therefore numerically consistent on the frozen cohort.

## 8. Frozen gate result

```text
predecessor reproduction                PASS
S0 geometry sanity                      PASS
M0 constant-rate model headroom         PASS
G0 material recovery                    FAIL
V0 material recovery                    PASS
```

By the pre-registered classification precedence:

```text
VISUAL_INERTIAL_RAW_BOARD_ORIENTATION_ERROR_DOMINANT
```

## 9. Interpretation

The prior VI0 negative result cannot be explained by a broken coordinate identity or by the constant-rate deck model. The exact-input model branch is more than one order of magnitude better than P0, and the exact-trajectory sanity branch is numerically exact.

The G2 inertial factor still contributes measurable residual error: G0 improves B0 from `0.004232` to `0.003843 rad` pooled RMSE. However that removal is not materially sufficient by the frozen `0.75×` rule.

The decisive change is V0. Replacing only the raw per-frame Planar-Board orientation reduces pooled RMSE by about `58%` and oldest-frame RMSE by about `36%`, while leaving the real G2 factor and the same constant-rate model in place.

The next causal question is therefore narrower: determine whether the raw Board-orientation damage is dominated by the **current-frame orientation anchor**, the **historical orientation samples**, or both. That distinction must be frozen before choosing a runtime smoothing/fusion architecture, because the safe minimal fix differs substantially between an endpoint-anchor problem and a historical-noise problem.

## 10. Prohibited rescue actions

This result does not authorize:

```text
Board-orientation smoothing/filter selection
visual/inertial weighting sweep
new VI0 fusion weights
window search
timing-offset search
gyro gain/bias fit
source-threshold relaxation
held-out access
CA endpoint scoring
production source switch
Landing Window/state-machine modification
relative/final descent
contact/NAV_LAND/automatic Disarm
```

A current-vs-historical Board-orientation oracle decomposition requires a new committed plan before implementation.

## 11. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_visual_inertial_relative_rotation_error_source_oracle_decomposition.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Expected conclusion:

```text
VISUAL_INERTIAL_RAW_BOARD_ORIENTATION_ERROR_DOMINANT
```
