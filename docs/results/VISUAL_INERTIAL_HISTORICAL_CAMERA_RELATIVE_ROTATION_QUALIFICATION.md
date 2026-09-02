# Visual-Inertial Historical Camera Relative-Rotation Design Qualification Result

## 1. Frozen conclusion

The pre-registered design-only qualification freezes:

```text
VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_SOURCE_NOT_SUPPORTED
```

The `VI0` architecture passed every runtime construction, timing, coverage and invariance gate, but its physical historical relative-camera-rotation error was materially worse than both the production P0 history and the already-rejected SensorCombined native-time G2 history.

The frozen source gate therefore failed before downstream endpoint-velocity evaluation:

```text
CA solver accessed = false
held-out accessed  = false
```

No window, solver weight, robust loss, gyro gain/bias, timing offset or source threshold was changed after observing the design result.

## 2. Plan checkpoint and evidence boundary

Plan/reference/build checkpoint:

```text
74fb514 plan visual inertial historical camera rotation
```

Formal design input only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

The historical rigid raw-image episode was not used for promotion because it does not contain the same SensorCombined recording contract:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL run or new Bag was generated.

## 3. Frozen VI0 construction

For each G2-supported `W=0.15 s` runtime origin, VI0 used:

```text
raw Planar-Board PnP orientation R_CD(t_i)
+ SensorCombined PX4-native relative camera propagation G_i
```

to construct the observed deck relative rotation:

```text
D_i^obs = R_CD(t_i)^T G_i R_CD(t_k)
```

A single constant deck angular-rate nuisance state was then fit by ordinary least squares:

```text
omega_D* = argmin sum_i ||Log(Exp(omega_D dt_i)^T D_i^obs)||^2
```

and the historical camera relative rotation was reconstructed as:

```text
V_i = R_CD(t_i) Exp(omega_D* dt_i) R_CD(t_k)^T
```

The current production camera attitude remained the exact endpoint anchor. Camera positions, raw pixels and camera-relative PnP initialization were preserved.

Ground Truth was loaded only after the complete P0/G2/VI0 runtime family and all rejection reasons were frozen.

## 4. Targeted synthetic regression

The new offline evaluator regression passed:

```text
16/16 PASS
```

The tests cover:

- SO(3) Log/Exp round trip;
- noncommuting multiplication order;
- visual `R_CD` cancellation of absolute camera attitude;
- exact static-deck recovery;
- exact constant deck-rate recovery with simultaneous camera rotation;
- current-anchor identity;
- non-attitude input preservation;
- improper rotation rejection;
- insufficient-history rejection;
- optimizer failure fail-closed behavior;
- source-gate boundaries;
- exact query-mapping gate;
- classification precedence;
- runtime anti-GT leakage;
- source-fail CA early-stop;
- no held-out CLI path.

The SO(3) logarithm uses a direct analytic implementation rather than `cv2.Rodrigues` so deterministic synthetic recovery is not limited by OpenCV rotation-vector roundoff. This numerical implementation choice was fixed before formal design scoring and does not alter any physical gate or estimator parameter.

## 5. Runtime-only precheck

Before the unique formal physical design score, runtime construction was exercised without Ground Truth or CA scoring.

Frozen counts:

```text
eligible P0 runtime windows             = 981
base G2 origins                         = 977
base G2 coverage                        = 977/981 = 99.5923%
image-query -> PX4-native mapping       = 100%
VI0 origins                             = 977
VI0 coverage                            = 977/981 = 99.5923%
```

VI0 construction rejections:

```text
runtime support                         = 0
optimizer failure                       = 0
nonfinite                               = 0
anchor mismatch                         = 0
P0/G2 pairing mismatch                  = 0
other                                   = 0
```

Cross-modal deck-fit residual:

```text
count                                   = 3907
mean                                    = 0.00330999 rad
RMSE                                    = 0.00384398 rad
P50                                     = 0.00294392 rad
P95                                     = 0.00700372 rad
max                                     = 0.01462809 rad
```

Fitted deck angular-rate norm:

```text
count                                   = 977
mean                                    = 0.0726980 rad/s
RMSE                                    = 0.0804107 rad/s
P50                                     = 0.0701835 rad/s
P95                                     = 0.1321412 rad/s
max                                     = 0.2007459 rad/s
```

Both predecessor provenance and VI0 runtime support gates passed before physical scoring.

## 6. Formal physical historical relative-attitude score

### 6.1 Pooled historical frames

| Source | Count | Mean rad | RMSE rad | P50 rad | P95 rad | Max rad |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| P0 production history | 3907 | 0.00172736 | 0.00208063 | 0.00150428 | 0.00383432 | 0.00762134 |
| G2 native SensorCombined | 3907 | 0.00145165 | 0.00178387 | 0.00124090 | 0.00348693 | 0.00560110 |
| VI0 visual-inertial | 3907 | 0.00370594 | 0.00423212 | 0.00338812 | 0.00757332 | 0.01501686 |

VI0/P0 pooled RMSE ratio:

```text
2.0340627645
```

Frozen requirement:

```text
<= 0.75
```

Result: `FAIL`.

### 6.2 Oldest frame in each window

| Source | Count | Mean rad | RMSE rad | P50 rad | P95 rad | Max rad |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| P0 production history | 977 | 0.00273008 | 0.00301092 | 0.00277277 | 0.00458807 | 0.00762134 |
| G2 native SensorCombined | 977 | 0.00228772 | 0.00257522 | 0.00229728 | 0.00415320 | 0.00560110 |
| VI0 visual-inertial | 977 | 0.00358752 | 0.00406114 | 0.00331647 | 0.00711935 | 0.01010938 |

VI0/P0 oldest-frame RMSE ratio:

```text
1.3488021046
```

Frozen requirement:

```text
<= 0.75
```

Result: `FAIL`.

## 7. Invariance and leakage gates

All non-source-quality gates passed:

```text
runtime coverage                        PASS
query mapping coverage                  PASS
physical GT common support              PASS
current-anchor mismatch max             0 rad, PASS
camera-position mutation                0, PASS
raw-pixel mutation                      0, PASS
camera-relative PnP-init mutation       0, PASS
```

Ground Truth was not an input to runtime candidate generation. It was used only for offline physical scoring after the runtime family was complete.

## 8. Frozen source-gate outcome

```text
runtime_coverage                        PASS
query_mapping_coverage                  PASS
gt_common_support                       PASS
current_anchor                          PASS
nonattitude_invariants                  PASS
pooled_rmse_ratio                       FAIL
pooled_p95                              FAIL
oldest_rmse_ratio                       FAIL
```

Therefore:

```text
VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_SOURCE_NOT_SUPPORTED
```

and, per the pre-registered stop rule:

```text
CA solver                               NOT RUN
endpoint-velocity score                 NOT RUN
held-out                                NOT ACCESSED
production source switch                NOT PERFORMED
```

## 9. Interpretation

The failure is structural rather than a runtime-support or numerical-solver problem. VI0 had complete usable G2 support for the same `977` origins, no construction failures, exact current-anchor preservation and a deterministic synthetic solver that recovers the intended constant-rate geometry. Nevertheless the cross-modal reconstruction more than doubled pooled relative-rotation RMSE relative to P0.

This rules out promoting the exact architecture:

```text
runtime Board orientation
+ G2 relative camera motion
+ single constant deck angular-rate fit
-> historical camera relative rotation
```

on the present design evidence.

The negative result does **not** identify which information term is dominant. Three structural possibilities remain confounded:

1. the residual G2 inertial relative-camera-motion error;
2. raw per-frame Planar-Board orientation error/noise;
3. incompatibility of a single constant deck angular-rate trajectory with the cross-modal observations over the frozen window.

The next highest-value work is therefore an offline, separately pre-registered oracle decomposition that changes one information layer at a time. It must diagnose the failed architecture before any new estimator is proposed; tuning VI0 weights/window/timing on this same design episode is prohibited.

## 10. Prohibited rescue actions

The following are not authorized from this result:

```text
denser/longer W search
robust-loss selection
visual/inertial weighting sweep
gyro gain or bias fitting
timing-offset search
source-threshold relaxation
reuse of VehicleAngularVelocity as a rescue topic
held-out access
production source switch
Landing Window/state-machine modification
relative/final descent
contact/NAV_LAND/automatic Disarm
```

## 11. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_visual_inertial_historical_camera_relative_rotation.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_visual_inertial_historical_camera_relative_rotation.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Expected conclusion:

```text
VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_SOURCE_NOT_SUPPORTED
```
