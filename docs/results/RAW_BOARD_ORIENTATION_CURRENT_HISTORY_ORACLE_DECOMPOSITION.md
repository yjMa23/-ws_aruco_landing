# Raw Board Orientation Current-vs-History Oracle Decomposition Result

## 1. Frozen conclusion

The pre-registered offline current-vs-history decomposition freezes:

```text
RAW_BOARD_ORIENTATION_HISTORICAL_SAMPLE_ERROR_DOMINANT
```

The failed VI0 predecessor reproduced exactly, and the A0 all-ideal-Board-orientation positive control reproduced the preceding V0 result to the frozen `1e-10 rad` tolerance.

Correcting only the current-frame Board orientation did not materially recover the failed VI0 history. Correcting only historical Board-orientation samples did satisfy the inherited `0.75×B0` material-recovery gate on pooled and oldest-frame RMSE while also improving pooled P95.

Therefore the dominant raw-visual orientation damage is in the trailing historical Board-orientation samples, not in the current-frame orientation anchor.

This remains offline diagnosis only. It does not authorize smoothing/filter/fusion selection, production source switching, Landing Window changes, dynamic descent or contact.

## 2. Plan checkpoint and evidence boundary

Plan-only checkpoint:

```text
c4cf014 plan raw board orientation current history oracle decomposition
```

Formal input only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

No new SITL run, Bag, seed, history window, timing offset, gyro gain/bias, smoothing kernel, filter gain, fusion weight, robust loss or source threshold was introduced.

The historical rigid held-out episode was not accessed.

## 3. Frozen branch definitions

```text
B0 = raw historical Board orientation + raw current Board orientation
C0 = raw historical Board orientation + ideal current Board orientation
H0 = ideal historical Board orientation + raw current Board orientation
A0 = ideal historical Board orientation + ideal current Board orientation
```

All four branches use the same frozen SensorCombined G2 relative camera propagation, `W=0.15 s`, single constant deck angular-rate OLS fit and production current camera-attitude endpoint anchor.

GT is loaded only after the runtime P0/G2/VI0 family is complete. It is used only for the explicitly named visual-orientation oracle factors and physical scoring.

## 4. Targeted regression

The new evaluator regression passed:

```text
15/15 PASS
```

Coverage includes:

- C0 changes only the current visual factor;
- H0 changes only historical visual factors;
- A0 changes both and matches the all-ideal branch on synthetic data;
- current production camera-attitude anchor preservation;
- camera-position/raw-pixel/PnP-init invariants;
- improper visual rotation and length mismatch fail closed;
- A0 exact positive-control boundary;
- C0/H0 material gate boundaries;
- classification precedence and all four material combinations;
- missing GT support fail closed;
- runtime predecessor failure before GT load;
- no held-out path;
- no CA solver dependency.

Fresh full-workspace validation also passed:

```text
colcon build                            PASS
colcon test-result                      538 tests, 0 errors, 0 failures, 0 skipped
git diff --check                       PASS
```

## 5. Predecessor reproduction

The frozen design predecessor reproduced exactly:

```text
eligible runtime windows               = 981
B0 / VI0 origins                       = 977
B0 / VI0 coverage                      = 99.5923%
query mapping                          = 100%
B0 pooled RMSE                         = 0.00423212457 rad
B0 pooled P95                          = 0.00757332420 rad
B0 oldest-frame RMSE                   = 0.00406113906 rad
```

All predecessor reproduction gates passed.

## 6. Oracle construction support and invariants

All `977` frozen origins constructed successfully:

```text
GT-support rejected origins            = 0
construction rejected origins          = 0
current camera-attitude anchor mismatch= 0 rad
camera-position mutations              = 0
raw-pixel mutations                    = 0
camera-relative PnP-init mutations     = 0
```

No downstream CA endpoint solver was run.

## 7. Branch scores

### 7.1 B0 — failed VI0 baseline

```text
pooled RMSE                             = 0.00423212457 rad
pooled P95                              = 0.00757332420 rad
oldest-frame RMSE                       = 0.00406113906 rad
```

### 7.2 C0 — ideal current frame only

```text
pooled RMSE                             = 0.00398999575 rad
pooled P95                              = 0.00697263653 rad
oldest-frame RMSE                       = 0.00386477046 rad
C0 / B0 pooled RMSE                     = 0.942788
C0 / B0 oldest RMSE                     = 0.951647
material recovery                       = FAIL
```

Correcting only the endpoint/current Board orientation produces only a modest change and does not cross the inherited `0.75×B0` material gate.

### 7.3 H0 — ideal historical samples only

```text
pooled RMSE                             = 0.00253706091 rad
pooled P95                              = 0.00452189506 rad
oldest-frame RMSE                       = 0.00297722565 rad
H0 / B0 pooled RMSE                     = 0.599477
H0 / B0 oldest RMSE                     = 0.733101
material recovery                       = PASS
```

Correcting only the trailing historical Board-orientation samples materially recovers the failed VI0 history while leaving the current raw Board orientation unchanged.

### 7.4 A0 — all Board orientations ideal

```text
pooled RMSE                             = 0.00177373672 rad
pooled P95                              = 0.00348390655 rad
oldest-frame RMSE                       = 0.00258873682 rad
A0 / B0 pooled RMSE                     = 0.419113
A0 / B0 oldest RMSE                     = 0.637441
positive-control reproduction           = PASS
```

A0 exactly reproduces the previous V0 all-ideal-visual branch:

```text
abs(A0 pooled RMSE - frozen V0)         = 0 rad
abs(A0 oldest RMSE - frozen V0)         = 0 rad
```

The positive-control provenance gate therefore passed.

## 8. Fit residual diagnostics

The same constant deck-rate model was used in every branch:

```text
C0 fit residual RMSE                    = 0.00357773185 rad
C0 fit residual P95                     = 0.00642708918 rad
H0 fit residual RMSE                    = 0.00182238561 rad
H0 fit residual P95                     = 0.00359890130 rad
A0 fit residual RMSE                    = 0.000213037364 rad
A0 fit residual P95                     = 0.000376733055 rad
```

The large residual reduction from C0 to H0/A0 is consistent with the classification that noisy historical Board-orientation samples are the material input corrupting the fitted historical relative-rotation reconstruction.

## 9. Frozen gate result

```text
predecessor reproduction                PASS
A0 positive control                     PASS
C0 material recovery                    FAIL
H0 material recovery                    PASS
```

By the pre-registered precedence:

```text
RAW_BOARD_ORIENTATION_HISTORICAL_SAMPLE_ERROR_DOMINANT
```

## 10. Interpretation

The previous stage established that raw Board orientation, rather than G2 camera motion or the constant-rate deck model, dominated VI0 error. This stage resolves the remaining ambiguity inside that visual channel.

The current-frame raw Board orientation is not the dominant mechanism. Replacing only that factor leaves pooled and oldest-frame RMSE at about `94%` and `95%` of B0.

In contrast, replacing only historical Board orientations cuts pooled RMSE by about `40%` and oldest-frame RMSE by about `27%`, and pooled P95 falls from `0.00757` to `0.00452 rad`. This is sufficient under the frozen material gate without changing the current visual endpoint.

The next causal question is now narrower: what temporal/error structure in the historical raw Board-orientation sequence creates this damage, and what minimal causal runtime operation could suppress it without introducing lag or hidden GT dependence. That question must be pre-registered before any smoothing/filter/fusion implementation is selected.

## 11. Prohibited rescue actions

This result does not authorize:

```text
arbitrary Board-orientation smoothing/filter selection
history-window search
visual/inertial fusion-weight sweep
robust-loss tuning
gyro gain/bias/timing search
held-out access
CA endpoint scoring
production VI0/runtime source switch
Landing Window/state-machine modification
relative/final descent
contact/NAV_LAND/automatic Disarm
```

A separate committed plan is required before any historical-orientation temporal-structure diagnosis or runtime denoising design.

## 12. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_raw_board_orientation_current_history_oracle_decomposition.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_raw_board_orientation_current_history_oracle_decomposition.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Expected conclusion:

```text
RAW_BOARD_ORIENTATION_HISTORICAL_SAMPLE_ERROR_DOMINANT
```
