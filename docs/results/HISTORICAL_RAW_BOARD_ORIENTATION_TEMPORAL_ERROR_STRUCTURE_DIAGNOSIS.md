# Historical Raw Board Orientation Temporal/Error-Structure Diagnosis Result

## 1. Frozen conclusion

The pre-registered offline diagnosis freezes:

```text
HISTORICAL_RAW_BOARD_ORIENTATION_FRAMEWISE_DIFFERENTIAL_ERROR_DOMINANT
```

The frozen B0 predecessor reproduced exactly and the H0 ideal-history positive control reproduced the previous stage exactly.

A per-window common-bias oracle produced essentially no material recovery. A zero-hyperparameter linear-in-age drift oracle improved the result modestly but also failed the inherited material gate. Only replacing the historical Board orientations themselves with physical ideal orientations retained the previously proven material recovery.

The dominant historical raw-Board orientation error is therefore not explained by a window-common bias or a first-order slow drift. The evidence is instead consistent with framewise / higher-frequency differential orientation error.

This remains offline diagnosis only. It does not authorize a runtime filter, smoothing horizon, visual/inertial fusion, source switch, Landing Window modification, dynamic descent or contact.

## 2. Plan checkpoint and frozen evidence

Plan-only checkpoint:

```text
1a4d275 plan historical board orientation temporal diagnosis
```

Formal input only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

No new SITL run, Bag, seed, history window, timing offset, gyro gain/bias, smoothing parameter, filter parameter, robust loss, clipping rule or source threshold was introduced.

The historical rigid held-out episode was not accessed and the CA endpoint solver was not run.

## 3. Frozen residual definition

For every raw/physical Board orientation pair:

```text
E_i = R_i_gt^T * R_i_raw
r_i = Log(E_i)
```

so locally:

```text
R_i_raw ~= R_i_gt * Exp(r_i)
```

Only historical frames `i<k` enter the temporal-structure statistics and oracle corrections. The current raw Board orientation remains unchanged in all diagnostic branches.

## 4. Targeted regression

The new regression passed:

```text
18/18 PASS
```

Coverage includes residual sign/geometry, exact common-bias and linear-drift synthetic recovery, nonconstant-sequence behavior, invalid/distinct-time fail-closed rules, current camera anchor and non-attitude invariants, common/differential energy, adjacent correlation handling, H0/material boundaries, classification precedence, anti-GT-before-runtime behavior, anti-held-out path and anti-CA dependency.

Fresh full-workspace validation also passed:

```text
colcon build                            PASS
colcon test-result                      539 tests, 0 errors, 0 failures, 0 skipped
git diff --check                       PASS
```

## 5. Predecessor and H0 reproduction

```text
eligible runtime windows               = 981
B0 / VI0 origins                       = 977
query mapping                          = 100%
B0 pooled RMSE                         = 0.00423212457 rad
B0 pooled P95                          = 0.00757332420 rad
B0 oldest-frame RMSE                   = 0.00406113906 rad

H0 pooled RMSE                         = 0.00253706091 rad
H0 pooled P95                          = 0.00452189506 rad
H0 oldest-frame RMSE                   = 0.00297722565 rad
H0/B0 pooled RMSE                      = 0.599477
H0/B0 oldest RMSE                      = 0.733101
H0 material recovery                   = PASS
```

The exact frozen reproduction tolerance was `1e-10 rad`; all predecessor and H0 positive-control gates passed.

## 6. Direct historical residual structure

The `977` windows contain `3907` historical residual samples:

```text
age median / P95 / max                 = 0.068 / 0.132 / 0.132 s
residual magnitude RMSE                = 0.00446975 rad
residual magnitude P95                 = 0.00728029 rad
age-vs-magnitude Pearson               = 0.001454
```

Oldest and most-recent historical samples have effectively the same error scale:

```text
oldest residual RMSE                   = 0.00448145 rad
oldest residual P95                    = 0.00730701 rad
most-recent historical RMSE            = 0.00446345 rad
most-recent historical P95             = 0.00725394 rad
```

There is therefore no evidence that the error simply accumulates with frame age over the frozen `0.15 s` history.

### 6.1 Common-mode versus differential energy

```text
common-mode norm RMSE                  = 0.00278226 rad
differential norm RMSE                 = 0.00350164 rad
common-energy-fraction mean            = 0.2693
common-energy-fraction median          = 0.2160
common-energy-fraction P95             = 0.6844
```

The typical window is not dominated by one shared orientation offset; differential energy is larger than common-mode energy in the median case.

### 6.2 Adjacent residual persistence

```text
adjacent pair count                    = 2930
adjacent increment RMSE                = 0.00559435 rad
adjacent increment P95                 = 0.01015845 rad
lag-1 Pearson x/y/z                    = 0.0486 / 0.3305 / -0.0439
adjacent cosine mean                   = 0.0572
adjacent cosine median                 = 0.1242
```

Persistence is weak overall. The `y` component has some positive lag-1 correlation, but the vector-level adjacent residual direction is not stably persistent enough to support a common/slow-drift interpretation.

## 7. Zero-hyperparameter oracle branches

### 7.1 OCB — common historical bias removed

For each window:

```text
b = mean_i(r_i)
R_i_OCB = R_i_raw * Exp(-b), i<k
```

Result:

```text
pooled RMSE                             = 0.00421321968 rad
pooled P95                              = 0.00751723939 rad
oldest-frame RMSE                       = 0.00403316300 rad
OCB/B0 pooled RMSE                      = 0.995533
OCB/B0 oldest RMSE                      = 0.993111
material recovery                       = FAIL
```

Removing the exact GT-derived common historical residual explains almost none of the failed VI0 relative-rotation error.

### 7.2 OLD — linear-in-age historical drift removed

Each residual component is fit by unweighted OLS:

```text
r_i ~= beta_0 + beta_1 * age_i
```

with no tuning parameter, robust loss or regularization.

Result:

```text
pooled RMSE                             = 0.00377723294 rad
pooled P95                              = 0.00671461487 rad
oldest-frame RMSE                       = 0.00374313624 rad
OLD/B0 pooled RMSE                      = 0.892515
OLD/B0 oldest RMSE                      = 0.921696
material recovery                       = FAIL
```

A first-order slow drift accounts for a measurable but insufficient part of the damage.

### 7.3 H0 — ideal history positive control

```text
pooled RMSE                             = 0.00253706091 rad
pooled P95                              = 0.00452189506 rad
oldest-frame RMSE                       = 0.00297722565 rad
H0/B0 pooled RMSE                       = 0.599477
H0/B0 oldest RMSE                       = 0.733101
material recovery                       = PASS
```

The gap between OLD and H0 shows substantial historical error remains after exact common and linear temporal components are removed.

## 8. Frozen constant-rate fit residuals

All branches retain the same G2 source and single constant deck-rate model:

```text
OCB fit residual RMSE / P95             = 0.00382414 / 0.00698474 rad
OLD fit residual RMSE / P95             = 0.00333728 / 0.00610090 rad
H0 fit residual RMSE / P95              = 0.00182239 / 0.00359890 rad
```

The ideal-history branch remains substantially cleaner than either structured correction, consistent with unresolved framewise differential visual-orientation error.

## 9. Frozen classification

```text
predecessor reproduction                PASS
H0 positive control                     PASS
OCB material recovery                   FAIL
OLD material recovery                   FAIL
```

Therefore:

```text
HISTORICAL_RAW_BOARD_ORIENTATION_FRAMEWISE_DIFFERENTIAL_ERROR_DOMINANT
```

## 10. Interpretation

Three independent observations agree:

1. residual magnitude has essentially zero correlation with frame age;
2. common-mode energy is not dominant in a typical history window and adjacent vector persistence is weak;
3. exact common-bias and linear-drift oracle removal do not cross the same material gate that ideal historical orientation does.

The next useful question is no longer whether to estimate a static bias or slow drift. It is whether the framewise orientation error is **observable online from already-available per-frame image/PnP quality evidence**. If a runtime-observable quality signal reliably identifies high-error frames, a minimal causal reject/downweight design may be justified. If not, this route requires a genuinely multi-frame image-space orientation estimator rather than threshold tuning.

That observability question must be pre-registered separately before any runtime quality gate, robust loss, smoothing or fusion implementation.

## 11. Prohibited actions

This result does not authorize:

```text
moving-average / low-pass / Savitzky-Golay / Kalman smoothing
smoothing-window search
PnP reprojection threshold tuning
quality-score threshold tuning
robust-loss tuning
visual/inertial weight sweep
production VI0 source switch
held-out access
CA endpoint scoring
Landing Window/state-machine modification
relative/final descent
contact/NAV_LAND/automatic Disarm
```

## 12. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_historical_raw_board_orientation_temporal_structure.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_historical_raw_board_orientation_temporal_structure.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Expected conclusion:

```text
HISTORICAL_RAW_BOARD_ORIENTATION_FRAMEWISE_DIFFERENTIAL_ERROR_DOMINANT
```
