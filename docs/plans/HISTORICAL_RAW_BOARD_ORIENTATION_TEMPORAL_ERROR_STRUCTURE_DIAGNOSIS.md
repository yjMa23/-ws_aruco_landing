# Historical Raw Board Orientation Temporal/Error-Structure Diagnosis Plan

## 1. Goal

The immediately preceding frozen diagnosis concluded:

```text
RAW_BOARD_ORIENTATION_HISTORICAL_SAMPLE_ERROR_DOMINANT
```

on the frozen failed VI0 architecture. The key branch scores were:

```text
B0 raw history + raw current          pooled/oldest RMSE = 0.00423212 / 0.00406114 rad
C0 raw history + ideal current        pooled/oldest RMSE = 0.00399000 / 0.00386477 rad, material FAIL
H0 ideal history + raw current        pooled/oldest RMSE = 0.00253706 / 0.00297723 rad, material PASS
A0 ideal history + ideal current      pooled/oldest RMSE = 0.00177374 / 0.00258874 rad, positive-control PASS
```

The remaining causal question is the temporal/error structure inside the historical raw Planar-Board orientation sequence itself:

1. approximately common-mode orientation bias over a trailing window;
2. slowly varying approximately linear drift over the trailing window;
3. framewise / higher-frequency differential error that neither zero-hyperparameter structure explains materially.

This stage is offline diagnosis only. It must not choose a production smoothing/filter/fusion architecture and must not tune any runtime parameter.

## 2. Frozen evidence boundary

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Do not access:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL run, Bag, seed, history window, timing offset, gyro gain/bias, smoothing horizon, filter gain, fusion weight, robust loss, clipping threshold or source threshold is allowed.

Reuse exactly:

```text
W = 0.15 s
SensorCombined PX4-native G2 relative camera propagation
single constant deck angular-rate ordinary-least-squares fit
production current camera-attitude endpoint anchor
raw current-frame Board orientation
```

## 3. Frozen predecessor and positive control

Before temporal classification, reproduce exactly:

```text
eligible windows                    = 981
B0 origins                          = 977
query mapping                       = 100%
B0 pooled RMSE                      = 0.004232124566851986 rad
B0 oldest-frame RMSE                = 0.004061139059675878 rad
H0 pooled RMSE                      = 0.0025370609131887415 rad
H0 oldest-frame RMSE                = 0.0029772256547242015 rad
```

Use `1e-10 rad` reproduction tolerance.

H0 must remain materially better than B0 under the inherited gate:

```text
H0 pooled RMSE <= 0.75 * B0 pooled RMSE
H0 oldest RMSE <= 0.75 * B0 oldest RMSE
H0 pooled P95 <= B0 pooled P95
```

If predecessor/H0 reproduction fails, freeze:

```text
HISTORICAL_RAW_BOARD_ORIENTATION_TEMPORAL_STRUCTURE_PROVENANCE_MISMATCH
```

and stop.

## 4. Orientation residual definition

For every frozen P0/G2-supported origin and every frame, recover:

```text
R_i_raw = raw Planar-Board R_CD(t_i)
R_i_gt  = physical ideal R_CD^GT(t_i)
```

Define the right-multiplicative small-angle orientation residual:

```text
E_i = R_i_gt^T * R_i_raw
r_i = Log(E_i) in R^3, rad
```

so locally:

```text
R_i_raw ~= R_i_gt * Exp(r_i)
```

Historical frames are all `i < k`; the current endpoint `i=k` remains raw and is never corrected in the diagnostic oracle branches.

All residual statistics must report radians and use the original physical sample times.

## 5. Direct temporal/error-structure diagnostics

For historical residual vectors `r_i`, report over all frozen origins:

### 5.1 Raw residual magnitude versus frame age

For each historical sample:

```text
age_i = t_k - t_i > 0
m_i = ||r_i||
```

Report:

- historical sample count;
- age median/P95/max;
- residual magnitude mean/RMSE/P50/P95/max;
- Pearson correlation of `age_i` with `m_i`;
- oldest-frame residual magnitude summary;
- most-recent-historical-frame residual magnitude summary.

No age-bin boundary may be tuned or selected from the data.

### 5.2 Within-window common-mode versus differential energy

For each origin with `n>=2` historical samples:

```text
b = mean_i(r_i)
d_i = r_i - b
```

Report pooled vector norms and energy:

```text
common energy per sample       = ||b||^2
differential energy per sample = mean_i ||d_i||^2
common energy fraction         = ||b||^2 / (||b||^2 + mean_i ||d_i||^2)
```

Also report distribution of `||b||` and `||d_i||`.

This is descriptive only and does not itself classify the runtime fix.

### 5.3 Adjacent historical residual increments

For temporally ordered historical residuals:

```text
Delta r_i = r_{i+1} - r_i
```

Report:

- adjacent-pair count;
- `||Delta r_i||` mean/RMSE/P50/P95/max;
- componentwise lag-1 Pearson correlation between consecutive `r_i` values when finite;
- vector cosine similarity between consecutive residuals when both norms are nonzero.

These statistics distinguish persistent/slowly varying structure from framewise differential noise without introducing a tuned filter.

## 6. Frozen zero-hyperparameter oracle branches

All oracle corrections use physical GT only after the runtime P0/G2/VI0 family has been fully generated. They are diagnostic upper bounds and must not enter production code.

### B0 — failed baseline

```text
historical Board orientation = raw
current Board orientation    = raw
```

### OCB — per-window common-bias oracle

Using only the historical residual vectors in the same window:

```text
b = mean_i(r_i), i < k
R_i_OCB = R_i_raw * Exp(-b), i < k
R_k_OCB = R_k_raw
```

There is no tunable hyperparameter, horizon, weight, loss or threshold.

### OLD — per-window linear-drift oracle

Fit each residual component by ordinary least squares over historical frame age using the exact same historical samples:

```text
r_i ~= beta_0 + beta_1 * age_i
```

with unweighted closed-form least squares and no robust loss or regularization. Correct each historical sample with its fitted residual:

```text
rhat_i = beta_0 + beta_1 * age_i
R_i_OLD = R_i_raw * Exp(-rhat_i), i < k
R_k_OLD = R_k_raw
```

There is no tunable hyperparameter. Require at least 2 distinct historical sample times; otherwise fail closed for that origin.

### H0 — ideal-history positive control

```text
historical Board orientation = physical ideal GT
current Board orientation    = raw
```

H0 must reproduce the previous frozen result exactly.

Every OCB/OLD/H0 candidate then reuses the same frozen G2 factors and the same single constant deck-rate fit before physical relative-camera-rotation scoring.

## 7. Invariants

Every candidate output window must preserve exactly:

```text
production current camera-attitude endpoint anchor
current raw Board orientation factor
camera positions
raw pixels
camera-relative PnP initialization
window/origin membership, except explicit fail-closed invalid oracle support
G2 relative camera factors
```

Oracle correction must be applied only to temporary historical visual-orientation factors passed into the frozen fitted-branch builder. Stored raw frames must not be mutated.

## 8. Metrics

For B0/OCB/OLD/H0 report:

- valid origin count / rejected count;
- pooled historical physical relative-camera-rotation mean/RMSE/P50/P95/max;
- oldest-frame mean/RMSE/P50/P95/max;
- current camera-anchor mismatch;
- camera-position/raw-pixel/PnP-init mutation counts;
- frozen constant deck-rate fit residual RMSE/P95/max for OCB/OLD/H0.

Report diagnostic ratios:

```text
OCB/B0 pooled and oldest RMSE
OLD/B0 pooled and oldest RMSE
H0/B0 pooled and oldest RMSE
```

No CA endpoint solver is run.

## 9. Material-recovery gates

Reuse the inherited diagnosis gate exactly:

```text
candidate_material :=
  candidate pooled RMSE <= 0.75 * B0 pooled RMSE
  and candidate oldest RMSE <= 0.75 * B0 oldest RMSE
  and candidate pooled P95 <= B0 pooled P95
```

Apply independently to OCB and OLD.

H0 must be material before any temporal classification.

## 10. Frozen classification

After predecessor/H0 positive-control PASS:

```text
OCB material = true
-> HISTORICAL_RAW_BOARD_ORIENTATION_COMMON_MODE_BIAS_MATERIAL
```

Common-bias classification takes precedence because it is the lower-complexity structure. OLD may still be reported diagnostically but cannot override it.

```text
OCB material = false, OLD material = true
-> HISTORICAL_RAW_BOARD_ORIENTATION_LINEAR_DRIFT_MATERIAL
```

```text
OCB material = false, OLD material = false, H0 material = true
-> HISTORICAL_RAW_BOARD_ORIENTATION_FRAMEWISE_DIFFERENTIAL_ERROR_DOMINANT
```

If H0 is not material or does not reproduce the frozen predecessor result:

```text
HISTORICAL_RAW_BOARD_ORIENTATION_TEMPORAL_STRUCTURE_PROVENANCE_MISMATCH
```

Continuous direct residual statistics remain diagnostic and cannot override this frozen classification.

## 11. Stop rule

After classification, stop.

Do not in this stage:

- choose moving average / low-pass / Savitzky-Golay / Kalman / complementary / spline smoothing;
- choose a smoothing horizon;
- tune visual/inertial weights;
- fit production bias/drift states;
- modify VI0 production/runtime code;
- run CA endpoint scoring;
- access held-out;
- change Landing Window/state machine;
- enable relative/final descent or contact.

The classification may authorize only a separately committed design plan targeting the identified temporal structure.

## 12. Implementation landing

Add only:

```text
scripts/diagnose_historical_raw_board_orientation_temporal_structure.py
src/aruco_precision_landing_cpp/test/test_historical_raw_board_orientation_temporal_structure.py
```

Register the new Python regression in CMake.

Reuse:

- `evaluate_visual_inertial_historical_camera_relative_rotation.py` for the frozen runtime P0/G2/VI0 family;
- `evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition.py` for GT rotation factors, frozen fitted-branch construction and branch scoring;
- `evaluate_raw_board_orientation_current_history_oracle_decomposition.py` for predecessor constants and H0 reproduction semantics;
- existing `so3_exp` / `so3_log` helpers.

No duplicated Bag reader, raw-image decoder, timing mapper, G2 integrator, GT interpolator or branch scorer is allowed.

## 13. Required regression tests

At minimum cover:

1. right-multiplicative residual is zero for identical orientation;
2. right-multiplicative residual recovers a known small rotation;
3. OCB removes exact constant historical residual and leaves current raw factor unchanged;
4. OLD removes exact linear-in-age historical residual and leaves current raw factor unchanged;
5. OCB does not exactly remove a nonconstant residual sequence;
6. OLD fails closed with fewer than 2 distinct historical sample times;
7. improper/nonfinite orientation fails closed;
8. current production camera-attitude endpoint remains exact;
9. camera position/raw pixels/PnP init remain unchanged;
10. common/differential energy decomposition sanity;
11. adjacent residual increment/correlation finite handling;
12. H0 predecessor positive-control boundary;
13. OCB material boundary;
14. OLD material boundary;
15. classification precedence;
16. runtime predecessor failure stops before GT load;
17. no held-out path;
18. no CA solver dependency.

## 14. Validation before completion

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_historical_raw_board_orientation_temporal_structure.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_historical_raw_board_orientation_temporal_structure.py \
  results/runtime_attitude_source_capture_20260902/combined_s1

colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

## 15. Safety boundary

This remains offline and safe-altitude only. Ground Truth is forbidden in production estimator/controller logic. Production smoothing/fusion, source switching, Landing Window changes, dynamic descent, touchdown/contact, `NAV_LAND` and automatic Disarm remain forbidden.
