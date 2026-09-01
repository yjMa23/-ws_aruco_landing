# Fixed-Lag Landing Window Relative-Speed Veto Offline Qualification

## 1. Frozen conclusion

```text
FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED
```

The frozen two-bin fixed-lag innovation reconstruction remains useful as a causal Relative-MPC state candidate, but it **does not qualify as a direct Reactive Landing Window relative-speed veto**.

This is an offline-only result. No production Landing Window, TargetStateEstimator, MPC, state machine, threshold, coefficient, descent setting, or SITL configuration was changed.

## 2. Frozen candidate

The qualification used the already-approved receipt-time fixed-lag reconstruction without refitting:

```text
history window = 0.40 s
recent bin     = [t-0.20, t]
old bin        = (t-0.40, t-0.20)
w_recent       = 1.0841008128249028
w_old          = -0.24123558180605872
event time     = estimator callback receipt_time_s
```

Candidate semantics were veto-only. Recorded non-RelativeSpeed rejection bits were preserved; the candidate could only add a RelativeSpeed rejection. Enter/exit thresholds remained `0.15 / 0.25 m/s`, and the required dwell remained `1.00 s`.

Ground Truth was used only for offline scoring.

## 3. Frozen inputs

Mandatory false-open reproduction:

```text
results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/
  rigid_body_motion_s1_baseline/bag
```

Clean retention evidence:

```text
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
```

Frozen formal dynamic evidence:

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

No new bag was generated and no seed was replaced.

## 4. Mandatory NEW rigid false-open result

The original production false-open occurred at approximately:

```text
receipt time = 1788229557.24343 s
```

During the preceding 1.00 s:

```text
candidate samples                    = 20
candidate availability               = 20/20 = 100%
baseline online relative-speed max  = 0.135251 m/s
fixed-lag candidate speed max        = 0.218709 m/s
physical GT relative-speed max       = 0.208734 m/s
candidate speed-veto cycles          = 7
```

Therefore the frozen candidate **does break the original speed-false-safe dwell**.

However the augmented replay later opened again at approximately:

```text
receipt time = 1788229560.99358 s
```

That new open was also physically false:

```text
truth history span                  = 1.00 s
GT horizontal-error max             = 0.209682 m > 0.15 m
GT relative-speed max               = 0.136202 m/s <= 0.15 m/s
failure                             = gt_horizontal_error_exceeded
```

Thus a speed-only veto merely moved the unsafe authorization from a relative-speed false-safe interval to a later horizontal-position false-safe interval. The mandatory frozen gate required **zero augmented false-open transitions**, so it failed.

## 5. Static / rollpitch retention diagnostics

Both clean smoke bags had `100%` candidate availability.

| Episode | Original opens | Augmented opens | Original false opens | Augmented false opens | True-open retention |
| --- | ---: | ---: | ---: | ---: | ---: |
| `static_s1_shadow` | 1 | 1 | 1 | 0 | N/A |
| `rollpitch_s1_shadow` | 1 | 1 | 0 | 0 | 100% |

The static/rollpitch retention gate passed under the frozen qualification semantics. This does not override the mandatory dynamic false-open failure.

The candidate-speed P95 absolute-error ratio versus baseline was about `1.233` for static and `1.214` for rollpitch; these are diagnostic because the formal P95 material-regression gate was pre-registered on held-out dynamic episodes.

## 6. Held-out dynamic false-veto result

The four frozen held-out episodes all had `100%` candidate availability, and candidate relative-speed P95 error improved versus the baseline estimator. Nevertheless, direct thresholding of the reconstructed speed produced excessive false vetoes on physically safe samples.

The frozen cohort was:

```text
all recorded non-RelativeSpeed online reject bits clear
GT horizontal error <= 0.15 m
GT relative speed <= 0.15 m/s
candidate valid
```

Results:

| Episode | False veto / evaluable | False-veto fraction | Candidate/Baseline P95 error ratio |
| --- | ---: | ---: | ---: |
| `combined_s2` | 38 / 83 | 45.78% | 0.804 |
| `combined_s3` | 40 / 69 | 57.97% | 0.782 |
| `rigid_body_motion_s2` | 33 / 71 | 46.48% | 0.773 |
| `rigid_body_motion_s3` | 23 / 58 | 39.66% | 0.762 |
| **aggregate** | **134 / 281** | **47.69%** | worst **0.804** |

Frozen gates were:

```text
aggregate true-safe false-veto <= 15%
per-episode true-safe false-veto <= 25%
held-out candidate availability >= 95%
worst candidate P95 absolute-error ratio vs baseline <= 1.10
```

Observed:

```text
availability gate                 = PASS
P95 material-regression gate      = PASS (worst ratio 0.8037)
aggregate false-veto gate         = FAIL (47.69% > 15%)
per-episode false-veto gate       = FAIL (4/4 > 25%)
mandatory zero-false-open gate    = FAIL
```

This distinction is important: lower average/P95 estimation error does **not** imply that the reconstructed speed is calibrated for a hard safety threshold. Threshold crossings near `0.15 m/s` remain poorly classified.

## 7. Interpretation

The previous baseline diagnosis showed that the first unsafe open was caused by a relative-velocity phase/direction error. The present result adds two new facts:

1. the same fixed-lag correction can recover enough speed magnitude to veto that particular interval;
2. directly thresholding it is not selective enough for Landing Window safety and creates a large true-safe false-veto rate.

The later augmented false-open also shows that Landing Window dynamic safety is now a **multi-channel estimator problem**, not only a relative-speed problem. Horizontal position can independently become false-safe after the speed dwell is blocked.

Therefore the already-supported fixed-lag candidate must remain confined to its current default-off MPC shadow role. It must not be promoted into the production Landing Window or a safety veto from this evidence.

## 8. Promotion-gate summary

```text
frozen coefficients unchanged                         PASS
receipt-time causal history                           PASS
candidate availability in NEW false-open dwell        PASS: 100%
original speed-false-safe dwell broken                PASS: 7 veto cycles
augmented false-open transition count = 0             FAIL: 1
static/rollpitch retention                            PASS
held-out availability >=95%                           PASS: 100% each
held-out aggregate false-veto <=15%                   FAIL: 47.69%
held-out per-episode false-veto <=25%                 FAIL: 4/4
held-out worst P95 error ratio <=1.10                 PASS: 0.8037
Ground Truth candidate/runtime leakage                0
future horizontal twist usage                         0
```

Final conclusion:

```text
FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED
```

## 9. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

/usr/bin/python3 scripts/evaluate_fixed_lag_landing_window_relative_speed_veto.py \
  --false-open-bag results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag \
  --retention-bag results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag \
  --retention-bag results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag \
  --formal-dynamic-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag \
  --formal-dynamic-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag \
  --formal-dynamic-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag \
  --formal-dynamic-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag \
  --formal-dynamic-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag \
  --formal-dynamic-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

A failed qualification intentionally returns a non-zero process exit code.
