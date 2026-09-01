# Fixed-Lag Landing Window Relative-Speed Veto Offline Qualification Plan

## 1. Purpose and boundary

This stage is an **offline-only qualification** of one safety-veto idea motivated by the frozen baseline false-open diagnosis:

```text
ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE
```

The production Reactive Landing Window currently evaluates the horizontal relative-speed norm from the production TargetStateEstimator velocity and PX4 UAV velocity. In the 2026-09-01 `rigid_body_motion_s1_baseline` false-open dwell, the online relative-speed norm remained below the frozen `0.15 m/s` enter threshold while physical Ground Truth exceeded it, and the dominant vector error came from the estimated deck velocity.

The only candidate examined in this stage is the already-frozen causal two-bin fixed-lag innovation reconstruction:

```text
history window = 0.40 s
recent bin     = [t-0.20, t]
old bin        = (t-0.40, t-0.20)
w_recent       = 1.0841008128249028
w_old          = -0.24123558180605872
event time     = estimator callback receipt_time_s
```

This stage does **not** modify production Landing Window code, thresholds, TargetStateEstimator, Relative MPC, state machine, descent logic, YAML, launch parameters, or SITL configuration. It does not generate new bags. Ground Truth is offline scoring evidence only.

A successful qualification authorizes only a later separately planned **default-off shadow veto implementation**. It does not authorize command authority, descent, contact, `NAV_LAND`, automatic Disarm, coefficient refit, or threshold tuning.

## 2. Frozen inputs

### 2.1 Required false-open reproduction bag

```text
results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/
  rigid_body_motion_s1_baseline/bag
```

This clean-commit baseline contains the frozen false-open transition. It is mandatory and may not be replaced by another seed/run.

### 2.2 Clean static/rollpitch retention bags

```text
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
```

These already passed runtime fixed-lag strict replay and contain the required estimator provenance.

### 2.3 Frozen formal dynamic bags

Use the same six bags and the same design/held-out split as the previously frozen fixed-lag reconstruction evidence:

```text
design identification provenance only:
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag

held-out qualification:
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

No coefficient fitting is performed in this stage. The design bags are retained only for provenance/diagnostic completeness; promotion metrics must be reported separately for the four held-out episodes.

## 3. Frozen veto semantics

The candidate is **veto-only**. It can never turn an online rejection into an authorization.

For each WAIT_LANDING_WINDOW sample:

1. Reconstruct the causal fixed-lag candidate relative-velocity vector using only estimator replay provenance available by that receipt time and the frozen coefficients.
2. Compute:

```text
candidate_speed = norm(candidate_relative_velocity_xy)
```

3. Replay the Reactive Landing Window using the recorded online reject mask for all reasons except `RelativeSpeed`.
4. Recompute only the RelativeSpeed bit using the candidate speed and the existing frozen hysteresis:

```text
closed / dwell-building state: reject if candidate_speed > 0.15 m/s
open state:                   reject if candidate_speed > 0.25 m/s
```

5. Preserve the original required dwell:

```text
required_duration = 1.00 s
```

6. If the fixed-lag candidate is unavailable, the offline candidate must **not create authorization**. For this qualification it is treated as an additional veto for the augmented replay. Candidate availability is reported separately so fail-closed behavior cannot hide poor coverage.

This replay does not alter `HorizontalError`, visual validity/age, estimate validity, prediction validity, deck tilt, relative height, or invalid-time bits.

## 4. Offline truth scoring

Physical Ground Truth remains excluded from the candidate and is used only to classify whether an online/augmented open transition is physically valid.

For every false->true open transition, the preceding frozen 1.00 s truth dwell must satisfy:

```text
max horizontal deck-relative error <= 0.15 m
max horizontal deck-relative speed <= 0.15 m/s
history span >= 0.95 s
```

Use the existing `dynamic_physical_truth.py` semantics: Gazebo physical deck/UAV truth, receipt-time alignment for landing events, UAV velocity from simulation/header-time finite difference.

## 5. Required evaluator

Implement one offline evaluator, preferably:

```text
scripts/evaluate_fixed_lag_landing_window_relative_speed_veto.py
```

It must reuse the existing fixed-lag reconstruction implementation/parsers rather than duplicate coefficient fitting logic.

Required outputs per episode:

```text
sample_count
candidate_valid_count
candidate_availability_fraction
original_open_transition_count
augmented_open_transition_count
original_false_open_transition_count
augmented_false_open_transition_count
false_open_transitions_prevented
true_open_transitions_retained
true_open_transition_retention_fraction
original_longest_zero_reject_dwell_s
augmented_longest_zero_reject_dwell_s
candidate_speed_rmse_vs_gt_mps
candidate_speed_p95_abs_error_vs_gt_mps
baseline_speed_rmse_vs_gt_mps
baseline_speed_p95_abs_error_vs_gt_mps
candidate_true_safe_false_veto_count
candidate_true_safe_evaluable_count
candidate_true_safe_false_veto_fraction
Ground Truth runtime usage = none
future horizontal twist usage = none
```

Also report the first NEW rigid false-open dwell in detail:

```text
candidate availability over preceding 1.00 s
baseline online speed max
candidate speed max
GT speed max
candidate RelativeSpeed veto sample count
whether the original false-open transition is eliminated
```

## 6. Promotion gates

All gates are frozen before running the evaluator.

### 6.1 Causality/provenance gate

```text
frozen coefficients used exactly                         = PASS
receipt-time causal history only                         = PASS
Ground Truth in candidate/runtime feature                = 0
future horizontal twist usage                            = 0
candidate finite whenever valid                          = PASS
```

### 6.2 Mandatory NEW rigid false-open gate

The frozen false-open transition must be eliminated without modifying any non-speed reject bit:

```text
NEW rigid first false-open eliminated                    = YES
augmented false-open transition count                    = 0
candidate availability over the preceding 1.00 s dwell   = 100%
```

If this gate fails, freeze the result as NOT SUPPORTED and stop. Do not tune coefficients or thresholds.

### 6.3 Static/rollpitch safety-retention gate

For `static_s1_shadow` and `rollpitch_s1_shadow`:

```text
augmented false-open transitions <= original false-open transitions
no originally Ground-Truth-valid open transition may become false-open
candidate availability in WAIT_LANDING_WINDOW >= 95%
```

If an originally Ground-Truth-valid online open exists, at least `90%` of such true-open transitions must be retained by the augmented replay. If no true-open transition exists in an episode, report `NOT_APPLICABLE` rather than manufacturing a retention score.

### 6.4 Held-out dynamic false-veto/material-regression gate

On the four frozen held-out dynamic episodes only, evaluate samples where:

```text
all recorded non-RelativeSpeed online reject bits are clear
physical GT horizontal error <= 0.15 m
physical GT relative speed <= 0.15 m/s
candidate is valid
```

These are physically speed-safe samples for which the new veto could create a false rejection. Require:

```text
aggregate candidate true-safe false-veto fraction <= 15%
no held-out episode candidate true-safe false-veto fraction > 25%
held-out candidate availability >= 95% per episode
```

The `15%` aggregate bound inherits the already frozen maximum-worsening fraction used for fixed-lag qualification; it is not selected after observing these results.

### 6.5 Estimation-quality guard

Across the four held-out dynamic episodes:

```text
worst candidate relative-speed P95 absolute-error ratio vs baseline <= 1.10
```

This is a material-regression guard only. Improvement in RMSE/P95 cannot override any false-open or false-veto gate.

## 7. Decision outcomes

### Supported

Only if every applicable gate passes, freeze:

```text
FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_SUPPORTED_FOR_DEFAULT_OFF_SHADOW_DESIGN
```

Then the next stage may only save and commit a default-off shadow-veto theory/build plan before implementation.

### Not supported

If any mandatory gate fails, freeze:

```text
FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED
```

Do not refit coefficients, change the `0.15/0.25 m/s` thresholds, shorten the 1.00 s dwell, replace seeds, or rerun until a favorable trajectory appears. Return to causal diagnosis using the frozen evidence.

## 8. Verification and stage close

Before the qualification-stage commit:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

Create/update in the same stage close:

```text
docs/results/FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_QUALIFICATION.md
docs/results/DATA_PROVENANCE.md
docs/reference/SYSTEM_OVERVIEW.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/README.md
README.md
src/aruco_precision_landing_cpp/README.md
docs/guides/OPERATIONS.md
```

No new SITL is authorized in this stage.
