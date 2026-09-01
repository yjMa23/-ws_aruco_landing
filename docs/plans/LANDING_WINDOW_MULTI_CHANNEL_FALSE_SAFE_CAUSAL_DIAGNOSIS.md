# Landing Window Multi-Channel False-Safe Causal Diagnosis Plan

## 1. Purpose

The current dynamic safety blocker is no longer a single RelativeSpeed threshold problem.

Frozen evidence has established:

```text
ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE
FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED
```

The fixed-lag candidate can break the first recorded speed-false-safe dwell, but a later augmented replay false-open is caused by Ground-Truth horizontal error, and direct thresholding creates excessive held-out true-safe false vetoes.

This stage is therefore diagnosis-only. It must determine whether HorizontalError and RelativeSpeed false-safe behavior share a common causal estimator error, and separate TargetStateEstimator deck-state error from PX4 UAV local-state error.

No new safety threshold, margin, fusion weight, covariance gate, fixed-lag coefficient, controller setting, Landing Window implementation, or SITL bag may be introduced in this stage.

## 2. Frozen input bags

### Primary failure bag

```text
results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/
  rigid_body_motion_s1_baseline/bag
```

This contains the actual production false-open and all required online estimator/MPC/window/physical-truth topics.

### Reproducibility reference

```text
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/
  rigid_body_motion_s1/bag
```

### Clean static / rollpitch context

```text
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
```

### Frozen held-out dynamic context

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

No bag may be replaced after results are observed.

## 3. Frozen threshold semantics

Diagnosis labels use the existing Landing Window enter thresholds only:

```text
horizontal error safe      <= 0.15 m
horizontal relative speed  <= 0.15 m/s
required dwell             = 1.00 s
```

These thresholds are labels for diagnosis and may not be changed.

At every WAIT_LANDING_WINDOW sample define, independently for each channel:

```text
online_safe = online metric <= frozen enter threshold
truth_safe  = physical Ground Truth metric <= same frozen threshold

true_safe    = online_safe  and truth_safe
false_safe   = online_safe  and not truth_safe
false_reject = not online_safe and truth_safe
true_reject  = not online_safe and not truth_safe
```

Also report the four-way joint state of HorizontalError and RelativeSpeed.

## 4. Required decomposition

### 4.1 Relative-state vector error

For every aligned sample compute:

```text
online relative position vector
physical relative position vector
online relative velocity vector
physical relative velocity vector

position vector error norm
velocity vector error norm
position direction cosine
velocity direction cosine
```

Norm-only agreement is insufficient; direction/phase consistency must be reported.

### 4.2 Deck-state vs UAV-state attribution

Decompose the online relative-state error using the same PX4-local frame where possible:

```text
relative position error = deck position estimate error - UAV local position error
relative velocity error = deck velocity estimate error - UAV local velocity error
```

Report per channel:

```text
TargetStateEstimator deck-state vector error RMSE/P50/P95/max
PX4 UAV local-state vector error RMSE/P50/P95/max
relative-state reconstruction closure error
fraction of samples where deck-state error norm > UAV-state error norm
```

Ground Truth remains offline-only.

### 4.3 False-safe cohorts

Primary cohorts are frozen before evaluation:

```text
A. all WAIT_LANDING_WINDOW samples
B. horizontal-error false-safe samples
C. relative-speed false-safe samples
D. joint horizontal-error + relative-speed false-safe samples
E. samples in the 1.00 s preceding the actual NEW rigid production false-open
F. samples in the 1.00 s preceding the later speed-veto augmented horizontal-error false-open
```

For B-F report vector errors, direction cosine, deck/UAV attribution, TargetStateEstimator update age/status, and estimator covariance if available.

### 4.4 Dwell-level causality

Build continuous false-safe intervals for both channels and report:

```text
count
maximum duration
P50/P95 duration
whether interval overlaps online zero-reject dwell
whether interval overlaps actual/counterfactual false-open transition
```

The objective is to distinguish isolated threshold crossings from sustained estimator phase errors capable of creating a 1 s authorization dwell.

### 4.5 Estimator confidence/calibration diagnostics

Read only already-recorded estimator covariance/provenance. Do not invent a new gate.

For horizontal position and velocity errors separately report:

```text
actual vector-error norm vs estimator covariance-derived sigma
normalized error when definable
coverage inside 1-sigma / 2-sigma / 3-sigma
Spearman/Pearson diagnostic association between covariance scale and actual error
false-safe cohort covariance distribution vs true-safe cohort
```

This section is diagnostic only. It may conclude that covariance is not calibrated or not discriminative.

## 5. Revision/config proof

Retain the already established provenance facts and verify them in the evaluator output:

```text
scenario config old/new byte-identical
ArUco detector config old/new byte-identical
LandingWindow core unchanged across relevant commits
TargetStateEstimator core unchanged across relevant commits
new controller config differences are default-off / identity-scale / unrelated-mode additions
```

This prevents a dynamic trajectory difference from being mislabeled as a hidden threshold/config change.

## 6. Pre-registered causal classification

The evaluator must end with one of these conclusions, chosen from evidence rather than by tuning:

```text
TARGET_STATE_ESTIMATOR_COMMON_PHASE_ERROR
  Deck position and velocity estimator errors dominate corresponding UAV-state errors,
  and both false-safe channels show sustained direction/phase inconsistency.

TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR
  Velocity false-safe is estimator-dominant but horizontal-position false-safe has a
  materially different source/mechanism.

PX4_UAV_LOCAL_STATE_DOMINANT
  UAV local position/velocity errors dominate both relative-state channels.

MIXED_DECK_AND_UAV_STATE_ERROR
  Neither source dominates consistently and both materially contribute.

INSUFFICIENT_MULTI_CHANNEL_FALSE_SAFE_EVIDENCE
  Alignment/provenance is insufficient for a defensible source classification.
```

No new controller or safety design is authorized by classification alone.

## 7. Quantitative dominance rule

For a channel to be called deck-estimator-dominant in a false-safe cohort, require both:

```text
deck-state vector-error median >= 1.5 * UAV-state vector-error median
fraction(deck error norm > UAV error norm) >= 70%
```

For UAV-state-dominant use the symmetric rule. Otherwise classify that channel as mixed.

A common phase-error classification additionally requires both position and velocity false-safe cohorts to show degraded direction consistency relative to true-safe samples and at least one sustained false-safe interval >= 0.50 s in the NEW rigid bag.

These rules are fixed before evaluator execution.

## 8. Required implementation

Prefer extending the existing diagnosis tooling with a dedicated offline evaluator:

```text
scripts/diagnose_landing_window_multi_channel_false_safe.py
```

Add ROS-free tests for:

```text
safe/false-safe label classification
continuous interval extraction
vector-error source dominance classification
joint-channel classification
fail-closed handling of missing/invalid aligned samples
```

No production C++ source or YAML change is allowed in this stage.

## 9. Stage close

Before commit:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

Create/update:

```text
docs/results/LANDING_WINDOW_MULTI_CHANNEL_FALSE_SAFE_CAUSAL_DIAGNOSIS.md
docs/reference/SYSTEM_OVERVIEW.md
docs/results/DATA_PROVENANCE.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/README.md
README.md
src/aruco_precision_landing_cpp/README.md
docs/guides/OPERATIONS.md
```

After the result is frozen, any proposed safety mechanism still requires a new separately saved and committed theory/build/qualification plan before implementation.
