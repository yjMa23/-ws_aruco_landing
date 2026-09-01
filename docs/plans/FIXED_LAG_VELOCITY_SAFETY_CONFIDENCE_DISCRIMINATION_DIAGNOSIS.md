# Fixed-Lag Velocity Safety-Confidence Discrimination Diagnosis Plan

## 1. Goal

Diagnose whether online-available disagreement/confidence features can separate two failure modes of the frozen fixed-lag velocity reconstruction **without selecting a new threshold or implementing a guard**:

```text
HAZARD_FALSE_SAFE:
  GT horizontal error <= 0.15 m
  GT relative speed > 0.15 m/s
  production horizontal error <= 0.15 m
  production relative speed <= 0.15 m/s
  all non-target Landing Window reject bits clear

TRUE_SAFE_RECON_FALSE_REJECT:
  GT horizontal error <= 0.15 m
  GT relative speed <= 0.15 m/s
  production horizontal error <= 0.15 m
  production relative speed <= 0.15 m/s
  reconstructed relative speed > 0.15 m/s
  all non-target Landing Window reject bits clear
```

This stage is diagnostic only. It may identify a feature family for a later separately frozen qualification, but it may not choose a runtime threshold, dwell, margin or new coefficient.

## 2. Frozen data use

Diagnosis/design only:

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag
```

Reserved and **not inspected in this stage** so they remain independent for a later guard qualification:

```text
combined_s2
combined_s3
rigid_body_motion_s2
rigid_body_motion_s3
static_s1_shadow
rollpitch_s1_shadow
```

## 3. Frozen velocity reconstruction

No coefficient refit:

```text
history = 0.40 s
recent boundary = 0.20 s
w_recent = 1.0841008128249028
w_old = -0.24123558180605872
latest event age <= 0.20 s
full history required
```

Only samples with valid frozen reconstruction are eligible for the two diagnostic cohorts.

## 4. Pre-registered online features

For production relative velocity `v_p`, reconstructed velocity `v_r`, correction `dv=v_r-v_p`, and two-bin sums `S_recent/S_old`, compute exactly:

```text
F1 correction_norm = ||dv||
F2 speed_delta = ||v_r|| - ||v_p||
F3 direction_disagreement = 1 - cosine(v_p, v_r)
F4 correction_projection_on_production = dv dot unit(v_p)
F5 recent_history_norm = ||S_recent||
F6 old_history_norm = ||S_old||
F7 history_vector_disagreement = 1 - cosine(S_recent, S_old)
F8 latest_event_age_s
F9 reconstructed_to_production_speed_ratio = ||v_r|| / max(||v_p||, 1e-6)
```

No scenario phase, Ground Truth quantity, future twist, position correction coefficient, or downstream guard state may enter a feature.

Undefined cosine features remain unavailable; they are not imputed from Ground Truth.

## 5. Cohort sufficiency gate

Before interpreting feature separation require:

```text
HAZARD_FALSE_SAFE pooled count >=20
TRUE_SAFE_RECON_FALSE_REJECT pooled count >=20
each cohort represented by >=2 of the 3 diagnosis episodes
```

If this fails, freeze `INSUFFICIENT_COHORT` and do not select a feature family.

## 6. Threshold-free discrimination metrics

For each pre-registered feature:

1. finite coverage in each cohort;
2. cohort mean/median/P05/P95;
3. Mann-Whitney rank AUC with `HAZARD_FALSE_SAFE` as positive class;
4. orientation-free separation AUC:

```text
AUC_sep = max(AUC, 1-AUC)
```

5. if an episode contains >=10 samples from each cohort, compute per-episode `AUC_sep`;
6. leave-one-episode-out pooled `AUC_sep` for each of the 3 diagnosis episodes when both classes remain present.

No threshold is derived from ROC or quantiles in this stage.

## 7. Pre-registered feature-family support gate

A feature is `ROBUSTLY_DISCRIMINATIVE` only if all hold:

```text
finite coverage >=95% in both cohorts
pooled AUC_sep >=0.80
minimum evaluable leave-one-episode-out AUC_sep >=0.75
at least 2 leave-one-episode-out folds evaluable
```

If multiple features pass, report all of them; do not rank them into a runtime rule here.

Allowed stage conclusions:

```text
FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_SUPPORTED_FOR_GUARD_QUALIFICATION
FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED
FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DIAGNOSIS_INSUFFICIENT_COHORT
```

A supported diagnosis authorizes only a new saved/committed offline guard-qualification plan using the still-unseen reserved Bags.

## 8. Implementation

Add only:

```text
scripts/diagnose_fixed_lag_velocity_safety_confidence_discrimination.py
src/aruco_precision_landing_cpp/test/test_fixed_lag_velocity_safety_confidence_discrimination.py
docs/results/FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DISCRIMINATION_DIAGNOSIS.md
```

Reuse the frozen receipt-time fixed-lag context and features from:

```text
scripts/analyze_causal_fixed_lag_innovation_reconstruction.py
```

No production C++/YAML/launch edits.

## 9. Prohibited actions

This stage may not:

- read the six reserved held-out/challenge Bags;
- tune/refit `w_recent/w_old`;
- select a feature threshold/margin/dwell;
- add feature combinations, learned classifiers or cross-axis fitting;
- change `0.15 m/s` or Landing Window dwell;
- use Ground Truth in candidate features;
- generate new SITL;
- implement any production/default-off guard;
- authorize command authority, descent or contact.

## 10. Completion gate

```text
diagnosis conclusion frozen
full workspace regression PASS
git diff --check PASS
SYSTEM_OVERVIEW / NEXT / DATA_PROVENANCE / READMEs / OPERATIONS synchronized
result committed
working tree clean
```
