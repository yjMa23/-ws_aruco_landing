# Fixed-Lag Velocity Safety-Confidence Cohort-Expansion Diagnosis Plan

## 1. Goal

Resolve the previously frozen:

```text
FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DIAGNOSIS_INSUFFICIENT_COHORT
```

by expanding the threshold-free diagnosis cohort with exactly two previously reserved seed2 dynamic Bags, while preserving an untouched independent qualification set.

This stage does **not** choose a guard threshold, dwell, margin, feature combination or classifier.

## 2. Prior frozen result

The initial diagnosis read only:

```text
combined_s1
rigid_body_motion_s1
rigid_body_motion_s1_baseline
```

and observed:

```text
HAZARD_FALSE_SAFE = 101, episode coverage 3/3
TRUE_SAFE_RECON_FALSE_REJECT = 12, episode coverage 2/3
```

The second cohort failed the frozen `>=20` count gate, so no AUC/LOEO feature scoring was performed.

## 3. Expanded diagnosis set

The only newly authorized Bags are:

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
```

Expanded diagnosis/design set therefore becomes exactly:

```text
combined_s1
rigid_body_motion_s1
rigid_body_motion_s1_baseline
combined_s2
rigid_body_motion_s2
```

## 4. Still-reserved independent qualification set

The following four Bags remain prohibited from this stage and must not be opened by the evaluator:

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
```

If this stage supports a feature family, these four Bags are the only data authorized for the next independent guard-qualification stage.

## 5. Frozen reconstruction and cohort definitions

Unchanged from the initial diagnosis:

```text
history = 0.40 s
recent boundary = 0.20 s
w_recent = 1.0841008128249028
w_old = -0.24123558180605872
latest event age <=0.20 s
full continuous history required
```

`HAZARD_FALSE_SAFE` and `TRUE_SAFE_RECON_FALSE_REJECT` definitions remain byte-for-byte semantically identical to the initial plan. No threshold changes are permitted.

## 6. Frozen feature set

Exactly the same nine online-only scalar features:

```text
F1 correction_norm
F2 speed_delta
F3 direction_disagreement
F4 correction_projection_on_production
F5 recent_history_norm
F6 old_history_norm
F7 history_vector_disagreement
F8 latest_event_age
F9 reconstructed_to_production_speed_ratio
```

No new feature, feature combination, learned classifier, scenario identity or Ground-Truth-derived runtime feature is allowed.

## 7. Cohort sufficiency gate

After adding only s2 require:

```text
HAZARD_FALSE_SAFE pooled count >=20
TRUE_SAFE_RECON_FALSE_REJECT pooled count >=20
each cohort represented by >=3 of the 5 expanded diagnosis episodes
```

If this still fails, freeze `INSUFFICIENT_COHORT_EXPANDED` and stop without AUC interpretation.

## 8. Threshold-free feature support gate

For each of the nine frozen features, compute the same metrics as the initial diagnosis:

- finite coverage in both cohorts;
- pooled rank AUC and orientation-free `AUC_sep`;
- per-episode AUC where each class has at least 10 samples;
- leave-one-episode-out pooled AUC for each of the 5 diagnosis episodes.

A feature is `ROBUSTLY_DISCRIMINATIVE` only if:

```text
coverage >=95% in both cohorts
pooled AUC_sep >=0.80
minimum evaluable LOEO AUC_sep >=0.75
at least 4 of 5 LOEO folds evaluable
```

If multiple features pass, report all. Do not select a runtime threshold or combine them in this stage.

## 9. Allowed conclusions

```text
FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_SUPPORTED_FOR_GUARD_QUALIFICATION
FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED
FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DIAGNOSIS_INSUFFICIENT_COHORT_EXPANDED
```

`SUPPORTED` authorizes only a new separately saved and committed guard-qualification plan on the four still-reserved Bags.

## 10. Implementation boundary

Modify only the existing offline diagnosis evaluator/tests as needed to accept exactly the five expanded diagnosis episodes and reject the four reserved episodes.

No production C++/YAML/launch changes. No new SITL.

## 11. Prohibited actions

- do not open combined_s3 / rigid_s3 / static / rollpitch;
- do not refit velocity coefficients;
- do not change cohort definitions;
- do not change any of the nine features;
- do not select a threshold/dwell/margin;
- do not implement a production/default-off guard;
- do not authorize command authority, descent or contact.

## 12. Completion gate

```text
expanded diagnosis conclusion frozen
full workspace regression PASS
git diff --check PASS
SYSTEM_OVERVIEW / NEXT / DATA_PROVENANCE / READMEs / OPERATIONS synchronized
result committed
working tree clean
```
