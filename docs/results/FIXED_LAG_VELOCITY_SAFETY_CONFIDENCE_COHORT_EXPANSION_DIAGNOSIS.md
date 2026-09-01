# Fixed-Lag Velocity Safety-Confidence Cohort-Expansion Diagnosis

## 1. Conclusion

Frozen conclusion:

```text
FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED
```

The expanded cohort is now sufficient, so the nine pre-registered online-only scalar features were scored. None passed the frozen pooled + leave-one-episode-out separation gate. No runtime threshold, dwell, margin, feature combination or classifier is authorized.

## 2. Data boundary

The evaluator read exactly the five pre-registered diagnosis/design Bags:

```text
combined_s1
rigid_body_motion_s1
rigid_body_motion_s1_baseline
combined_s2
rigid_body_motion_s2
```

The following four Bags remained prohibited and were not inspected by this evaluator:

```text
combined_s3
rigid_body_motion_s3
static_s1_shadow
rollpitch_s1_shadow
```

The evaluator reports `reserved_bags_inspected=false`.

## 3. Frozen reconstruction and cohort definitions

Unchanged from the initial diagnosis:

```text
history = 0.40 s
recent boundary = 0.20 s
w_recent = 1.0841008128249028
w_old = -0.24123558180605872
latest event age <= 0.20 s
Landing Window horizontal-error threshold = 0.15 m
Landing Window relative-speed threshold = 0.15 m/s
```

`HAZARD_FALSE_SAFE` is the cohort where Ground Truth relative speed is unsafe while production horizontal error / relative speed and all non-target reject bits are safe.

`TRUE_SAFE_RECON_FALSE_REJECT` is the cohort where Ground Truth and production are safe but the frozen reconstructed relative speed exceeds `0.15 m/s`.

Ground Truth is used only to label offline diagnostic cohorts.

## 4. Cohort sufficiency

| Cohort | Total | combined_s1 | combined_s2 | rigid_s1 | PRIMARY rigid baseline | rigid_s2 | Episode coverage |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `HAZARD_FALSE_SAFE` | `159` | `23` | `28` | `13` | `65` | `30` | `5/5` |
| `TRUE_SAFE_RECON_FALSE_REJECT` | `24` | `7` | `6` | `5` | `0` | `6` | `4/5` |
| `TRUE_SAFE_RECON_SAFE` | `190` | `26` | `30` | `9` | `104` | `21` | `5/5` |
| `OTHER` | `2617` | `542` | `534` | `571` | `429` | `541` | `5/5` |

Frozen expanded sufficiency gate:

```text
HAZARD_FALSE_SAFE pooled count >=20                 PASS (159)
TRUE_SAFE_RECON_FALSE_REJECT pooled count >=20     PASS (24)
each cohort represented by >=3/5 episodes          PASS (5/5, 4/5)
```

Therefore feature scoring is valid for this diagnosis.

## 5. Threshold-free feature separation

Frozen support gate for each feature:

```text
finite coverage >=95% in both cohorts
pooled separation AUC >=0.80
minimum evaluable LOEO separation AUC >=0.75
at least 4/5 LOEO folds evaluable
```

All nine features had `100%` finite coverage and all five LOEO folds were evaluable, but none passed pooled or LOEO separation:

| Feature | Pooled `AUC_sep` | Worst LOEO `AUC_sep` | Robust support |
| --- | ---: | ---: | --- |
| `correction_norm_mps` | `0.7002` | `0.6318` | FAIL |
| `speed_delta_mps` | `0.5637` | `0.5284` | FAIL |
| `direction_disagreement` | `0.7212` | `0.6934` | FAIL |
| `correction_projection_on_production_mps` | `0.5660` | `0.5288` | FAIL |
| `recent_history_norm_mps` | `0.6711` | `0.5969` | FAIL |
| `old_history_norm_mps` | `0.5128` | `0.5030` | FAIL |
| `history_vector_disagreement` | `0.5943` | `0.5078` | FAIL |
| `latest_event_age_s` | `0.5113` | `0.5019` | FAIL |
| `reconstructed_to_production_speed_ratio` | `0.6124` | `0.5804` | FAIL |

The best pooled feature was `direction_disagreement` at only `0.7212`, still materially below the frozen `0.80` gate; its worst LOEO separation was `0.6934 < 0.75`.

## 6. Interpretation

The earlier three-Bag result was only `INSUFFICIENT_COHORT`; after adding exactly the authorized two seed2 dynamic Bags, the cohort is sufficient and the negative feature-separation conclusion is now supported.

This means the current fixed-lag reconstruction cannot be promoted to a Landing Window hard-threshold state by simply enabling it conditionally with any one of the nine frozen scalar confidence features. Continuing to search a threshold, dwell or feature combination on the same diagnosis data would be post-hoc tuning and is prohibited.

The positive state-accuracy evidence for fixed-lag reconstruction remains valid. The negative result is specifically about safety discrimination between the hazard cohort and true-safe reconstruction false-reject cohort.

## 7. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
python3 scripts/diagnose_fixed_lag_velocity_safety_confidence_discrimination.py \
  --diagnosis-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag \
  --diagnosis-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag \
  --diagnosis-bag results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag \
  --diagnosis-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag \
  --diagnosis-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
```

Expected conclusion:

```text
FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED
```

The evaluator intentionally exits non-zero for the frozen negative conclusion.

## 8. Safety boundary

Unchanged:

```text
velocity coefficients unchanged
Landing Window thresholds/dwell unchanged
no runtime confidence threshold selected
no feature combination/classifier trained
combined_s3 / rigid_s3 / static / rollpitch not inspected
production C++ / YAML / launch unchanged
Ground Truth runtime leakage = 0
no command authority, dynamic descent or contact authorization
```
