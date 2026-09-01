# Fixed-Lag Velocity Safety-Confidence Discrimination Diagnosis

## 1. Conclusion

Frozen conclusion:

```text
FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DIAGNOSIS_INSUFFICIENT_COHORT
```

The diagnosis stopped at the pre-registered cohort-sufficiency gate. No feature AUC, threshold, margin, dwell or classifier was selected.

## 2. Data boundary

Only the three frozen diagnosis/design Bags were read:

```text
combined_s1
rigid_body_motion_s1
rigid_body_motion_s1_baseline
```

The following six Bags were explicitly reserved and were **not inspected by this evaluator**:

```text
combined_s2
combined_s3
rigid_body_motion_s2
rigid_body_motion_s3
static_s1_shadow
rollpitch_s1_shadow
```

This preserves them for a separately planned expansion/qualification split.

## 3. Frozen cohort definitions

`HAZARD_FALSE_SAFE` requires:

```text
GT horizontal error <=0.15 m
GT relative speed >0.15 m/s
production horizontal error <=0.15 m
production relative speed <=0.15 m/s
all non-target Landing Window reject bits clear
```

`TRUE_SAFE_RECON_FALSE_REJECT` requires:

```text
GT horizontal error <=0.15 m
GT relative speed <=0.15 m/s
production horizontal error <=0.15 m
production relative speed <=0.15 m/s
reconstructed relative speed >0.15 m/s
all non-target Landing Window reject bits clear
```

Only valid frozen receipt-time two-bin reconstruction samples are eligible.

## 4. Cohort counts

Observed without reading any reserved Bag:

| Cohort | Total | combined_s1 | rigid_s1 | PRIMARY rigid baseline | Episode coverage |
| --- | ---: | ---: | ---: | ---: | ---: |
| `HAZARD_FALSE_SAFE` | `101` | `23` | `13` | `65` | `3/3` |
| `TRUE_SAFE_RECON_FALSE_REJECT` | `12` | `7` | `5` | `0` | `2/3` |
| `TRUE_SAFE_RECON_SAFE` | `139` | `26` | `9` | `104` | `3/3` |
| `OTHER` | `1542` | `542` | `571` | `429` | `3/3` |

Frozen sufficiency gate:

```text
HAZARD_FALSE_SAFE pooled count >=20                 PASS
TRUE_SAFE_RECON_FALSE_REJECT pooled count >=20     FAIL (12)
each cohort represented by >=2 episodes            PASS
```

Because one hard prerequisite failed, the stage stopped immediately.

## 5. Feature analysis deliberately not executed

The nine pre-registered online-only features were:

```text
correction_norm
speed_delta
direction_disagreement
correction_projection_on_production
recent_history_norm
old_history_norm
history_vector_disagreement
latest_event_age
reconstructed_to_production_speed_ratio
```

Per the saved plan, no pooled AUC, leave-one-episode-out AUC or feature-family support decision is valid when the cohort-sufficiency gate fails. The evaluator therefore returned before feature scoring.

This result must **not** be rewritten as `FEATURE_SEPARATION_NOT_SUPPORTED`; there was not enough negative-class coverage in the three diagnosis Bags to test that claim.

## 6. Implication

The next legal step, if this route is continued, is a separately saved and committed cohort-expansion diagnosis plan. It must explicitly consume only part of the previously reserved data and leave an untouched subset for later qualification.

A reasonable non-overlapping split is:

```text
expanded diagnosis/design candidate:
  combined_s2
  rigid_body_motion_s2

remain reserved for future qualification:
  combined_s3
  rigid_body_motion_s3
  static_s1_shadow
  rollpitch_s1_shadow
```

This document does not authorize that split by itself; a new plan commit is required first.

## 7. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/diagnose_fixed_lag_velocity_safety_confidence_discrimination.py \
  --diagnosis-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag \
  --diagnosis-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag \
  --diagnosis-bag results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag
```

The expected exit is non-zero with the frozen `INSUFFICIENT_COHORT` conclusion.

## 8. Safety boundary

Unchanged:

```text
velocity coefficients unchanged
Landing Window thresholds/dwell unchanged
reserved Bags not inspected
production code unchanged
Ground Truth runtime leakage = 0
no shadow/command/descent/contact authorization
```
