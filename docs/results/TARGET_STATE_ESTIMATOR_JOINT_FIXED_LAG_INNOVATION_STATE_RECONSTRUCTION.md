# TargetStateEstimator Joint Fixed-Lag Innovation State Reconstruction Qualification

## 1. Conclusion

Frozen conclusion:

```text
TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_NOT_SUPPORTED
```

The candidate is **not** authorized for a production/default-off joint estimator-state shadow under the pre-registered qualification contract. This is not a state-accuracy failure: the position reconstruction and inherited velocity reconstruction both improve held-out estimator-state error. Promotion fails because using the reconstructed velocity directly as the Landing Window relative-speed state creates excessive Ground-Truth true-safe false rejects.

No production estimator, Landing Window, YAML, launch, controller, command path, descent or contact logic was modified in this stage.

## 2. Frozen data split

Fit/design only:

```text
combined_s1
rigid_body_motion_s1
```

Historical held-out:

```text
combined_s2
combined_s3
rigid_body_motion_s2
rigid_body_motion_s3
```

Independent challenge:

```text
rigid_body_motion_s1_baseline
static_s1_shadow
rollpitch_s1_shadow
```

No held-out/challenge sample entered position fitting.

## 3. Exact production-estimator replay

All nine Bags passed the frozen exact-replay prerequisite:

```text
status mismatch = 0 for every Bag
posterior position replay max error <= 3.56e-15 m
posterior velocity replay max error <= 7.78e-15 m/s
```

The threshold was `1e-9`, so the existing 14-field provenance is sufficient to reconstruct the production CV-KF pre-update state and accepted position innovation without approximation or future data.

## 4. Design-only position fit

Frozen family:

```text
history = 0.40 s
recent = age <= 0.20 s
old = 0.20 < age < 0.40 s
zero intercept
shared N/E coefficients
```

Design rows:

```text
2392 pooled N/E rows
rank(X) = 2
condition number = 3.1612744659830168
```

Fitted position coefficients:

```text
w_p_recent = 0.2412413368420786
w_p_old    = -0.09532652847865214
```

Design residual:

```text
RMSE = 0.06446 m
P95 absolute residual = 0.12010 m
```

The fit therefore passed the pre-registered identifiability gate.

Velocity coefficients were **not** refit:

```text
w_v_recent = 1.0841008128249028
w_v_old    = -0.24123558180605872
```

## 5. Historical held-out state-error gate

All four held-out episodes had joint candidate availability=`100%`.

| Episode | Position P95 baseline → candidate (m) | P95 ratio | Position mean baseline → candidate (m) | Velocity P95 baseline → candidate (m/s) | Velocity ratio |
| --- | ---: | ---: | ---: | ---: | ---: |
| `combined_s2` | `0.18842 → 0.15846` | `0.8410` | `0.10614 → 0.08594` | `0.30507 → 0.26511` | `0.8690` |
| `combined_s3` | `0.18780 → 0.15177` | `0.8081` | `0.09610 → 0.07692` | `0.31315 → 0.27743` | `0.8859` |
| `rigid_body_motion_s2` | `0.17849 → 0.14587` | `0.8172` | `0.09766 → 0.08033` | `0.31923 → 0.27793` | `0.8706` |
| `rigid_body_motion_s3` | `0.15730 → 0.13324` | `0.8471` | `0.09262 → 0.07419` | `0.34242 → 0.28080` | `0.8200` |

Aggregate position RMSE ratio:

```text
0.8111032077344918
```

Frozen state gates therefore all PASS:

```text
availability >=95% each                    PASS
position P95 ratio <=0.90 each             PASS
aggregate position RMSE ratio <=0.90       PASS
position mean improves 4/4                 PASS
velocity P95 ratio <=1.10 each             PASS
```

This is strong positive evidence for the **position innovation reconstruction as an estimator-state diagnostic candidate**. It does not override the later safety gate.

## 6. Independent challenge safety replay

The offline Landing Window replay replaced only the horizontal-error and relative-speed target channels. All recorded non-target reject bits were preserved. Candidate invalidity falls back to the unmodified production state.

All three independent challenge Bags had candidate availability=`100%` and baseline replay contract PASS.

Results:

```text
PRIMARY rigid_body_motion_s1_baseline:
  candidate GT false-open = 0
  longest satisfied dwell = 0.89997 s

static_s1_shadow:
  candidate GT false-open = 0
  candidate GT-valid open = 1

rollpitch_s1_shadow:
  candidate GT false-open = 0
  candidate GT-valid open = 1
  production GT-valid open retention = 100%
```

Thus the independent challenge gate PASS.

## 7. Held-out safety gate failure

Historical held-out dynamic candidate replay also had:

```text
GT false-open transitions = 0
baseline Landing Window replay contract = PASS
```

However, on samples where Ground Truth horizontal error and Ground Truth relative speed were both inside the frozen `0.15` thresholds and all non-target online reject bits were clear, the candidate produced:

```text
true-safe evaluable = 285
unique false-reject = 138
false-reject fraction = 48.421%
```

Frozen gate:

```text
aggregate <=15%
per episode <=25%
```

Both failed.

Per episode:

| Episode | True-safe false-reject |
| --- | ---: |
| `combined_s2` | `41/86 = 47.67%` |
| `combined_s3` | `40/69 = 57.97%` |
| `rigid_body_motion_s2` | `34/72 = 47.22%` |
| `rigid_body_motion_s3` | `23/58 = 39.66%` |

Channel breakdown across the four held-out episodes:

```text
position channel involved = 10 samples
velocity channel involved = 135 samples
both channels involved     = 7 samples
unique false-reject        = 138 samples
```

Therefore almost all safety-gate failures come from direct threshold use of the reconstructed velocity, not from the new position reconstruction.

The same pattern appears in challenge data: rollpitch has `137/423 = 32.39%` candidate true-safe false-rejects, all from the velocity channel, even though its GT-valid production open is retained and no false-open is created.

## 8. Interpretation

The frozen evidence separates two statements that must not be conflated:

1. **Estimator state accuracy:** supported as an offline observation. The position two-bin innovation reconstruction materially improves held-out deck-position error, while inherited velocity reconstruction also improves velocity P95.
2. **Direct Landing Window use of the joint reconstructed state:** not supported. The velocity reconstruction is too conservative/noisy around the hard `0.15 m/s` safety threshold and causes excessive true-safe rejection.

This is consistent with earlier evidence:

- direct fixed-lag speed-veto had `47.69%` held-out true-safe false-veto and was rejected;
- persistent velocity disagreement guard with `T_v=0.20 s` had only `0.1905%` held-out false-veto, but later residual speed false-opens showed that its sparse unsafe evidence was insufficient by itself.

The next step must therefore diagnose **which causal confidence/disagreement features separate true unsafe velocity false-safe samples from the large true-safe direct-reconstruction rejection cohort**. It may not tune the current coefficients or threshold after seeing this result.

## 9. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

/usr/bin/python3 scripts/evaluate_target_state_estimator_joint_fixed_lag_innovation_state_reconstruction.py \
  --design-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag \
  --design-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag \
  --primary-new-rigid results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag \
  --static-challenge results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag \
  --rollpitch-challenge results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
```

The evaluator returns non-zero for the frozen `NOT_SUPPORTED` conclusion.

## 10. Safety boundary

Unchanged:

```text
production TargetStateEstimator unchanged
production Landing Window unchanged
Ground Truth runtime leakage = 0
future horizontal twist usage = 0
no command authority
no dynamic descent/contact
```
