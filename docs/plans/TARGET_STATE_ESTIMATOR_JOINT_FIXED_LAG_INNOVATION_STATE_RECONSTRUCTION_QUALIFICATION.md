# TargetStateEstimator Joint Fixed-Lag Innovation State Reconstruction Qualification Plan

## 1. Goal

Qualify one shared causal position+velocity state-reconstruction family without modifying production estimator/control code or generating new SITL.

Theory/build:

```text
docs/reference/TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION.md
docs/guides/TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_BUILD.md
```

## 2. Frozen candidate family

Position:

```text
history = 0.40 s
recent boundary = 0.20 s
latest event age <= 0.20 s
full continuous history required
position innovation = accepted measurement - exact production pre-update prediction
position correction = w_p_recent * sum_recent + w_p_old * sum_old
zero intercept
shared N/E coefficients
```

Velocity is inherited unchanged:

```text
w_v_recent = 1.0841008128249028
w_v_old = -0.24123558180605872
```

No other parameter family is allowed.

## 3. Frozen data split

### Fit/design only

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
```

### Historical held-out

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

### Independent challenge

```text
results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
```

Held-out/challenge data may not influence position coefficients or gate thresholds.

## 4. Execution order

### A. Exact baseline replay

For all nine Bags require production estimator replay equivalence:

```text
status mismatch = 0
posterior position max error <= 1e-9 m
posterior velocity max error <= 1e-9 m/s
```

Stop immediately if this fails.

### B. Implement offline evaluator/tests

Add only:

```text
scripts/evaluate_target_state_estimator_joint_fixed_lag_innovation_state_reconstruction.py
src/aruco_precision_landing_cpp/test/test_target_state_estimator_joint_fixed_lag_innovation_state_reconstruction.py
```

No production C++/YAML/launch edits.

### C. Design fit

Fit exactly two position coefficients on design only. Require:

```text
rank(X)=2
condition <=1e4
finite weights
```

Do not inspect held-out to alter the family or coefficients.

### D. Historical held-out state metrics

Require all:

```text
availability >=95% each
position P95 ratio <=0.90 each
aggregate position RMSE ratio <=0.90
position mean error improves in 4/4
velocity P95 ratio <=1.10 each
```

### E. Challenge and safety replay

PRIMARY:

```text
candidate availability >=95%
GT false-open transitions = 0
```

Static/rollpitch:

```text
candidate availability >=95%
new GT false-open transitions = 0
rollpitch GT-valid production-open retention = 100%
```

Historical held-out safety:

```text
GT false-open transitions = 0
true-safe false-reject aggregate <=15%
true-safe false-reject per episode <=25%
```

### F. Freeze conclusion

PASS only if every gate passes:

```text
TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_SUPPORTED_FOR_SHADOW_DESIGN
```

Else:

```text
TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_NOT_SUPPORTED
```

## 5. Prohibited actions

This stage may not:

- tune TargetKF process or measurement noise;
- add a CA state/model;
- refit velocity coefficients;
- fit on PRIMARY/seed2/seed3/static/rollpitch;
- change Landing Window thresholds/dwell;
- change `W_env/T_p/T_v` downstream guard evidence;
- generate new SITL or swap seeds;
- modify production estimator/Landing Window/controller code;
- use Ground Truth in candidate runtime features;
- authorize command authority/descent/contact.

## 6. Completion gate

```text
qualification conclusion frozen
full workspace regression PASS
git diff --check PASS
SYSTEM_OVERVIEW / NEXT / DATA_PROVENANCE / READMEs / OPERATIONS synchronized
result committed
working tree clean
```
