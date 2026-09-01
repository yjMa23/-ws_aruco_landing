# Fixed-Lag Control-Authority Residual Readiness Diagnosis Plan

## 1. Goal

Explain the residual closed-loop readiness gap after the rejected velocity-only fixed-lag MPC control-authority design A/B, without rerunning or tuning the rejected candidate.

Frozen design evidence:

```text
combined formal GT readiness: 0.69989 -> 0.70031 s
rigid formal GT readiness:    0.50018 -> 0.80029 s
combined position RMSE:       -13.20%
rigid position RMSE:          -13.58%
combined relative-v RMSE:     -2.02%
rigid relative-v RMSE:        -4.74%
velocity-only design Gate B:  FAIL (rigid control Planar diagnostic pairing gate)
```

The next question is:

> After velocity-only fixed-lag control is active, is the remaining <1.00 s readiness primarily explained by an independent position-state error with enough causal command leverage to justify a later joint position+velocity control-state candidate, or is there no robust residual state channel worth promoting?

## 2. Evidence boundary

Read only the four new clean-commit design Bags:

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_baseline/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_baseline/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

Existing frozen historical evidence may be used only for constants and prior conclusions. No new SITL is allowed in this diagnosis stage.

Do not inspect held-out seed2/3 as new control-authority evidence.

## 3. Frozen constants

Do not refit or tune any existing velocity quantity:

```text
velocity history window = 0.40 s
velocity recent boundary = 0.20 s
w_v_recent = 1.0841008128249028
w_v_old = -0.24123558180605872
```

For the diagnostic position-only increment test, reuse the already frozen position reconstruction from the completed joint-state qualification:

```text
w_p_recent = 0.2412413368420786
w_p_old = -0.09532652847865214
same 0.40 s / 0.20 s receipt-time two-bin semantics
```

These position coefficients are diagnostic constants only. This plan does not authorize them for runtime control.

Landing Window remains:

```text
horizontal error enter = 0.15 m
relative speed enter = 0.15 m/s
required continuous duration = 1.00 s
```

## 4. Diagnosis A — residual physical break classification

For each control Bag:

1. recompute formal GT-counterfactual readiness with the frozen semantics;
2. identify every formal streak `>=0.20 s` that ends before reaching `1.00 s`;
3. classify the break as:

```text
POSITION_ONLY
SPEED_ONLY
POSITION_AND_SPEED
NON_TARGET_ONLINE_GATE
```

For the final `0.20 s` of each qualifying streak, report:

- GT horizontal position error and relative speed;
- production estimator deck position/velocity vector error vs GT;
- PX4 UAV position/velocity error vs GT;
- online horizontal-error and relative-speed reject bits;
- fixed-lag velocity reconstruction vector and active candidate acceleration;
- true relative acceleration projected on true relative velocity;
- whether acceleration/increment constraints are binding.

Ground Truth is offline scoring only.

## 5. Diagnosis B — incremental position-control leverage

Use the same recorded active-control cycles and existing ROS-free `RelativeMpcController` helper. The previous-control input for every counterfactual solve must be the **recorded previous actual selected acceleration**, preserving the production slew contract.

Compare three same-cycle variants:

```text
V0 = recorded velocity-only active candidate state
P1 = V0 + frozen fixed-lag position reconstruction applied only to relative position
P0 = production position + production velocity baseline replay (provenance reference)
```

Do not change reference, deck velocity, deck acceleration disturbance, horizon, weights or constraints.

Primary scoring on the last `0.20 s` of residual readiness-break events:

```text
candidate availability
strict solve failure
finite output
acceleration/increment contract
command delta projection on GT position-error correction direction
one-step horizontal position-error reduction, dt=0.05 s
one-step relative-speed reduction, dt=0.05 s
```

The one-step scores are offline command-space causal diagnostics using frozen recorded physical state; they are not closed-loop readiness claims.

## 6. Promotion gate for a later joint control-state candidate

A later joint position+velocity safe-altitude candidate is worth a separate plan only if all of the following hold:

```text
position reconstruction availability >=95%
strict solve failures = 0
command-contract violations = 0
P1 improves one-step horizontal error by >0.005 m in >=70% of residual tail samples
P1 worsens one-step horizontal error by >0.005 m in <=15%
mean one-step horizontal-error reduction >=0.005 m
positive mean effect in both combined and rigid control Bags
relative-speed one-step mean does not regress by >0.005 m/s in either Bag
```

If the residual cohort contains fewer than 20 tail samples or fewer than 2 episodes, freeze `INSUFFICIENT_RESIDUAL_COHORT` and do not promote a joint candidate from this dataset.

If the gate fails, freeze `POSITION_CONTROL_INCREMENT_NOT_SUPPORTED` and stop the fixed-lag control-state family rather than tune position coefficients or thresholds.

## 7. Planar failure treatment

The single unpaired pose-source frame in `rigid_body_motion_s1_control` remains a failed design hard gate. This diagnosis must not change Planar thresholds, pairing rules or rerun seed1 to erase it.

The diagnosis may report whether the unpaired frame occurs inside or outside the scored readiness/control window, but that fact cannot retroactively turn Gate B into PASS.

## 8. Stage completion

```text
plan saved and committed before evaluator implementation
read only the four frozen design Bags
new evaluator/test added if needed
result document freezes residual mechanism and promotion decision
SYSTEM_OVERVIEW / NEXT / DATA_PROVENANCE / README / package README / OPERATIONS synchronized
full workspace regression PASS
git diff --check PASS
result committed
working tree clean
```
