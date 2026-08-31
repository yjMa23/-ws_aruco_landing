# Landing-Window-Aware Relative MPC Soft Speed Envelope

## 1. Motivation

The current best safe-altitude controller is:

```text
PREDICTION_INFORMED_REFERENCE_MPC
prediction-informed lookahead = 0.45 s
velocity_feedforward_gain = 0.25
```

The truth-gated Marine dynamic 6-seed matrix improves horizontal and relative-speed RMSE substantially, but no episode reaches the frozen 1.00 s Landing Window dwell. Offline Ground Truth also fails to produce a 1.00 s continuous interval, so this is not only an estimator false-reject problem.

Readiness-break analysis shows relative speed is the dominant breaker of longer streaks. The existing Relative MPC contains relative velocity in the quadratic state cost, but its only explicit speed constraint is an absolute UAV speed limit. A global 2×/4× increase of relative-velocity state weight was already rejected because it degraded both position and speed tracking.

This motivates a different convex shaping term: penalize only the amount by which predicted **relative speed** exceeds the landing envelope.

## 2. State and frozen landing requirement

Relative MPC state remains:

```text
x = [e_x, e_y, v_rel_x, v_rel_y]
e = p_deck - p_uav
v_rel = v_deck - v_uav
```

The online Landing Window is unchanged:

```text
||e_xy|| <= 0.15 m
||v_rel_xy|| <= 0.15 m/s
continuous duration >= 1.00 s
```

No threshold in LandingWindow is modified by this experiment.

## 3. Convex soft relative-speed envelope

When explicitly enabled, add one non-negative slack `s_k` for every predicted state step `k=0..N`.

Use 16 equally spaced unit normals:

```text
d_j = [cos(2*pi*j/16), sin(2*pi*j/16)], j=0..15
```

Let:

```text
r = 0.15 * cos(pi/16)
```

For every step and polygon normal:

```text
d_j^T v_rel,k <= r + s_k
s_k >= 0
```

With `s_k=0`, the 16-sided polygon is inscribed in the true 0.15 m/s circle, so satisfying all linear constraints cannot create a looser controller envelope than the frozen Landing Window norm threshold.

Add to the QP objective:

```text
J_envelope = w_s * sum_k s_k^2
```

First and only initial counterfactual candidate:

```text
relative_speed_envelope.enabled = true
relative_speed_envelope.maximum_relative_speed_mps = 0.15
relative_speed_envelope.slack_weight = 1000
relative_speed_envelope.maximum_slack_mps = 2.0
polygon_sides = 16 (compile-time frozen)
```

No weight sweep is authorized before the first candidate is accepted/rejected.

## 4. Default-off backward compatibility

Production/default configuration remains:

```text
relative_speed_envelope.enabled = false
```

When disabled:

- no additional QP variables are allocated;
- no additional constraints are allocated;
- no new Hessian terms are present;
- historical Relative MPC dimensions and objective remain unchanged;
- existing node behavior is unchanged.

This is required so that implementing the experiment cannot silently alter the current best baseline.

## 5. ROS-free counterfactual gate

Before connecting the feature to the ROS node, replay the same recorded MPC state/input stream from the persistent truth-gated dynamic six bags.

Required checks:

1. disabled replay reproduces historical first-control to the existing numerical tolerance;
2. enabled QP solves without fallback/infeasibility on the replay stream;
3. when estimated `||v_rel|| > 0.15 m/s`, enabled-minus-disabled first-control should more often project in the damping direction than the opposite direction;
4. no increase of acceleration/increment limit violations is possible because the existing hard limits remain unchanged;
5. if the counterfactual does not show a consistent damping effect across combined and rigid seeds, stop before ROS wiring.

The counterfactual is diagnostic only and cannot establish closed-loop readiness by itself.

## 6. Safe-altitude closed-loop gate

Only if the ROS-free gate passes may the node expose an explicit experiment override. Defaults remain disabled.

First closed-loop set:

```text
combined seed1
rigid_body_motion seed1
Marine
30 s safe-altitude
velocity_ff_gain = 0.25
lookahead = 0.45 s
relative-speed envelope enabled
```

Required for held-out expansion:

1. Safety 2/2 PASS;
2. Planar substantive accuracy/source-routing gates pass;
3. dynamic GT false-open gate 2/2 PASS;
4. MPC fallback=0, non-solved=0, deadline miss=0;
5. horizontal RMSE in each scenario does not regress >10% versus the persistent gain=0.25 baseline;
6. relative-speed RMSE and P95 improve in both scenarios;
7. online or GT true readiness longest streak increases in at least one scenario without both scenarios decreasing;
8. no descent/contact state is entered.

If seed1 passes, run seeds2/3 without retuning. If it fails, freeze the candidate as not supported and keep the envelope disabled.

## 7. Safety boundary

This work does not authorize:

- changing Landing Window thresholds or dwell;
- Ground Truth in online control;
- future horizontal velocity or acceleration feedforward;
- Predictive Landing Window control authority;
- dynamic relative descent, final descent, contact, touchdown, `NAV_LAND`, or auto-disarm;
- scenario/seed-specific tuning.

## 8. Frozen counterfactual result

The default-off implementation was completed in the pure C++ QP and kept the historical variable/constraint dimensions unchanged when disabled. Targeted MPC tests pass with the feature disabled and enabled under production solver settings.

The pre-registered ROS-free replay gate rejected the candidate before any ROS/control wiring:

- 16-direction polygon: strict `SOLVED` coverage was only about 68–72% per dynamic episode;
- 8-direction structural simplification: strict `SOLVED` coverage improved only to about 74–81%;
- successful enabled-minus-disabled controls were usually damping relative speed, but solver reliability failed the mandatory 100% strict-solve requirement;
- baseline replay remained numerically equivalent to the recorded controller and existing acceleration/increment hard limits remained intact.

Conclusion:

```text
LANDING_WINDOW_AWARE_RELATIVE_MPC_COUNTERFACTUAL_NOT_SUPPORTED
```

The envelope remains default-off and is not connected to the ROS node. Accepting `SOLVED_INACCURATE`, relying on fallback, or weakening the 0.15 m/s Landing Window threshold is not authorized.
