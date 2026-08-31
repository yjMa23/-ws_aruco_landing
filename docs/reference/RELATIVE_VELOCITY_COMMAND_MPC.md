# Relative Velocity-Command MPC — safe-altitude structural candidate

## Purpose

The current strongest Marine tracker combines a 0.45 s prediction-informed horizontal
position target, a bounded deck-velocity feedforward, a Relative MPC acceleration
feedforward, and PX4's own position/velocity loops. Frozen 6-episode oracle-state replay
shows that replacing the Relative MPC current state and deck acceleration with Ground Truth
only yields a small one-step relative-speed benefit. Therefore the remaining readiness gap
is not primarily an estimator-accuracy problem; the two-layer control architecture itself
must be tested.

This document pre-registers a **ROS-free velocity-command MPC** candidate. It does not
modify descent/contact authorization and must not use Ground Truth online.

## Model

Horizontal deck-relative position is

```text
e = p_deck - p_uav
```

The decision variable is the UAV horizontal velocity command `u_k` sent to PX4. Current
estimated deck velocity `v_D` is held constant over the short MPC horizon because no future
horizontal-velocity trusted horizon exists.

```text
e_{k+1} = e_k + dt * (v_D - u_k)
```

No future deck velocity or acceleration is assumed.

## Cost

For horizon `N`:

```text
J = sum_{k=0}^{N-1} [
      q_e ||e_k||^2
    + q_r ||v_D - u_k||^2
    + r_du ||u_k - u_{k-1}||^2
    ]
    + q_f ||e_N||^2
```

Frozen first candidate parameters:

```text
dt = 0.05 s
N = 20
q_e = 8.0 per axis
q_r = 2.0 per axis
q_f = 16.0 per axis
r_du = 1.0 per axis
|u_x|, |u_y| <= 2.0 m/s
|u_k - u_{k-1}| <= 0.075 m/s per cycle
```

The `0.075 m/s` command-change limit corresponds to `1.5 m/s^2 * 0.05 s`, matching the
existing Relative MPC absolute horizontal acceleration limit. It is not tuned from
Ground Truth.

## Interface semantics

If later authorized for SITL:

- XY `TrajectorySetpoint.position` becomes NaN in this explicit experimental mode only.
- Z position remains the existing safe-altitude target.
- XY `TrajectorySetpoint.velocity` is the first velocity-MPC command.
- Horizontal acceleration feedforward is NaN/disabled.
- Z/yaw, visual handover, safety FSM, Landing Window, Predictive Window, descent guards,
  and touchdown logic remain unchanged.
- Invalid estimator input or failed QP must fall back to the current frozen
  `PREDICTION_INFORMED_REFERENCE_MPC` tracker, not to an unsafe velocity command.
- This mode is forbidden with relative descent or final descent until a separate staged
  authorization is completed.

## ROS-free gate before any SITL wiring

Frozen Marine dynamic bags:

```text
combined seeds 1/2/3
rigid_body_motion seeds 1/2/3
```

The pure C++ QP must satisfy all of the following:

1. strict OSQP `SOLVED` for every replayed WAIT sample;
2. finite command and all hard velocity/command-increment constraints satisfied;
3. deterministic replay for repeated identical input;
4. command continuity P95 per-cycle change <= 0.075 m/s (+ numerical tolerance);
5. compared with the recorded PX4 effective velocity target, the candidate must reduce the
   offline `command - GT deck velocity` worst-episode P95 by at least 15%, with no episode
   P95 regression. Ground Truth is scoring-only.

The last criterion is intentionally only a **counterfactual promotion gate**, not a claim of
closed-loop improvement. Passing it authorizes only combined_s1 + rigid_s1 safe-altitude
SITL.

## SITL seed-1 promotion gate

If the ROS-free gate passes, the first closed-loop experiment must keep all current safety
thresholds unchanged and require:

- Safety 2/2 PASS;
- Planar 2/2 PASS (diagnostic-pairing-only exceptions reported separately);
- dynamic Ground-Truth false-open gate 2/2 PASS;
- no solver fallback / non-solved / deadline miss;
- horizontal RMSE not worse by >10% in either scenario;
- relative-speed RMSE and P95 improve in both scenarios;
- true/GT readiness duration increases in at least one scenario and does not decrease in
  both.

Only then may seeds 2/3 be run. Dynamic descent/contact remains forbidden regardless of
safe-altitude tracking improvement until the frozen 1.0 s truth-gated readiness condition is
actually met.
