# Capture-Phase Relative MPC Velocity Weight

## Motivation

The current truth-gated safe-altitude baseline uses `PREDICTION_INFORMED_REFERENCE_MPC`, prediction lookahead 0.45 s and velocity feedforward gain 0.25. It improves dynamic tracking substantially but still does not produce a true 1.00 s Landing Window dwell.

Two prior results constrain the next candidate:

- globally scaling Relative MPC velocity-state weights by 2x/4x degrades tracking and readiness, so a global retune is rejected;
- B1 future-reference lead is usually *helping* relative-velocity damping at long readiness-break events, so tapering B1 toward B0 near the window is not supported.

The remaining question is whether stronger relative-velocity weighting is useful only after the vehicle has already entered the instantaneous Landing Window envelope.

## Candidate semantics

Keep the current scale-1 Relative MPC for ordinary tracking. A future production experiment may instantiate a second MPC with only the relative-velocity state weights doubled:

```text
stage weights:    [8, 8, 2, 2] -> [8, 8, 4, 4]
terminal weights: [16,16,4,4] -> [16,16,8,8]
```

All model matrices, control weights, deck-acceleration disturbance, acceleration limits, increment limits, solver settings, B1 reference, velocity feedforward gain and Landing Window thresholds remain unchanged.

The candidate may only be activated during a future **capture phase**, never globally. Initial capture eligibility is the existing instantaneous Reactive Landing Window condition `reject_mask == 0`; the frozen 1.00 s dwell remains the authorization requirement and is not shortened.

## ROS-free counterfactual gate

Before any node/state-machine change, replay the persistent dynamic six bags on samples where the recorded online `window_reject_reasons == 0`.

Compare the historical scale-1 QP against a scale-2-velocity-weight QP using identical recorded current state, deck velocity/acceleration and previous control.

Required gates:

1. scale-1 replay P95 first-control error <= 0.03 m/s^2 and max <= 0.10 m/s^2;
2. scale-2 strict `SOLVED` on 100% of paired capture samples;
3. enabled-minus-baseline acceleration projected along true `v_rel = v_deck-v_uav` is damping in at least 65% of eligible samples and anti-damping in at most 15%;
4. mean projection improvement is positive;
5. existing acceleration and increment hard constraints remain unchanged.

Failure of any gate freezes this candidate before ROS wiring.

## Closed-loop gate if counterfactual passes

First run only Marine combined seed1 and rigid_body_motion seed1 at safe altitude. Activation must be hysteretic/stateful and must never authorize descent by itself.

Required before held-out seeds:

- Safety 2/2 PASS;
- substantive Planar gates pass;
- GT false-open gate 2/2 PASS;
- MPC fallback/non-solved/deadline miss all zero;
- horizontal RMSE no worse than 10% versus the persistent gain=0.25 baseline;
- relative-speed RMSE/P95 improve in both scenarios;
- longest online or GT true readiness increases in at least one scenario without both decreasing;
- no descent/contact state is entered.

No scenario-specific gain, threshold or seed-specific tuning is authorized.
