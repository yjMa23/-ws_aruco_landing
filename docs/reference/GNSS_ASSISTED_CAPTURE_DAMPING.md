# GNSS-Assisted Capture Damping

## Scope

This is a default-disabled, safe-altitude-only experiment layered on the frozen
`PREDICTION_INFORMED_REFERENCE_MPC` baseline. It does **not** change Reactive Landing
Window thresholds, the 1.00 s dwell, prediction lookahead, Relative MPC weights, PX4
gains, descent logic, contact logic, or touchdown authorization.

The purpose is narrow: when the online Reactive Landing Window has no instantaneous
reject reason but has not yet completed its 1.00 s dwell, add a small velocity-setpoint
correction using an independent current deck-velocity source instead of a derivative of
visual position.

## Frozen candidate

The candidate is enabled only when all conditions hold:

```text
tracking mode == PREDICTION_INFORMED_REFERENCE_MPC
state == WAIT_LANDING_WINDOW
landing_window_result is valid
landing_window_result.reject_reasons == 0
fresh deck GNSS velocity is available
fresh PX4 UAV horizontal velocity is available
||v_deck,GNSS - v_uav|| <= 0.20 m/s
```

The additional horizontal velocity command is

```text
delta_v = 0.25 * (v_deck,GNSS - v_uav)
||delta_v|| <= 0.05 m/s
```

The combined horizontal velocity feedforward is then limited by the existing absolute
feedforward limit. The extra 0.05 m/s bound also limits an entry/exit step to the existing
1.0 m/s^2 feedforward slew equivalent at the 20 Hz control rate.

The 0.20 m/s activation bound is **not** a Landing Window relaxation. The Landing Window
entry threshold remains 0.15 m/s. The 0.20 value only ensures that the fixed 0.25 gain can
never request more than the pre-registered 0.05 m/s extra command.

If GNSS is stale/unavailable, the assist is inactive and the frozen B1+Relative-MPC
controller continues unchanged. Ground Truth never enters online control.

## Frozen-bag direction gate

Using the persistent six dynamic truth-gated bags and ideal GNSS only as the existing
simulated sensor source, the candidate was evaluated only on recorded `reject_mask == 0`
samples additionally satisfying GNSS relative speed <= 0.20 m/s.

Across all six episodes:

```text
eligible fraction of zero-reject samples: 65.8% to 78.7%
assisting direction fraction: 98.3% to 100.0%
opposing direction fraction: 0.0% in all episodes
maximum extra command: 0.0492 to 0.0498 m/s
```

Therefore the candidate passes the pre-SITL direction/magnitude gate.

## SITL promotion gate

Only combined_s1 and rigid_body_motion_s1 may be run first. Promotion requires:

- Safety Gate PASS in both episodes;
- Planar substantive gates PASS in both episodes;
- dynamic GT false-open gate PASS in both episodes;
- Relative MPC strict solve/fallback behavior unchanged;
- horizontal RMSE must not regress by more than 10% versus the persistent gain=0.25 baseline;
- relative-speed RMSE and P95 must improve in both episodes;
- online or GT true readiness must increase in at least one episode without decreasing in both.

No descent, final descent, touchdown, `NAV_LAND`, or auto-disarm may be enabled during
this experiment.

## Seed-1 SITL result

The candidate passed Safety, Planar and GT false-open gates in combined_s1 and
rigid_body_motion_s1, but failed the pre-registered tracking promotion gate.

```text
combined: horizontal RMSE 0.158 -> 0.167 m
combined: relative-speed RMSE/P95 0.264/0.439 -> 0.271/0.465 m/s
rigid:    horizontal RMSE 0.156 -> 0.228 m
rigid:    relative-speed RMSE/P95 0.278/0.482 -> 0.337/0.812 m/s
```

Online maximum zero-reject duration increased to about 0.648 s in both runs, but the
large rigid-body tracking/tail regression is disqualifying. The candidate is therefore
not expanded to held-out seeds and remains default-disabled.

Frozen conclusion:

```text
GNSS_ASSISTED_CAPTURE_DAMPING_NOT_SUPPORTED
```
