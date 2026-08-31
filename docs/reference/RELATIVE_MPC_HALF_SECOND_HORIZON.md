# Relative MPC 0.5 s Horizon A/B

## Motivation

The frozen production Relative MPC uses `dt=0.05 s` and `horizon_steps=20`, so its
internal constant-acceleration deck model is propagated for 1.0 s. Independent frozen
prediction evidence supports horizontal deck position only to about 0.55 s, while
future horizontal velocity has no trusted horizon. Multiple closed-loop diagnostics
also show that simple global model corrections and fixed delay models do not generalize.

This experiment therefore tests one evidence-based structural change only:

```text
sample period: 0.05 s (unchanged)
horizon steps: 20 -> 10
horizon duration: 1.00 -> 0.50 s
```

Everything else stays frozen:

- tracking mode `PREDICTION_INFORMED_REFERENCE_MPC`;
- prediction-informed position lookahead `0.45 s`;
- velocity feedforward gain `0.25`;
- Relative MPC weights and terminal weights;
- acceleration limit `1.5 m/s^2`;
- acceleration increment limit `0.25 m/s^2/cycle`;
- acceleration feedforward scale `1.0`;
- deck-acceleration disturbance scale `1.0`;
- PX4 gains and 20 Hz controller rate;
- Reactive Landing Window thresholds and 1.00 s dwell.

No future horizontal velocity/acceleration is introduced.

## Seed-1 promotion gate

Run only combined_s1 and rigid_body_motion_s1 at 7 m safe altitude first. Promotion to
held-out seeds requires:

- Safety PASS in both episodes;
- substantive Planar gates PASS in both episodes;
- GT false-open gate PASS in both episodes;
- Relative MPC fallback=0 and non-solved status count=0;
- horizontal RMSE must not regress by more than 10% in either episode;
- relative-speed RMSE and P95 must improve in both episodes;
- online or GT true readiness must increase in at least one episode without decreasing
  in both.

The 0.5 s horizon is the only horizon candidate in this experiment. No horizon sweep is allowed.

## Seed-1 horizon-only diagnosis

The horizon-only run failed the GT false-open safety gate, so it is not promotable as-is.
However, offline GT diagnosis showed a useful structural split:

```text
combined: GT speed-only continuous-safe duration = 1.05 s
rigid:    GT speed-only continuous-safe duration = 1.60 s
combined/rigid GT speed+position duration = about 0.70 s
```

Thus the shorter horizon improved true speed continuity but weakened position closure.
The only follow-up candidate is therefore an **integrated-cost-equivalent position compensation**:

```text
horizon steps = 10
position state weight scale = 2.0
position terminal weight scale = 2.0
velocity/control weights = unchanged
```

Halving the number of stages approximately halves accumulated position cost; multiplying only
position weights by two restores the original accumulated position emphasis while retaining the
0.5 s model-propagation horizon. This is not a parameter sweep. No other position-weight scale is
allowed from the seed-1 result.

The same Safety, Planar, GT false-open, solver, tracking and readiness promotion gates remain in
force.

Dynamic descent, final descent, touchdown, `NAV_LAND` and auto-disarm remain forbidden.
