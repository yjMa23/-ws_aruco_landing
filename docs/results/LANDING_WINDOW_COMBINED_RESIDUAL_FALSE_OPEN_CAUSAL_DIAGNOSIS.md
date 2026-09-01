# Landing Window Combined Residual False-Open Causal Diagnosis

## 1. Scope

This stage diagnosed the two residual false-opens left by the frozen offline combination:

```text
velocity persistent guard: T_v = 0.20 s
position marker-event envelope: W_env = 0.10 s, diagnostic T_p = 0.30 s
```

Only the existing PRIMARY NEW rigid Bag was used. Ground Truth remained offline-only.

## 2. Frozen residuals

The combined replay contains exactly two residual false-open transitions:

| channel | open time (s) | GT failure |
|---|---:|---|
| position | 1788229566.494 | horizontal error exceeded |
| velocity | 1788229569.144 | relative speed exceeded |

### Position residual

Core 1.00 s dwell:

```text
production horizontal-error max = 0.14733 m
GT horizontal-error max         = 0.18557 m
position-envelope max           = 0.16621 m
candidate availability          = 20/20 = 100%
candidate unsafe evidence       = 6/20 = 30%
persistent veto active          = 0/20
```

Source attribution:

```text
TargetStateEstimator deck-position error median = 0.10396 m
PX4 UAV-position error median                   = 0.05018 m
deck error > UAV error                          = 20/20 = 100%
relative-state reconstruction error median      = 0.00510 m
```

Estimator timing remained healthy:

```text
latest update age median ~= 0.0177 s
receipt-sample age median ~= 0.0120 s
marker age median ~= 0.00006 s
status = updated for 20/20 samples
```

### Velocity residual

Core 1.00 s dwell:

```text
production relative-speed max = 0.12648 m/s
GT relative-speed max         = 0.19437 m/s
fixed-lag candidate max       = 0.15505 m/s
candidate availability        = 20/20 = 100%
candidate unsafe evidence     = 2/20 = 10%
persistent veto active        = 0/20
```

Source attribution:

```text
TargetStateEstimator deck-velocity error median = 0.20406 m/s
PX4 UAV-velocity error median                   = 0.03457 m/s
deck error > UAV error                          = 20/20 = 100%
relative-state reconstruction error median      = 0.00309 m/s
```

Estimator/history timing remained healthy:

```text
latest update age median ~= 0.0190 s
receipt-sample age median ~= 0.0120 s
fixed-lag latest age median ~= 0.0180 s
status = updated for 20/20 samples
```

## 3. Persistence-dropout hypothesis rejected

The pre-registered `GUARD_EVIDENCE_PERSISTENCE_DROPOUT` classification required candidate unsafe evidence in at least `70%` of available samples while the persistent flag remained false.

Observed:

```text
position candidate unsafe fraction = 30%
velocity candidate unsafe fraction = 10%
```

Both candidates were available for `100%` of the scoring dwell, so the issue is not candidate unavailability or timer reset. The candidate state itself often remains falsely safe because it is still derived from / correlated with the same deck-state estimation process.

## 4. Common source attribution

Both residual channels satisfy the frozen deck-dominance rule:

```text
deck error median >= 1.5 * UAV error median
deck error > UAV error in >=70% samples
```

Actual dominance is stronger: `100%` of samples for both residuals.

The production relative-state reconstruction errors are small compared with deck-state errors, showing that the Landing Window is faithfully consuming the recorded estimated states; the dominant problem is upstream deck-state estimation accuracy, not downstream arithmetic or PX4 UAV-state reconstruction.

## 5. Frozen classification

```text
COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR
```

The position and velocity residuals therefore share a common upstream failure family: the TargetStateEstimator deck state can be over-optimistic relative to physical truth even when update status, observation age, marker freshness and fixed-lag history availability are all nominal.

## 6. Implication

Adding more downstream veto timers is no longer the highest-value direction. The next stage should determine **why the accepted marker updates produce a biased/lagged deck state** in these residual phases, and whether a causal estimator-state correction can improve both position and velocity on held-out episodes without destabilizing static/rollpitch behavior.

No estimator tuning is authorized by this diagnosis alone.

## 7. Safety boundary

Still prohibited:

- modifying `0.15 m / 0.15 m/s / 1.00 s` safety thresholds;
- changing `W_env`, `T_p`, `T_v`, or fixed-lag coefficients;
- production Landing Window integration of the candidate guards;
- new dynamic SITL before a separately frozen estimator qualification plan;
- command authority, dynamic descent or contact.
