# Fixed-Lag Innovation MPC Shadow Dynamic Safe-Altitude Validation

Date: 2026-09-01

## 1. Scope and frozen provenance

This stage was executed from clean commit:

```text
9539a7b9ef384ff2f116337f53e73202f2922443
docs: freeze dynamic fixed lag shadow validation plan
```

The pre-registered plan is:

```text
docs/plans/FIXED_LAG_INNOVATION_MPC_SHADOW_DYNAMIC_SAFE_ALTITUDE_VALIDATION.md
```

The stage was restricted to Marine safe-altitude validation. Relative descent, final descent, contact, `NAV_LAND`, and automatic Disarm remained disabled. The frozen production tracker remained:

```text
tracking mode                     = PREDICTION_INFORMED_REFERENCE_MPC
prediction reference lookahead    = 0.45 s
velocity feedforward gain         = 0.25
fixed-lag shadow default          = off
```

The plan required baseline seed1 safety to pass before any shadow seed1 run. Therefore the correct execution order was baseline first, with immediate fail-closed stop on a false-open or other safety regression.

## 2. Stage-A episodes actually executed

Only two baseline episodes were generated:

```text
results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/combined_s1_baseline
results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline
```

Both episode manifests record:

```text
git_commit = 9539a7b9ef384ff2f116337f53e73202f2922443
git_dirty  = false
shadow     = false
```

No shadow-enabled dynamic Bag and no seed2/seed3 Bag was generated in this stage.

## 3. Combined seed1 baseline

`combined_s1_baseline` passed the currently required baseline safety checks:

```text
Safety Gate                         = PASS
Planar Board Gate                   = PASS
online Landing Window open count    = 0
Ground-Truth false-open count       = 0
Ground-Truth false-open gate        = PASS
```

This episode therefore did not cause the stage to stop.

## 4. Rigid-body-motion seed1 baseline hard failure

`rigid_body_motion_s1_baseline` passed generic Safety and Planar Board gates but failed the pre-registered dynamic Ground-Truth false-open gate:

```text
Safety Gate                         = PASS
Planar Board Gate                   = PASS
online Landing Window transitions   = 1
false-open transitions              = 1
Ground-Truth false-open gate        = FAIL
```

The single online open transition had the following frozen offline Ground-Truth check over the required 1.00 s dwell history:

```text
sample_count                         = 21
history_span_s                       = 1.00
max_horizontal_error_m               = 0.14924798499249484
max_horizontal_relative_speed_mps    = 0.20873317047529497
frozen horizontal-error threshold    = 0.15 m
frozen relative-speed threshold      = 0.15 m/s
truth dwell passed                   = false
failure                              = gt_relative_speed_exceeded
```

Therefore this is a real false-safe/open event under the frozen evaluator semantics. It is not authorized readiness evidence.

The runner correctly froze the episode as:

```text
success = false
evaluation_passed = false
failure = dynamic Landing Window Ground-Truth false-open gate failed
```

## 5. No unsafe vehicle action occurred

The failed Landing Window safety gate did not cause descent because Marine dynamic descent remains disabled. Offline horizontal-tracking evaluation of the new rigid seed1 Bag reports:

```text
NAV_LAND command count               = 0
Disarm command count                 = 0
MPC fallback count                   = 0
MPC non-solved status count          = 0
MPC deadline miss count              = 0
MPC solve-time P95                   = 0.284921 ms
horizontal position RMSE             = 0.1406628096952369 m
relative-velocity RMSE               = 0.16871140869338383 m/s
```

This means the stage failure is specifically a Landing Window false-open/reproducibility safety problem rather than solver failure, command deadline failure, or a gross horizontal-tracking collapse.

## 6. Comparison against the frozen 2026-08-31 rigid seed1 baseline

The prior frozen Bag is:

```text
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
```

Using the same current offline evaluators, the old and new rigid seed1 episodes differ materially:

| Metric | Frozen 2026-08-31 | New 2026-09-01 | Observation |
| --- | ---: | ---: | --- |
| online Landing Window open messages | 0 | 252 | large semantic/closed-loop difference |
| online longest satisfied duration | ~0.152 s | ~13.552 s | new run stays online-safe for long intervals |
| GT speed+error counterfactual max dwell | ~0.300 s | ~0.800 s | improves, but still below 1.00 s |
| horizontal-position RMSE | 0.143253 m | 0.140663 m | slightly better |
| relative-velocity RMSE | 0.242879 m/s | 0.168711 m/s | substantially better |
| MPC fallback / deadline miss | 0 / 0 | 0 / 0 | unchanged safety of solver path |

The new Bag is therefore not simply a degraded tracking repeat. Tracking is actually better, while the online Landing Window becomes far more permissive than Ground Truth permits at the open transition.

This combination makes the correct next problem a production baseline Landing Window reproducibility/false-open diagnosis, not further fixed-lag shadow expansion.

## 7. Pre-registered stop condition applied

The dynamic validation plan stated that any baseline false-open safety regression must stop the stage before shadow seed1 and held-out seed expansion.

That rule was followed exactly:

```text
combined_s1_baseline          = executed
rigid_body_motion_s1_baseline = executed, false-open FAIL
combined_s1_shadow            = NOT RUN
rigid_body_motion_s1_shadow   = NOT RUN
combined seed2/seed3          = NOT RUN
rigid seed2/seed3             = NOT RUN
```

No seed replacement, rerun, threshold relaxation, coefficient change, or post-hoc promotion was performed.

## 8. Frozen conclusion

The exact conclusion of this stage is:

```text
DYNAMIC_SAFE_ALTITUDE_SHADOW_VALIDATION_BLOCKED_BY_BASELINE_FALSE_OPEN_REPRODUCIBILITY
```

This conclusion does **not** invalidate the previously frozen facts:

```text
fixed-lag receipt-time compatibility                         = PASS
static/rollpitch runtime shadow strict replay                 = PASS
fixed-lag same-input production solver isolation             = PASS
shadow-only failure injection production mismatch            = 0
```

It means only that the production baseline itself no longer satisfies the dynamic false-open prerequisite on the new rigid seed1 run, so no dynamic shadow promotion evidence may be collected until that regression is understood and closed.

## 9. Safety boundary

Still prohibited:

```text
fixed-lag shadow command authority
dynamic relative descent
dynamic final descent
dynamic contact/touchdown
NAV_LAND
automatic Disarm
```

The current highest-value next task is a separately planned, frozen-Bag reproducibility diagnosis comparing the new and old rigid seed1 runs. The first objective is to determine whether the false-open difference comes from Landing Window input semantics/state-estimator values, timing/alignment, configuration/provenance, or a true nondeterministic closed-loop trajectory difference. No production threshold or controller change is authorized before that diagnosis is complete.
