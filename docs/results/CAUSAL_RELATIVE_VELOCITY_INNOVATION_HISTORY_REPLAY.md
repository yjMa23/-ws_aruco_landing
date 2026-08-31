# Causal Relative-Velocity Accepted-Innovation History — Frozen Replay

## 1. Scope

This experiment evaluates the fixed accepted-innovation-history candidate defined by:

- [`../reference/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY.md`](../reference/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY.md)
- [`../guides/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_BUILD.md`](../guides/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_BUILD.md)

The evaluator is:

```text
scripts/analyze_causal_relative_velocity_innovation_history.py
```

It uses the same frozen Marine dynamic six-bag matrix and the existing ROS-free production RelativeMpcController helper. No SITL was rerun and no production estimator/controller/parameter/topic was modified.

Ground Truth is used only for offline physical scoring and the oracle relative-velocity upper bound.

## 2. Fixed candidate

The history window was frozen before implementation from the shortest globally passing sequential oracle window:

```text
W = 0.40 s
```

For accepted normal TargetStateEstimator updates:

```text
Δv_j = measurement-induced KF horizontal velocity correction
```

The candidate is:

```text
Δv_hist,k = Σ Δv_j,  t_k - 0.40 s < t_j <= t_k
v_rel,hist,k = v_rel,production,k + Δv_hist,k
```

Every event has unit weight. There is no history-window, weight, multiplier, seed, scenario, or event-specific tuning.

History fails closed to baseline unless the latest event is finite `kUpdated`, rosbag receipt age is `<=0.20 s`, and one uninterrupted normal-update segment covers the complete previous `0.40 s`. Any reset/reinitialize/rejected/non-monotonic/discontinuous event clears continuity.

## 3. Pre-registered gates

Promotion required all of:

```text
6/6 replay finite = PASS
Ground Truth/controller leakage = 0
future horizontal twist usage = 0
all qualifying events history-available = PASS
strict solve failures = 0
command-contract violations = 0
long-break-tail improving fraction >= 70%
worsening fraction <= 15%
mean one-step true-speed reduction >= 0.005 m/s
at least 4/5 qualifying episode mean effects positive
candidate worst-episode current relative-velocity P95 <= 1.10 * baseline P95
```

Failure freezes `INNOVATION_HISTORY_RELATIVE_VELOCITY_NOT_SUPPORTED`; no post-hoc history/weight sweep is allowed.

## 4. Replay/provenance and availability

Estimator replay provenance passes in all six episodes. Across all `3588` WAIT samples:

```text
candidate availability = 100%
long-speed-break-tail availability = 100%
```

All `11/11` qualifying sequential events have a complete valid history window.

The typical `0.40 s` history contains `12` accepted updates. The cumulative correction is much larger than C1's single correction:

| Episode | history correction P95 (m/s) | median accepted updates |
|---|---:|---:|
| combined s1 | 0.3773 | 12 |
| combined s2 | 0.3718 | 12 |
| combined s3 | 0.3932 | 12 |
| rigid s1 | 0.3934 | 12 |
| rigid s2 | 0.3809 | 12 |
| rigid s3 | 0.3801 | 12 |

For comparison, C1 single-correction P95 was only about `0.033–0.036 m/s`.

## 5. Current relative-velocity result

| Episode | B0 rel-vel P95 (m/s) | history rel-vel P95 (m/s) | B0 tail direction cosine mean | history tail direction cosine mean |
|---|---:|---:|---:|---:|
| combined s1 | 0.2916 | 0.3005 | 0.503 | 0.821 |
| combined s2 | 0.2669 | 0.2857 | 0.528 | 0.495 |
| combined s3 | 0.2772 | 0.3050 | 0.028 | 0.747 |
| rigid s1 | 0.3056 | 0.3504 | N/A | N/A |
| rigid s2 | 0.2777 | 0.3093 | 0.391 | 0.864 |
| rigid s3 | 0.2988 | 0.3144 | -0.168 | 0.816 |

Aggregate conservative worst-episode P95:

```text
baseline = 0.305583 m/s
candidate = 0.350425 m/s
candidate / baseline = 1.14674
required <= 1.10
```

Therefore the material-regression guard fails.

The history sum substantially improves readiness-tail direction consistency in four of five scored episodes, but its magnitude over-corrects the full current relative-velocity distribution. `combined_s2` also shows that direction improvement is not universal.

## 6. Sequential Relative-MPC result

The fixed `0.40 s` sequential replay propagates each variant's own solved first control while keeping recorded state/reference/physical trajectories frozen.

### 6.1 Innovation-history candidate

```text
qualifying events = 11 / 11 available
scored tail samples = 46
strict solve failures = 0
command-contract violations = 0
improving >0.005 m/s = 67.39%
worsening >0.005 m/s = 15.22%
neutral = 17.39%
mean one-step true-speed reduction = 0.010871 m/s
mean control-delta projection along true v_rel = +0.30247 m/s^2
positive episode-level mean effect = 5 / 5
```

Per-episode mean one-step reductions:

```text
combined_s1          +0.007362 m/s
combined_s2          +0.002608 m/s
combined_s3          +0.010068 m/s
rigid_body_motion_s2 +0.019150 m/s
rigid_body_motion_s3 +0.030773 m/s
```

The candidate clearly has more causal control leverage than C1: C1 had `0%` samples above the `0.005 m/s` improvement threshold and mean reduction `0.002646 m/s`. However, the fixed history candidate still misses both coverage tails:

```text
67.39% < required 70% improving
15.22% > allowed 15% worsening
```

and independently fails the estimator-level P95 guard.

### 6.2 Oracle upper bound

The same replay with physical current relative velocity remains:

```text
improving = 91.30%
worsening = 2.17%
mean one-step true-speed reduction = 0.023729 m/s
positive episode-level effect = 5 / 5
solve/command-contract violations = 0
```

The remaining gap is therefore not a lack of Relative-MPC sensitivity.

### 6.3 Verification

The frozen implementation was revalidated without changing the evidence set or thresholds:

```text
python unit suite: 12 tests, all PASS
repository regression: 471 tests, 0 errors, 0 failures, 0 skipped
six-bag replay conclusion: INNOVATION_HISTORY_RELATIVE_VELOCITY_NOT_SUPPORTED
```

The targeted unit suite explicitly covers history-window membership, full-history coverage, exact freshness boundary, initialized/reinitialized resets, every rejected status, nonfinite fail-closed behavior, non-monotonic sample time, future-event exclusion, sequence-gap rejection, candidate channel isolation, sequential previous-control propagation, and promotion-gate selection.

## 7. Frozen conclusion

```text
INNOVATION_HISTORY_RELATIVE_VELOCITY_NOT_SUPPORTED
```

The result is close to some command-level thresholds but fails three independent pre-registered gates:

1. improving coverage is below `70%`;
2. worsening coverage is above `15%`;
3. worst-episode current relative-velocity P95 regresses by about `14.7%`, exceeding the permitted `10%` material-regression envelope.

Consequently:

- do **not** change the `0.40 s` window after seeing this result;
- do **not** tune per-event weights or add a history multiplier on the frozen six bags;
- do **not** add a production shadow or run SITL for this candidate;
- keep dynamic descent locked;
- preserve the result as a negative/ablation result.

## 8. Causal interpretation and next question

The sequence of frozen experiments now brackets the missing correction magnitude:

```text
single latest correction (C1): too weak
unit-weight sum of all 0.40 s corrections: too strong/noisy
oracle current relative velocity: strongly effective
```

This supports one final estimator-history question before leaving the route: can a **low-dimensional causal fixed-lag reconstruction with weights identified only on design seeds and frozen before held-out seeds** shape the same `0.40 s` innovation evidence without post-hoc tuning on the evaluation episodes?

That next model must be defined theoretically before implementation and must use explicit design/held-out separation. If held-out validation fails, the project should stop additive/history estimator correction work and return to reference/plant closed-loop structure rather than continue estimator parameter search.
