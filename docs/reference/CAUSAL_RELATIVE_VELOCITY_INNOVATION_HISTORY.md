# Causal Relative-Velocity Accepted-Innovation History

## 1. Purpose

The frozen dynamic Marine evidence has narrowed the unresolved Landing-Window readiness failure to current horizontal relative-velocity timing/history interacting with the Relative-MPC acceleration slew state.

Two preceding results define the boundary for this candidate:

1. sequential oracle current-relative-velocity replay at a globally fixed `0.40 s` history reaches `91.3%` improving long-break-tail samples with zero solve/command-contract violations;
2. a single extra latest accepted Kalman velocity correction (`C1`, multiplier `1.0`) improves current relative-velocity P95 and direction consistency but produces only `0.002646 m/s` mean one-step true-speed reduction, below the `0.005 m/s` gate.

Therefore the next question is not whether to increase a scalar C1 gain. The question is whether the **causal history of accepted estimator innovations over the already-frozen `0.40 s` interval** carries enough persistent measurement-induced velocity correction to approximate the timing information seen in the oracle upper bound.

This document freezes that hypothesis before any evaluator implementation.

## 2. Non-goals and safety boundary

This candidate is offline/MPC-shadow research only. It does not authorize or change:

- `TargetStateEstimator::estimate()`;
- tracking velocity feedforward;
- B1 prediction-informed position reference;
- Relative-MPC cost/constraints/horizon;
- Landing Window thresholds or dwell;
- Predictive Landing Window authority;
- dynamic descent, final descent, touchdown, `NAV_LAND`, or automatic Disarm.

Forbidden candidate inputs are:

```text
Gazebo deck Ground Truth
Gazebo UAV Ground Truth
evaluator outputs
scenario or seed identity
simulator motion phase
future horizontal deck velocity
future horizontal deck acceleration
future-position temporal derivative
```

Ground Truth may appear only in the offline evaluator for scoring and the oracle upper bound.

## 3. Coordinate and unit contract

All horizontal vectors use PX4 local NED:

```text
x = North
y = East
```

Units:

```text
position          m
velocity          m/s
velocity correction m/s
time              s
```

The current Relative-MPC relative velocity is:

```text
v_rel,k = v_deck,k - v_uav,k
```

No ENU/NED sign conversion is introduced inside this candidate; it consumes the same already-aligned TargetStateEstimator and PX4 local-velocity quantities used by production Relative MPC.

## 4. Existing TargetStateEstimator equations

The estimator state is:

```text
x_k = [p_N, p_E, p_D, v_N, v_E, v_D]^T
```

with a constant-velocity transition:

```text
x^-_k = F_k x^+_{k-1}

F_k = [ I  Δt I
        0    I  ]
```

The position-only measurement is:

```text
z_k = H x_k + n_k
H   = [I 0]
```

For a normally accepted update:

```text
y_k   = z_k - H x^-_k
S_k   = H P^-_k H^T + R
K_k   = P^-_k H^T S_k^-1
x^+_k = x^-_k + K_k y_k
```

The horizontal measurement-induced velocity correction is:

```text
Δv_k = K_v,k y_k
```

where `K_v,k` is the horizontal velocity block of the Kalman gain.

Because the CV prediction leaves velocity unchanged between normal updates:

```text
v^-_k = v^+_{k-1}
```

and therefore, on a continuous normal update sequence:

```text
Δv_k = v^+_k - v^+_{k-1}
```

This is exactly the same causal quantity reconstructed by the already-validated C1 replay evaluator.

## 5. Why use innovation history instead of a multiplier

C1 tested:

```text
v_deck,C1,k = v^+_k + Δv_k
```

and was rejected. Its accepted correction P95 was only about `0.033–0.036 m/s`, while the oracle current-relative-velocity gap near readiness breaks is much larger.

A gain sweep such as:

```text
v^+_k + α Δv_k
```

is explicitly prohibited because `α` would be selected after observing the frozen six-bag results and would not answer whether the estimator's own recent causal correction history contains the missing information.

Instead, the new candidate uses a history length fixed **before this experiment** by the independent sequential oracle result:

```text
W = 0.40 s
```

No `0.20/0.60 s` history sweep is permitted.

## 6. Fixed candidate definition

Let `J_k` be all normally accepted estimator update events whose rosbag receipt times satisfy:

```text
t_k - W < t_j <= t_k
W = 0.40 s
```

For a continuous valid history, define the cumulative accepted velocity correction:

```text
Δv_hist,k = Σ_{j ∈ J_k} Δv_j
```

The fixed candidate deck velocity is:

```text
v_deck,hist,k = v^+_k + Δv_hist,k
```

and the MPC-only relative velocity shadow is:

```text
v_rel,hist,k = v_deck,hist,k - v_uav,k
```

All corrections use unit weight. There is:

```text
no multiplier
no decay coefficient
no learned weight
no seed/scenario branch
no adaptive history length
```

The candidate changes only the current relative-velocity input presented to the offline Relative-MPC replay. Position error, current deck acceleration, deck velocity field used elsewhere by the QP, B1 reference, previous-control constraint, horizon, cost, and solver remain baseline.

## 7. Interpretation of the cumulative correction

`Δv_hist,k` is not claimed to be an unbiased physical velocity estimate. It is a causal de-lag shadow formed from the estimator's own measurement-induced changes.

Within a pure CV predictor, repeated measurement innovations are the mechanism by which the posterior velocity catches up to curved/periodic target motion. Summing those corrections over the independently frozen readiness-relevant history interval asks:

> If the last `0.40 s` of measurement evidence has persistently pushed the CV velocity in one direction, does one additional cumulative application of exactly that evidence move the MPC current relative velocity toward the physically useful phase soon enough for slew-limited commands to build the correct history?

This is deliberately a diagnostic correction rather than a new physical motion model.

## 8. Dual time semantics

Two time domains must remain separate.

### 8.1 Estimator sample time

The replay payload contains the image/estimator sample time used by `TargetStateEstimator::update()`.

It is used to validate:

```text
strictly increasing estimator sample sequence
reinitialize/non-monotonic semantics
```

### 8.2 Rosbag receipt time

Cross-topic causal matching uses the actual rosbag message timestamp recorded for `/landing/target_state_estimator/replay_provenance/update`.

The C1 implementation discovered that the payload's internal receipt field is a simulation-relative clock while bag timestamps are epoch-based. These clocks must never be mixed for topic alignment.

History membership and correction freshness therefore use:

```text
replay_event.bag_time_s
```

not the payload receipt field.

## 9. Continuity and fail-closed contract

The history candidate is valid only if every condition below holds.

### 9.1 Latest event

The latest event at or before the control cycle must be:

```text
status = kUpdated
estimate valid and finite
bag receipt age in [0, 0.20 s]
```

### 9.2 Full history coverage

The continuous accepted segment must extend at least to:

```text
t_k - 0.40 s
```

A candidate is not formed immediately after initialization/reset; baseline is used until a complete history interval is available.

### 9.3 Discontinuity reset

Any of the following breaks continuity and clears the accumulated history:

```text
sequence gap or duplicate
non-monotonic sample time
kInitialized
kReinitialized
kRejectedInvalidInput
kRejectedNonMonotonicTime
kRejectedOutlier
malformed replay row
non-finite estimate/correction
```

The candidate may become valid again only after a new uninterrupted `0.40 s` accepted history has accumulated.

### 9.4 No held stale correction

If the latest accepted event becomes older than `0.20 s`, the candidate fails closed to baseline even if an older `0.40 s` window could mathematically be summed.

## 10. Difference from previous rejected routes

### 10.1 C1 single innovation lead

C1 applies only the latest `Δv_k`. The new candidate applies the unit-weight sum of the full fixed causal correction history. It does not tune C1's multiplier.

### 10.2 Process-noise tuning

Changing process noise globally changes the Kalman bandwidth, covariance, posterior state, and every estimator consumer. Innovation history leaves production estimator state unchanged and creates an MPC-only shadow.

### 10.3 Position-fit / constant-acceleration prediction

The candidate does not fit position history, differentiate positions, estimate acceleration, or extrapolate future velocity.

### 10.4 Direct visual velocity

No finite-difference ArUco velocity is constructed. Only the existing Kalman measurement-induced velocity corrections are used.

### 10.5 GNSS fusion

No GNSS velocity or additional sensor timing model is introduced.

### 10.6 Sequential oracle replay

The oracle replay uses physical current relative velocity and is only an upper bound. Innovation history is fully causal and uses no physical truth.

## 11. Expected failure modes

The candidate may fail because:

- measurement noise corrections accumulate instead of canceling;
- periodic reversals make a `0.40 s` cumulative correction over-lead near phase change;
- accepted outlier-boundary measurements create a large history bias;
- low camera rate gives too few corrections to reconstruct the missing phase;
- frequent reject/reset events make full `0.40 s` coverage unavailable;
- the physical gap is not representable as measurement-induced CV correction history;
- UAV velocity error or PX4 plant dynamics dominate after the estimator correction;
- summing corrections double-counts information already present in the posterior velocity more strongly than the readiness benefit permits.

No failure may be repaired by changing `W`, adding a scalar multiplier, fitting event-specific weights, or selecting different settings by seed/scenario on the frozen matrix.

## 12. Frozen hypothesis

The hypothesis is:

```text
A unit-weight sum of accepted TargetStateEstimator horizontal velocity corrections over
the independently frozen 0.40 s history provides enough causal current-relative-velocity
de-lag for the existing slew-limited Relative MPC to materially improve readiness-local
true relative-speed behavior, without changing the production estimator or using future
horizontal twist.
```

The hypothesis is judged only by the gates in [`../guides/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_BUILD.md`](../guides/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_BUILD.md).

If those gates fail, the mandatory conclusion is:

```text
INNOVATION_HISTORY_RELATIVE_VELOCITY_NOT_SUPPORTED
```

and no history-window/weight/multiplier sweep is authorized.

## 13. 2026-08-31 frozen replay status

The fixed unit-weight `0.40 s` candidate has now been evaluated on the frozen dynamic six-bag matrix. Provenance and availability pass, and the candidate produces meaningful control leverage, but it fails three independent pre-registered gates: improving coverage=`67.39% < 70%`, worsening coverage=`15.22% > 15%`, and worst-episode current relative-velocity P95 ratio=`1.1467 > 1.10`.

The frozen status is therefore:

```text
INNOVATION_HISTORY_RELATIVE_VELOCITY_NOT_SUPPORTED
```

No window/weight/multiplier sweep or SITL promotion is authorized. Full evidence is in [`../results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_REPLAY.md`](../results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_REPLAY.md).
