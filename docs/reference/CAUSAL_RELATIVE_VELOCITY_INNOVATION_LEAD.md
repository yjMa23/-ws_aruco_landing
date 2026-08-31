# Causal Relative-Velocity Innovation Lead

## 1. Purpose and authorization boundary

This document freezes the theory for the next **offline-only** readiness candidate after the frozen sequential oracle command-history result:

```text
RELATIVE_VELOCITY_NEEDS_MULTI_CYCLE_HISTORY_CORRECTION
```

The sequential oracle result shows that replacing only the current relative-velocity input with physical truth is weak when every control cycle is constrained by the recorded previous command, but becomes strongly useful when the corrected velocity acts coherently over multiple slew-limited cycles. The shortest globally fixed passing diagnostic history was `0.40 s`.

That result does **not** authorize Ground Truth, a fixed `0.40 s` delay compensation, future horizontal velocity, or a production estimator change. It only authorizes testing a causal online-available current-velocity correction.

The first candidate is therefore deliberately minimal:

```text
TargetStateEstimator accepted measurement velocity correction
→ one additional MPC-only velocity lead correction
→ corrected current relative velocity shadow
```

The candidate does not change the public `TargetStateEstimate`, position reference, velocity feedforward, deck acceleration, Landing Window, descent state machine, or any other estimator consumer.

## 2. Existing estimator model

`TargetStateEstimator` uses the six-state constant-velocity Kalman filter

```text
x = [p_N, p_E, p_D, v_N, v_E, v_D]^T
```

in PX4 local NED:

- position: metres;
- velocity: metres per second;
- sample time: seconds in the image/estimator sample-time basis.

For a sample interval `Δt`, the transition is

```text
F(Δt) = [ I  Δt I
          0    I   ]
```

and the position-only observation model is

```text
z_k = H x_k + n_k
H   = [ I  0 ]
```

with the existing horizontal/vertical measurement covariance and white-acceleration process covariance already implemented by `TargetStateEstimator`.

The normal Kalman update is

```text
x^-_k = F_k x^+_{k-1}
P^-_k = F_k P^+_{k-1} F_k^T + Q_k

y_k   = z_k - H x^-_k
S_k   = H P^-_k H^T + R
K_k   = P^-_k H^T S_k^-1

x^+_k = x^-_k + K_k y_k
```

Partitioning the gain into position and velocity rows gives

```text
K_k = [ K_p,k
        K_v,k ]
```

so the accepted measurement contributes the velocity correction

```text
Δv_k = K_v,k y_k
```

and therefore

```text
v^+_k = v^-_k + Δv_k.
```

## 3. Why `Δv_k` is causally observable without Ground Truth

The CV transition has an identity velocity block and no deterministic acceleration input:

```text
v^-_k = v^+_{k-1,internal}
```

between measurement events. A rejected outlier may advance estimator time, but the CV prediction still leaves velocity unchanged. Therefore, for a normal `kUpdated` event, the exact accepted velocity correction is recoverable from estimator replay states as

```text
Δv_k = v^+_k - v_before_update,k.
```

In the frozen replay stream, `v_before_update,k` is the velocity in the latest preceding estimator replay result, including a rejected-outlier prediction result if one occurred. No simulation state is required.

This identity is specific to the current constant-velocity estimator. It must be revisited if the production estimator transition later includes deterministic acceleration or another velocity-changing prediction model.

## 4. Candidate definition

Only horizontal components are considered:

```text
Δv_xy,k = [Δv_N,k, Δv_E,k]^T.
```

For an accepted normal update, define the MPC-only deck-velocity shadow

```text
v_deck,lead,xy = v_deck,KF,xy + Δv_xy,k
```

with fixed lead multiplier

```text
λ_lead = 1.0.
```

No gain sweep is authorized in the first experiment.

At a control cycle with current PX4 horizontal velocity `v_uav,xy`, define

```text
v_rel,lead,xy
= v_deck,lead,xy - v_uav,xy.
```

The existing Relative MPC state

```text
[e_N, e_E, v_rel,N, v_rel,E]
```

is changed only in its last two components for offline C1 replay. All other inputs are identical to baseline.

## 5. Interpretation

The candidate is an **innovation lead**, not a future-velocity predictor.

The filter has already used `Δv_k` once to move `v^-_k` to `v^+_k`. The candidate presents one additional copy of the same fully causal accepted-measurement correction to the MPC-only shadow input:

```text
v_MPC = v^+_k + Δv_k.
```

The hypothesis is not that this is a statistically optimal posterior velocity. The hypothesis is narrower:

> In periodic deck motion, the position-only CV KF current velocity is phase-lagged enough that its latest accepted innovation correction contains useful causal phase-lead direction. Supplying one additional correction only to the slew-limited Relative MPC may move command history toward the physically useful direction earlier, without globally retuning the estimator.

This is specifically motivated by the frozen sequential oracle result and must be judged by frozen-bag evidence, not by theoretical preference.

## 6. Time semantics

Three times are distinct:

1. **image/sample time** — the time passed into `TargetStateEstimator::update`;
2. **measurement receipt time** — when the processed ArUco observation becomes available to the node;
3. **control/replay time** — the current Relative-MPC solve time.

Causality requires:

```text
receipt_time(update) <= control_time.
```

The candidate may use only the latest estimator update event already received by the control time.

The correction is tied to the latest update event and is invalidated when that latest event is not a normal accepted update. For the first offline candidate, the correction age must also satisfy the already-frozen `0.20 s` prediction-informed-reference freshness bound:

```text
0 <= control_time - receipt_time(update) <= 0.20 s.
```

This reuses an existing conservative visual/prediction freshness bound and does not introduce a new tuned timeout.

The `0.40 s` sequential-oracle history is **not** used as a candidate delay or freshness parameter. It is only the pre-registered scoring window over which command-history effects are evaluated.

## 7. Status and fail-closed semantics

The estimator update statuses are:

```text
kInitialized
kUpdated
kReinitialized
kRejectedInvalidInput
kRejectedNonMonotonicTime
kRejectedOutlier
```

The first candidate behaves as follows.

### `kUpdated`

If current and preceding replay estimates are valid and finite, sequence/sample time is monotonic, and correction age is within the freshness bound:

```text
C1 valid = true
Δv_k = v^+_k - v_before_update,k
```

### `kInitialized` / `kReinitialized`

Velocity is reset or lacks a meaningful preceding posterior correction:

```text
C1 valid = false
fallback = baseline estimated relative velocity
```

### rejected update

For invalid input, non-monotonic time, or outlier rejection:

```text
C1 valid = false immediately
fallback = baseline estimated relative velocity
```

The candidate does not keep an older correction across a rejection in the first version.

### stale update

If correction age exceeds `0.20 s`, is negative, or non-finite:

```text
C1 valid = false
fallback = baseline
```

### invalid PX4 UAV velocity

No corrected relative velocity may be formed; the existing Relative-MPC/fallback safety path remains authoritative.

## 8. Safety and data-flow boundary

Allowed online information:

```text
accepted ArUco-derived local-NED position update
TargetStateEstimator update result/history
current TargetStateEstimator velocity
current PX4 UAV horizontal velocity
existing state/receipt timestamps
```

Forbidden candidate inputs:

```text
Gazebo deck Ground Truth
Gazebo UAV Ground Truth
evaluation result
scenario/seed identity
simulation phase
future deck velocity
future deck acceleration
future horizontal position derivative
offline-selected event-specific timing
```

Ground Truth is allowed only for offline evaluation of C1.

The first implementation must remain outside production control. It may not change:

- `TargetStateEstimator::estimate()` output;
- tracking velocity feedforward;
- B1 future-position reference;
- Landing Window reject logic;
- prediction trust horizons;
- descent/contact/touchdown behavior.

## 9. Difference from rejected routes

This candidate is intentionally not a repetition of earlier negative experiments.

### Process-noise sweep

Rejected process-noise changes globally alter KF bandwidth and all posterior states. C1 leaves the production KF unchanged and tests a single causal update correction only in the MPC shadow input.

### Position-history quadratic / direct visual velocity fit

Those routes estimate velocity by differentiating a history of absolute/relative positions. C1 performs no numerical position differentiation and uses the already-computed Kalman innovation velocity correction.

### GNSS velocity fusion / delayed GNSS fusion

C1 uses no GNSS velocity and adds no external sensor timing model.

### Future-position temporal derivative

C1 uses no future-position trajectory and is not a derivative of predicted future positions.

### Memoryless acceleration-direction governor

The rejected governor modifies the MPC output after solving. C1 changes only the current velocity state presented before the existing constrained QP, allowing the normal slew constraints to shape the command over multiple cycles.

## 10. Expected failure modes

The candidate may fail if:

- measurement innovation is dominated by pose noise rather than velocity phase lag;
- the extra correction over-leads at deck velocity reversals;
- accepted updates arrive in bursts and the held correction is temporally inconsistent;
- outlier-gate boundary measurements produce large but technically accepted innovations;
- visual update frequency becomes too low for a `0.20 s` correction lifetime;
- UAV velocity error rather than deck velocity lag dominates the physical relative-velocity error;
- the sequential oracle benefit requires a more accurate velocity history than one extra innovation correction can provide.

No failure may be repaired by an unregistered multiplier sweep in the first experiment.

## 11. Frozen hypothesis and exit condition

The hypothesis is:

```text
H1:
A parameter-free, causal, MPC-only extra copy of the latest accepted KF velocity
innovation correction improves readiness-local relative-velocity direction often enough
for the existing slew-limited Relative MPC to accumulate useful command history.
```

The hypothesis is supported only if the offline build/validation gates in
`CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_BUILD.md` pass. Otherwise the frozen conclusion must be:

```text
INNOVATION_LEAD_RELATIVE_VELOCITY_NOT_SUPPORTED
```

and production remains unchanged.

## 12. 2026-08-31 frozen replay status

The fixed `multiplier=1.0` candidate has now been evaluated on the frozen dynamic six-bag matrix. Estimator replay provenance is exact in `6/6`, candidate availability is `100%`, and worst-episode current relative-velocity P95 improves from `0.3056` to `0.2835 m/s`. However, the fixed `0.40 s` sequential Relative-MPC gate scores `46/46` long-break-tail samples as neutral under the pre-registered `0.005 m/s` threshold; mean one-step true-speed reduction is only `0.002646 m/s`.

Therefore the frozen status is:

```text
INNOVATION_LEAD_RELATIVE_VELOCITY_NOT_SUPPORTED
```

No lead-multiplier sweep or SITL promotion is authorized for C1. Full evidence is in [`../results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_REPLAY.md`](../results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_REPLAY.md).
