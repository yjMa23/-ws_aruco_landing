# Causal Relative-Velocity Innovation Lead — Frozen Replay

## 1. Scope

This result evaluates the first fixed causal current-relative-velocity correction defined in:

- [`../reference/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD.md`](../reference/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD.md)
- [`../guides/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_BUILD.md`](../guides/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_BUILD.md)

The evaluator is:

```text
scripts/analyze_causal_relative_velocity_innovation_lead.py
```

The evidence is the same frozen Marine dynamic six-bag matrix:

```text
combined_s1 / combined_s2 / combined_s3
rigid_body_motion_s1 / rigid_body_motion_s2 / rigid_body_motion_s3
```

No SITL was rerun. No production estimator/controller parameter, ROS topic, Landing Window threshold, descent state, touchdown path, `NAV_LAND`, or Disarm behavior was changed.

Ground Truth is used only for offline physical scoring and the O1 oracle upper bound. It never enters C1.

## 2. Fixed candidate

The production TargetStateEstimator is a position-only constant-velocity Kalman filter. For a normal accepted `kUpdated` measurement, CV prediction does not change velocity, so the posterior horizontal velocity change is the Kalman velocity correction:

```text
Δv_k = v^+_k - v^+_{k-1,predicted}
```

Because CV prediction preserves velocity between accepted updates, the replay stream permits the same correction to be reconstructed from consecutive internal velocity states when the status/time contract is valid.

The fixed candidate is:

```text
B0:
  v_rel = v_deck,KF - v_uav

C1:
  v_deck,lead = v_deck,KF + Δv_k
  v_rel,lead  = v_deck,lead - v_uav
  lead multiplier = 1.0

O1:
  physical current relative velocity oracle upper bound
```

C1 is allowed only when the latest replay event is a finite, monotonic, normally accepted `kUpdated` event and its rosbag receipt age is `<= 0.20 s`. Initialized, reinitialized, rejected, stale, malformed, nonfinite, or causally future events fail closed to B0.

The `0.40 s` interval used in the sequential MPC evaluation comes from the previously frozen command-history upper bound. It is a scoring window, not a production delay parameter.

## 3. Time-basis correction discovered during implementation

The replay-provenance payload contains an internal simulation receipt/sample time, while rosbag message timestamps are epoch-based receipt timestamps. Cross-topic control/replay matching must therefore use the **rosbag timestamp recorded for the replay message**, not payload field 1.

Using the payload receipt field as if it were the rosbag clock incorrectly paired nearly every control sample with the final estimator event and produced an artificial `~0.77 m/s` provenance error. After using one common rosbag receipt-time basis, the six-bag estimator-velocity replay provenance error is exactly zero.

This correction is part of the evaluator contract and is covered by unit tests; it is not a controller change.

## 4. Pre-registered gates

C1 could be promoted only if all conditions passed:

```text
6/6 replay finite = PASS
Ground Truth/controller leakage = 0
strict solve failures = 0
command-contract violations = 0
SC1 long-break-tail improving fraction >= 70%
worsening fraction <= 15%
mean one-step true-speed reduction >= 0.005 m/s
at least 4/5 qualifying episodes have positive mean effect
C1 worst-episode current relative-velocity P95 <= 1.10 * B0 P95
```

No lead multiplier sweep was allowed after observing the result.

## 5. Estimator-level result

Estimator replay provenance passes in all six episodes. Candidate availability is `100%` over all `3588` scored WAIT samples and `100%` over every available long-speed-break tail sample.

| Episode | provenance | C1 availability | B0 rel-vel P95 (m/s) | C1 rel-vel P95 (m/s) | B0 tail direction cosine mean | C1 tail direction cosine mean | correction P95 (m/s) | correction age P95 (s) |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| combined s1 | PASS | 100% | 0.2916 | 0.2667 | 0.503 | 0.679 | 0.0344 | 0.0321 |
| combined s2 | PASS | 100% | 0.2669 | 0.2481 | 0.528 | 0.563 | 0.0334 | 0.0324 |
| combined s3 | PASS | 100% | 0.2772 | 0.2508 | 0.028 | 0.375 | 0.0354 | 0.0320 |
| rigid s1 | PASS | 100% | 0.3056 | 0.2835 | N/A | N/A | 0.0358 | 0.0327 |
| rigid s2 | PASS | 100% | 0.2777 | 0.2577 | 0.391 | 0.599 | 0.0352 | 0.0328 |
| rigid s3 | PASS | 100% | 0.2988 | 0.2767 | -0.168 | 0.065 | 0.0341 | 0.0319 |

Aggregate worst-episode relative-velocity P95:

```text
B0 = 0.305583 m/s
C1 = 0.283502 m/s
C1 / B0 = 0.92774
```

So C1 improves the worst episode by about `7.2%` and easily passes the `<= 1.10 × B0` material-regression guard. The direction-cosine result also moves toward physical relative velocity in every episode that has a qualifying long-break tail.

The correction magnitude is nevertheless small: episode correction P95 is only about `0.033–0.036 m/s`.

## 6. Sequential Relative-MPC result

For the fixed `0.40 s` history window, each variant propagates its own solved first control as the next Relative-MPC previous-control state while all recorded physical/reference state trajectories remain frozen.

### 6.1 B0 provenance

```text
11 / 11 events available
46 tail samples scored
solve failures = 0
command-contract violations = 0
improving >0.005 m/s = 0%
worsening >0.005 m/s = 0%
```

B0 behaves as numerical replay provenance and remains essentially neutral, as expected.

### 6.2 C1 innovation lead

```text
11 / 11 events available
46 tail samples scored
solve failures = 0
command-contract violations = 0
improving >0.005 m/s = 0 / 46 = 0%
worsening >0.005 m/s = 0 / 46 = 0%
neutral = 46 / 46 = 100%
mean one-step true-speed reduction = 0.002646 m/s
mean control-delta projection along true v_rel = +0.05681 m/s^2
positive episode-level mean effect = 5 / 5 qualifying episodes
```

Per-episode C1 mean one-step reductions are all positive:

```text
combined_s1          0.003287 m/s
combined_s2          0.001507 m/s
combined_s3          0.001686 m/s
rigid_body_motion_s2 0.004217 m/s
rigid_body_motion_s3 0.002361 m/s
```

C1 therefore has the correct average direction, but not enough magnitude to cross the pre-registered `0.005 m/s` per-sample improvement threshold or the required aggregate mean.

### 6.3 O1 oracle upper bound

The identical sequential evaluator with oracle current relative velocity remains strong:

```text
improving = 91.3%
worsening = 2.2%
mean one-step true-speed reduction = 0.023729 m/s
positive episode-level effect = 5 / 5
solve failures = 0
command-contract violations = 0
```

This confirms that the evaluator and command-history mechanism retain enough causal leverage; C1 fails because its causal correction is too weak, not because the frozen scoring path is insensitive.

## 7. Frozen conclusion

```text
INNOVATION_LEAD_RELATIVE_VELOCITY_NOT_SUPPORTED
```

The result is intentionally more specific than “innovation is useless”:

- one extra accepted KF velocity correction improves current relative-velocity estimation and tail direction consistency;
- it does not create a material safety regression;
- it preserves strict Relative-MPC solve and command constraints;
- but its `~0.03–0.04 m/s` correction scale is insufficient to reproduce the multi-cycle oracle command-history effect needed near readiness breaks.

Therefore:

- do **not** add a production C1 shadow channel;
- do **not** tune `lead multiplier` on the frozen six bags;
- do **not** run SITL for C1;
- keep dynamic descent locked;
- preserve C1 as a negative/ablation result.

## 8. Next question

The next admissible question is whether a **causal history of accepted estimator innovations**, rather than a scalar multiplier on only the latest correction, can reconstruct enough of the missing current relative-velocity timing information.

That next candidate must be specified theoretically before implementation. Its history length must come from the already frozen `0.40 s` sequential oracle evidence, not from a new seed-dependent sweep. It must remain MPC-only/offline first, fail closed across rejected or discontinuous estimator updates, and must not introduce Ground Truth or unauthorized future horizontal twist.
