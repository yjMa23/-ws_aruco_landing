# Readiness-Local Relative-MPC Oracle Input Decomposition

## 1. Scope

This stage tests whether one current Relative-MPC input channel is sufficient to explain the dynamic readiness break before designing another estimator or controller modification.

Implementation:

```text
scripts/analyze_readiness_relative_mpc_oracle_decomposition.py
```

The frozen Marine dynamic six-bag matrix is reused. The production ROS-free `RelativeMpcController` helper, horizon, costs, constraints, zero relative-position objective, and recorded previous-control slew state are unchanged.

Ground Truth is used **offline only** for oracle substitutions and physical scoring. No Ground Truth, future horizontal twist, new estimator output, or new controller mode enters production.

## 2. Fixed decomposition

At the same recorded control times:

```text
E0  ESTIMATED_REPLAY
O1  ORACLE_RELATIVE_VELOCITY_ONLY
O2  ORACLE_POSITION_ONLY
O3  ORACLE_DECK_ACCELERATION_ONLY
O4  ORACLE_RELATIVE_STATE
O5  FULL_CURRENT_ORACLE_UPPER_BOUND
```

Only the named current input channel is replaced. Estimated deck velocity, reference, constraints, solver configuration, and recorded previous control remain identical unless explicitly listed above.

The primary cohort is the final `0.20 s` of every online zero-reject streak `>=0.20 s` that is then broken by the RelativeSpeed reject bit.

Primary scoring compares each oracle to the recorded command using offline physical relative velocity:

```text
first-control delta projection along true v_rel
one-step true relative-speed reduction at dt = 0.05 s
improving fraction (> 0.005 m/s)
worsening fraction (> 0.005 m/s in the wrong direction)
strict solve / finite status
absolute acceleration and per-cycle increment contract
```

## 3. Provenance gate

Before interpreting oracle differences, `E0` must reproduce the recorded first control with:

```text
P95 <= 0.03 m/s²
```

Frozen result:

| Episode | E0 replay P95 (m/s²) | long-break tail samples | long speed-break endpoints |
|---|---:|---:|---:|
| combined s1 | ~0.000000 | 12 | 3 |
| combined s2 | 0.000049 | 13 | 3 |
| combined s3 | 0.000004 | 8 | 2 |
| rigid s1 | 0.000001 | 0 | 0 |
| rigid s2 | 0.000011 | 9 | 2 |
| rigid s3 | ~0.000000 | 4 | 1 |

```text
ESTIMATED_REPLAY_PROVENANCE = PASS
```

The primary tail cohort contains `46` samples across five episodes; `rigid_body_motion_s1` has no qualifying online zero-reject streak `>=0.20 s`, so it contributes no tail sample rather than being fabricated as success/failure.

## 4. Primary tail results

All variants have:

```text
solve failures = 0
command-contract violations = 0
```

| Variant | improving fraction | worsening fraction | mean one-step true-speed reduction (m/s) | positive-effect episodes | pre-registered gate |
|---|---:|---:|---:|---:|---|
| E0 estimated replay | 0.0% | 0.0% | ~0.000000 | 3 | FAIL / provenance only |
| O1 relative velocity only | 45.7% | 0.0% | 0.00561 | 5 | FAIL |
| O2 position only | 6.5% | 0.0% | 0.00138 | 5 | FAIL |
| O3 deck acceleration only | 8.7% | 6.5% | 0.00031 | 3 | FAIL |
| O4 relative state | 47.8% | 2.2% | 0.00551 | 5 | FAIL |
| O5 full current oracle upper bound | 47.8% | 0.0% | 0.00681 | 5 | FAIL |

Pre-registered promotion required simultaneously:

```text
strict solve / finite = PASS
command contract = PASS
improving fraction >= 70%
worsening fraction <= 15%
mean reduction >= 0.005 m/s
positive effect in >= 5/6 episodes
```

O1 meets the mean-reduction, worsening, and cross-episode direction requirements but fails the key coverage requirement (`45.7% < 70%`). More importantly, even O5 — the full current-state/deck-acceleration oracle upper bound — reaches only `47.8%` improving samples.

## 5. Episode effect means

Mean one-step reduction in the primary tail cohort:

| Episode | O1 velocity | O2 position | O3 deck accel | O4 relative state | O5 full current oracle |
|---|---:|---:|---:|---:|---:|
| combined s1 | 0.00342 | 0.00043 | -0.00073 | 0.00381 | 0.00424 |
| combined s2 | 0.00596 | 0.00028 | 0.00110 | 0.00466 | 0.00684 |
| combined s3 | 0.00620 | 0.00105 | 0.00197 | 0.00665 | 0.00813 |
| rigid s1 | N/A | N/A | N/A | N/A | N/A |
| rigid s2 | 0.00554 | 0.00347 | -0.00209 | 0.00563 | 0.00563 |
| rigid s3 | 0.01004 | 0.00385 | 0.00298 | 0.01080 | 0.01438 |

Relative velocity clearly has more leverage than position or deck acceleration, but the frozen evidence does **not** support promoting it as a sufficient current-cycle repair.

## 6. Interpretation

This result explains why the preceding current-cycle governor/half-space route was too late.

The current relative-velocity estimate is relevant: O1 gives the largest single-channel mean improvement and a consistent positive episode-level effect in all five scored episodes. However, replacing the current velocity while **keeping the recorded previous-control slew state** only improves `45.7%` of tail samples. O4 and O5 do not materially solve that coverage problem.

Therefore the unresolved mechanism is not adequately modeled as:

```text
bad current state -> replace current state -> current command becomes safe
```

A substantial part of the limitation is already embedded in earlier rate-limited command history / closed-loop trajectory before the current tail sample. The full current oracle cannot undo that history in one cycle.

This does not prove that estimator velocity is irrelevant. It proves that a current-cycle estimator-only correction is insufficient under the frozen command history.

## 7. Frozen conclusion

```text
RELATIVE_MPC_CURRENT_INPUT_ORACLE_DOES_NOT_EXPLAIN_READINESS_BREAK
```

Consequences:

- do not start another TargetKF/process-noise/current-velocity parameter sweep;
- do not promote current relative-velocity de-lag solely from the O1 mean effect;
- do not modify the current-cycle MPC objective/constraint based on this oracle result;
- keep dynamic descent/contact locked;
- move the next diagnosis earlier in time and explicitly test sequential command-history effects.

## 8. Next question

The next stage is a **sequential oracle command-history upper-bound**. Instead of resetting every counterfactual solve to the recorded previous control, it lets an oracle variant propagate its own previous control over a fixed pre-break window while all recorded states remain frozen. This isolates whether the failed one-cycle oracle is mainly blocked by the slew-history contract.

The sequential experiment remains offline-only and cannot claim closed-loop success because the recorded state trajectory is not re-simulated under the changed commands. Its purpose is strictly causal: determine whether earlier rate-feasible command evolution is worth taking to a later closed-loop replay/SITL design.
