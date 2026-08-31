# Readiness Sequential Oracle Command-History Upper Bound

## 1. Scope

This frozen-bag experiment tests one causal question left open by the one-cycle oracle decomposition:

> Does the recorded Relative-MPC previous-control slew history prevent a useful current relative-velocity correction from taking effect near long Landing-Window speed breaks?

The implementation is:

```text
scripts/analyze_readiness_sequential_oracle_command_history.py
```

It uses only the already-frozen dynamic Marine six-bag matrix:

```text
combined_s1 / combined_s2 / combined_s3
rigid_body_motion_s1 / rigid_body_motion_s2 / rigid_body_motion_s3
```

No new SITL was run. No production estimator/controller/parameter was changed.

Ground Truth is used only for oracle input substitution and offline physical scoring. The recorded position, velocity, reference, deck-state and plant trajectories remain frozen. Changed commands are **not** fed back into the recorded state trajectory, so this is a command-history causal upper bound rather than a closed-loop readiness result.

## 2. Pre-registered sequential variants

Three variants use the same ROS-free production `RelativeMpcController`, horizon, cost, constraints, zero relative-position reference and solver:

```text
S0  SEQUENTIAL_ESTIMATED_REPLAY
S1  SEQUENTIAL_ORACLE_RELATIVE_VELOCITY
S5  SEQUENTIAL_FULL_CURRENT_ORACLE
```

Each long online zero-reject streak `>=0.20 s` broken by the RelativeSpeed reject bit is replayed independently. At the start of a fixed pre-break window, previous control is initialized from the recorded production command. Inside the window, each variant propagates its own solved first control as the next cycle's previous-control slew state.

The globally fixed anticipation windows were pre-registered as:

```text
0.20 s
0.40 s
0.60 s
```

No seed/scenario/event-specific window selection is allowed.

## 3. Provenance gate

S0 must reproduce the recorded first control while propagating its own sequential previous-control state.

Across all three windows:

```text
11/11 events available
strict solve failures = 0
command-contract violations = 0
endpoint replay P95 = 1.17e-5 ... 1.82e-5 m/s²
required endpoint replay P95 <= 0.03 m/s²
```

Therefore:

```text
SEQUENTIAL_ESTIMATED_REPLAY_PROVENANCE = PASS
```

The numerical replay error is orders of magnitude below the frozen provenance threshold, so S1/S5 differences can be interpreted as oracle/history effects rather than helper drift.

## 4. Aggregate results

The primary cohort is the final `0.20 s` of each long speed-break event. There are `11` qualifying events and `46` scored tail samples across five episodes; `rigid_body_motion_s1` has no qualifying online long speed-break event.

### 4.1 S1 — sequential oracle current relative velocity

| Global history window | Improving fraction | Worsening fraction | Mean one-step true-speed reduction | Positive-effect episodes | Gain vs one-cycle O1 | Gate |
|---|---:|---:|---:|---:|---:|---|
| 0.20 s | 67.4% | 0.0% | 0.01087 m/s | 5/5 | +21.7 pp | FAIL |
| 0.40 s | **91.3%** | **2.2%** | **0.02373 m/s** | **5/5** | **+45.7 pp** | **PASS** |
| 0.60 s | 91.3% | 2.2% | 0.02671 m/s | 5/5 | +45.7 pp | PASS |

The shortest globally fixed passing S1 window is therefore:

```text
0.40 s
```

For S1 at `0.40 s`:

```text
strict solve failures = 0
command-contract violations = 0
improving fraction = 42/46 = 91.3%
worsening fraction = 1/46 = 2.2%
mean one-step true relative-speed reduction = 0.02373 m/s
mean command delta projection along true v_rel = +0.4798 m/s²
positive-effect episode count = 5/5
one-cycle O1 improving fraction = 45.7%
sequential coverage gain = +45.7 percentage points
```

Per-episode mean tail effect at `0.40 s` is positive in every scored episode:

```text
combined_s1             +0.02734 m/s
combined_s2             +0.01616 m/s
combined_s3             +0.02039 m/s
rigid_body_motion_s2    +0.03152 m/s
rigid_body_motion_s3    +0.01934 m/s
```

One individual `combined_s2` event has a small negative event-mean effect, but the aggregate worsening fraction remains only `2.2%` and the episode-level mean remains positive.

### 4.2 S5 — sequential full current oracle

S5 already passes at the shortest `0.20 s` window:

```text
improving fraction = 73.9%
worsening fraction = 2.2%
mean one-step true-speed reduction = 0.01298 m/s
positive-effect episodes = 5/5
gain vs one-cycle O5 = +26.1 percentage points
strict solve failures = 0
command-contract violations = 0
```

At `0.40 s` and `0.60 s`, S5 also reaches `91.3%` improving coverage.

This confirms that command-history slew state is a material part of the one-cycle failure. However, because S1 itself passes the pre-registered gate at `0.40 s`, a coupled multi-channel correction is not required as the first online hypothesis.

## 5. Causal interpretation

The prior one-cycle oracle result was:

```text
O1 relative-velocity-only improving fraction = 45.7%
O5 full-current-oracle improving fraction     = 47.8%
```

Keeping the recorded previous-control state at every sample made even oracle current inputs look insufficient. Once the oracle relative velocity is allowed to act consistently for multiple cycles and its own solved command becomes the next slew-state reference, S1 improving coverage rises to `91.3%` at a globally fixed `0.40 s` history window.

Therefore the frozen evidence supports the following narrower mechanism:

```text
current relative-velocity phase/direction error
+ per-cycle acceleration slew state
→ several cycles of command-history accumulation are needed
→ one-cycle state replacement cannot expose the available correction authority
```

This does **not** prove that an online velocity de-lag implementation will achieve a 1.00 s Landing Window. The state trajectory is frozen, so the replay does not include plant response, estimator feedback, reference evolution caused by changed vehicle motion, or future false-open behavior.

## 6. Frozen conclusion

```text
RELATIVE_VELOCITY_NEEDS_MULTI_CYCLE_HISTORY_CORRECTION
selected diagnostic history = 0.40 s
```

Consequences:

- the current relative-velocity channel is again authorized as the next research target, but now specifically as a **causal multi-cycle timing/history problem**, not a process-noise or current-cycle cost problem;
- do not implement a memoryless velocity correction or another current-cycle governor;
- do not use the `0.40 s` diagnostic history directly as a production delay parameter;
- before any estimator/controller code change, write a precise theory/build document for an online current-relative-velocity time-alignment/de-lag candidate;
- the online candidate must use only causal recorded history and current observations, with no Ground Truth or future horizontal twist;
- frozen-bag held-out replay must pass before any SITL promotion.

Dynamic descent remains locked. The formal GT-counterfactual readiness maximum remains `<1.00 s`, and no result in this experiment changes the existing Landing Window or contact authorization.
