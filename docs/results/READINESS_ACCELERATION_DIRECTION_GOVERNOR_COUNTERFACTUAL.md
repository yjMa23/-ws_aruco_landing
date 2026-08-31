# Readiness Acceleration-Direction Governor — Frozen Command Counterfactual

## 1. Scope

This experiment evaluates the first structural candidate selected by the completed readiness-break diagnosis. It is **frozen-bag command-space replay only**:

```text
scripts/analyze_readiness_acceleration_direction_governor.py
```

Inputs are the six already-frozen Marine dynamic bags:

```text
combined_s1 / combined_s2 / combined_s3
rigid_body_motion_s1 / rigid_body_motion_s2 / rigid_body_motion_s3
```

Ground Truth usage is exactly:

```text
NONE
```

No production controller, launch parameter, Landing Window threshold, descent state, touchdown path, `NAV_LAND`, or automatic Disarm behavior is changed by this experiment.

## 2. Pre-registered candidate

The candidate uses only current-cycle quantities already delivered to PX4 / available to the controller:

```text
p_sp, p_uav, v_ff, v_uav, a_mpc
```

It reconstructs the effective horizontal PX4 velocity correction direction with the frozen position-loop gain:

```text
v_eff = 0.95 * (p_sp - p_uav) + v_ff
d_v   = v_eff - v_uav
```

Activation is restricted to recorded `WAIT_LANDING_WINDOW` samples where:

```text
/landing/window_reject_reasons == 0
```

For an active sample, if:

```text
dot(a_mpc, d_v) < 0
```

the memoryless candidate removes exactly the component of `a_mpc` opposing `d_v`. Orthogonal acceleration is unchanged. Outside readiness the candidate is exactly the recorded baseline command.

No fitted gain, seed-specific threshold, scenario-specific branch, Ground Truth, Gazebo motion phase, or future horizontal velocity/acceleration is used.

## 3. Command-space hard gates

The saved plan required all six episodes to satisfy simultaneously:

```text
finite candidate command = PASS
|a_x|, |a_y| <= 1.5 m/s^2 = PASS
per-axis command increment <= 0.25 m/s^2/cycle = PASS
outside readiness command difference = 0
active conflicting acceleration component never increases
```

Failure of this command gate stops the candidate before any closed-loop replay or SITL.

## 4. Frozen six-bag results

| Episode | readiness samples | changed samples | removed conflict P95 (m/s²) | increment violations | candidate max increment (m/s²) | long online speed-break endpoint coverage | command gate |
|---|---:|---:|---:|---:|---:|---:|---|
| combined s1 | 108 | 36 | 0.766 | 29 | 0.974 | 1/3 | FAIL |
| combined s2 | 120 | 44 | 0.695 | 36 | 0.748 | 1/3 | FAIL |
| combined s3 | 91 | 23 | 0.804 | 16 | 1.182 | 1/2 | FAIL |
| rigid s1 | 43 | 14 | 0.683 | 13 | 1.086 | no qualifying online long speed-break | FAIL |
| rigid s2 | 86 | 28 | 0.490 | 21 | 0.557 | 0/1 | FAIL |
| rigid s3 | 76 | 23 | 0.686 | 17 | 0.911 | 0/2 | FAIL |

Aggregate:

```text
supported episodes = 0 / 6
total increment-limit violations = 132
worst candidate per-axis increment = 1.182 m/s^2/cycle
long online speed-break endpoints changed = 3 / 11
absolute 1.5 m/s^2 acceleration-limit violations = 0
outside-readiness command differences = 0
active post-governor opposing-component violations = 0
```

## 5. Interpretation

The causal diagnosis was useful: there really is a local direction conflict. However, the simplest memoryless correction is **not a valid controller candidate**.

The negative result has two independent reasons:

1. **Existing input-rate safety is broken.** Removing the full conflicting component creates large discontinuities at activation/deactivation and within readiness streaks. The frozen `0.25 m/s²/cycle/axis` limit is violated in all six episodes, often by several times the permitted increment.
2. **Targeting is incomplete.** Even if the rate-limit failure were ignored, only `3/11` online zero-reject streaks of at least `0.20 s` that end with the relative-speed bit have their last safe command changed by this rule. Therefore the exact memoryless rule does not robustly target the observed break boundary.

This is not evidence that the underlying direction-conflict diagnosis is wrong. It is evidence that **post-hoc full-vector projection is structurally incompatible with the existing Relative-MPC input-rate contract and is too sparse at the relevant online break endpoints**.

## 6. Frozen conclusion

```text
READINESS_ACCELERATION_DIRECTION_GOVERNOR_COMMAND_GATE_REJECTED
```

Consequences:

- do **not** implement this projection in the ROS node;
- do **not** add a production mode or parameter for it;
- do **not** run SITL for it;
- do **not** proceed to the previously planned closed-loop readiness model gate for this candidate, because command-space Gate A already failed;
- preserve the result as a thesis / engineering negative result.

## 7. Next question

The next useful task is not a tuned projection gain sweep. It is a parameter-free **constraint-feasibility diagnosis**: determine whether the desired non-opposing acceleration half-space is reachable at readiness samples under the already-frozen `±1.5 m/s²` acceleration and `±0.25 m/s²/cycle/axis` increment box. That will distinguish:

```text
(a) direction correction is usually feasible, but the memoryless full projection is the wrong realization
```

from:

```text
(b) the existing rate contract itself makes the desired correction unreachable near readiness breaks
```

Only case (a) would justify a constraint-consistent MPC formulation; case (b) would require a different structural hypothesis rather than another governor tuning sweep.
