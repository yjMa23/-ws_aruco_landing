# Readiness Direction Constraint Feasibility — Frozen Geometry Diagnosis

## 1. Scope

This stage answers whether the local non-opposing acceleration direction selected by the readiness-break diagnosis is even reachable under the already-frozen Relative-MPC input contract.

Implementation:

```text
scripts/analyze_readiness_direction_constraint_feasibility.py
```

Evidence inputs are unchanged:

```text
combined_s1 / combined_s2 / combined_s3
rigid_body_motion_s1 / rigid_body_motion_s2 / rigid_body_motion_s3
```

This is a frozen-bag geometry diagnostic only. Ground Truth usage is `NONE`; future horizontal velocity/acceleration usage is `NONE`; no controller, launch parameter, Landing Window threshold, descent path, touchdown path, `NAV_LAND`, or automatic Disarm behavior is changed.

## 2. Pre-registered geometry

For recorded production previous control `u_(k-1)`, the next command must remain inside the existing per-axis box:

```text
-1.5 <= u_k,x <= 1.5 m/s²
-1.5 <= u_k,y <= 1.5 m/s²
u_(k-1),x - 0.25 <= u_k,x <= u_(k-1),x + 0.25
u_(k-1),y - 0.25 <= u_k,y <= u_(k-1),y + 0.25
```

Using only current online quantities, the same PX4 effective velocity-correction direction as the rejected governor is reconstructed:

```text
v_eff = 0.95 * (p_sp - p_uav) + v_ff
d_v   = v_eff - v_uav
```

For non-degenerate `d_v`, the desired direction half-space is:

```text
dot(u_k, d_v) >= 0
```

The script analytically intersects this half-space with the frozen acceleration/increment box. No numerical optimizer is used. For a feasible conflicting sample, the closest feasible point to the recorded baseline command is returned only as a geometry witness.

Classification is fixed as:

```text
BASELINE_NON_CONFLICTING
BASELINE_CONFLICTING_BUT_FEASIBLE
BASELINE_CONFLICTING_AND_INFEASIBLE
DIRECTION_DEGENERATE
```

## 3. Pre-registered gate

Promotion to a constraint-consistent MPC formulation required:

```text
6/6 geometry finite
aggregate conflicting long speed-break endpoint feasibility >= 80%
no episode with conflicting endpoints below 50% feasibility
median minimum per-axis command change <= 0.25 m/s²
no GT / future horizontal twist / seed-specific branch
```

If this fails, the direction-constraint/governor route must stop rather than be softened or gain-tuned.

## 4. Frozen six-bag results

| Episode | readiness samples | conflicting | feasible conflict | infeasible conflict | conflict feasible fraction | long speed-break endpoints | conflicting endpoints | feasible conflicting endpoints |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| combined s1 | 108 | 36 | 10 | 26 | 27.8% | 3 | 1 | 1 |
| combined s2 | 120 | 44 | 10 | 34 | 22.7% | 3 | 1 | 0 |
| combined s3 | 91 | 23 | 7 | 16 | 30.4% | 2 | 1 | 0 |
| rigid s1 | 43 | 14 | 0 | 14 | 0.0% | 0 | 0 | 0 |
| rigid s2 | 86 | 28 | 4 | 24 | 14.3% | 2 | 0 | 0 |
| rigid s3 | 76 | 23 | 5 | 18 | 21.7% | 1 | 0 | 0 |

Aggregate:

```text
readiness samples = 524
baseline direction-conflicting readiness samples = 168
conflicting but feasible = 36
conflicting and infeasible = 132
readiness conflict feasibility = 21.4%

long online speed-break endpoints = 11
conflicting long speed-break endpoints = 3
feasible conflicting endpoints = 1
conflicting endpoint feasibility = 33.3%
```

All six episodes are finite and the recorded baseline commands satisfy the frozen rate contract. The geometry failure is therefore not caused by malformed bag data or a historical baseline limit violation.

## 5. Interpretation

The rejected memoryless projection was not merely implemented with the wrong smoothing rule. The deeper problem is that, once the recorded command history reaches many readiness samples, the current `±0.25 m/s²/cycle/axis` rate box itself no longer intersects the desired non-opposing acceleration half-space.

This is strongest at the exact target cohort:

```text
3 conflicting long speed-break endpoints
1 feasible
2 infeasible
```

The pre-registered aggregate `>=80%` gate fails by a large margin (`33.3%`). The per-episode gate also fails in `combined_s2` and `combined_s3`, where the one conflicting endpoint in each episode is infeasible.

Across all readiness samples the same pattern is broader rather than isolated: only `36/168 = 21.4%` of conflicting samples are direction-correctable without violating the already-frozen command-history contract.

Therefore adding the same half-space directly to the existing QP at the current cycle would frequently make the desired direction unreachable or force a different relaxation/fallback mechanism. That would not solve the causal problem demonstrated by the frozen data.

## 6. Frozen conclusion

```text
READINESS_DIRECTION_CONFLICT_NOT_REACHABLE_UNDER_FROZEN_RATE_CONTRACT
```

Consequences:

- do not add the current-cycle `dot(u,d_v)>=0` half-space to production Relative MPC;
- do not tune a projection gain or soft penalty around the rejected governor;
- do not relax the frozen acceleration-increment contract as a rescue step;
- do not run SITL for this direction-constraint family;
- preserve the result as a negative engineering/thesis result.

## 7. Next causal question

The next useful question moves upstream in time: **what drives the command history into an unrecoverable direction before the final readiness break?**

The readiness-local diagnosis already showed that, near speed breaks, estimated relative velocity is frequently phase/direction inconsistent with physical relative velocity. The next stage therefore performs a frozen-bag oracle decomposition of the existing Relative-MPC inputs, separately replacing current relative velocity, current position error, and deck acceleration with offline truth for causal scoring. The purpose is not to design an oracle controller, but to determine which current-state channel has enough causal leverage to justify a new online estimator/alignment method.
