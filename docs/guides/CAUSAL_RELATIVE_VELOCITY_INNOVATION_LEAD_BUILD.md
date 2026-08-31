# Causal Relative-Velocity Innovation Lead — Build and Validation Guide

## 1. Scope

This guide defines the implementation order for the first innovation-lead current-relative-velocity candidate. It is intentionally staged so that **offline replay must pass before any production shadow or control integration**.

Theory is frozen in:

```text
docs/reference/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD.md
```

First-candidate constants are frozen as:

```text
lead multiplier = 1.0
correction freshness maximum = 0.20 s
primary sequential scoring history = 0.40 s
```

The `0.40 s` value is a scoring/history window inherited from the sequential oracle diagnosis, not a production delay parameter.

## 2. Frozen data inputs

Use only the existing frozen dynamic six-bag matrix:

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

No new SITL is authorized for the first implementation.

Required recorded topics already exist:

```text
/landing/target_state_estimator/replay_provenance/update
/landing/estimated_deck_odometry
/landing/relative_mpc/current_state
/landing/relative_mpc/first_control
/landing/estimated_deck_acceleration
/landing/window_reject_reasons
/landing/state
/fmu/out/vehicle_local_position_v1
/simulation/deck/ground_truth                 # scoring only
/simulation/uav/ground_truth_pose             # scoring only
```

## 3. Replay-provenance message layout

`/landing/target_state_estimator/replay_provenance/update` is a `Float64MultiArray` with the current frozen layout:

```text
[0]  replay sequence
[1]  measurement receipt time s
[2]  estimator sample time s
[3]  measurement North m
[4]  measurement East m
[5]  measurement Down m
[6]  TargetStateUpdateStatus numeric value
[7]  estimate valid flag
[8]  posterior position North m
[9]  posterior position East m
[10] posterior position Down m
[11] posterior velocity North m/s
[12] posterior velocity East m/s
[13] posterior velocity Down m/s
```

The offline evaluator must reject malformed rows, non-finite values, non-monotonic replay sequence, and impossible status/value combinations.

Do not silently depend on enum numbers without documenting them in the evaluator test. The current declaration order is:

```text
0 kInitialized
1 kUpdated
2 kReinitialized
3 kRejectedInvalidInput
4 kRejectedNonMonotonicTime
5 kRejectedOutlier
```

If the C++ enum changes later, the evaluator must fail loudly rather than reinterpret old bags.

## 4. Offline correction reconstruction

Create one offline evaluator script with a capability name, for example:

```text
scripts/analyze_causal_relative_velocity_innovation_lead.py
```

Do not add production parameters or ROS-node branches in this step.

For estimator replay events ordered by receipt time:

1. preserve the latest replay estimate velocity from every valid replay result;
2. when the current event status is `kUpdated`, compute

```text
Δv_xy = v_post,current,xy - v_previous_internal,xy
```

where `v_previous_internal` is the velocity from the immediately preceding valid estimator replay result;
3. mark the correction invalid for initialized/reinitialized/rejected events;
4. store both sample time and receipt time;
5. at a control time, use only the latest event with `receipt_time <= control_time`;
6. require

```text
0 <= control_time - receipt_time <= 0.20 s.
```

If any condition fails, C1 must equal baseline.

Because the current CV prediction does not deterministically change velocity, the difference above is the accepted measurement velocity correction. The evaluator must include a unit test proving this assumption against a synthetic CV update sequence.

## 5. Candidate current relative velocity

At each eligible Relative-MPC replay sample:

```text
v_deck,C1 = v_deck,B0 + Δv_xy
v_rel,C1  = v_deck,C1 - v_uav,current
```

where:

- `v_deck,B0` is the same production estimated deck velocity used by baseline;
- `v_uav,current` is the current PX4 UAV velocity used by baseline;
- position state, deck acceleration, QP parameters, reference and solver remain unchanged.

The first candidate must not alter:

```text
position error
B1 position reference
deck acceleration disturbance
velocity feedforward
Landing Window
prediction trust
relative-MPC weights/constraints
previous-control limit
```

## 6. Baseline, candidate and oracle groups

The offline evaluator must compare exactly:

```text
B0  production estimated current relative velocity
C1  innovation-lead current relative velocity, multiplier 1.0
O1  physical current relative velocity oracle, scoring upper bound only
```

No other lead multipliers are allowed in this first evaluator.

## 7. Estimator-level scoring

Ground Truth is used only after C1 has been constructed without it.

Report per episode and aggregate:

```text
candidate availability / coverage
B0 deck-velocity error RMSE / P95
C1 deck-velocity error RMSE / P95
B0 relative-velocity error RMSE / P95
C1 relative-velocity error RMSE / P95
long-speed-break-tail direction cosine to physical v_rel
long-speed-break-tail vector error
accepted-update correction norm P50 / P95 / max
correction age P50 / P95 / max
```

A C1 availability miss is baseline fallback, not deletion of a sample.

The aggregate current-relative-velocity P95 material-regression guard is:

```text
C1 P95 <= 1.10 * B0 P95
```

and no episode may hide invalid/non-finite C1 samples.

## 8. Sequential Relative-MPC command replay

Reuse the existing ROS-free `relative_mpc_reference_counterfactual` helper and the event/window semantics from:

```text
scripts/analyze_readiness_sequential_oracle_command_history.py
```

For each qualifying long speed-break event, replay the globally fixed `0.40 s` pre-endpoint history independently.

Variants:

```text
SB0 sequential baseline estimated relative velocity
SC1 sequential innovation-lead relative velocity
SO1 sequential oracle relative velocity upper bound
```

Initialization:

```text
previous control before window = recorded production first control
```

Inside each window, every variant propagates its own solved first control as its next previous-control state.

Recorded state/reference trajectory remains frozen. Therefore this remains a command-history counterfactual, not a closed-loop result.

## 9. Primary command-level gates

Before any production-shadow code is authorized, SC1 must satisfy on the final `0.20 s` tail of qualifying events:

```text
all frozen six bags finite = PASS
Ground Truth used only for scoring/O1 = PASS
strict solve failures = 0
command-contract violations = 0
improving fraction >0.005 m/s >= 70%
worsening fraction >0.005 m/s <= 15%
mean one-step true relative-speed reduction >= 0.005 m/s
positive episode-level mean effect >= 4/5 qualifying episodes
C1 aggregate current relative-velocity P95 <= 1.10 * B0 P95
```

The evaluator must also report SO1 to show the remaining oracle gap, but SC1 is judged against the frozen threshold, not by closeness to oracle alone.

## 10. Required tests

Add a ROS-free Python unit test for at least:

- replay row parsing and exact field count;
- status mapping guard;
- `kUpdated` correction reconstruction;
- initialized/reinitialized/rejected fail-closed behavior;
- receipt-time causality (`future receipt` cannot be used);
- `0.20 s` freshness boundary, including exact-boundary acceptance;
- non-finite correction rejection;
- baseline identity when C1 invalid;
- sequential previous-control propagation;
- gate/conclusion selection.

If any reusable C++ API is later added, add corresponding GTest before ROS integration.

## 11. Result artifact

The offline implementation stage must create:

```text
docs/results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_REPLAY.md
```

The result must freeze exactly one of:

```text
INNOVATION_LEAD_RELATIVE_VELOCITY_SUPPORTED_FOR_PRODUCTION_SHADOW
INNOVATION_LEAD_RELATIVE_VELOCITY_NOT_SUPPORTED
```

No ambiguous `PROMISING` state is allowed.

## 12. Production-shadow build path, only if offline gate passes

If and only if the offline gate passes, a later committed stage may add a default-off MPC-only shadow path.

Preferred minimal production landing point:

1. extend `TargetStateUpdateResult` with the current accepted velocity correction or another directly equivalent ROS-free result field;
2. do not change `TargetStateEstimate::velocity_ned`;
3. cache correction status/receipt time in `Px4ArucoLandingNode`;
4. construct a shadow Relative-MPC current relative velocity;
5. publish diagnostics only at first;
6. baseline command remains authoritative.

Required fail-closed reset triggers:

```text
estimator reset
initialized/reinitialized update
rejected update
non-monotonic time
invalid/non-finite correction
correction age > 0.20 s
visual recovery/reset transition
```

Only after `static_s1 -> combined_s1 -> rigid_s1 -> dynamic 6-seed -> full Marine 4x3` safe-altitude shadow evidence may a separate plan consider command authority.

The frozen offline gate did **not** pass. The implemented evaluator and unit tests are now present, and the result is `INNOVATION_LEAD_RELATIVE_VELOCITY_NOT_SUPPORTED`; therefore this production-shadow path is not authorized for C1. See [`../results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_REPLAY.md`](../results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_REPLAY.md).

## 13. Explicit non-goals

Do not in this route:

- change KF process noise;
- fit a new polynomial velocity estimator;
- add GNSS velocity fusion;
- derive velocity from future-position prediction;
- authorize future horizontal velocity/acceleration;
- change `0.15 m / 0.15 m/s / 1.00 s` Landing Window thresholds;
- enable dynamic descent, touchdown, `NAV_LAND`, or auto-disarm.
