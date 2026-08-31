# Causal Relative-Velocity Accepted-Innovation History — Build and Validation

## 1. Scope

This guide freezes the offline implementation path for the accepted-innovation-history candidate defined in:

```text
docs/reference/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY.md
```

No production estimator/controller code is authorized by this guide. The first implementation is a frozen-bag evaluator only.

The fixed evidence set is:

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

Do not run new SITL, change seeds, or alter the Landing Window thresholds for this experiment.

## 2. Fixed constants

The implementation must define these values as frozen experiment constants, not CLI tuning knobs:

```text
history window W = 0.40 s
latest correction max age = 0.20 s
history correction weight = 1.0 for every accepted event
sequential scoring window = 0.40 s
one-step dt = 0.05 s
improvement threshold = 0.005 m/s
```

The `0.40 s` history comes from the shortest globally passing sequential oracle command-history window. The `0.20 s` freshness bound is inherited from the existing predictive/visual freshness safety contract and the preceding C1 design.

## 3. Reuse existing components

The evaluator should reuse instead of duplicating:

```text
scripts/analyze_causal_relative_velocity_innovation_lead.py
  EstimatorReplayEvent
  replay 14-field parser/status mapping
  rosbag receipt-time causality
  physical relative-velocity scoring utilities

scripts/analyze_readiness_relative_mpc_oracle_decomposition.py
  SampleInput
  physical scoring
  Relative-MPC helper row construction

scripts/analyze_readiness_sequential_oracle_command_history.py
  speed-break event extraction
  fixed-window event selection
  previous-control sequential propagation concepts

build/aruco_precision_landing_cpp/relative_mpc_reference_counterfactual
  production-equivalent ROS-free RelativeMpcController solver
```

Do not add another controller implementation.

## 4. Required implementation artifacts

After this theory/build stage is committed, the next coding stage may add exactly:

```text
scripts/analyze_causal_relative_velocity_innovation_history.py
src/aruco_precision_landing_cpp/test/test_causal_relative_velocity_innovation_history.py
docs/results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_REPLAY.md
```

and register the Python unit test in the package CMake test list.

No ROS topic, parameter, C++ public API, YAML, launch argument, or production state is needed for the offline stage.

## 5. Replay event history construction

### 5.1 Parse once in bag order

Read `/landing/target_state_estimator/replay_provenance/update` in rosbag order using the already-validated 14-field schema.

Each event must retain:

```text
sequence
bag receipt timestamp
payload sample time
status
estimate-valid flag
posterior horizontal velocity
reconstructed Δv correction when valid
```

### 5.2 Clock contract

Use:

```text
bag message timestamp
```

for cross-topic causality and history membership.

Use:

```text
payload estimator sample time
```

only for estimator monotonicity/status semantics.

Do not compare epoch bag time directly with the payload simulation-relative receipt/sample fields.

### 5.3 Continuity segment

Maintain a continuous segment of normally accepted events.

Append only a finite `kUpdated` event with:

```text
sequence exactly previous + 1
sample time strictly greater than previous sample time
valid reconstructed horizontal Δv
```

Clear the segment on:

```text
kInitialized
kReinitialized
any rejected status
sequence discontinuity
sample-time nonmonotonicity
malformed/nonfinite row
```

For offline malformed schema testing, fail explicitly rather than silently constructing a candidate.

## 6. Candidate construction at a control sample

At Relative-MPC control time `t_k`:

1. select only replay events with `bag_time <= t_k`;
2. require the latest event age in `[0, 0.20 s]`;
3. require an uninterrupted valid segment covering at least `t_k - 0.40 s`;
4. select accepted events satisfying `t_k - 0.40 s < bag_time <= t_k`;
5. sum their horizontal corrections with unit weight:

```text
Δv_hist = Σ Δv_j
```

6. form:

```text
v_deck,hist = v_deck,production + Δv_hist
v_rel,hist  = v_rel,production + Δv_hist
```

The deck velocity field passed to the Relative-MPC helper must remain the recorded production deck velocity unless the helper's current-state relative-velocity field explicitly requires the candidate replacement. Do not silently replace other channels.

If any validity condition fails:

```text
candidate_available = false
candidate relative velocity = baseline relative velocity
```

## 7. Fixed variants

Only three variants are permitted:

```text
BASELINE_ESTIMATED_RELATIVE_VELOCITY
INNOVATION_HISTORY_RELATIVE_VELOCITY
ORACLE_RELATIVE_VELOCITY_UPPER_BOUND
```

Ground Truth may be substituted only for the oracle variant and offline scoring.

There is no history-window sweep and no weighted-history family in this stage.

## 8. Estimator-level scoring

For every WAIT sample, report at least:

```text
candidate availability / fallback fraction
history accepted-update count
history correction norm P50/P95/max
latest correction age P50/P95/max
B0 relative-velocity vector-error RMSE/P95
candidate relative-velocity vector-error RMSE/P95
long-speed-break-tail direction cosine
long-speed-break-tail vector error
```

Report per episode and aggregate worst-episode P95.

Material-regression guard:

```text
candidate worst-episode relative-velocity P95
<= 1.10 * baseline worst-episode relative-velocity P95
```

## 9. Sequential Relative-MPC scoring

For each qualifying online zero-reject streak `>=0.20 s` broken by `RelativeSpeed`:

- use the same fixed `0.40 s` pre-endpoint sequence;
- initialize each variant with the recorded control immediately before the window;
- propagate each variant's solved first control as its own next `previous_control`;
- keep recorded position/reference/physical trajectories frozen;
- replace only current relative velocity for the history/oracle variant.

Report for the last `0.20 s` tail:

```text
strict solve failures
command-contract violations
control-delta projection along physical v_rel
one-step physical relative-speed reduction
fraction improving by >0.005 m/s
fraction worsening by >0.005 m/s
mean one-step reduction
positive episode-level mean-effect count
```

This remains a frozen-state causal command-history replay, not closed-loop proof.

## 10. Pre-registered promotion gate

The history candidate is supported only if every condition passes:

```text
all six bags parse/replay finite = PASS
Ground Truth used only for scoring/oracle = PASS
candidate uses no future horizontal twist = PASS
strict solve failures = 0
command-contract violations = 0
all qualifying events available = PASS
last-0.20s improving fraction >= 70%
worsening fraction <= 15%
mean one-step physical true-speed reduction >= 0.005 m/s
positive episode-level mean effect >= 4/5 qualifying episodes
candidate worst-episode current relative-velocity P95 <= 1.10 * baseline P95
```

If the gate fails, freeze exactly:

```text
INNOVATION_HISTORY_RELATIVE_VELOCITY_NOT_SUPPORTED
```

Do not tune:

```text
history window
per-event weights
history multiplier
freshness threshold
seed/scenario-specific branches
```

If the gate passes, freeze exactly:

```text
INNOVATION_HISTORY_RELATIVE_VELOCITY_SUPPORTED_FOR_PRODUCTION_SHADOW
```

A later stage must still design a default-off production shadow before any command authority or SITL promotion.

## 11. Required unit tests

The offline implementation must add tests for at least:

- accepted correction history sum;
- exact `0.40 s` open-left/closed-right window membership;
- full-history-coverage requirement;
- latest-age exact `0.20 s` boundary;
- sequence gap reset;
- initialized/reinitialized reset;
- every rejected status reset;
- sample-time nonmonotonic reset;
- future bag event exclusion;
- malformed/nonfinite replay rejection;
- baseline identity when history unavailable;
- candidate changes only Relative-MPC current relative velocity;
- sequential previous-control propagation;
- gate/conclusion selection.

## 12. Build and regression commands

Use the repository-standard environment:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

The frozen six-bag evaluator command must list the six bag paths explicitly so the evidence set is visible in shell history/result documentation.

## 13. Documentation synchronization

In the implementation/result commit, synchronize:

```text
docs/reference/SYSTEM_OVERVIEW.md
docs/results/PREDICTION_INFORMED_MPC_DYNAMIC_READINESS_20260831.md
docs/results/DATA_PROVENANCE.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/README.md
```

The result artifact must state both estimator-level and command-level outcomes. An estimator RMSE/P95 improvement alone does not authorize production shadow.

## 14. Production path only if supported

Only after the frozen offline gate passes may a later plan consider a default-off MPC-only production shadow.

That later design must still preserve:

```text
public TargetStateEstimator output unchanged
baseline command authoritative initially
history reset/freshness fail-closed
no Ground Truth/future horizontal twist
static/rollpitch no-regression
Safety Gate / GT false-open gates
```

and validate in order:

```text
static_s1
-> combined_s1
-> rigid_s1
-> dynamic 6-seed
-> full Marine 4x3
```

No dynamic descent is authorized by offline support alone.

The frozen offline gate has now been executed and did not pass. The conclusion is `INNOVATION_HISTORY_RELATIVE_VELOCITY_NOT_SUPPORTED`; therefore no production-shadow path or SITL promotion is authorized for the unit-weight history candidate. See [`../results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_REPLAY.md`](../results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_REPLAY.md).
