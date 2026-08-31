# Causal Fixed-Lag Innovation MPC Shadow — Build and Validation

## 1. Scope

This guide freezes the implementation sequence for the production-shadow design in [`../reference/CAUSAL_FIXED_LAG_INNOVATION_MPC_SHADOW.md`](../reference/CAUSAL_FIXED_LAG_INNOVATION_MPC_SHADOW.md).

The implementation is **default-off and shadow-only**. It may compute a reconstructed current relative velocity and a second Relative-MPC solve, but it may not write production estimator state, production Relative-MPC state, production setpoints, Landing Window decisions, state transitions, touchdown logic, `NAV_LAND`, or Disarm.

No new SITL is allowed in the implementation-only stage. Safe-altitude SITL is a later clean-commit validation stage.

## 2. Frozen model and constants

The implementation must use exactly:

```text
history window W            = 0.40 s
recent/old boundary         = 0.20 s
latest-event maximum age    = 0.20 s
oldest boundary             = open
recent boundary             = recent-inclusive
w_recent                    = 1.0841008128249028
w_old                       = -0.24123558180605872
```

For control-cycle query time `t`:

```text
S_recent = Σ Δv_j, t-0.20 <= event_time_j <= t
S_old    = Σ Δv_j, t-0.40 <  event_time_j <  t-0.20

δv_recon = w_recent * S_recent + w_old * S_old
v_rel,shadow = v_rel,production + δv_recon
```

The four numeric model constants are compile-time/frozen implementation constants. They must not become ROS parameters, launch overrides, scenario-specific values, or runtime-fit coefficients.

## 3. Mandatory implementation order

The next implementation commit must follow this order and stop immediately if a gate fails:

1. add receipt-time frozen-bag compatibility replay;
2. run the frozen six-bag promotion gate using receipt-time event age;
3. only if step 2 passes, add the ROS-free online history/reconstruction class;
4. add deterministic unit tests for that class;
5. add default-off node integration with an independent shadow Relative-MPC controller;
6. add fixed-schema shadow telemetry and default YAML parameter;
7. add replay/static isolation tests;
8. run full build/test and `git diff --check`;
9. synchronize active documentation and create the implementation commit.

Do not start step 3 if receipt-time compatibility fails.

## 4. Receipt-time compatibility replay

### 4.1 Existing evidence must remain reproducible

The existing command and conclusion in:

```text
docs/results/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_REPLAY.md
```

must remain reproducible with the historical rosbag publish-time semantics.

Do not silently change the default meaning of the already frozen result.

### 4.2 Allowed evaluator change

Extend:

```text
scripts/analyze_causal_fixed_lag_innovation_reconstruction.py
```

with an explicit non-tuning event-time selector:

```text
--event-time-source bag
--event-time-source receipt
```

Default must remain `bag` for backward compatibility. The option changes only causal event age/index time. It must not change:

- frozen design/held-out split;
- coefficients or coefficient fitting source;
- bin boundaries;
- history width;
- Relative-MPC helper;
- sequential scoring window;
- promotion thresholds;
- physical scoring semantics.

The JSON result must report:

```text
event_time_source
```

### 4.3 Receipt-time history semantics

For receipt mode:

```text
event_time_s = replay field receipt_time_s
```

The rosbag message timestamp remains provenance only and may not be substituted after loading.

All causality and boundary operations in `HistoryIndex` / two-bin feature extraction must use the selected event-time array consistently.

### 4.4 Compatibility command

Run the same six paths and frozen split:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

python3 scripts/analyze_causal_fixed_lag_innovation_reconstruction.py \
  --event-time-source receipt \
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

### 4.5 Receipt-time compatibility gate

Before any production C++ integration, receipt mode must still produce:

```text
conclusion = FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN
fit source = combined_s1 + rigid_body_motion_s1 only
rank(X) = 2
κ2(X) <= 1e4
4/4 held-out replay finite
all held-out qualifying events candidate-available
strict solve failures = 0
command-contract violations = 0
held-out improving fraction >= 70%
held-out worsening fraction <= 15%
held-out mean one-step true-speed reduction >= 0.005 m/s
4/4 held-out episode mean effect > 0
held-out worst-P95 ratio <= 1.10
Ground Truth runtime leakage = 0
future horizontal twist usage = 0
```

The fitted coefficients used by the later online shadow remain the already frozen values from the prior design result. Receipt mode is a compatibility check, not a refit opportunity. If receipt-mode identification gives numerically different coefficients, report them as diagnostic only; do not replace the frozen online constants in this stage.

If any gate fails, freeze the result and stop. Do not adjust window, bins, weights, thresholds, split, or seeds.

## 5. ROS-free history/reconstruction class

### 5.1 Files

After the compatibility gate passes, add:

```text
src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/fixed_lag_innovation_reconstruction.hpp
src/aruco_precision_landing_cpp/src/fixed_lag_innovation_reconstruction.cpp
src/aruco_precision_landing_cpp/test/test_fixed_lag_innovation_reconstruction.cpp
```

Register the source in the existing math/library target and the GTest in package CMake.

### 5.2 Public data structures

Use a minimal ROS-free API. It must represent at least:

```text
FixedLagInnovationFallbackReason
FixedLagInnovationQueryResult
FixedLagInnovationReconstruction
```

The result must expose:

```text
valid
fallback_reason
latest_age_valid
latest_age_s
recent_sum_xy
recent_count
old_sum_xy
old_count
reconstruction_xy
shadow_relative_velocity_xy
```

The class must not depend on ROS messages, rosbag, Ground Truth, MotionProfile, or future prediction types.

### 5.3 Update input

The node supplies one event after every `TargetStateEstimator::update()` call:

```text
sequence
receipt_time_s
sample_time_s
TargetStateUpdateStatus
optional posterior velocity XY
```

The class reconstructs accepted velocity correction from consecutive internal posterior velocities exactly as the frozen parser does:

```text
Δv_k = v_post,k - v_internal_previous
```

A correction is accepted only for `kUpdated`, a valid finite posterior, strictly monotonic sample time, contiguous sequence, and an available prior posterior velocity.

Whenever an event has a finite valid posterior estimate, update the stored previous internal velocity after processing the event, including reject statuses whose estimator result still contains an estimate. This preserves the existing replay parser semantics.

### 5.4 Segment reset

Invalidate the current continuous segment on:

```text
kInitialized
kReinitialized
kRejectedInvalidInput
kRejectedNonMonotonicTime
kRejectedOutlier
missing estimate
nonfinite posterior velocity
nonfinite reconstructed correction
sequence gap or duplicate
non-monotonic sample time
```

Never infer a missing correction.

### 5.5 Query

`query(query_time_s, production_relative_velocity_xy)` must fail closed unless:

```text
query time and production v_rel are finite
latest event is a continuous kUpdated event
0 <= query_time - latest_receipt_time <= 0.20 s
continuous segment covers complete (t-0.40, t]
recent bin contains at least one accepted update
all sums/correction finite
```

On invalid history:

```text
reconstruction = [0,0]
shadow v_rel = production v_rel
valid = false
```

No partial-window fallback or last-known correction is allowed.

### 5.6 Bounded storage

Keep only enough history to answer the frozen 0.40 s query plus a small deterministic boundary margin. Do not add a generic configurable history framework.

## 6. Unit tests for the ROS-free class

Add deterministic tests for at least:

- exact `0.20 s` event belongs to recent;
- exact `0.40 s` event is excluded;
- full 0.40 s continuous coverage is required;
- latest age exact `0.20 s` is accepted and a value just above is stale;
- each TargetStateEstimator reset/reject status invalidates the segment;
- sequence gap and duplicate fail closed;
- non-monotonic sample time fails closed;
- nonfinite posterior/correction/query input fails closed;
- previous posterior velocity is updated with estimate-valid rejected events exactly like the frozen parser;
- known synthetic recent/old corrections reproduce the frozen two-coefficient formula;
- invalid history is identity fallback;
- coefficients/window/bin constants equal the frozen evidence values.

The tests must not start ROS, PX4, Gazebo, or SITL.

## 7. Node integration

### 7.1 Parameter

Add exactly one new runtime parameter:

```text
fixed_lag_innovation_mpc_shadow.enabled
```

Default in code and:

```text
src/aruco_precision_landing_cpp/config/px4_aruco_landing.yaml
```

must be `false`.

Do not add parameters for the window, bin boundary, coefficients, thresholds, or solver tuning.

### 7.2 History update location

In `aruco_pose_callback`, after:

```text
target_state_estimator_->update(...)
```

and before leaving the callback, submit the same event sequence, callback receipt time, image sample time, update status, and returned posterior velocity to the shadow history.

The existing `/landing/target_state_estimator/replay_provenance/update` schema must remain unchanged. Reuse the same sequence value for runtime history and replay provenance so frozen-bag reconstruction can prove cycle correspondence.

History maintenance itself does not require shadow solving to be enabled; however when the feature is disabled, no second QP solve may occur.

### 7.3 Independent shadow solver

When the parameter is enabled, create a separate `RelativeMpcController` instance with exactly the same `RelativeMpcParameters` as production. Do not share warm-start/internal solver state.

Maintain separate:

```text
last_shadow_relative_mpc_control_xy
shadow_relative_mpc_result
shadow fallback/status counters only if required for diagnostics
```

No shadow member may alias or overwrite:

```text
relative_mpc_result_
last_relative_mpc_control_xy_
relative_mpc_fallback_count_
production setpoint members
landing-window/state-machine members
```

### 7.4 Shadow query and solve location

In the existing Relative-MPC family control path, construct production `RelativeMpcInput` exactly as today.

If shadow is enabled and the phase is non-terminal:

1. copy the complete production `mpc_input`;
2. query reconstruction using the same control-cycle `now.seconds()` and production `relative_state.tail<2>()`;
3. replace only `shadow_input.relative_state.tail<2>()` with the returned shadow relative velocity;
4. replace only `shadow_input.previous_control_xy` with shadow-owned previous control;
5. solve with the independent shadow controller;
6. record the result;
7. never feed it into `set_horizontal_acceleration_feedforward()` or any production command path.

All position/reference/deck-acceleration/constraint inputs remain copied from production.

### 7.5 Shadow previous-control semantics

On a successful finite shadow solve, update shadow previous control with the shadow first control.

On shadow failure/nonfinite/command-contract violation:

```text
reset shadow controller
shadow previous control = [0,0]
production path unchanged
```

When entering terminal rule-based tracking or a non-Relative-MPC mode, reset only the shadow solver/previous-control state. Estimator innovation history may continue independently.

## 8. Telemetry contract

### 8.1 Numeric replay topic

Add:

```text
/landing/fixed_lag_innovation_mpc_shadow/replay_provenance/control
```

using `std_msgs/msg/Float64MultiArray` with the exact 31-field schema frozen in the theory document.

All fields must be finite. Use explicit valid/status fields instead of NaN sentinels.

Publish one record for every control-cycle location where the production Relative-MPC family path is evaluated while the shadow feature is enabled, including terminal/non-solve records. Do not publish a fabricated valid solve while disabled.

`sequence` is a shadow control-cycle sequence, independent from estimator-event sequence.

### 8.2 Human status topic

Add:

```text
/landing/fixed_lag_innovation_mpc_shadow/status
```

using `std_msgs/msg/String`.

Formal replay must depend only on numeric fields, never free text.

### 8.3 Numeric enums

`fallback_reason_code` must use the fixed code table from the theory document.

`shadow_solve_status` may use the stable numeric value of the current `RelativeMpcStatus` enum within this repository revision; the evaluator must also retain the human-readable status when generating result documentation.

`tracking_mode` must use the current `TrackingControlMode` enum value, not a scenario-derived code.

## 9. Command-isolation tests

The implementation stage must add tests that prove at least:

- YAML default is `false`;
- frozen constants are not declared as ROS parameters;
- when disabled, the second shadow solve path is not invoked;
- history update cannot write production estimator state;
- candidate modifies only current relative velocity in the copied MPC input;
- shadow previous-control propagation is independent from production previous control;
- shadow failure resets only shadow state;
- terminal/non-MPC mode does not solve and resets shadow solver state;
- shadow output is never passed to the production acceleration-feedforward setter;
- replay schema field count/order remains fixed and finite.

Prefer ROS-free unit tests for logic. A small source/config contract test is acceptable only for invariants that cannot be exercised without constructing the full PX4 node.

## 10. Replay strict-equivalence preparation

The implementation commit must include an offline parser/evaluator for the new 31-field topic or extend an existing evaluator with a clearly separated parser.

It must be able to reconstruct from bag evidence:

```text
receipt-time history events
candidate availability/fallback reason
recent/old sums and counts
reconstruction correction
shadow v_rel
shadow previous control
shadow Relative-MPC first control
command-contract validity
production first control comparison
```

For later safe-altitude validation, strict replay requires per-cycle agreement within pre-registered numerical tolerances:

```text
query time <= 1e-6 s
bin sums / reconstruction / v_rel <= 1e-6
shadow previous control <= 1e-6
shadow first control <= existing Relative-MPC strict helper tolerance
status/fallback/valid/count fields = exact
```

No Ground Truth is needed for strict equivalence. Ground Truth remains offline scoring only.

## 11. Implementation-stage build and regression

After receipt compatibility passes and all implementation changes are complete:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

The implementation stage passes only with zero build/test failures and a clean diff check.

Do not run new SITL in this stage.

## 12. Documentation synchronization in implementation commit

Synchronize at least:

```text
docs/reference/SYSTEM_OVERVIEW.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/results/DATA_PROVENANCE.md
docs/results/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_REPLAY.md
docs/README.md
src/aruco_precision_landing_cpp/README.md
```

If receipt-time compatibility fails, document the negative result and remove production-shadow C++ integration from the next plan.

If implementation passes, `NEXT_DEVELOPMENT_PLAN.md` must advance to a separate clean-commit safe-altitude production-shadow validation stage. Do not leave completed implementation work in the active plan.

## 13. Clean-commit validation is a separate stage

Only after the implementation commit exists and the working tree is clean may a later stage run safe-altitude SITL with shadow enabled.

That stage must first save its own exact scenario/seed/command/evaluator plan locally before running new bags, and must prove command/state isolation before using shadow-control metrics as evidence.

Even a successful shadow validation does not authorize dynamic descent or contact.
