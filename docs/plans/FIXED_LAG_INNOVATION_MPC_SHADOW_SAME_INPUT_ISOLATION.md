# Fixed-Lag Innovation MPC Shadow — Deterministic Same-Input Isolation Plan

## 1. Goal

Close the exact production-command isolation gap left by the independent closed-loop A/B smoke without generating new SITL bags.

The previous stage established:

```text
runtime causal reconstruction strict replay = PASS
runtime shadow Relative-MPC strict replay    = PASS
static/rollpitch Safety/Planar smoke         = 4/4 PASS
cross-run exact command isolation            = NOT ESTABLISHED
```

The failure was caused by the validation method: separate closed-loop executions did not expose a common production-input time sequence. This stage therefore compares two controller chains on exactly the same frozen production inputs.

This stage does not change the estimator, reconstruction model, Relative-MPC parameters, command path, Landing Window, state machine, or any safety threshold.

## 2. Frozen input evidence

Use only the already generated clean-commit shadow bags:

```text
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
```

Bag-generation provenance:

```text
commit = f2fd5f82ba4032096642c0db63b1997dd66f87da
dirty  = false
```

No Ground Truth topic may be read by this validation.

Required recorded inputs:

```text
/landing/fixed_lag_innovation_mpc_shadow/replay_provenance/control
/landing/relative_mpc/current_state
/landing/estimated_deck_odometry
/landing/estimated_deck_acceleration
```

The first two smoke bags each contain 600 validated shadow control records. The existing strict evaluator has already shown 600/600 causal candidate matches and zero shadow first-control error for each bag.

## 3. Frozen controller configuration

Use the exact production `RelativeMpcParameters` defaults already frozen in the node for `PREDICTION_INFORMED_REFERENCE_MPC`:

```text
sample_period_s                      = 0.05
horizon_steps                        = 20
position/velocity/control weights    = current production defaults
maximum_acceleration_mps2            = 1.5
maximum_acceleration_increment_mps2  = 0.25
use deck acceleration disturbance    = true
all OSQP settings                    = current production defaults
```

Do not introduce validation-only MPC tuning.

The fixed-lag reconstruction remains:

```text
history window = 0.40 s
recent bin     = [t-0.20, t]
old bin        = (t-0.40, t-0.20)
w_recent       = 1.0841008128249028
w_old          = -0.24123558180605872
```

## 4. Deterministic dual-chain replay

Add one minimal ROS-free C++ executable dedicated to validation. It must not be linked into the production node.

For every recorded non-terminal control cycle, the Python evaluator supplies one finite row containing:

```text
sequence
relative_position_error_n
relative_position_error_e
production_relative_velocity_n
production_relative_velocity_e
deck_velocity_n
deck_velocity_e
deck_acceleration_valid        # exact integer token 0/1
deck_acceleration_n
deck_acceleration_e
shadow_relative_velocity_n
shadow_relative_velocity_e
```

No recorded production previous-control value is supplied. Previous-control histories are generated independently inside the helper so that hidden coupling can be detected.

The helper owns exactly three controllers:

```text
production_only_controller       # chain A
production_with_shadow_controller# chain B production solver
shadow_controller                # chain B independent diagnostic solver
```

It also owns:

```text
previous_production_A = [0,0]
previous_production_B = [0,0]
previous_shadow       = [0,0]
```

For each row execute in this exact order:

1. construct one common production input from the frozen row;
2. set chain-A `previous_control_xy = previous_production_A` and solve A;
3. set chain-B production `previous_control_xy = previous_production_B` and solve B-production;
4. compare A and B-production before running the shadow solve;
5. copy the B-production input into `shadow_input`;
6. replace only `shadow_input.relative_state.tail<2>()` with the recorded strict-replay shadow relative velocity;
7. replace only `shadow_input.previous_control_xy` with `previous_shadow`;
8. solve the independent shadow controller;
9. update A/B production previous-control using the same production success/failure semantics independently;
10. update/reset only shadow previous-control/controller from the shadow result.

The helper must never share a `RelativeMpcController` object, result object, previous-control vector, or reset call between A-production, B-production, and shadow.

## 5. Same-input exact-isolation gate

For every cycle in both 600-record smoke sequences, require:

```text
A production success == B production success
A production RelativeMpcStatus == B production RelativeMpcStatus
A production first_control_x/y == B production first_control_x/y within 1e-12 m/s^2
A production active_constraints == B production active_constraints
A propagated previous_control_x/y == B propagated previous_control_x/y within 1e-12 m/s^2
A/B production failure/reset decisions identical
all production values finite whenever success=true
```

The final report must contain:

```text
record_count
production_success_mismatch_count
production_status_mismatch_count
production_first_control_max_abs_error_mps2
production_first_control_mismatch_count
production_active_constraint_mismatch_count
production_previous_control_max_abs_error_mps2
production_previous_control_mismatch_count
production_reset_decision_mismatch_count
same_input_isolation_pass
```

Pass requires every mismatch count to equal zero.

## 6. Shadow-failure injection gate

A separate synthetic pass must prove a shadow-only failure cannot perturb later production warm-start/history.

Use the static seed1 frozen input sequence and inject exactly one shadow-only invalid input at fixed replay index:

```text
injected_shadow_failure_index = 200
```

At that index only:

```text
shadow_input.relative_state.x = NaN
```

The helper must execute normal production A and B solves first, then force only the shadow solve to fail and reset only shadow-owned state.

Required result:

```text
injected shadow failure count = 1
production A/B mismatch count before injection = 0
production A/B mismatch count at injection     = 0
production A/B mismatch count after injection  = 0
production A/B final previous control exact     = PASS
shadow controller recovers on later finite rows = PASS
```

No production failure may be injected.

## 7. Independent state-machine/setpoint isolation proof

Same-input MPC replay only proves solver/history isolation. State-machine and command-path isolation remains a separate static/data-flow gate.

The existing contract tests must continue to prove the shadow update function contains no:

```text
set_horizontal_acceleration_feedforward(...)
set_velocity_feedforward(...)
set_target(...)
transition_to(...)
write to relative_mpc_result_
write to last_relative_mpc_control_xy_
write to relative_mpc_fallback_count_
write to landing_window_ / state-machine members
```

The helper/evaluator added by this stage may not modify production node code.

## 8. Runtime evidence retained from smoke

Re-run the existing strict evaluator on both unchanged shadow bags and require:

```text
candidate strict match = 600/600 each
shadow first-control max error = 0
shadow solve/nonfinite/contract failure = 0
Ground Truth runtime usage = none
future horizontal twist usage = none
```

The existing four smoke runs must remain Safety/Planar PASS. Do not regenerate them in this stage.

## 9. Tests

Add deterministic tests for at least:

- exact helper row field count and integer acceleration-valid serialization;
- same-input production chains remain exact when no shadow is run;
- same-input production chains remain exact when a finite shadow solve runs every cycle;
- independent production previous-control propagation;
- shadow previous-control cannot alias production previous-control;
- injected shadow failure at index 200 does not change production output before/at/after failure;
- injected shadow failure resets only shadow state and later shadow solve recovers;
- evaluator returns non-zero if any production mismatch count is non-zero;
- evaluator rejects nonfinite required production inputs;
- evaluator never imports Ground Truth.

## 10. Build and regression

Before conclusion:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

No SITL may be started in this stage.

## 11. Conclusion labels

If both frozen smoke sequences and the injected-failure pass satisfy every exact gate:

```text
FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION_PASS
```

If A/B production differs on any common-input cycle:

```text
FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION_FAILED
```

If the frozen bags cannot reconstruct the required production input without ambiguity:

```text
FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_EVIDENCE_INSUFFICIENT
```

Do not alter the input bags, tolerances, injection index, controller parameters, or reconstruction coefficients after seeing results.

## 12. Stage completion and next boundary

On completion synchronize:

```text
docs/reference/SYSTEM_OVERVIEW.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/results/DATA_PROVENANCE.md
docs/results/FIXED_LAG_INNOVATION_MPC_SHADOW_SAFE_ALTITUDE_VALIDATION.md
docs/README.md
src/aruco_precision_landing_cpp/README.md
```

and add a dedicated same-input result document. Commit all validation tooling/tests/docs as one stage-completion commit.

Only `FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION_PASS` may unlock a separately saved plan to resume dynamic `combined/rigid_body_motion` safe-altitude shadow validation. It still does not authorize command authority, descent, contact, `NAV_LAND`, or Disarm.
