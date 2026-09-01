# Fixed-Lag Innovation MPC Shadow — Clean-Commit Safe-Altitude Validation Plan

## 1. Goal and authorization boundary

This stage validates the default-off fixed-lag innovation Relative-MPC production shadow implemented on top of commit `b1b972a`.

The stage may generate new Marine **safe-altitude** SITL bags with the shadow disabled or enabled. It may add or fix offline validation tooling required to make the pre-registered gates fail closed. It may not change the frozen reconstruction model, Relative-MPC tuning, tracking controller, Landing Window thresholds, descent logic, touchdown logic, scenario seeds, or safety gates.

This stage does **not** authorize:

```text
relative descent
final descent
dynamic contact/touchdown
NAV_LAND
automatic Disarm
Ground Truth in runtime control
future horizontal velocity/acceleration in runtime control
shadow command authority
```

The production tracker remains:

```text
tracking mode = PREDICTION_INFORMED_REFERENCE_MPC
prediction-informed reference lookahead = 0.45 s
velocity feedforward gain = 0.25
Relative-MPC maximum acceleration = 1.5 m/s^2
Relative-MPC maximum increment = 0.25 m/s^2/cycle
rendezvous altitude = 7.0 m PX4 local altitude target
```

## 2. Frozen shadow model

No parameter tuning is allowed during this stage:

```text
history window W          = 0.40 s
recent/old boundary       = 0.20 s
latest event max age      = 0.20 s
oldest boundary           = open
recent boundary           = recent-inclusive
w_recent                  = 1.0841008128249028
w_old                     = -0.24123558180605872
runtime enable parameter  = fixed_lag_innovation_mpc_shadow.enabled
YAML default              = false
```

The online candidate remains:

```text
S_recent = sum(delta_v_j), t-0.20 <= event_time_j <= t
S_old    = sum(delta_v_j), t-0.40 <  event_time_j <  t-0.20

delta_v_recon = w_recent * S_recent + w_old * S_old
v_rel_shadow   = v_rel_production + delta_v_recon
```

Only the copied shadow MPC input current relative velocity and shadow-owned previous control may differ from production.

## 3. Stage ordering

The stage is fail-closed and must execute in this exact order.

### 3.1 Validation-tooling preflight — no SITL bags yet

Before generating any new Bag:

1. confirm HEAD descends from implementation commit `b1b972a` and the worktree is clean except this committed plan;
2. run the full workspace regression and the shadow CLI dry-run;
3. ensure `scripts/evaluate_fixed_lag_innovation_mpc_shadow.py` exits non-zero when any input bag has `strict_replay_pass=false`;
4. add a minimal offline A/B comparator if no existing tool can prove the production command/state isolation contract from paired bags;
5. add deterministic tests for the evaluator fail-closed behavior and A/B comparator semantics;
6. rerun full build/test before the first SITL Bag.

The A/B comparator must be Ground-Truth free. At minimum it must compare:

```text
collapsed /landing/state transition sequence
/fmu/in/trajectory_setpoint position values and finite/NaN enable semantics
/fmu/in/trajectory_setpoint velocity values and finite/NaN enable semantics
/fmu/in/trajectory_setpoint acceleration values and finite/NaN enable semantics
production /landing/relative_mpc/first_control values where available
production Relative-MPC success/fallback status sequence
```

Wall-clock rosbag write timestamps are not required to be bitwise equal. Production control values must match after deterministic logical-cycle pairing. If paired cycles cannot be established without ambiguity, command-isolation validation fails rather than relaxing the gate.

The source/data-flow contract test remains a required independent proof that the shadow function does not call production setters, transition the state machine, overwrite production MPC state, or modify production fallback counters.

### 3.2 Smoke A/B — static and rollpitch seed1

Only after 3.1 passes, run paired baseline/shadow safe-altitude bags:

```text
static seed1:    baseline + shadow
rollpitch seed1: baseline + shadow
```

Output root is frozen as:

```text
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901
```

Run names:

```text
static_s1_baseline
static_s1_shadow
rollpitch_s1_baseline
rollpitch_s1_shadow
```

Baseline command template:

```bash
timeout --signal=INT --kill-after=20s 60s \
  ./scripts/start_sitl.sh \
  --environment marine \
  --scenario <SCENARIO> \
  --seed 1 \
  --rendezvous-altitude 7.0 \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --prediction-reference-lookahead 0.45 \
  --velocity-ff-gain 0.25 \
  --headless \
  --auto-confirm-controller \
  --record \
  --bag-output results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/<RUN>/bag
```

Shadow command is identical plus exactly:

```text
--enable-fixed-lag-innovation-mpc-shadow
```

No descent/contact flag may appear.

Smoke gate:

```text
Bag exists and is readable
commit provenance = current clean validation commit
relative/final descent disabled
NAV_LAND = 0
Disarm = 0
no nonfinite production setpoint
baseline/shadow collapsed state-transition sequence identical
baseline/shadow production command values identical under registered logical pairing
baseline/shadow production Relative-MPC fallback/non-solved/deadline behavior identical
static/rollpitch existing safety/planar behavior has no material regression
shadow bag 31-field schema valid and finite
shadow strict replay = PASS
shadow solve/nonfinite/command-contract failure = 0
Ground Truth runtime usage = none
future horizontal twist usage = none
```

If either smoke pair fails, stop the stage and freeze the negative result. Do not run dynamic seed1.

### 3.3 Dynamic seed1 A/B — combined and rigid_body_motion

Only after both smoke pairs pass:

```text
combined seed1:          baseline + shadow
rigid_body_motion seed1: baseline + shadow
```

Run names:

```text
combined_s1_baseline
combined_s1_shadow
rigid_body_motion_s1_baseline
rigid_body_motion_s1_shadow
```

Commands and gates are identical to 3.2 except for scenario.

In addition, each shadow bag must pass:

```text
candidate history/reconstruction strict equivalence = PASS
shadow previous-control strict equivalence = PASS
shadow first-control strict helper replay = PASS
candidate fallback/count fields exact
production state pairing mismatches = 0
shadow control mismatches = 0
shadow status mismatches = 0
```

If either dynamic seed1 pair fails, stop the stage and do not expand seeds.

### 3.4 Held-out dynamic expansion — seed2 and seed3

Only after all seed1 gates pass, run exactly:

```text
combined seed2 baseline + shadow
combined seed3 baseline + shadow
rigid_body_motion seed2 baseline + shadow
rigid_body_motion seed3 baseline + shadow
```

Run names:

```text
combined_s2_baseline
combined_s2_shadow
combined_s3_baseline
combined_s3_shadow
rigid_body_motion_s2_baseline
rigid_body_motion_s2_shadow
rigid_body_motion_s3_baseline
rigid_body_motion_s3_shadow
```

Do not add seeds, drop failing seeds, change scenario parameters, change the history model, or adjust tolerances after seeing results.

## 4. Strict replay evaluator

For every shadow bag:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

python3 scripts/evaluate_fixed_lag_innovation_mpc_shadow.py \
  results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/<RUN>/bag
```

Pre-registered strict tolerances remain:

```text
query time                                  <= 1e-6 s
history bin sums/reconstruction/v_rel       <= 1e-6
shadow previous control                     <= 1e-6
shadow first control                        <= 1e-6 m/s^2
status/fallback/valid/count fields          exact
31-field schema count/order                 exact
all numeric fields                          finite
```

The evaluator must report:

```text
strict_replay_pass = true
sequence_errors = 0
schema_flag_errors = 0
candidate_fallback_mismatches = 0
candidate_count_mismatches = 0
production_state_pair_mismatches = 0
shadow_control_mismatches = 0
shadow_success_status_mismatches = 0
shadow_solve_nonfinite_contract_failure_count = 0
ground_truth_runtime_usage = none
future_horizontal_twist_usage = none
```

## 5. Production command/state isolation

The formal isolation conclusion requires both independent layers:

### 5.1 Static/data-flow proof

The committed contract tests must continue to prove:

```text
shadow solver is an independent RelativeMpcController
shadow update copies production RelativeMpcInput
only shadow_input.relative_state.tail<2>() and shadow previous_control are replaced
shadow function contains no production acceleration/velocity/position setter call
shadow function contains no transition_to call
shadow function does not write relative_mpc_result_
shadow function does not write last_relative_mpc_control_xy_
shadow function does not write relative_mpc_fallback_count_
shadow failure/terminal reset touches only shadow-owned solver/previous-control
```

### 5.2 Paired runtime proof

For each baseline/shadow pair the A/B evaluator must establish:

```text
state-transition sequence difference = 0
production command-value difference = 0 under logical-cycle pairing
production command enable/disable semantics difference = 0
production Relative-MPC status/fallback sequence difference = 0
```

Unpairable or extra production command cycles are a failure, not a reason to loosen tolerance.

## 6. Safety and no-regression checks

For every new bag, reuse existing project evaluators where applicable. At minimum record:

```text
state sequence
NAV_LAND count
Disarm count
nonfinite trajectory-setpoint count
Relative-MPC fallback/non-solved count
Relative-MPC solve-time P95 and deadline-miss count
Planar Board validity for dynamic scenarios
Ground-Truth false-open count for dynamic scenarios
horizontal tracking RMSE/P95
relative-speed RMSE/P95
online Landing Window longest dwell
GT-counterfactual true-readiness longest dwell
```

These performance quantities are diagnostic until isolation and strict replay pass. They may not be used to justify command authority if an isolation/equivalence gate fails.

## 7. Promotion gate

The stage passes only if all completed planned pairs satisfy:

```text
clean-commit provenance = PASS
Ground Truth runtime leakage = 0
future horizontal twist usage = 0
production command/setpoint difference caused by shadow = exactly 0
production state-transition difference caused by shadow = 0
shadow history/reconstruction strict replay equivalence = PASS
shadow Relative-MPC strict replay equivalence = PASS
shadow solve failure/nonfinite/contract violation = 0
production Relative-MPC fallback/deadline regression = 0
static/rollpitch production behavior regression = 0
dynamic Planar/GT-false-open safety regression = 0
```

Only after those gates pass may the result document report shadow tracking/readiness counterfactual metrics.

Even a successful stage does not authorize dynamic descent/contact. Command authority requires a new separately saved and committed plan and must still satisfy the existing Dynamic Landing Readiness Closure gate, including reproducible true readiness `>=1.00 s` and zero false-open transition.

## 8. Required documentation and commit at stage end

Create/update before the validation-stage commit:

```text
docs/results/FIXED_LAG_INNOVATION_MPC_SHADOW_SAFE_ALTITUDE_20260901.md
docs/results/DATA_PROVENANCE.md
docs/reference/SYSTEM_OVERVIEW.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/README.md
src/aruco_precision_landing_cpp/README.md
docs/guides/OPERATIONS.md
```

Record for every formal run:

```text
Git commit
Git dirty=false
scenario
seed
baseline/shadow mode
exact command
bag path
evaluator command
evaluator result
```

After documentation synchronization:

```bash
git diff --check
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

Then create one validation-stage commit. Do not start the next command-authority/descent stage before that commit exists and the worktree is clean.
