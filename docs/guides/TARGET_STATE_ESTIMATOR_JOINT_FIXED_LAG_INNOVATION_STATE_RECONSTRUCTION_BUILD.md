# TargetStateEstimator Joint Fixed-Lag Innovation State Reconstruction Build and Qualification

## 1. Scope

This stage is offline-only. It adds evaluator/tests and freezes a qualification result. It must not modify production C++ estimator logic, YAML, launch files, Landing Window thresholds, or SITL behavior.

Theory:

```text
docs/reference/TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION.md
```

## 2. Reuse before new code

Reuse:

- `scripts/analyze_target_state_estimator_process_noise.py`
  - 14-field provenance loader;
  - exact production TargetEstimator replay;
  - physical deck truth conversion.
- `scripts/analyze_causal_fixed_lag_innovation_reconstruction.py`
  - receipt-time/history bin semantics;
  - frozen velocity coefficients;
  - control query time mapping.
- `scripts/evaluate_dynamic_landing_window_truth_gate.py`
  - Ground-Truth 1.00 s scoring semantics.
- existing split-channel/replay helpers for non-target reject preservation.

Do not create another estimator model implementation if the existing exact replay can expose the pre-update innovation with a minimal extension inside the new offline evaluator.

## 3. New files

```text
scripts/evaluate_target_state_estimator_joint_fixed_lag_innovation_state_reconstruction.py
src/aruco_precision_landing_cpp/test/test_target_state_estimator_joint_fixed_lag_innovation_state_reconstruction.py
docs/results/TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION.md
```

Register the Python tests in the existing package CMake testing section.

## 4. Baseline replay gate

For every evaluated Bag, replay the production estimator with frozen production parameters and require:

```text
status mismatch count = 0
recorded posterior position max abs error <= 1e-9 m
recorded posterior velocity max abs error <= 1e-9 m/s
```

Any failure stops the stage; no fitted result is valid without exact baseline provenance replay.

## 5. Event extraction

For every production event:

1. preserve sequence order;
2. before update, capture exact replay predicted state `x^-`;
3. run the production replay update;
4. if the event is `kUpdated`, finite and sequence/sample-time continuous, compute horizontal measurement innovation:

```text
nu_p = measurement_xy - predicted_position_xy
```

5. commit the innovation only after update completion at the event receipt/availability time;
6. initialize/reinitialize/rejected/discontinuous events reset the active history segment.

The evaluator must test that no event with availability after the control query can enter its features.

## 6. Feature construction

At control query time use exactly:

```text
history window = 0.40 s
recent = age <= 0.20 s
old = 0.20 < age < 0.40 s
latest-event freshness <= 0.20 s
full continuous history required
```

Construct separate N/E rows but fit one shared two-coefficient model with zero intercept.

## 7. Design fit

Only these two bags may enter fitting:

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
```

Required fit gate:

```text
rank = 2
condition number <= 1e4
finite coefficients
```

The generated JSON must include design row counts per episode and explicitly list every non-design Bag as excluded from fitting.

## 8. Historical held-out state-error gates

On exactly:

```text
combined_s2
combined_s3
rigid_body_motion_s2
rigid_body_motion_s3
```

require:

```text
candidate availability >= 95% each
position-error P95 candidate / baseline <= 0.90 in every episode
aggregate position RMSE candidate / baseline <= 0.90
mean horizontal position error decreases in 4/4 episodes
```

Velocity uses the already frozen fixed-lag coefficients and must retain:

```text
velocity-error P95 candidate / baseline <= 1.10 in every episode
```

This is a no-material-regression check, not a second velocity promotion fit.

## 9. Independent challenge gates

Evaluate without refitting:

```text
PRIMARY NEW rigid baseline
static_s1_shadow
rollpitch_s1_shadow
```

Require candidate availability >=95% each.

For PRIMARY NEW rigid, offline Landing Window target-channel replay using reconstructed relative position and velocity, while preserving all non-horizontal online reject bits, must have:

```text
Ground-Truth false-open transitions = 0
```

For static/rollpitch:

```text
new Ground-Truth false-open transitions = 0
rollpitch GT-valid production-open retention = 100%
```

If an episode has no GT-valid production open, no artificial retention denominator is created.

## 10. Held-out safety replay gates

Using the same reconstructed joint state and preserving recorded non-target reject bits:

```text
historical held-out dynamic false-open transitions = 0
true-safe false-reject aggregate <=15%
true-safe false-reject per episode <=25%
```

A true-safe sample means both GT horizontal error and GT relative speed satisfy the frozen `0.15` thresholds and all non-target online reject bits are clear.

## 11. Promotion conclusion

PASS only if every independent gate passes:

```text
TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_SUPPORTED_FOR_SHADOW_DESIGN
```

Otherwise:

```text
TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_NOT_SUPPORTED
```

Do not relax any gate after inspecting results.

## 12. Regression and stage close

Before result commit:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test --event-handlers console_direct+
colcon test-result --verbose
git diff --check
```

Synchronize:

```text
docs/reference/SYSTEM_OVERVIEW.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/results/DATA_PROVENANCE.md
README.md
src/aruco_precision_landing_cpp/README.md
docs/guides/OPERATIONS.md
docs/README.md
```

Only after the result commit and a clean worktree may a later shadow implementation stage begin.
