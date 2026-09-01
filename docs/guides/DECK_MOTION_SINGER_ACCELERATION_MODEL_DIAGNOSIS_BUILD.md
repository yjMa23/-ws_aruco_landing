# DeckMotion Singer Acceleration Model Diagnosis Build & Validation

## 1. Scope

This stage is offline-only. Do not modify production `DeckMotionEstimator`, ROS interfaces, YAML, Landing Window, Relative MPC or PX4 configuration.

Inputs are fixed to:

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

No new SITL and no seed2/3 reads are allowed in the design stage.

## 2. Implementation location

Add one scorer:

```text
scripts/diagnose_deck_motion_singer_acceleration_model.py
```

and one regression test:

```text
src/aruco_precision_landing_cpp/test/test_deck_motion_singer_acceleration_model.py
```

Register the regression test with CTest.

The scorer may reuse existing formal replay loaders/helpers. It should not require a new production C++ getter if the frozen replay INPUT/status stream already contains enough information to reconstruct the translation observer.

## 3. Candidate replay

Implement a Python `SingerTranslationReplay` with:

```text
state      = 9-vector [p_N,p_E,p_D,v_N,...,a_D]
covariance = 9x9
uav_velocity_previous
state_time
initialized
```

### 3.1 Initialization

Match production:

```text
p = measurement relative position
v = current UAV NED velocity
a = 0
P diagonal = production initial position/velocity/acceleration variances
```

### 3.2 Propagation

Use exact 3-state Singer `F(dt,tau)` and `Q(dt,tau,q_j)` for each axis.

For each full production observation interval:

1. split filter propagation by production `maximum_sample_dt_s`;
2. propagate state/covariance through each substep;
3. subtract UAV trapezoidal displacement **once** using the full observation `dt` and previous/current UAV velocity;
4. set state time to current sample time.

### 3.3 Update

When formal production status says UPDATED:

- compute candidate innovation/NIS for diagnostics;
- always apply the position update with production measurement covariance;
- do not use candidate NIS to reject the frozen accepted measurement.

When production status says REINITIALIZED, reinitialize. For production rejected/non-monotonic input, preserve the production event semantics and do not let the candidate consume extra measurements.

## 4. Exact discretization regression

Tests must cover:

1. finite positive tau input validation;
2. zero/small dt behavior;
3. deterministic transition against analytic one-axis formulas;
4. Van Loan `Q` symmetry and nonnegative diagonal;
5. very-large-tau (`1e8 s`) transition/Q converges to the production CA formulas within numerical tolerance;
6. block-diagonal 3-axis assembly;
7. UAV displacement applied once per full interval;
8. production-status-driven measurement acceptance;
9. shared tau selection and all four classifications.

No regression test may open ROS bags.

## 5. Formal scoring flow

For each episode:

1. load formal production replay inputs/provenance;
2. require strict production replay equivalence;
3. reconstruct the candidate replay from the exact INPUT/status event stream;
4. reconstruct the frozen full-future INNER cohort;
5. reproduce K0 current RMSE and K0 shared count;
6. run each tau from the frozen grid:

```text
0.25, 0.50, 1.00, 2.00, 4.00 s
```

7. score current acceleration error, fixed lag profile and current-ZOH shared-control feasibility;
8. select exactly one shared tau using the pre-registered worst-RMSE rule;
9. classify automatically.

Ground Truth is only read after each causal candidate state has been produced.

## 6. Required provenance checks

Before candidate classification require:

```text
strict replay origins                 = 622/622 each episode
full-future INNER                     = 127 / 114
K0 current RMSE                       = 0.3971665641 / 0.3723672141 m/s²
K0 current-ZOH shared                 = 10 / 127, 15 / 114
candidate future/GT input usage       = 0
nonfinite candidate output            = 0
```

K0 RMSE comparison tolerance:

```text
1e-9
```

Shared-count baseline must match exactly.

## 7. Formal command

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
source install/setup.bash

/usr/bin/python3 scripts/diagnose_deck_motion_singer_acceleration_model.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

The script should print deterministic JSON. Exit code `0` is reserved for `SINGER_ACCELERATION_MODEL_SUPPORTED_FOR_HELD_OUT_REPLAY`; scientific negative classifications return nonzero without being treated as execution failures.

## 8. Stage exit

Run:

```bash
git diff --check
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

Then synchronize:

```text
README.md
docs/README.md
src/aruco_precision_landing_cpp/README.md
docs/reference/SYSTEM_OVERVIEW.md
docs/guides/OPERATIONS.md
docs/results/DATA_PROVENANCE.md
docs/results/DECK_MOTION_SINGER_ACCELERATION_MODEL_DIAGNOSIS.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
```

and commit a clean checkpoint before any held-out replay or production implementation.
