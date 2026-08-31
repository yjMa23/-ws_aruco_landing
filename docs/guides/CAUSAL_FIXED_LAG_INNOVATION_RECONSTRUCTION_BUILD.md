# Causal Fixed-Lag Innovation Reconstruction — Build and Validation

## 1. Scope

This guide freezes the offline implementation for [`../reference/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION.md`](../reference/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION.md). It authorizes only a frozen-bag evaluator and tests. No production estimator/controller, ROS interface, YAML/launch, SITL, dynamic descent, contact, `NAV_LAND`, or auto-Disarm change is allowed.

Use exactly these existing bags:

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

## 2. Frozen split and constants

```text
design:
  combined_s1
  rigid_body_motion_s1
held-out:
  combined_s2
  combined_s3
  rigid_body_motion_s2
  rigid_body_motion_s3

history window W                      = 0.40 s
recent/old boundary                   = 0.20 s
latest accepted-event max age         = 0.20 s
oldest boundary                       = open (age == 0.40 excluded)
sequential scoring window             = 0.40 s
one-step dt                           = 0.05 s
improvement threshold                 = 0.005 m/s
maximum design condition κ2(X)        = 1e4
held-out worst-P95 ratio              = 1.10
held-out improving minimum            = 70%
held-out worsening maximum            = 15%
held-out positive episode requirement = 4/4
```

Do not expose split, bins, thresholds, regularization, weights, or multipliers as tuning CLI options.

## 3. Reuse existing validated path

Reuse the parser, replay status mapping, rosbag receipt-time causality, history continuity, `SampleInput`, speed-break extraction, physical scoring, helper-row construction, and sequential previous-control semantics from:

```text
scripts/analyze_causal_relative_velocity_innovation_history.py
scripts/analyze_causal_relative_velocity_innovation_lead.py
scripts/analyze_readiness_sequential_oracle_command_history.py
```

Reuse the production-equivalent ROS-free solver:

```text
build/aruco_precision_landing_cpp/relative_mpc_reference_counterfactual
```

Do not implement another estimator replay schema or Relative-MPC controller.

## 4. Allowed implementation artifacts

Only after this documentation commit may the next stage add:

```text
scripts/analyze_causal_fixed_lag_innovation_reconstruction.py
src/aruco_precision_landing_cpp/test/test_causal_fixed_lag_innovation_reconstruction.py
docs/results/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_REPLAY.md
```

and register the Python test in `src/aruco_precision_landing_cpp/CMakeLists.txt`.

## 5. Input and episode validation

Derive episode names from paths and require each frozen episode exactly once. Fail on missing, duplicate, unknown, or role-mismatched episodes. Never infer design/held-out role from argument order.

## 6. Causal two-bin history

At control time `t_k`:

1. use only estimator events with `bag_time <= t_k`;
2. require latest event finite/valid `kUpdated` and age `<=0.20 s`;
3. require uninterrupted normal-update coverage through the complete previous `0.40 s`;
4. reset/fail closed on initialize, reinitialize, any reject, sequence discontinuity, non-monotonic sample time, malformed/nonfinite required data;
5. exclude an event exactly `0.40 s` old.

Bins are fixed:

```text
recent: 0.00 <= age <= 0.20 s
old:    0.20 < age < 0.40 s
```

Compute:

```text
S_recent = Σ Δv_j in recent
S_old    = Σ Δv_j in old
```

If complete history is unavailable, candidate availability is false and the candidate equals baseline.

## 7. Design matrix

Only design episodes contribute fit rows. For every valid design WAIT/control sample with complete history and finite deck Ground Truth:

```text
r = v_deck,GT - v_deck,production

North: [S_recent,N, S_old,N] -> r_N
East:  [S_recent,E, S_old,E] -> r_E
```

Use all valid design samples. Do not fit only readiness tails, resample scenarios, use held-out rows, or fit to command benefit.

## 8. OLS identification and gate

Fit exactly the shared two-coefficient zero-intercept model:

```text
y = X w + ε
w = [w_recent, w_old]^T
w* = argmin ||Xw-y||²
```

Use SVD-based `numpy.linalg.lstsq(..., rcond=None)` or an equivalent stable OLS solver; do not explicitly invert `X^T X`.

Report:

```text
row count
rank(X)
singular values
κ2(X) = σmax/σmin
w_recent, w_old
design residual RMSE/P95
per-design-episode row count
```

Before held-out scoring require:

```text
X/y finite
row_count > 2
rank(X) == 2
two positive finite singular values
κ2(X) <= 1e4
coefficients finite
```

If this fails, freeze `FIXED_LAG_INNOVATION_RECONSTRUCTION_NOT_IDENTIFIABLE` and stop. No ridge/regularization/bin/split rescue is allowed.

## 9. Anti-leakage structure

Separate the implementation conceptually as:

```text
build_design_matrix(design) -> X,y
fit_fixed_lag_coefficients(X,y) -> frozen coefficients
apply_reconstruction(sample, history, frozen coefficients) -> candidate
score_episode(...) -> metrics
```

Held-out evaluation must never call the fit function. Ground Truth may enter design `y` and offline scoring only; it must never enter candidate feature construction.

A unit test must prove that poisoning held-out targets cannot change the fitted coefficients.

## 10. Candidate application

For valid history:

```text
δv = w_recent*S_recent + w_old*S_old
v_rel,candidate = v_rel,production + δv
```

Change only current relative velocity in candidate Relative-MPC replay. Keep position error, B1/reference trajectory, recorded deck acceleration, other current-state channels, QP cost/horizon/constraints, acceleration limits, slew limits, and previous-control semantics unchanged.

The coefficients are frozen once after design fitting and are never refit per episode or cycle.

## 11. Held-out estimator scoring

Report design and held-out sections separately. Held-out per episode must include at least:

```text
sample count
candidate availability/fallback
recent/old accepted-update counts
|S_recent|, |S_old| summaries
|δv| P50/P95/max
baseline vs candidate current-relative-velocity RMSE/P95
long-speed-break-tail direction cosine/vector error
```

Held-out material-regression guard:

```text
max(candidate held-out episode P95)
<= 1.10 * max(baseline held-out episode P95)
```

Design performance cannot promote the candidate.

## 12. Held-out sequential Relative-MPC scoring

Reuse the fixed `0.40 s` sequential replay. For held-out qualifying zero-reject streaks broken by `RelativeSpeed`:

- use the same fixed pre-endpoint sample sequence;
- initialize from recorded previous control;
- propagate each variant's own solved first control;
- keep recorded position/reference/physical trajectories frozen;
- replace only current relative velocity for candidate/oracle.

Variants:

```text
BASELINE_ESTIMATED_RELATIVE_VELOCITY
FIXED_LAG_INNOVATION_RECONSTRUCTION
ORACLE_RELATIVE_VELOCITY_UPPER_BOUND
```

Last-`0.20 s` metrics:

```text
strict solve failures
command-contract violations
control-delta projection along physical v_rel
one-step true-speed reduction
improving/worsening/neutral fractions
mean reduction
per-episode mean effect
```

## 13. Held-out promotion gate

Support requires all:

```text
design identifiability gate = PASS
4/4 held-out replay finite = PASS
Ground Truth runtime leakage = 0
future horizontal twist usage = 0
all held-out qualifying events candidate-available = PASS
strict solve failures = 0
command-contract violations = 0
held-out improving fraction >= 70%
held-out worsening fraction <= 15%
held-out mean one-step reduction >= 0.005 m/s
4/4 held-out qualifying episode mean effects > 0
held-out worst-P95 ratio <= 1.10
```

If all pass, freeze:

```text
FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN
```

If any held-out gate fails after an identifiable fit, freeze:

```text
FIXED_LAG_INNOVATION_RECONSTRUCTION_NOT_SUPPORTED
```

Passing authorizes only a later **separate theory/build plan** for a default-off MPC-only production shadow. It does not authorize SITL or command authority.

## 14. Required unit tests

Add deterministic tests for at least:

- exact recent/old boundary membership and exact `0.40 s` exclusion;
- full-history/freshness and all reset/reject/nonfinite semantics;
- synthetic two-axis recovery of known shared coefficients;
- zero-intercept baseline identity;
- rank-deficient rejection and `κ2(X)` gate boundary;
- exact frozen design/held-out split;
- held-out-target poisoning cannot change coefficients;
- candidate modifies only current relative velocity;
- sequential previous-control propagation;
- held-out-only aggregation/promotion;
- exact non-identifiable, supported, and not-supported conclusions.

Tests must be ROS-runtime independent and must never arm/run SITL.

## 15. Required evaluator command

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

python3 scripts/analyze_causal_fixed_lag_innovation_reconstruction.py \
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

Keep all six paths explicit in evidence documentation.

## 16. Build, regression and result documentation

After implementation:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

The result file `docs/results/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_REPLAY.md` must record the exact split, OLS rows/rank/singular values/condition, frozen coefficients, design residuals, held-out estimator and command metrics, each gate, final conclusion, and that no SITL/production code changed.

Synchronize in the same implementation commit:

```text
docs/reference/SYSTEM_OVERVIEW.md
docs/results/PREDICTION_INFORMED_MPC_DYNAMIC_READINESS_20260831.md
docs/results/DATA_PROVENANCE.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/README.md
```

If held-out validation fails, remove further additive/innovation-history tuning from the next plan and return to reference/plant closed-loop anticipation. A negative result is a valid completed stage.

## 17. Documentation-stage exit

This theory/build stage is complete only when both documents exist, `NEXT_DEVELOPMENT_PLAN.md` points to this frozen evaluator implementation, the docs index/system overview are synchronized, `git diff --check` passes, and a documentation-only commit has been created. Evaluator code may be written only after that commit.
