# Fixed-Lag Innovation MPC Shadow — Dynamic Safe-Altitude Validation Plan

## 1. Authorization and scope

This stage is authorized only because the previous deterministic isolation stage froze:

```text
FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION_PASS
```

The stage evaluates runtime behavior and usefulness on dynamic Marine scenarios. It remains safe-altitude only.

Forbidden throughout this stage:

```text
relative descent
final descent
touchdown/contact
NAV_LAND
automatic Disarm
shadow command authority
re-fitting or tuning fixed-lag coefficients
changing Landing Window thresholds/dwell
```

## 2. Frozen controller and shadow configuration

```text
environment = marine
tracking mode = PREDICTION_INFORMED_REFERENCE_MPC
rendezvous altitude = 7.0 m PX4 local altitude
prediction reference lookahead = 0.45 s
velocity feedforward gain = 0.25
relative_mpc maximum acceleration = 1.5 m/s^2
relative_mpc maximum acceleration increment = 0.25 m/s^2/cycle
shadow history window = 0.40 s
shadow recent bin = [t-0.20, t]
shadow old bin = (t-0.40, t-0.20)
w_recent = 1.0841008128249028
w_old = -0.24123558180605872
```

Baseline and shadow runs differ only by:

```text
--enable-fixed-lag-innovation-mpc-shadow
```

## 3. Output root and provenance

Use exactly:

```text
results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901
```

Every run must be generated from the clean plan commit and runner manifest must record:

```text
git_commit = current validation commit
git_dirty = false
scenario
seed
exact command
```

Do not overwrite an existing episode directory.

## 4. Stage A — dynamic seed1

Run exactly four episodes:

```text
combined_s1_baseline
combined_s1_shadow
rigid_body_motion_s1_baseline
rigid_body_motion_s1_shadow
```

Use `scripts/run_deck_motion_shadow_experiments.py` with:

```text
--environment marine
--tracking-mode PREDICTION_INFORMED_REFERENCE_MPC
--prediction-reference-lookahead 0.45
--velocity-ff-gain 0.25
--scenarios combined rigid_body_motion
--seeds 1
--require-clean-git
--record-duration 30
```

Baseline adds:

```text
--episode-suffix baseline
```

Shadow adds:

```text
--episode-suffix shadow
--enable-fixed-lag-innovation-mpc-shadow
```

### 4.1 Seed1 hard gates

All four episodes must satisfy runner safety gates:

```text
Safety Gate = PASS
Planar Board Gate = PASS
GT false-open Gate = PASS
unsafe descent/contact state count = 0
NAV_LAND = 0
Disarm = 0
```

Each shadow bag must additionally satisfy `scripts/evaluate_fixed_lag_innovation_mpc_shadow.py`:

```text
strict_replay_pass = true
candidate fallback/count mismatch = 0
production state pair mismatch = 0
shadow control mismatch = 0
shadow success/status mismatch = 0
shadow solve/nonfinite/contract failure = 0
Ground Truth runtime usage = none
future horizontal twist usage = none
```

Run deterministic same-input isolation on the two dynamic shadow bags. Require every production mismatch count to equal 0 and first-control/previous-control max error to equal `0.0`; the fixed injection index remains `200` on the first supplied bag.

### 4.2 Seed1 closed-loop no-material-regression gate

Run `scripts/evaluate_horizontal_tracking.py` on every baseline and shadow bag. For each same-scenario seed1 pair require:

```text
shadow horizontal_position_rmse_m / baseline <= 1.10
shadow relative_velocity_rmse_mps / baseline <= 1.10
shadow mpc_fallback_count = baseline mpc_fallback_count = 0
shadow mpc_deadline_miss_count = baseline mpc_deadline_miss_count = 0
shadow mpc_solve_time_p95_ms < 50.0
```

These are material-regression guards, not claims of bitwise closed-loop equality.

If any seed1 hard/no-regression gate fails, freeze the negative result and do not run seed2-3.

## 5. Stage B — held-out seed2 and seed3 expansion

Only after all seed1 gates pass, run exactly eight episodes:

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

Use the identical runner configuration from Stage A with:

```text
--seeds 2 3
```

Apply the same per-episode Safety/Planar/GT-false-open, runtime strict replay, same-input isolation, MPC fallback/deadline, and 1.10 tracking-RMSE material-regression gates.

Do not add seeds, remove a failing seed, change scenario parameters, or loosen a gate after observing results.

## 6. Runtime-shadow usefulness gate

Only after all six dynamic shadow episodes pass safety/equivalence/isolation, run the frozen causal reconstruction evaluator on the six **new shadow bags** using receipt-time event semantics:

```bash
python3 scripts/analyze_causal_fixed_lag_innovation_reconstruction.py \
  --event-time-source receipt \
  <combined_s1_shadow/bag> \
  <combined_s2_shadow/bag> \
  <combined_s3_shadow/bag> \
  <rigid_body_motion_s1_shadow/bag> \
  <rigid_body_motion_s2_shadow/bag> \
  <rigid_body_motion_s3_shadow/bag>
```

The evaluator may compute a diagnostic receipt-time seed1 fit, but runtime/held-out candidate scoring must continue to apply the frozen coefficients:

```text
w_recent = 1.0841008128249028
w_old = -0.24123558180605872
```

Original design/held-out provenance remains:

```text
design provenance = combined seed1 + rigid seed1
held-out promotion = combined seed2-3 + rigid seed2-3
```

Require the original held-out promotion gate unchanged:

```text
4/4 held-out replay finite
Ground Truth runtime leakage = 0
future horizontal twist usage = 0
all qualifying held-out events available
strict solve failures = 0
command-contract violations = 0
held-out improving fraction >= 0.70
held-out worsening fraction <= 0.15
held-out mean one-step true-speed reduction >= 0.005 m/s
held-out episode mean effect > 0 for 4/4 episodes
candidate worst relative-velocity P95 <= 1.10 * baseline
```

This Ground Truth usage is offline scoring only. It must not enter the runtime shadow candidate.

## 7. Readiness diagnostics

For all six new dynamic shadow bags record, without changing any gate:

```text
online Landing Window longest zero-reject dwell
GT speed-only counterfactual longest dwell
GT speed+horizontal-error counterfactual longest dwell
```

Use the existing `scripts/analyze_landing_window_truth_rejects.py` semantics: only horizontal-error/relative-speed bits may be replaced by Ground Truth while all other online safety bits remain unchanged.

These readiness values are diagnostic. A shadow-only candidate cannot improve the actual closed-loop state because it has no command authority.

## 8. Stage conclusion labels

If every safety/equivalence/isolation/no-regression gate passes and the original held-out usefulness gate passes:

```text
FIXED_LAG_INNOVATION_MPC_SHADOW_DYNAMIC_SAFE_ALTITUDE_VALIDATED
```

This may authorize only a separately planned **safe-altitude command-authority A/B** for the fixed-lag candidate.

If runtime strict replay or same-input isolation fails:

```text
FIXED_LAG_INNOVATION_MPC_SHADOW_DYNAMIC_EQUIVALENCE_FAILED
```

If closed-loop baseline-vs-shadow material-regression guard fails:

```text
FIXED_LAG_INNOVATION_MPC_SHADOW_DYNAMIC_REGRESSION
```

If safety/equivalence/isolation pass but the original held-out usefulness gate fails:

```text
FIXED_LAG_INNOVATION_MPC_SHADOW_RUNTIME_USEFULNESS_NOT_SUPPORTED
```

No conclusion from this stage authorizes descent/contact.

## 9. Stage completion

Before committing the stage result, create/update:

```text
docs/results/FIXED_LAG_INNOVATION_MPC_SHADOW_DYNAMIC_SAFE_ALTITUDE_VALIDATION.md
docs/results/DATA_PROVENANCE.md
docs/reference/SYSTEM_OVERVIEW.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/README.md
src/aruco_precision_landing_cpp/README.md
docs/guides/OPERATIONS.md
```

Record the exact run commit, dirty status, episode paths, safety counts, strict replay output, same-input output, tracking metrics, held-out usefulness gate, readiness diagnostics, and frozen conclusion.

Run final regression and `git diff --check`, then commit the complete stage before any command-authority plan is created.
