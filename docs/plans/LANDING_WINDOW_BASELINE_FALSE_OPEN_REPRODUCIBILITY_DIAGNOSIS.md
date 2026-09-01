# Landing Window Baseline False-Open Reproducibility Diagnosis Plan

Date: 2026-09-01

## 1. Objective

Diagnose why the clean-commit 2026-09-01 `rigid_body_motion seed1` **production baseline with fixed-lag shadow disabled** opens the online Landing Window and produces a Ground-Truth false-open, while the frozen 2026-08-31 `rigid_body_motion seed1` baseline does not open the window.

This stage is diagnosis-only. It does not authorize a controller or threshold change.

Frozen conclusion that triggered this plan:

```text
DYNAMIC_SAFE_ALTITUDE_SHADOW_VALIDATION_BLOCKED_BY_BASELINE_FALSE_OPEN_REPRODUCIBILITY
```

## 2. Frozen evidence inputs

Use exactly these two existing episode directories:

```text
OLD = results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1
NEW = results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline
```

Both runs use:

```text
environment = marine
scenario = rigid_body_motion
seed = 1
tracking mode = PREDICTION_INFORMED_REFERENCE_MPC
gnss profile = ideal
velocity feedforward gain = 0.25
rendezvous altitude = 7.0 m
fixed-lag shadow = disabled
relative/final descent = disabled
```

The new run additionally records clean provenance:

```text
git_commit = 9539a7b9ef384ff2f116337f53e73202f2922443
git_dirty = false
```

No new SITL Bag may be generated in this stage.

## 3. Frozen safety thresholds

Do not change or sweep:

```text
horizontal error enter threshold       = 0.15 m
horizontal relative speed threshold    = 0.15 m/s
required satisfied duration            = 1.00 s
```

Do not change prediction lookahead, Relative-MPC parameters, estimator parameters, scenario parameters, seed, marker configuration, or safety logic while diagnosing.

## 4. Questions to answer in order

The diagnosis must distinguish these causes instead of treating them as one issue.

### 4.1 Configuration/provenance difference

Compare the frozen per-episode snapshots byte-for-byte and structurally:

```text
controller_config.yaml
detector_config.yaml
scenario_config.yaml
manifest.json command/config fields
```

Record SHA256 for old/new snapshots and an exact semantic diff. Determine whether any Landing Window, estimator, tracking, timing, sensor, scenario, or detector parameter differs.

If a safety-relevant config difference alone explains the open, stop after proving the causal field and document it. Do not modify production in this stage.

### 4.2 Online Landing Window reject-bit semantics

Reconstruct and compare the full `WAIT_LANDING_WINDOW` timeline for old/new Bags using the existing online decision/debug topics.

At minimum extract per control cycle:

```text
time
landing state
window safe/open boolean
satisfied duration
reject mask / reject reasons
online horizontal error
online horizontal relative speed
marker freshness/age gate
estimator-valid gate
prediction-valid gate
tilt gate
relative-height gate if present
```

Identify:

```text
first cycle where NEW begins its long zero-reject streak
first NEW open transition
OLD cycles at the same scenario phase / motion phase
which reject bits prevent OLD from opening
which online values become permissive in NEW
```

Do not align the two independent runs by raw bag timestamp alone. Use scenario-motion phase or observable deck state where possible, and report any ambiguity.

### 4.3 Ground-Truth versus online error/speed around the false-open

For NEW, freeze a diagnostic window covering at least:

```text
1.5 s before first online open
1.0 s dwell ending at the open transition
1.0 s after the open
```

Compare online values used by Landing Window against offline Ground Truth:

```text
online horizontal error vs GT horizontal error
online relative speed vs GT relative speed
online reject bits vs GT-safe/unsafe classification
```

For OLD, identify analogous rigid-body-motion phase windows by deck state/phase rather than post-hoc selecting the best numerical match.

Quantify bias, RMSE, P95, sign/direction agreement, and threshold-crossing timing for the online horizontal-error and relative-speed quantities.

### 4.4 TargetStateEstimator / relative-velocity path

The current project history already identifies relative-velocity phase/direction error as a readiness bottleneck. Determine whether the new false-open is caused by a more permissive or biased production relative-velocity estimate.

Compare old/new:

```text
TargetStateEstimator update status counts
accepted/rejected update timing
posterior deck velocity
production Relative-MPC current relative velocity
UAV velocity input used for relative velocity
observation age / callback receipt timing
sequence gaps / resets / reinitializations
```

Where replay provenance exists, use the production replay stream instead of approximating from rosbag topic write order. If OLD lacks a newly added provenance topic, explicitly separate directly comparable fields from unavailable fields.

### 4.5 Horizontal-position path

Determine whether the NEW online horizontal error is genuinely lower because of improved closed-loop tracking or is biased by target-position estimation/reference semantics.

Compare:

```text
estimated deck position vs GT deck position
UAV PX4 local position vs GT UAV position where offline-only comparison is valid
production target/reference position
prediction-informed reference candidate/decision
horizontal position error used by Landing Window
```

The diagnosis must distinguish:

```text
true tracking improvement
estimated-target bias
coordinate/time alignment difference
reference-lookahead semantic difference
```

### 4.6 State-machine/timing path

Compare state sequence and entry times relative to observable scenario motion:

```text
TRACK_TARGET
WAIT_LANDING_WINDOW
window satisfied-duration accumulation
any recovery/reset transition
```

Check whether the new run enters `WAIT_LANDING_WINDOW` at a substantially different rigid-body-motion phase and therefore observes an easier segment. This must be reported separately from estimator bias; seed equality alone does not guarantee identical phase at visual handover.

### 4.7 Code/config revision audit

Identify the production revisions between the known 2026-08-31 baseline implementation and current clean commit `9539a7b` that can affect:

```text
LandingWindow input construction
TargetStateEstimator update/reset semantics
prediction-informed reference
tracking controller
control-loop timing
start/runner behavior
scenario start phase
sensor timing
```

Only changes with a plausible data-flow path to the false-open may be considered causal candidates. Do not revert or patch them during this diagnosis stage.

## 5. Required tooling

Prefer extending or adding one offline evaluator that takes exactly `OLD` and `NEW` episode/bag paths and emits machine-readable JSON plus a concise text summary.

Suggested path:

```text
scripts/diagnose_landing_window_baseline_false_open_reproducibility.py
```

The evaluator may reuse existing loaders/functions from:

```text
scripts/evaluate_dynamic_landing_window_truth_gate.py
scripts/analyze_landing_window_truth_rejects.py
scripts/evaluate_horizontal_tracking.py
scripts/evaluate_deck_motion_shadow.py
```

Requirements:

```text
Ground Truth remains offline-only
no threshold sweep
no seed selection
no run regeneration
finite/missing-data checks fail closed
all topic/schema availability reported explicitly
```

Add deterministic unit tests for pure parsing/comparison logic where practical. Do not start ROS nodes or SITL from tests.

## 6. Pre-registered diagnostic classifications

The stage must end in one of these explicit classes:

```text
CONFIG_PROVENANCE_DIFFERENCE_EXPLAINS_FALSE_OPEN
STATE_PHASE_NONDETERMINISM_EXPLAINS_FALSE_OPEN
ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE
ONLINE_HORIZONTAL_POSITION_ESTIMATION_FALSE_SAFE
TIMING_ALIGNMENT_SEMANTICS_EXPLAINS_FALSE_OPEN
MULTI_FACTOR_FALSE_OPEN
ROOT_CAUSE_NOT_IDENTIFIED
```

A classification requires direct evidence. If more than one factor is necessary, use `MULTI_FACTOR_FALSE_OPEN` rather than forcing a single explanation.

## 7. Promotion/exit gate

This stage passes as a diagnosis only when all of the following are documented:

```text
old/new config semantic diff complete
old/new online reject timeline reconstructed
new false-open 1.00 s dwell decomposed into online vs GT error/speed
old/new estimator/relative-velocity comparison complete to available provenance
old/new horizontal-position/reference comparison complete
state-machine/scenario-phase difference quantified
plausible code/config revision candidates audited
one frozen diagnostic classification emitted
```

This diagnosis stage does not by itself re-authorize dynamic shadow validation.

If the root cause implies a production fix, the fix must get its own separately saved and committed implementation plan before code changes. If the cause is scenario-phase nondeterminism rather than a code defect, the next plan must first define a reproducible phase-controlled validation method before generating new formal Bags.

## 8. Required stage-end synchronization

Before the diagnosis commit, synchronize at least:

```text
docs/results/LANDING_WINDOW_BASELINE_FALSE_OPEN_REPRODUCIBILITY_DIAGNOSIS.md
docs/reference/SYSTEM_OVERVIEW.md
docs/results/DATA_PROVENANCE.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/README.md
README.md
src/aruco_precision_landing_cpp/README.md
docs/guides/OPERATIONS.md
```

Then run:

```bash
git diff --check
```

If code/tests are added, also run the full required workspace build/test regression before committing.

## 9. Safety boundary

Throughout this stage:

```text
NO new SITL
NO fixed-lag shadow command authority
NO dynamic descent/contact
NO NAV_LAND
NO auto Disarm
NO threshold/gain/seed tuning
```
