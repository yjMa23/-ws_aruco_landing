# Simulator GT Velocity Clean Capture Re-Qualification Plan

## Goal

Validate the repaired PX4 top-level model-resolution path with exactly one new clean safe-altitude `marine/combined/seed1` capture, then run the already frozen simulator GT odometry source/frame/time/derivative contract without changing any gate.

This is a source-contract re-qualification stage only. It does not authorize rigid held-out access, runtime-source scoring, production GT/source switch, Landing Window changes, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.

## Prerequisite checkpoint

Implementation checkpoint:

```text
bfade72 repair simulator gt velocity model resolution
SIMULATOR_GT_VELOCITY_TOP_LEVEL_MODEL_RESOLUTION_REPAIR_READY_FOR_CLEAN_CAPTURE_PLAN
```

The implementation preserves upstream `PX4_GZ_MODELS` by default and overrides the top-level PX4 model root only under `--record-uav-gt-velocity` so the project-owned `models_gt_velocity/x500_mono_cam_down/model.sdf` is actually instantiated.

Fresh implementation regression before this plan:

```text
simulator GT capture contract   9/9 PASS
attitude recorder contract      8/8 PASS
experiment/runner               55/55 PASS
full workspace                  552 tests, 0 failures
```

## Frozen capture parameters

Run exactly one episode:

```text
environment = marine
scenario = combined
seed = 1
tracking mode = PREDICTION_INFORMED_REFERENCE_MPC
gnss profile = ideal
velocity feedforward gain = 0.25
prediction reference lookahead = 0.45 s
record camera debug = true
record UAV GT velocity = true
startup timeout = 180 s
record duration = 30 s
require clean git = true
```

Do not enable:

```text
fixed-lag innovation control authority
relative descent
final descent
contact stabilization authority
NAV_LAND
automatic Disarm
```

Output root is frozen to:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903
```

The path is currently unused and `/tmp` has about 62 GB free, so no `/home` Bag storage is authorized for this run.

## Exact runner command

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
source install/setup.bash

python3 scripts/run_deck_motion_shadow_experiments.py \
  --output /tmp/simulator_gt_velocity_capture_requalification_20260903 \
  --environment marine \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --gnss-profile ideal \
  --velocity-ff-gain 0.25 \
  --prediction-reference-lookahead 0.45 \
  --record-camera-debug \
  --record-uav-gt-velocity \
  --scenarios combined \
  --seeds 1 \
  --startup-timeout 180 \
  --record-duration 30 \
  --require-clean-git
```

No parameter/gate may be changed after seeing the run.

## Qualification order

After the runner exits, use only the new `combined_s1` episode.

### Gate 1 — infrastructure / provenance

Require:

```text
manifest git_dirty=false
manifest commit = clean current plan/implementation history
rosbag opens successfully
no ENOSPC / SQLite storage failure
episode retains safe-altitude/no-descent/no-contact configuration
```

Infrastructure failure is not a source PASS/FAIL. Do not rerun automatically unless a new recovery plan is first committed.

### Gate 2 — source existence

Inspect `/simulation/uav/ground_truth_odometry` count.

If:

```text
Count = 0
```

stop immediately and classify the repaired source path as still not producing samples. Do not loosen plugin/frame/numerical gates and do not access held-out data.

If:

```text
Count > 0
```

continue to the frozen validator.

### Gate 3 — frozen native GT contract

Run the existing validator unchanged:

```bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/validate_simulator_gt_velocity_capture.py \
  /tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

Mandatory gates remain exactly:

```text
finite GT pose/twist                       = 100%
source rate                                >= 50 Hz
sample period P95                          <= 25 ms
visual-origin latest-prior GT coverage     >= 99%
visual-origin bracketing GT coverage       >= 99%
frame/time semantic validator              PASS
linear derivative agreement RMSE/P95       <= 0.05/0.10 m/s
angular derivative agreement RMSE/P95      <= 0.05/0.10 rad/s
5 chronological blocks                     = 5/5
worst-block linear RMSE                     <= 0.08 m/s
Safety / Planar / GT false-open             PASS
NAV_LAND / automatic Disarm                 0 / 0
descent/contact                             disabled
```

Central derivative span remains `<=30 ms`.

## Allowed conclusions

If source remains absent or any mandatory gate fails:

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_NOT_SUPPORTED
```

If every mandatory gate passes:

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING
```

A PASS still does not authorize runtime source scoring in this same stage. That requires a new committed plan.

## Closeout

Record exact provenance/counts/gates in a new result file, synchronize `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, relevant README/provenance text, run targeted/fresh regression as appropriate, commit the complete stage, and verify the working tree is clean.
