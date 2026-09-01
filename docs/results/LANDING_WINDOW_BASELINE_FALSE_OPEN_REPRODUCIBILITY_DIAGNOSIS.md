# Landing Window Baseline False-Open Reproducibility Diagnosis

Date: 2026-09-01

## 1. Scope

This diagnosis follows the frozen plan:

```text
docs/plans/LANDING_WINDOW_BASELINE_FALSE_OPEN_REPRODUCIBILITY_DIAGNOSIS.md
```

It uses only two already-recorded rigid-body-motion seed1 episodes:

```text
OLD = results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1
NEW = results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline
```

No new SITL Bag was generated. Ground Truth is used offline only.

The diagnosis was triggered because NEW is a clean-commit (`9539a7b`, dirty=false), fixed-lag-shadow-disabled production baseline that produces one Ground-Truth false-open, whereas OLD has no Landing Window open.

## 2. Frozen classification

The diagnosis classification is:

```text
ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE
```

The direct false-open mechanism is not horizontal-position false-safe and not a changed Landing Window threshold. During the 1.00 s dwell preceding NEW's first open:

```text
online horizontal error max       = 0.12598 m
GT horizontal error max           = 0.14851 m
frozen error threshold            = 0.15 m

online relative-speed max         = 0.13525 m/s
GT relative-speed max             = 0.20873 m/s
frozen speed threshold            = 0.15 m/s
```

Both online and GT horizontal error stay inside the frozen position threshold. The online relative-speed estimate stays inside the frozen speed threshold while physical Ground Truth violates it. Therefore the relative-speed gate is the necessary false-safe mechanism.

## 3. Configuration/provenance audit

### 3.1 Detector and scenario snapshots

They are byte-identical:

```text
detector_config.yaml SHA256 = b9109f04b0cc71a9bff5edc5915d9f91cd910789142e191856b6b31be899ebd3
scenario_config.yaml SHA256 = 34525f1c74860900867eb241763ce98f5c4f5ae265f8abc2c5bf5461d6dda8a4
```

The rigid-body scenario therefore keeps exactly the same frozen motion parameters, including seed=1, XY periods/amplitudes, heave, attitude oscillation, and 50 Hz update rate.

### 3.2 Controller snapshot differences

The controller snapshot is not byte-identical because later revisions added explicit parameters for other already-frozen experiments and the new default-off fixed-lag shadow. The semantic additions are:

```text
fixed_lag_innovation_mpc_shadow.enabled = false
relative_mpc.deck_acceleration_disturbance_scale = 1.0
relative_mpc.position_state_weight_scale = 1.0
tracking.gnss_capture_damping.enabled = false
tracking.gnss_capture_damping.gain = 0.25
tracking.gnss_capture_damping.max_relative_speed_mps = 0.20
tracking.gnss_capture_damping.max_extra_velocity_mps = 0.05
tracking.gnss_visual_position_gain = 0.95
```

For the frozen `PREDICTION_INFORMED_REFERENCE_MPC` mode these are default-off, identity-scale, or unrelated-mode parameters. The detector/scenario are identical and no Landing Window threshold differs.

NEW explicitly passes `--prediction-reference-lookahead 0.45`; OLD did not pass the CLI override, but its controller snapshot already contains the same frozen `prediction_informed_reference.lookahead_s=0.45`. This is not a semantic difference.

Conclusion:

```text
CONFIG_PROVENANCE_DIFFERENCE_EXPLAINS_FALSE_OPEN = NOT SUPPORTED
```

## 4. Landing Window reject timeline

Both episodes contain 599 WAIT_LANDING_WINDOW reject-mask samples.

### OLD

```text
zero-reject samples                 = 43 / 599
horizontal-error reject bit count   = 174
relative-speed reject bit count     = 485
longest zero-reject streak          = 0.14997 s
online open transitions             = 0
```

### NEW

```text
zero-reject samples                 = 349 / 599
horizontal-error reject bit count   = 65
relative-speed reject bit count     = 154
longest zero-reject streak          = 13.54977 s
online open transitions             = 1
```

The dominant semantic difference is that NEW stops asserting the RelativeSpeed reject bit for long continuous intervals. This is consistent with the direct false-safe decomposition above.

## 5. False-open dwell decomposition

NEW's first open occurs at approximately simulation time `40.88 s`.

For the preceding 1.00 s:

| Metric | Online | Ground Truth |
| --- | ---: | ---: |
| horizontal error mean | 0.11042 m | 0.13541 m |
| horizontal error P95 | 0.12550 m | 0.14602 m |
| horizontal error max | 0.12598 m | 0.14851 m |
| relative speed mean | 0.08940 m/s | 0.14040 m/s |
| relative speed P95 | 0.13312 m/s | 0.20656 m/s |
| relative speed max | 0.13525 m/s | 0.20873 m/s |

The relative-speed norm bias over the dwell has mean approximately `-0.0510 m/s`, but the more important error is directional:

```text
relative-velocity vector error mean = 0.15242 m/s
relative-velocity vector error P95  = 0.20151 m/s
direction cosine mean               = 0.13295
direction cosine median             = -0.02080
direction cosine minimum            = -0.59970
```

The online relative-velocity direction is therefore nearly uncorrelated with physical Ground Truth through the critical dwell, even while its norm appears safely below 0.15 m/s.

## 6. Velocity-source attribution

Landing Window uses:

```text
v_rel_online = v_deck_TargetStateEstimator - v_uav_PX4
```

The recorded `RelativeMpcInput` current relative velocity reconstructs from these two sources within only small topic-pairing error:

```text
relative-state reconstruction error mean = 0.00643 m/s
P95                                      = 0.02241 m/s
```

During the false-open dwell:

```text
TargetStateEstimator deck-velocity vector error mean = 0.20495 m/s
TargetStateEstimator deck-velocity vector error P95  = 0.24660 m/s
PX4 UAV-velocity vector error mean                    = 0.06756 m/s
PX4 UAV-velocity vector error P95                     = 0.10195 m/s
```

The deck/TargetStateEstimator term is the dominant source of the relative-velocity direction error. PX4 UAV velocity contributes but is not large enough to explain the false-safe alone.

## 7. Estimator update/timing audit

Both runs show continuous accepted estimator operation:

```text
OLD events = 938: 1 initialize + 937 updated
NEW events = 937: 1 initialize + 936 updated
```

There is no evidence that the false-open is caused by estimator reject/reset gaps.

Receipt-minus-sample age differs:

```text
OLD mean / median / P95 ≈ 0.024 / 0.024 / 0.024 s
NEW mean / median / P95 ≈ 0.0119 / 0.012 / 0.012 s
```

The new run actually has fresher callback timing, so a simple observation-staleness explanation is not supported. The relative-velocity direction error remains large despite lower observation age.

## 8. State/scenario phase and closed-loop trajectory reproducibility

The first WAIT_LANDING_WINDOW occurs at different simulation phases:

```text
OLD first WAIT sim time = 28.04 s
NEW first WAIT sim time = 26.92 s
delta                   = -1.12 s
```

Because rigid-body motion includes periods of 6, 8, and 10 seconds, a 1.12 s visual-handover/WAIT phase shift is material. Seed equality therefore does not imply identical closed-loop initial conditions for the WAIT segment.

At the exact simulation-phase interval used by NEW's false-open (`39.88–40.88 s`), OLD and NEW also have materially different physical UAV-relative trajectories:

### OLD same phase

```text
GT horizontal-error mean/max = 0.16388 / 0.18751 m
GT relative-speed mean/max   = 0.20585 / 0.38561 m/s
online relative-speed mean/max = 0.23349 / 0.47331 m/s
```

### NEW same phase

```text
GT horizontal-error mean/max = 0.13607 / 0.14925 m
GT relative-speed mean/max   = 0.14114 / 0.20873 m/s
online relative-speed mean/max = 0.08780 / 0.13525 m/s
```

So NEW genuinely reaches a much closer-to-ready physical trajectory at this phase. This explains why NEW exposes a dangerous near-threshold region that OLD never reaches. It does **not** by itself explain the false-safe: the false-open still requires the online relative-speed estimate to remain below 0.15 m/s while GT exceeds it.

The reproducibility difference is therefore:

```text
closed-loop phase/trajectory difference = contributing trigger condition
relative-velocity estimation false-safe = direct safety-gate failure mechanism
```

## 9. Production revision audit

A clean revision audit from `8992dff` (the later 2026-08-31 prediction-informed tracking validation commit) to `9539a7b` finds:

```text
landing_window.cpp / landing_window.hpp = no diff
target_state_estimator.cpp/.hpp         = no diff
scenario implementation                 = no relevant diff
```

The production-node changes in that interval are the default-off fixed-lag reconstruction history/diagnostic shadow additions. With the runtime parameter false, no second shadow MPC solve is created or applied; previously frozen source contracts and deterministic same-input tests prove no production solver/state/setpoint aliasing.

The OLD Bag itself predates clean Git provenance and was generated from a development worktree, so exact commit identity cannot be retroactively asserted. Nevertheless its frozen controller/detector/scenario snapshots and current evaluator replay do not reveal a Landing Window threshold or estimator configuration change that explains the false-open.

Conclusion:

```text
production Landing Window semantic revision as root cause = NOT SUPPORTED
```

## 10. Final causal interpretation

The current evidence supports the following chain:

```text
independent SITL timing/visual-handover phase differs
→ closed-loop UAV trajectory differs
→ NEW enters a physically near-ready interval
→ TargetStateEstimator relative-velocity phase/direction error remains large
→ online relative-speed norm is underestimated below 0.15 m/s
→ RelativeSpeed reject bit remains clear for >= 1.00 s
→ Landing Window opens
→ offline GT finds relative speed up to 0.20873 m/s
→ false-open safety gate fails
```

The direct diagnostic classification is therefore frozen as:

```text
ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE
```

`STATE_PHASE_NONDETERMINISM_EXPLAINS_FALSE_OPEN` is not used as the primary classification because phase/trajectory variation only determines whether the system visits the near-ready region; it does not turn a GT-unsafe speed into an online-safe speed. The actual unsafe authorization is caused by the relative-velocity estimation error.

## 11. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

/usr/bin/python3 scripts/diagnose_landing_window_baseline_false_open_reproducibility.py \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1 \
  results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline
```

The script reports machine-readable JSON and exits non-zero only if it cannot establish one of the pre-registered false-safe classifications.

## 12. Safety boundary and next action

No threshold or controller parameter is changed in this stage. No new SITL was run.

Still prohibited:

```text
dynamic shadow expansion
fixed-lag command authority
dynamic relative/final descent
dynamic contact/touchdown
NAV_LAND
automatic Disarm
```

The next highest-value step is not to rerun seed1. It is to use the already frozen fixed-lag innovation reconstruction as an **offline-only Landing Window relative-speed veto candidate** and test whether it catches this new false-open while preserving previously safe static/rollpitch behavior and avoiding material held-out dynamic regression. That candidate requires its own saved/committed plan before evaluation or implementation.
