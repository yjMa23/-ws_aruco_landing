# Tracked Board Optical-Flow Camera-Motion Subchannel Oracle Decomposition Plan

## 1. Goal

The previous frozen oracle decomposition concluded:

```text
TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_ERROR_DOMINANT
```

with B0/C0 horizontal velocity RMSE:

```text
B0 = 0.17232922190618263 m/s
C0 = 0.036963604962928914 m/s
```

This stage must determine whether C0 recovery is dominated by runtime camera translation history, runtime camera attitude/relative-rotation history, or their interaction.

## 2. Data and safety boundary

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Forbidden:

- reserved rigid held-out;
- new SITL/Bag/seed;
- production detector/controller/YAML/topic changes;
- Ground Truth runtime correction;
- Landing Window threshold/dwell changes;
- relative/final descent, contact, `NAV_LAND`, automatic Disarm.

Ground Truth is offline oracle/scoring only and may be loaded only after the B0 runtime candidate/provenance cohort is frozen.

## 3. Baseline and full-camera replay gates

Reuse the committed oracle machinery from `0559ad4` and require:

```text
B0 origin count                       = 983
B0 horizontal RMSE                    = 0.17232922190618263 m/s
B0 P95                                = 0.2999514589865171 m/s
B0 best lag                           = +0.10 s
C0 horizontal RMSE                    = 0.036963604962928914 m/s
C0 P95                                = 0.052177306415565644 m/s
C0 best lag                           = 0.00 s
```

Tolerance for scalar replay values: `1e-9`.

If B0/C0 cannot be reproduced, freeze provenance mismatch and stop.

## 4. Frozen subchannel branches

All branches preserve B0 raw tracked correspondence, B0 current camera-relative PnP Board geometry, B0 origin/track identity and unchanged first-order midpoint twist solve.

### CT0 — physical camera translation only

Replace the previous/current camera **translation displacement** with physical GT camera translation displacement while preserving the B0 runtime camera rotations at the corresponding image times.

Do not mix absolute Gazebo/PX4 local origins. Construct physical translation only as a relative displacement over the frame pair:

```text
dp_camera_GT = p_camera_GT(current) - p_camera_GT(previous)
```

and re-anchor that displacement to the B0 runtime current camera position:

```text
p_current_CT0  = p_current_B0
p_previous_CT0 = p_current_B0 - dp_camera_GT
```

Runtime current/previous camera rotations remain B0.

### CR0 — physical camera attitude/relative rotation only

Replace camera attitude history with physical GT relative rotation while preserving B0 runtime camera translation displacement.

Avoid absolute orientation-frame mixing by preserving the B0 runtime current camera orientation as anchor and importing only physical relative rotation:

```text
R_rel_GT = R_camera_GT(previous)^T R_camera_GT(current)
R_current_CR0  = R_current_B0
R_previous_CR0 = R_current_B0 R_rel_GT^T
```

B0 camera positions remain unchanged.

### C0 — full physical camera-motion positive reference

Reuse the corrected committed C0 branch as the full-camera oracle reference. It must not be redefined from new data-dependent choices.

## 5. Scoring

For B0, CT0, CR0, C0 report:

```text
origin coverage vs B0
horizontal RMSE/P95
RMSE/B0 ratio
best lag on {-0.10,-0.05,0,+0.05,+0.10} s
5 chronological block RMSE
worst block RMSE
construction/support failure count
```

## 6. Frozen material gate

CT0 or CR0 is material only if all hold:

```text
coverage vs B0 >= 99%
RMSE/B0 <= 0.70
P95 <= B0 P95
abs(best lag) <= 0.05 s
worst block RMSE <= 0.12 m/s
```

Additionally record recovery fraction toward C0:

```text
recovery_fraction = (RMSE_B0 - RMSE_branch) / (RMSE_B0 - RMSE_C0)
```

This is diagnostic only and is not a tuning threshold.

## 7. Frozen classification

```text
only CT0 material
-> TRACKED_BOARD_OPTICAL_FLOW_CAMERA_TRANSLATION_ERROR_DOMINANT

only CR0 material
-> TRACKED_BOARD_OPTICAL_FLOW_CAMERA_ATTITUDE_HISTORY_ERROR_DOMINANT

CT0 and CR0 material
-> TRACKED_BOARD_OPTICAL_FLOW_CAMERA_TRANSLATION_AND_ATTITUDE_BOTH_MATERIAL

neither material while C0 remains material
-> TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_INTERACTION_DOMINANT

B0/C0 replay mismatch
-> TRACKED_BOARD_OPTICAL_FLOW_CAMERA_SUBCHANNEL_PROVENANCE_MISMATCH
```

No threshold/window/source/gain may be changed after observing scores.

## 8. Allowed implementation

Only:

- offline diagnostic script;
- deterministic regression test;
- CTest registration;
- result document and required documentation synchronization.

Reuse `diagnose_tracked_board_optical_flow_velocity_error_source_oracle.py` helpers. Do not modify the committed B0 evaluator or previous oracle classification.

## 9. Stop rule

This stage ends after classification, targeted/full regression, synchronized documentation and Git commit. It does not authorize implementing a runtime replacement in the same stage.
