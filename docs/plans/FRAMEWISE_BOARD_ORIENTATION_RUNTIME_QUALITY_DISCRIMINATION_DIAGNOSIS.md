# Framewise Board-Orientation Runtime-Quality Discrimination Diagnosis Plan

## 1. Goal

The immediately preceding frozen diagnosis concluded:

```text
HISTORICAL_RAW_BOARD_ORIENTATION_FRAMEWISE_DIFFERENTIAL_ERROR_DOMINANT
```

The historical raw Board-orientation residual is not materially explained by a window-common bias or a linear-in-age drift. The next question is whether high-error historical frames are identifiable from information that is already available online from the same raw image/PnP frame.

This stage answers only:

```text
Can a pre-registered runtime-observable scalar quality signal discriminate the frozen physical orientation-error tail robustly enough to justify a later reject/downweight design?
```

It does not select a runtime threshold, does not reject any frame, and does not modify production estimation/control.

## 2. Prior evidence and non-circular rationale

The older frozen `PLANAR_BOARD_ORIENTATION_DIAGNOSIS.md` reported, on a different formal matrix, that raw normal error and production Board reprojection RMSE had frame-level correlation `+0.9395`, while tracking marker count was effectively constant. It also associated near-fronto-parallel Board geometry with worse orientation conditioning.

That prior evidence exists before this plan and therefore justifies placing reprojection residual first in a fixed feature precedence. It does not authorize carrying over any threshold or claiming that the same relationship holds on the current frozen `combined_s1` cohort.

## 3. Frozen evidence boundary

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Do not access:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL run, Bag, seed, history window, detector parameter, PnP parameter, reprojection threshold, quality threshold, smoothing parameter, robust loss, visual/inertial weight or source threshold is allowed.

Reuse exactly the historical raw frames contributing to the frozen P0/G2/VI0 cohort under `W=0.15 s`.

## 4. Unit of analysis and de-duplication

The preceding temporal diagnosis contains repeated historical observations because the same raw frame can belong to multiple trailing windows. This stage must not overweight repeated frames.

Construct the runtime P0/G2/VI0 family first, then collect all historical `CornerFrame` entries `i<k` from the frozen `977` origins and de-duplicate them by exact `sample_time_s` within the existing timing tolerance.

For duplicate occurrences require exact equality of:

```text
camera matrix / distortion
object points
image points
camera-relative PnP initialization
raw Board rotation
```

Any duplicate mismatch is a provenance failure.

The final discrimination dataset is one row per unique raw historical frame.

## 5. Frozen physical target

For each unique frame recover:

```text
R_raw = raw Planar-Board R_CD
R_gt  = physical ideal R_CD^GT at the same sample time
error_rad = ||Log(R_gt^T * R_raw)||
```

The previous stage froze the pooled historical orientation residual P95 as:

```text
FROZEN_ERROR_TAIL_RAD = 0.007280286890194448 rad
```

Define the binary tail label without re-estimating a threshold:

```text
tail = error_rad >= FROZEN_ERROR_TAIL_RAD
```

GT is used only after all runtime feature values have been generated. It must not influence feature availability, value, sign, ordering or candidate selection.

## 6. Pre-registered runtime-observable feature set

No feature may be added after seeing the current design result.

All risk features are oriented so **larger value means higher expected orientation risk**.

### F0 — selected-PnP reprojection RMSE

Recompute from the stored raw frame and its production PnP initialization:

```text
F0 = reprojection_rmse_px
```

Inputs are only object points, image points, camera intrinsics/distortion and the raw PnP pose already present in the frame.

### F1 — fronto-parallel score

Using raw `R_CD`:

```text
n_C = R_CD * [0,0,1]^T
F1 = -n_C.z
```

The valid production-facing geometry has `n_C.z < 0`; therefore larger `F1` means the Board is closer to fronto-parallel/facing the optical axis and, from prior evidence, potentially more poorly conditioned for normal estimation.

### F2 — IPPE ambiguity risk

Re-run `SOLVEPNP_IPPE` on the exact same raw object/image points with unchanged intrinsics. After only finite/positive-depth/facing geometry checks, compute the best and second-best candidate reprojection RMSE values:

```text
gap_px = second_best_rmse - best_rmse
F2 = -gap_px
```

Larger F2 means a smaller best-vs-second-best reprojection gap and therefore greater planar-branch ambiguity.

No previous-frame temporal continuity term and no tuned candidate threshold is used in this diagnostic feature.

If fewer than two geometrically legal IPPE candidates exist, F2 is unavailable for that frame.

### F3 — inverse normalized corner spread

Undistort raw image points to normalized camera coordinates, subtract their centroid and compute:

```text
spread = sqrt(mean_j ||p_j - mean(p)||^2)
F3 = 1 / spread
```

Only finite positive spread is valid. Larger F3 means less angular image support.

### F4 — marker scarcity

The raw Board observation uses four corners per accepted marker:

```text
marker_count = corner_count / 4
F4 = -marker_count
```

Larger F4 means fewer markers. This feature is intentionally retained as a negative/constant control because older tracking data suggested it may have little variance.

## 7. Feature invariants

Before GT scoring require:

- F0/F1/F3/F4 use only fields already stored in the raw `CornerFrame` and static camera geometry;
- F2 re-solves only the same-frame raw IPPE geometry;
- no feature accesses current/future frames beyond the sample itself;
- no feature accesses G2, deck-motion GT, UAV GT, estimator output, future trajectory or Landing Window state;
- no feature changes the raw frame or production PnP initialization.

Feature generation must be complete before GT orientation is loaded.

## 8. Metrics

For each feature report:

- valid count / coverage;
- distribution summary;
- Pearson correlation with `error_rad`;
- Spearman rank correlation with `error_rad`;
- pooled ROC AUC for the frozen tail label, using the pre-registered risk direction;
- chronological block AUCs.

Also report overall target statistics:

- unique frame count;
- tail-positive count and prevalence;
- physical error mean/RMSE/P50/P95/max;
- exact frozen-P95 reproduction error.

## 9. Chronological robustness split

No random split is allowed because adjacent image frames are strongly dependent.

Sort unique frames by `sample_time_s`, then split their row indices into exactly five contiguous equal-count blocks using deterministic array splitting.

For each feature:

- compute AUC independently in each block using only valid feature rows;
- a block is evaluable only if it contains both tail and non-tail samples;
- report evaluable block count and worst evaluable AUC.

No model is trained and no threshold is fit, so this is robustness stratification rather than cross-validation training.

## 10. Frozen discrimination gate

A feature is `SUPPORTED` only if all are true:

```text
coverage >= 99%
pooled AUC >= 0.80
5/5 chronological blocks evaluable
worst-block AUC >= 0.75
```

These AUC gates reuse the already-established discrimination standard used elsewhere in the project; they are not selected from the current result.

Pearson/Spearman values remain diagnostic and cannot override the gate.

## 11. Fixed feature precedence and classification

Feature precedence is frozen before evaluation:

```text
F0 reprojection_rmse_px
F1 fronto_parallel_score
F2 ippe_ambiguity_risk
F3 inverse_corner_spread
F4 marker_scarcity
```

If one or more features pass, the first passing feature in this list is the only feature authorized for a separately planned threshold-free/threshold-design next stage:

```text
FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_SIGNAL_SUPPORTED
```

Record:

```text
selected_runtime_quality_signal = first passing feature by frozen precedence
```

If none pass:

```text
FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_SIGNAL_NOT_SUPPORTED
```

and scalar quality-gating/threshold rescue is closed on this design evidence; the next route must be a genuinely multi-frame image-space orientation estimator or another independently justified architecture.

If runtime provenance, de-duplication, feature-before-GT ordering, or frozen P95 reproduction fails:

```text
FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_PROVENANCE_MISMATCH
```

and stop.

## 12. Stop rule

After classification, stop.

Do not in this stage:

- choose a reprojection threshold;
- search a percentile/quantile cutoff;
- reject/downweight frames;
- combine features;
- train a classifier;
- tune detector/PnP settings;
- add a smoothing/filter state;
- run CA endpoint scoring;
- access held-out;
- modify production VI0, estimator, Landing Window or controller;
- enable dynamic descent/contact.

## 13. Implementation landing

Add only:

```text
scripts/diagnose_framewise_board_orientation_runtime_quality.py
src/aruco_precision_landing_cpp/test/test_framewise_board_orientation_runtime_quality.py
```

Register the Python regression in CMake.

Reuse existing helpers for:

- P0/G2/VI0 runtime family construction;
- raw Board rotation recovery;
- GT camera/deck pose interpolation;
- `reprojection_rmse`;
- planar positive-depth/facing checks;
- SO(3) residual/log;
- numeric summaries.

Do not duplicate Bag readers, raw-image decoders, timing mapping, PnP frame loading or GT interpolation.

## 14. Required regression tests

At minimum cover:

1. duplicate frame de-duplication and exact invariant match;
2. duplicate mismatch fails closed;
3. F0 exact reprojection RMSE on synthetic projection;
4. F1 fronto-parallel risk direction;
5. F2 IPPE ambiguity gap sign/availability;
6. F3 corner-spread risk direction;
7. F4 marker-count extraction and invalid non-multiple-of-four case;
8. feature generation contains no GT dependency;
9. orientation-tail label uses the frozen numerical threshold exactly;
10. AUC perfect ordering = 1;
11. AUC reversed ordering = 0;
12. AUC tie handling = 0.5;
13. chronological 5-block deterministic split;
14. discrimination gate coverage boundary;
15. pooled AUC boundary;
16. worst-block AUC boundary;
17. fixed feature-precedence selection;
18. no supported feature classification;
19. runtime predecessor failure stops before GT;
20. no held-out path;
21. no CA solver dependency.

## 15. Validation before completion

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_framewise_board_orientation_runtime_quality.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_framewise_board_orientation_runtime_quality.py \
  results/runtime_attitude_source_capture_20260902/combined_s1

colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

## 16. Safety boundary

This stage is offline diagnosis at safe altitude. Ground Truth is forbidden in runtime feature generation and all production estimator/controller paths. Dynamic descent, touchdown/contact, `NAV_LAND` and automatic Disarm remain forbidden.
