# Causal Multi-Frame Raw-Image Board-Orientation Estimator Build and Validation

## 1. Scope

This guide implements and validates only the offline candidate defined in:

```text
docs/reference/CAUSAL_MULTIFRAME_BOARD_ORIENTATION_ESTIMATOR.md
```

The implementation must not alter any production ROS node, detector parameter, controller parameter, Landing Window threshold or descent/contact safety gate.

## 2. Reused components

Reuse existing code rather than duplicating I/O or geometry:

```text
scripts/evaluate_joint_image_space_planar_board_pose_twist.py
  load_corner_frames
  collect_causal_corner_window
  window_has_minimum_evidence
  so3_exp
  optimizer constants

scripts/diagnose_joint_visual_twist_error_source_oracle.py
  camera_relative_init

scripts/evaluate_visual_inertial_historical_camera_relative_rotation.py
  runtime_families

scripts/evaluate_visual_inertial_relative_rotation_error_source_oracle_decomposition.py
  _gt_rotation_factors
  _g2_relatives
  score_branch_windows
  material_recovery_pass
  rotation_geodesic
```

Do not add a second rosbag raw-image decoder, ArUco detector implementation or camera-info mapper.

## 3. New files

Add:

```text
scripts/evaluate_causal_multiframe_board_orientation_estimator.py
src/aruco_precision_landing_cpp/test/test_causal_multiframe_board_orientation_estimator.py
```

Register the test in:

```text
src/aruco_precision_landing_cpp/CMakeLists.txt
```

## 4. Candidate data structure

Use a small immutable result structure containing at least:

```text
sample_time_s
omega_ned_radps[3]
visual_rotations[]
fit_residual_px[]
solver_nfev
```

The number and sample times of `visual_rotations` must exactly match the input causal window.

## 5. Orientation residual implementation

For each causal frame:

1. recover raw same-frame PnP translation with `camera_relative_init(frame)`;
2. compute endpoint raw deck orientation:

```text
R_ND,k = R_NC,k * R_CD,k_raw
```

3. for state `omega` and `tau=t_i-t_k`:

```text
R_ND,i = Exp(omega*tau) * R_ND,k
R_CD,i = R_NC,i^T * R_ND,i
```

4. project each object point using fixed raw translation;
5. return stacked `projected - measured` pixel residuals.

Invalid depth or nonfinite geometry must return a large finite residual during optimization and fail the final candidate check.

## 6. Solver

Freeze:

```text
state dimension = 3
initial state   = zeros(3)
method          = trf
loss            = linear
```

Reuse the existing image-space solver's:

```text
MAX_NFEV
OPT_TOL
INVALID_RESIDUAL_PX
```

No new optimization threshold is tuned from the design episode.

## 7. Final candidate validation

After optimization require:

```text
solver success
omega finite
all output rotations proper SO(3)
all final projected depths positive
all final residuals finite
max abs residual < existing INVALID_RESIDUAL_PX
endpoint visual orientation matches raw endpoint within existing invariant tolerance
raw per-frame camera-relative translation unchanged
```

The candidate output must not mutate the input `CornerFrame` objects.

## 8. Design source generation

For each origin in the frozen `load_corner_frames(combined_s1)` sequence:

```text
causal = collect_causal_corner_window(frames, origin_time, 0.15)
```

Reject insufficient evidence using the existing `window_has_minimum_evidence` contract.

Run the orientation solver once. No alternate window or retry model is allowed.

Separately construct frozen `vi0.runtime_families(combined_s1)` for predecessor reproduction and G2-supported VI0 scoring.

Candidate/VI0 origin pairing must be by endpoint sample time with existing `1e-12 s` tolerance. Missing candidate support fails that origin closed.

## 9. GT ordering

Required call order inside `evaluate(...)`:

```text
1. build raw corner frames
2. build all orientation candidates
3. build runtime P0/G2/VI0 families
4. verify runtime provenance/support
5. only now call load_pose_oracles(...)
6. score raw/candidate Board orientation
7. score B0/candidate VI0 camera-relative rotation
```

Regression tests must patch the GT loader and prove it is not called after an early runtime/provenance failure.

## 10. Board-orientation scorer

For every candidate window and each historical frame `i<k`:

- compute physical `R_CD,i^GT` using existing GT camera/deck factors;
- score raw `R_CD,i^raw` and candidate `R_CD,i*` on the same occurrence;
- report pooled numerical summaries.

The design predecessor must reproduce:

```text
raw occurrence count = 3907
raw RMSE = 0.004469753098627027 rad
raw P95  = 0.007280286890194448 rad
```

Use `1e-10 rad` reproduction tolerance.

## 11. Candidate VI0 branch

For every G2-supported frozen origin:

1. match the orientation candidate window by endpoint time;
2. use its candidate `R_CD,i*` sequence;
3. use the unchanged G2 relative camera factors;
4. call the existing frozen fitted-branch builder;
5. score candidate camera-relative rotation with the existing branch scorer.

Do not change the fitted constant deck-rate implementation.

The raw B0 predecessor must reproduce:

```text
pooled RMSE = 0.004232124566851986 rad
oldest RMSE = 0.004061139059675878 rad
```

## 12. Chronological stability

Sort design origins by endpoint sample time and split into exactly five contiguous blocks with deterministic `numpy.array_split`.

For each block score B0 and candidate pooled camera-relative RMSE on the same origins and report:

```text
candidate_rmse / B0_rmse
```

All blocks must be evaluable. Worst ratio must be `<=0.90`.

No block-specific parameter exists.

## 13. Held-out access guard

The evaluator CLI accepts design episode as the positional argument and optional:

```text
--held-out <episode>
```

But held-out evaluation must execute only when the design result is exactly:

```text
CAUSAL_MULTIFRAME_BOARD_ORIENTATION_DESIGN_SUPPORTED_FOR_HELDOUT
```

If design fails, a supplied held-out path must not be opened and result must report:

```text
held_out_accessed=false
```

Regression tests must patch the held-out source loader and prove no call occurs after design failure.

## 14. Test matrix

Targeted tests must include:

- exact endpoint anchor;
- synthetic constant-rate recovery;
- synthetic noisy historical orientation/corners improve under bundle fit;
- fixed translation preservation;
- no G2 use inside orientation optimizer source;
- invalid depth/nonfinite fail closed;
- insufficient evidence fail closed;
- predecessor reproduction boundary;
- Board material gate boundary;
- VI0 material gate boundary;
- five chronological block boundary;
- design classification precedence;
- held-out access guard;
- same fixed parameters used for held-out;
- no CA solver or production controller dependency.

## 15. Reproduction commands

Targeted regression:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_causal_multiframe_board_orientation_estimator.py
```

Design qualification:

```bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_causal_multiframe_board_orientation_estimator.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Held-out may be added only after design PASS and without changing any parameter:

```bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_causal_multiframe_board_orientation_estimator.py \
  results/runtime_attitude_source_capture_20260902/combined_s1 \
  --held-out results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

Full regression before stage completion:

```bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

## 16. Expected completion artifacts

If design fails:

- freeze the design failure result;
- do not access held-out;
- synchronize `SYSTEM_OVERVIEW.md` and `NEXT_DEVELOPMENT_PLAN.md`;
- close this exact model structure.

If design and held-out pass:

- freeze source qualification only;
- still do not modify production;
- next plan must explicitly qualify the source through the downstream CA endpoint and dynamic-readiness safe-altitude chain.
