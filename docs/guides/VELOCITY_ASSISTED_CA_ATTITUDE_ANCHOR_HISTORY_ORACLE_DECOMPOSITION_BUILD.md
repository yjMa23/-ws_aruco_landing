# Velocity-Assisted CA Attitude Anchor/History Oracle Decomposition — Build & Validation

## 1. Planned artifacts

Only after this plan/reference/build checkpoint is committed may implementation add:

```text
scripts/diagnose_velocity_assisted_ca_attitude_anchor_history_oracle.py
src/aruco_precision_landing_cpp/test/test_velocity_assisted_ca_attitude_anchor_history_oracle.py
```

Register the new regression in CTest.

No production C++ node, launch file, YAML, estimator, controller, Landing Window or descent/contact path may change in this stage.

## 2. Frozen evidence

The evaluator must accept exactly one design episode and read only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

The CLI must not expose a held-out argument and the implementation must not contain the rigid held-out dataset path.

## 3. Reuse boundary

Reuse existing helpers for:

- velocity-assisted B0 runtime-window generation;
- frozen `W=0.15 s` CA solver;
- Ground-Truth UAV/camera-pose interpolation;
- camera-relative PnP-seed-preserving `replace_camera_pose()`;
- CA endpoint scoring, lag-grid scoring, reprojection and acceleration diagnostics;
- baseline provenance checking.

Do not add another corner detector, timestamp mapper, camera extrinsic convention or solver implementation.

## 4. Generation order

Implementation order inside the evaluator:

```text
A. generate complete B0 runtime windows without GT
B. solve/score B0 baseline provenance
C. if B0 mismatch, stop before GT oracle construction
D. load physical UAV GT only after B0 provenance passes
E. construct H1/C1/A1 on one common cohort
F. verify branch invariants
G. solve H1/C1/A1 with unchanged CA solver
H. verify A1 positive-control reproduction
I. apply frozen classification
```

## 5. Branch construction

For each B0 window/current origin, interpolate GT camera rotation for every frame.

Implement pure/testable helpers:

```text
make_h1_history_relative_oracle_window()
make_c1_current_anchor_oracle_window()
make_a1_full_attitude_oracle_window()
rotation_geodesic_error()
branch_invariant_score()
classify_attitude_anchor_history_oracle()
```

H1:

```text
R_i = R_k_prod R_k_gt^T R_i_gt
```

C1:

```text
Q = R_k_gt R_k_prod^T
R_i = Q R_i_prod
```

A1:

```text
R_i = R_i_gt
```

All replacements must use the project helper that preserves camera-relative PnP initialization.

## 6. Frozen invariant checks

At minimum report and gate:

```text
common origin count
GT support missing origins/frames
H1 current-anchor mismatch
H1 GT-relative-history mismatch
C1 GT-current-anchor mismatch
C1 production-relative-history mismatch
A1 GT-attitude mismatch
camera-position mutation count
raw-pixel mutation count
camera-relative-init mutation count
```

The angular invariant tolerance is exactly `1e-7 rad`; mutation counts must be zero.

## 7. Frozen scoring

Score B0/H1/C1/A1 on the exact common cohort using the existing CA endpoint scorer and augment every branch with N/E signed endpoint errors and solver failure counts.

B0 provenance requirement:

```text
abs(RMSE_B0 - 0.1678360101727201) <= 5e-4 m/s
```

A1 positive-control requirement:

```text
abs(RMSE_A1 - 0.08669969093019887) <= 5e-4 m/s
A1 frozen endpoint source-quality gate = PASS
```

H1/C1 use the same frozen source-quality gate; no new accuracy threshold is allowed.

## 8. Required regression tests

At minimum cover:

1. B0 generator has no GT dependency;
2. H1 current frame exactly preserves production anchor;
3. H1 historical relative rotation equals GT on synthetic noncommuting rotations;
4. C1 current frame equals GT current anchor;
5. C1 preserves production historical relative rotation on synthetic noncommuting rotations;
6. A1 replaces camera attitude with GT;
7. H1/C1/A1 preserve camera position;
8. H1/C1/A1 preserve raw corner pixels;
9. H1/C1/A1 preserve camera-relative PnP seed;
10. rotation geodesic metric correctness;
11. missing GT support excludes a whole origin;
12. invariant gate exact boundaries;
13. B0 reproduction tolerance boundary;
14. A1 reproduction tolerance boundary;
15. all pre-registered classification outcomes;
16. baseline mismatch stops before oracle construction/GT loader;
17. construction mismatch stops before classification;
18. positive-control mismatch has precedence over H1/C1 result;
19. serial/parallel solves are numerically identical if parallelism is used;
20. CLI contains no held-out argument or rigid dataset path.

## 9. Execution order

```text
A. implement evaluator + regression + CTest registration
B. targeted regression + git diff --check
C. execute exactly once on combined_s1
D. freeze one classification
E. write result/provenance evidence
F. synchronize SYSTEM_OVERVIEW / NEXT_DEVELOPMENT_PLAN / DATA_PROVENANCE /
   OPERATIONS / docs index / root README / package README
G. full workspace build/test + git diff --check
H. commit completed stage
```

## 10. Reproduction CLI

Planned command:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_velocity_assisted_ca_attitude_anchor_history_oracle.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Output must be one JSON object containing:

```text
frozen parameters
B0 runtime provenance
common-cohort/invariant diagnostics
B0/H1/C1/A1 branch scores
B0/A1 reproduction checks
all gate booleans
held_out_accessed=false
one conclusion string
```

## 11. Final validation

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
export RELATIVE_MPC_PREFIX="$HOME/.local/p8b-mpc/osqp-1.0.0-osqpeigen-0.11.2"
export CMAKE_PREFIX_PATH="$RELATIVE_MPC_PREFIX${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$RELATIVE_MPC_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

The stage is complete only after all synchronized documentation and the result are committed.
