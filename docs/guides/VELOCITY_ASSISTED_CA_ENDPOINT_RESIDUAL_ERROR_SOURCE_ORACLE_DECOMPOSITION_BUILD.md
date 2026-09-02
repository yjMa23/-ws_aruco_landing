# Velocity-Assisted CA Endpoint Residual Error-Source Oracle Decomposition — Build & Validation

## 1. Planned artifacts

Only after this plan/reference/build checkpoint is committed may implementation add:

```text
scripts/diagnose_velocity_assisted_ca_endpoint_residual_error_source_oracle.py
src/aruco_precision_landing_cpp/test/test_velocity_assisted_ca_endpoint_residual_error_source_oracle.py
```

No production C++ node, estimator, controller, launch file, YAML parameter, Landing Window threshold, descent path or contact path is modified.

## 2. Frozen evidence and reuse boundary

Read only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Do not open:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

Reuse the existing offline helpers and frozen semantics for:

- raw image/camera_info decoding;
- Planar Board corner extraction and board geometry;
- PX4 VehicleOdometry sample-time mapping;
- velocity-assisted historical body translation using mapped NED velocity and piecewise-linear integration;
- production body/camera attitude history and frozen camera extrinsic;
- current camera-relative PnP pose initialization;
- constant-acceleration joint image-space solver;
- physical GT camera/deck loading, interpolation, coordinate conversion and scoring;
- lag-grid and reprojection metrics.

The diagnosis may add only the minimum branch-construction/oracle plumbing needed to replace one frozen input channel at a time.

## 3. Frozen solver design

Use exactly:

```text
motion history H = 0.20 s
CA solver window W = 0.15 s
loss = existing linear loss
bounds/tolerances/max iterations = predecessor values
```

`W=0.20 s` is not evaluated in this stage. The design cohort, origin timestamps, marker IDs/object points and optimizer settings are held fixed across all branches.

## 4. Required branches

Implement exactly:

```text
B0 = velocity-assisted translation + production camera attitude + raw corners + production PnP initialization
A1 = B0, replacing only camera attitude/history with physical GT attitude
I1 = B0, replacing only raw corner pixels with ideal GT-consistent projections
P1 = B0, replacing only solver pose initialization with physical GT deck pose
S0 = physical GT camera pose + ideal GT corners + physical GT deck-pose initialization
```

The velocity-assisted historical translation remains frozen in B0/A1/I1/P1. S0 is a full physical solver/model sanity oracle and may use the physical GT camera position as specified in the plan/reference.

No pairwise A1+I1/A1+P1/I1+P1 branch may be introduced after seeing results.

## 5. Baseline provenance requirement

Before GT oracle replacement is allowed, construct the complete B0 runtime candidate family without any Ground Truth argument.

B0 must reproduce the predecessor frozen `W=0.15 s` endpoint-velocity result within:

```text
abs(R_B0 - 0.1678360101727201) <= 0.0005 m/s
```

If this fails, stop with:

```text
VELOCITY_ASSISTED_CA_ENDPOINT_ORACLE_BASELINE_PROVENANCE_MISMATCH
```

and do not interpret oracle branches.

## 6. Common-cohort construction

After B0 is complete, load GT support and retain only origins for which every frame needed by A1/I1/P1/S0 has valid physical camera/deck support and finite ideal projection.

Score:

- full-cohort B0 for predecessor provenance;
- common-cohort B0 for branch ratios;
- A1/I1/P1/S0 on the identical common cohort.

Missing oracle support reduces the common cohort and must be counted explicitly. No timestamp substitution or nearest-sample fallback is allowed outside the established interpolation contract.

## 7. Frozen source-quality gate and classification

Apply the same gate to every branch:

```text
coverage >= 0.90
nonfinite = 0
horizontal endpoint velocity RMSE <= 0.10 m/s
horizontal endpoint velocity P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

Classification order:

1. B0 provenance must pass.
2. S0 must pass; otherwise freeze `VELOCITY_ASSISTED_CA_ENDPOINT_ORACLE_MODEL_OR_SOLVER_LIMITED`.
3. If S0 passes, classify single-component sufficiency from A1/I1/P1 exactly as specified by the plan.
4. If none passes, freeze `VELOCITY_ASSISTED_CA_ENDPOINT_MIXED_OR_INTERACTION_LIMITED` and stop; any pairwise diagnosis requires a later separately committed plan.

## 8. Required regressions

At minimum cover:

1. B0 candidate generation does not accept or consume Ground Truth;
2. B0 predecessor RMSE reproduction tolerance;
3. A1 changes camera rotation only and preserves B0 camera position/raw corners/PnP initialization;
4. I1 changes corner pixels only and preserves B0 solver camera pose/PnP initialization;
5. P1 changes pose initialization only and preserves B0 camera pose/raw corners;
6. S0 ideal physical self-consistency on a synthetic CA trajectory;
7. ideal corner projection rejects nonpositive depth/nonfinite values;
8. common-cohort intersection and oracle-support missing accounting;
9. branch gate boundary behavior;
10. full classification truth table including B0 provenance mismatch and S0 failure;
11. branch RMSE ratio uses common-cohort B0;
12. CLI and implementation do not reference the rigid held-out path.

Register the regression in CTest.

## 9. Execution order

```text
A. implement evaluator + regression only
B. targeted regression + git diff --check
C. generate all-runtime B0 on combined_s1 without GT
D. verify B0 predecessor provenance
E. load GT and build the common oracle cohort
F. evaluate frozen A1/I1/P1/S0 exactly once
G. freeze exactly one classification
H. write result/provenance evidence and stop
I. full workspace build/test + git diff --check
J. synchronize SYSTEM_OVERVIEW / NEXT_DEVELOPMENT_PLAN / DATA_PROVENANCE /
   OPERATIONS / docs index / root README / package README
K. commit the completed diagnosis stage
```

No held-out episode is used in this stage.

## 10. Reproduction CLI

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_velocity_assisted_ca_endpoint_residual_error_source_oracle.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

The evaluator must emit one JSON object containing frozen parameters, provenance reproduction, full/common cohort counts, B0/A1/I1/P1/S0 metrics, per-branch gate booleans, RMSE ratios and exactly one conclusion string.

## 11. Final validation

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

The diagnosis is complete only after the result is synchronized into the project fact/provenance/operations/README documentation and the implementation/result/docs are committed together.
