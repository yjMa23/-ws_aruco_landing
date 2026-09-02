# VehicleOdometry Angular-Rate-Assisted Camera-Attitude History Qualification — Build & Validation

## 1. Planned artifacts

Only after this plan/reference/build checkpoint is committed may implementation add:

```text
scripts/evaluate_vehicle_odometry_angular_rate_assisted_camera_attitude_history.py
src/aruco_precision_landing_cpp/test/test_vehicle_odometry_angular_rate_assisted_camera_attitude_history.py
```

The implementation may extend an existing offline VehicleOdometry support helper only when the extension remains read-only and regression-covered.

No production C++ node, launch file, YAML parameter, estimator, Landing Window threshold, controller or descent/contact path is modified in this design stage.

## 2. Frozen evidence

Read only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

The evaluator CLI must not accept a held-out argument and must not contain the rigid held-out dataset path.

## 3. Reuse boundary

Reuse existing project helpers for:

- raw Planar Board corner-frame reconstruction;
- PX4 `timestamp_sample` -> ROS sample-time provenance;
- production image-time body/camera pose interpolation;
- frozen camera extrinsic;
- velocity-assisted historical camera translation;
- camera-relative PnP seed preservation;
- physical GT camera pose interpolation/scoring;
- frozen constant-acceleration `W=0.15 s` solver;
- endpoint-velocity lag/reprojection/acceleration/nfev scoring.

Do not introduce a second timestamp mapping or alternate quaternion convention.

## 4. New read-only angular-rate support

Load, at minimum, for every raw `VehicleOdometry` record:

```text
raw timestamp / timestamp_sample identity
mapped sample time
pose_frame
q
angular_velocity[3]
reset_counter
```

Validate from the local message contract that `angular_velocity` is body-fixed FRD. Report:

```text
raw record count
mapped record count
unmapped count
pose-frame distribution
reset-counter distribution
nonfinite q count
nonfinite angular-rate count
```

No Ground Truth argument is allowed in the runtime support loader or R0 history generator.

## 5. Frozen R0 integrator

Implement pure/testable helpers for:

```text
linear interpolation of body-FRD angular rate at an arbitrary mapped sample time
SO(3) exponential map
backward Lie-group midpoint integration over [t_i,t_k]
reconstruction of R_NB(t_i) from current production R_NB(t_k)
composition to R_NC(t_i) with frozen extrinsic
```

The integration knot set is exactly interval endpoints plus mapped angular-rate sample times inside the interval.

No gain, bias, clipping, low-pass filter or optional integration method is exposed.

## 6. Runtime P0/R0 generation order

Before any GT loader is called:

1. load/reconstruct the frozen raw image `CornerFrame` family;
2. load mapped angular-rate support;
3. construct every eligible `W=0.15 s` velocity-assisted P0 causal window;
4. construct the corresponding R0 window with identical camera positions/corners/relative PnP seed and only reconstructed camera rotation changed;
5. verify exact current-anchor identity;
6. store complete P0/R0 runtime families.

Only after this family is complete may GT be loaded for source scoring.

## 7. Source scoring

Use the exact same P0/R0 origin/frame cohort where both runtime sources are valid and GT support exists after runtime generation.

For pooled all-frame and oldest-frame-to-current relative camera rotations, report SO(3) geodesic error summaries:

```text
count / RMSE / P50 / P95 / max
```

Also report:

```text
origin coverage
R0/P0 pooled RMSE ratio
R0/P0 oldest-frame RMSE ratio
current-anchor mismatch RMSE/P95/max
source gate fields
```

The source gate is exactly the one pre-registered in the plan.

## 8. CA endpoint scoring

Only if source gate PASS:

- solve P0 and R0 with frozen `W=0.15 s` CA solver;
- require P0 endpoint RMSE provenance within `5e-4 m/s` of `0.1678360101727201`;
- apply the existing endpoint source-quality gate to R0;
- report all diagnostics specified by the plan.

If the source gate fails, do not run a post-hoc alternative integrator or another history horizon.

## 9. Required regressions

At minimum cover:

1. local message/frame contract constant for body-FRD angular rate is handled explicitly;
2. finite angular-rate interpolation at exact endpoint;
3. linear interpolation at midpoint;
4. interpolation fails outside causal support;
5. zero body rate preserves orientation exactly;
6. constant body-x/y/z rate backward integration matches analytic `R_k Exp(-omega dt)`;
7. noncommuting two-axis synthetic trajectory uses right multiplication and rejects a left-multiplication implementation;
8. knot construction includes interval endpoints and internal mapped-rate timestamps exactly once;
9. current R0 orientation equals production current orientation within numerical precision;
10. R0 frame replacement preserves camera position, raw pixels and camera-relative PnP initialization;
11. reset discontinuity fails closed;
12. nonfinite angular rate fails closed;
13. P0/R0 runtime generation has no GT dependency;
14. relative-rotation geodesic metric synthetic correctness;
15. exact source-gate boundaries;
16. P0 CA baseline reproduction tolerance boundary;
17. four classification outcomes;
18. source-gate failure prevents CA candidate promotion logic;
19. CLI has no held-out argument/path;
20. serial/parallel execution, if parallelization is used, is numerically identical.

Register the regression in CTest.

## 10. Execution order

```text
A. implement runtime angular-rate support/integrator + evaluator + regression
B. targeted regression + git diff --check
C. generate complete P0/R0 runtime family on combined_s1 without GT
D. load GT and score frozen relative-attitude source gate
E. if source gate PASS, run frozen P0/R0 W=0.15 CA endpoint qualification
F. freeze exactly one pre-registered classification
G. write result/provenance evidence
H. full workspace build/test + git diff --check
I. synchronize SYSTEM_OVERVIEW / NEXT_DEVELOPMENT_PLAN / DATA_PROVENANCE /
   OPERATIONS / docs index / root README / package README
J. commit the completed stage
```

No held-out episode is used in this stage.

## 11. Reproduction CLI

Planned CLI:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_vehicle_odometry_angular_rate_assisted_camera_attitude_history.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Output must be one JSON object with:

```text
frozen parameters
VehicleOdometry angular-rate provenance
P0/R0 runtime/common cohort counts
relative-attitude source metrics + gates
P0/R0 CA metrics when authorized
held_out_accessed=false
one conclusion string
```

## 12. Final validation

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

The stage is complete only after result/provenance/current-fact/operations/README/next-plan documentation is synchronized and the completed stage is committed.
