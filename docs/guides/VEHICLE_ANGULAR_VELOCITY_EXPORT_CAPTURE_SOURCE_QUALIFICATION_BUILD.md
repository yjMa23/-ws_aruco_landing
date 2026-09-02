# VehicleAngularVelocity Export, Clean Capture and Source Qualification Build Guide

## 1. Purpose

This guide implements the frozen plan in three ordered checkpoints:

```text
A. PX4 DDS export + baseline recorder contract
B. one clean combined seed1 safe-altitude capture
C. source-only historical-relative-attitude qualification
```

Do not combine checkpoint C with a CA endpoint solve. A source PASS only authorizes a later plan.

## 2. Repositories

Baseline:

```text
/home/j/ws_aruco_landing
```

PX4:

```text
/home/j/PX4-Autopilot
```

Before editing PX4, record:

```bash
cd /home/j/PX4-Autopilot
git rev-parse HEAD
git status --short
```

Expected audited base HEAD:

```text
6f5be87b4cb764d7d2d7956ac4d052e4e4e94fa2
```

Four pre-existing dirty submodule entries were present during the provenance audit. Do not stage, reset, update or otherwise alter those submodules.

## 3. Checkpoint A1: PX4 uXRCE-DDS export

Edit only:

```text
src/modules/uxrce_dds_client/dds_topics.yaml
```

Uncomment the existing two-line entry for:

```yaml
- topic: /fmu/out/vehicle_angular_velocity
  type: px4_msgs::msg::VehicleAngularVelocity
```

Do not edit the Zenoh file in this stage because the project runtime uses uXRCE-DDS.

Verify the diff contains exactly this tracked superproject change:

```bash
git diff -- src/modules/uxrce_dds_client/dds_topics.yaml
git status --short
```

Build the existing SITL target used by the landing project. Prefer the same target already present in the checkout/build tree; the build must regenerate/validate uXRCE-DDS topic code and succeed without message-definition changes.

After successful build, commit only the DDS YAML file. Leave pre-existing submodule statuses untouched.

## 4. Checkpoint A2: baseline recorder contract

Edit only the static topic acquisition path and associated tests/docs required by the plan.

In:

```text
scripts/start_sitl.sh
```

add:

```text
/fmu/out/vehicle_angular_velocity
```

while preserving:

```text
/fmu/out/vehicle_odometry
/fmu/out/vehicle_attitude
/fmu/out/sensor_combined
```

Extend the existing recorder-contract regression rather than adding a second competing recorder parser when practical.

Required static assertions:

```text
VehicleAngularVelocity appears exactly once in bag_topics
VehicleOdometry remains present
VehicleAttitude remains present
SensorCombined remains present
no production source subscription/config dependency added
```

Run the combined safe-altitude dry-run used by the preceding attitude-source capture and verify no descent/contact flags are introduced.

Commit the baseline implementation checkpoint before generating data.

## 5. Checkpoint B: clean capture command

Use the existing shadow-experiment runner with the same frozen parameters as the previous clean attitude-source design capture, changing only the output root.

The command must resolve to:

```text
environment=marine
scenario=combined
seed=1
gnss_profile=ideal
tracking_mode=PREDICTION_INFORMED_REFERENCE_MPC
rendezvous_altitude_m=7.0
velocity_feedforward_gain=0.25
prediction_lookahead_s=0.45
record_camera_debug=true
duration_s=30
fixed_lag_shadow=false
fixed_lag_control_authority=false
relative_descent=false
final_descent=false
contact=false
```

Output:

```text
results/vehicle_angular_velocity_source_capture_20260902/combined_s1
```

Require baseline `git status --porcelain` empty immediately before launch and use the runner's `--require-clean-git` option.

Record the PX4 commit separately in the resulting stage result document because the baseline manifest tracks the baseline Git commit, not the external PX4 repository.

Run seed1 exactly once. Preserve the top-level runner exit status even if a single-episode marker-diversity aggregate condition returns nonzero while all episode source gates pass.

## 6. Capture validation

Reuse existing validators for:

```text
episode evaluation
Safety Gate
Planar Board Gate
dynamic GT false-open gate
raw sensor-input contract
no descent/contact/NAV_LAND/Disarm
```

Add/extend an offline acquisition validator for `VehicleAngularVelocity` that reports:

```text
message_count
valid_timestamp_sample_count/coverage
monotonicity violations
nonfinite xyz count
nonfinite xyz_derivative count
P50/P95/max native sample period
approximate rate
frame/unit contract from local message definition
```

Frozen acquisition gates:

```text
message_count > 0
timestamp_sample coverage = 1.00
monotonicity violations = 0
finite xyz coverage = 1.00
rate >= 100 Hz
P95 period <= 0.010 s
max period <= 0.020 s
```

If any fail, stop before physical source scoring.

## 7. Source evaluator

Add:

```text
scripts/evaluate_vehicle_angular_velocity_historical_relative_attitude.py
```

The evaluator should reuse existing helpers from the VehicleAttitude/SensorCombined historical-relative-attitude qualification where that reduces duplicated frame, GT and P0 logic.

The CLI accepts only the design episode path. Do not add:

```text
--held-out
--time-offset
--gain
--bias
--window
--smoothing
```

The window is frozen in code/document contract at `0.15 s` for this stage.

## 8. Native-time data structure

Represent each accepted sample with at least:

```text
timestamp_sample_us
omega_body_frd[3]
```

Sort by recorded order/sample timestamp and reject nonmonotonic or nonfinite data rather than silently reordering invalid provenance.

Map every required frame query into PX4 native time with the already-qualified latest-prior VehicleOdometry anchor relation.

The evaluator must complete all runtime-only candidate construction before invoking the physical GT loader.

## 9. ZOH integration implementation

For interval `[tau_a, tau_b]`:

1. locate the latest rate sample `tau_k <= tau_a`;
2. define segment boundaries using each subsequent sample timestamp up to `tau_b`;
3. use `omega_k` over `[max(tau_a,tau_k), min(tau_b,tau_{k+1}))`;
4. reject if any positive sample gap exceeds `0.020 s`;
5. when reconstructing backward from current orientation, apply segment increments newest-to-oldest with right multiplication:

```python
R = R_current
for segment in reversed(segments):
    R = R @ so3_exp(-segment.omega * segment.dt)
```

The exact camera/body extrinsic convention must match the preceding rate-history source evaluator.

## 10. Invariants

For every common P0/candidate window assert/report:

```text
current endpoint rotation mismatch
camera position mutation
raw pixel mutation
camera-relative PnP initialization mutation
query mapping failures
source support-gap failures
nonfinite failures
```

Frozen limits:

```text
current endpoint mismatch <= 1e-9 rad
all non-attitude mutation counts = 0
```

## 11. Physical scoring order

The implementation order must be explicit in code:

```text
load bag runtime inputs
build P0 runtime windows
load/map VehicleAngularVelocity
build candidate runtime windows
freeze common cohort/rejections
THEN load physical GT
score P0 and candidate relative rotations
```

Tests should inspect the evaluator structure/source to ensure GT is absent from the runtime-family construction helper, following the existing anti-leakage test style.

## 12. Frozen gates and conclusion

Use exactly:

```text
coverage >= 0.99
query mapping = 1.00
GT common support = 1.00
current anchor <= 1e-9 rad
non-attitude mutation counts = 0
pooled RMSE ratio <= 0.75
candidate pooled P95 <= P0 pooled P95
oldest RMSE ratio <= 0.75
```

Return exactly one of:

```text
VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_BASELINE_GATE_FAILED
VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_SOURCE_CONTRACT_FAILED
VEHICLE_ANGULAR_VELOCITY_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH
VEHICLE_ANGULAR_VELOCITY_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED
VEHICLE_ANGULAR_VELOCITY_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_FOR_CA_QUALIFICATION
```

The evaluator must report `held_out_accessed=false` and must not call the CA endpoint solver.

## 13. Targeted regression

Add tests covering at least:

```text
recorder contains the new topic exactly once
DDS export entry enabled in the expected PX4 source snapshot/check
latest-prior image-query -> PX4-time mapping
ZOH single-segment integration
partial first/last segment
noncommuting reverse multiplication order
missing latest-prior sample rejects
>20 ms source gap rejects
20 ms boundary accepts
nonfinite rate rejects
current anchor preserved
non-attitude invariants preserved
coverage boundary 0.99 passes
RMSE ratio boundary 0.75 passes
P95 non-regression boundary passes
GT is absent from runtime construction
no held-out CLI/reference
no CA solver call
```

Do not test physical expected PASS/FAIL using fabricated thresholds beyond the frozen gate boundaries.

## 14. Full validation

Checkpoint A baseline commit, and again final stage completion, require:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

PX4 checkpoint requires successful SITL/uXRCE build and `git diff --check` for the tracked DDS change before commit.

## 15. Documentation synchronization

Final capture/qualification completion must update as applicable:

```text
docs/reference/SYSTEM_OVERVIEW.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/results/DATA_PROVENANCE.md
docs/guides/OPERATIONS.md
README.md
docs/README.md
src/aruco_precision_landing_cpp/README.md
```

Create a human-readable result document and preserve machine-readable source/capture evidence under the stage result directory or a force-tracked compact JSON artifact if the output root is ignored by Git.

If the source gate fails, `NEXT_DEVELOPMENT_PLAN.md` must stop existing-topic rotational source enumeration and move to a higher-level attitude-estimator / visual-inertial relative-rotation architecture diagnosis/design.

If the source gate passes, the next task may only be a separately planned CA endpoint qualification on the frozen source; it still does not authorize production source switching or descent/contact.
