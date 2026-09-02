# Runtime Historical Relative-Attitude Source Inventory Audit — Build & Validation

## 1. Planned artifacts

Only after this plan/reference/build checkpoint is committed may implementation add:

```text
scripts/audit_runtime_historical_relative_attitude_sources.py
src/aruco_precision_landing_cpp/test/test_runtime_historical_relative_attitude_source_audit.py
```

Register the regression in CTest.

No production node, launch file, recorder topic list, YAML parameter, estimator or controller is changed in this audit stage.

## 2. Frozen evidence

The audit CLI accepts one episode root and is executed only on:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

The CLI must not expose a held-out argument and must not contain the rigid held-out dataset path.

## 3. Recorder-contract parser

Read `scripts/start_sitl.sh` as text and extract the static `bag_topics` entries relevant to PX4 rotational state. Do not execute or modify the launcher.

The result must report at minimum whether the recorder includes:

```text
/fmu/out/vehicle_odometry
/fmu/out/vehicle_attitude
/fmu/out/vehicle_angular_velocity
/fmu/out/sensor_combined
```

If exact names differ in the local project, report the actual configured names rather than inventing aliases.

## 4. Bag inventory

Use the existing ROS 2 Bag reader helpers to list every topic, ROS type and message count in the frozen Bag.

Select candidate rotational topics by:

1. the pre-registered known PX4 topic/type set above;
2. any additional `/fmu/out/*` topic whose ROS message type or fields expose an attitude quaternion, angular velocity or gyro vector.

The discovery logic must be deterministic and testable.

## 5. Per-source diagnostics

For each candidate source, inspect messages and report:

```text
message count
sample timestamp count / coverage
nonpositive sample timestamp count
sample-time monotonicity violations
first/last sample timestamp
sample period P50/P95
approximate rate
nonfinite rotation payload count
invalid quaternion count, where applicable
reset/discontinuity fields and distributions, where available
frame/field semantics extracted from local px4_msgs message definition/constants
```

Use `timestamp_sample` when the message defines it and it is positive; otherwise use the documented physical-sample timestamp field. Do not substitute Bag receipt time as the source sample time.

## 6. Technical eligibility

Implement one pure gate helper for the pre-registered causal eligibility rule:

```text
count > 0
valid sample timestamp coverage >= 0.99
monotonicity violations = 0
finite rotational payload coverage = 1.00
valid quaternion coverage = 1.00 when applicable
rate >= 20 Hz
frame semantics explicit
```

The gate must separately identify whether an eligible source is:

```text
orientation
angular_rate_or_gyro
VehicleOdometry baseline family
```

## 7. Required regressions

At minimum cover:

1. recorder parser identifies VehicleOdometry entry;
2. recorder parser does not invent absent topics;
3. known orientation topic classification;
4. known filtered-rate topic classification;
5. known gyro topic classification;
6. unrelated PX4 topic exclusion;
7. timestamp-sample preference over receipt time;
8. nonpositive timestamp failure;
9. monotonicity violation failure;
10. finite payload gate;
11. quaternion validity gate;
12. exact 20 Hz rate boundary passes;
13. below-20 Hz rate fails;
14. VehicleOdometry is excluded from alternate-source promotion;
15. orientation-source classification precedence;
16. rate-source classification when no orientation source qualifies;
17. present-but-ineligible classification;
18. only-VehicleOdometry classification;
19. CLI has no held-out argument/path;
20. audit has no Ground Truth loader dependency.

## 8. Execution order

```text
A. implement audit + tests + CTest registration
B. targeted regression + git diff --check
C. execute exactly once on combined_s1
D. freeze one classification
E. synchronize result/provenance/system/operations/README/next-plan docs
F. full workspace build/test + git diff --check
G. commit completed audit stage
```

## 9. Reproduction CLI

Planned command:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/audit_runtime_historical_relative_attitude_sources.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Output must be one JSON object containing:

```text
recorder contract
Bag topic inventory summary
rotational candidate diagnostics
eligible independent orientation/rate sources
held_out_accessed=false
one conclusion string
```

## 10. Final validation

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

The stage is complete only after result and synchronized current-fact/next-plan documentation are committed.
