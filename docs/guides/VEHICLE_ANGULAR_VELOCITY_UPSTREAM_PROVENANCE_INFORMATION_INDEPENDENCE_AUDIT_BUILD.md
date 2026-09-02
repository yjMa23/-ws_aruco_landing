# VehicleAngularVelocity Upstream Provenance / Information-Independence Audit Build and Validation Guide

## 1. Scope

This guide describes a read-only static provenance audit of the local PX4 checkout and the baseline-repository artifacts required to freeze the result.

The PX4 source tree is evidence only:

```text
/home/j/PX4-Autopilot
```

Do not modify that checkout, DDS configuration, recorder topics, estimator code, controller code, or launch scripts in this stage.

## 2. Preconditions

Baseline repository:

```text
/home/j/ws_aruco_landing
```

Required frozen predecessor conclusion:

```text
SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED
```

Required predecessor result document:

```text
docs/results/SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_QUALIFICATION.md
```

PX4 checkout must be a Git repository. Record, but do not require a particular branch/commit.

## 3. Planned audit implementation

Add one offline script in the baseline repository:

```text
scripts/audit_vehicle_angular_velocity_upstream_provenance.py
```

The script shall accept the PX4 root explicitly, for example:

```bash
/usr/bin/python3 scripts/audit_vehicle_angular_velocity_upstream_provenance.py \
  --px4-root /home/j/PX4-Autopilot \
  --output results/vehicle_angular_velocity_upstream_provenance_audit_20260902.json
```

No default absolute user path may be embedded in production/runtime code. The explicit CLI path is allowed for this offline local-source audit.

## 4. Discovery strategy

The implementation should use deterministic text/source inspection only. It should search the supplied PX4 root for:

```text
vehicle_angular_velocity publication
VehicleAngularVelocity uORB type usage
vehicle_odometry publication and angular_velocity assignment
sensor_combined publication / gyro_rad assignment
gyro bias subscriptions and subtraction
sensor selection / calibration / thermal correction
filter objects applied to angular rate
DDS topic configuration entries
```

The result must record the exact files and matching source lines used for classification.

The audit must not silently choose the first textual match. Multiple publishers/assignments must be retained as evidence and resolved only when source/configuration makes the active relation explicit.

## 5. Expected inspected source classes

Exact file names may vary with PX4 revision, so discovery is symbol-driven. At minimum inspect source containing these symbols/fields when present:

```text
vehicle_angular_velocity_s
vehicle_odometry_s
sensor_combined_s
angular_velocity
angular_velocity_var
gyro_rad
gyro_integral_dt
timestamp_sample
estimator_sensor_bias
sensor_gyro
sensor_gyro_fifo
```

Also inspect the current DDS/YAML topic export file(s) containing entries for:

```text
/fmu/out/vehicle_odometry
/fmu/out/sensor_combined
/fmu/out/vehicle_angular_velocity
```

The script should report missing symbols/configs rather than fabricate a relation.

## 6. Machine-readable schema

The JSON output must contain at least:

```json
{
  "px4_repo": "...",
  "px4_head": "...",
  "px4_branch": "...",
  "px4_dirty": false,
  "vehicle_angular_velocity": {
    "publishers": [],
    "inputs": [],
    "bias_correction": [],
    "filters": [],
    "timestamp_semantics": [],
    "frame_semantics": []
  },
  "vehicle_odometry_angular_velocity": {
    "assignments": [],
    "upstream_relation": []
  },
  "sensor_combined_gyro": {
    "publishers": [],
    "upstream_relation": []
  },
  "dds_export": {
    "vehicle_angular_velocity": {},
    "vehicle_odometry": {},
    "sensor_combined": {}
  },
  "information_independence": {
    "value": false,
    "reasons": []
  },
  "export_feasible_with_minimal_topic_change": false,
  "ground_truth_accessed": false,
  "held_out_accessed": false,
  "px4_modified": false,
  "new_capture_run": false,
  "conclusion": "..."
}
```

Additional fields are allowed when needed to preserve multiple source paths or ambiguity.

## 7. Evidence extraction rules

Each evidence entry should include:

```text
relative PX4 source path
1-based line number
symbol/function context
short normalized source snippet
reason the line matters
```

Avoid copying long source sections into the result; retain only enough text to make the relation auditable.

## 8. Classification implementation

The script must apply the plan labels exactly and deterministically:

```text
VEHICLE_ANGULAR_VELOCITY_UPSTREAM_PROVENANCE_UNRESOLVED
VEHICLE_ANGULAR_VELOCITY_NO_NEW_ROTATIONAL_INFORMATION
VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_EXPORT_BLOCKED
VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_SUPPORTED_FOR_EXPORT_CAPTURE_PLAN
```

Precedence:

1. unresolved provenance;
2. no new information;
3. independent but export blocked;
4. independent and minimal export feasible.

The implementation must never infer physical accuracy from source structure.

## 9. Targeted tests

Add:

```text
src/aruco_precision_landing_cpp/test/test_vehicle_angular_velocity_upstream_provenance_audit.py
```

Use temporary synthetic PX4-like source trees to test at least:

1. direct-copy/equivalent source -> `NO_NEW_ROTATIONAL_INFORMATION`;
2. explicit estimator-bias subtraction -> independent source;
3. independent source + DDS output entry absent but editable topic config present -> supported for future export/capture plan;
4. ambiguous multiple assignments -> `UPSTREAM_PROVENANCE_UNRESOLVED`;
5. missing PX4 root/source files -> fail closed;
6. audit never accesses baseline result/GT/held-out data;
7. script has no write path inside the supplied PX4 root.

Register the test in the existing package test configuration following current project conventions.

## 10. One-shot real audit

After targeted tests pass, run exactly once against the current PX4 checkout:

```bash
/usr/bin/python3 scripts/audit_vehicle_angular_velocity_upstream_provenance.py \
  --px4-root /home/j/PX4-Autopilot \
  --output results/vehicle_angular_velocity_upstream_provenance_audit_20260902.json
```

Do not edit PX4 between inspection and result freeze.

Create a human-readable result document:

```text
docs/results/VEHICLE_ANGULAR_VELOCITY_UPSTREAM_PROVENANCE_INFORMATION_INDEPENDENCE_AUDIT.md
```

It must include the frozen classification, PX4 commit, decisive source-path evidence, DDS status, and explicit statements:

```text
ground_truth_accessed=false
held_out_accessed=false
px4_modified=false
new_capture_run=false
```

## 11. Documentation synchronization

On stage completion update, as applicable:

```text
docs/reference/SYSTEM_OVERVIEW.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/results/DATA_PROVENANCE.md
docs/guides/OPERATIONS.md
README.md
docs/README.md
src/aruco_precision_landing_cpp/README.md
```

If the result is `...SUPPORTED_FOR_EXPORT_CAPTURE_PLAN`, the next-plan file may authorize only a new plan for minimal export + clean design capture + pre-registered qualification. It must still prohibit performing that next stage in the same unplanned change.

If the result is any other label, close `VehicleAngularVelocity` source enumeration and move the next-plan priority to higher-level attitude-estimator architecture / visual-inertial relative-rotation design.

## 12. Full validation

Before committing the completed audit:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

/usr/bin/python3 -m unittest \
  src/aruco_precision_landing_cpp/test/test_vehicle_angular_velocity_upstream_provenance_audit.py

colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

Acceptance:

```text
targeted tests PASS
full workspace tests: 0 errors / 0 failures / 0 skipped
git diff --check PASS
PX4 checkout unchanged by audit
one frozen classification only
documentation synchronized
```

## 13. Commit boundary

Plan/reference/build documents are committed before implementation.

The completed audit implementation, tests, JSON/result document and synchronized project documentation are committed together as the audit-stage completion checkpoint.
