# SensorCombined Gyro PX4-Native-Time / Image-Time Consistency Diagnosis — Build & Validation

## 1. Planned artifacts

Only after the plan/reference/build checkpoint is committed may implementation add:

```text
scripts/diagnose_sensor_combined_gyro_image_time_consistency.py
src/aruco_precision_landing_cpp/test/test_sensor_combined_gyro_image_time_consistency.py
```

Register the regression in CTest.

No production C++ node, launch file, YAML, estimator/controller source, Landing Window or descent/contact code may change.

## 2. Frozen input

The evaluator accepts exactly one episode:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

No held-out argument is permitted. The implementation must not reference the rigid held-out path.

## 3. Reuse boundary

Reuse existing project helpers for:

- `_parse_timing_mapping()`;
- frozen B0/P0 runtime-window generation;
- rosbag loading and PX4 message deserialization;
- numeric summary formatting where applicable.

Do not load pose Ground Truth, deck Ground Truth or invoke any CA/attitude source scorer.

## 4. Data structures

Implement minimal immutable records:

```text
TimingAnchor(px4_timestamp_us, mapped_time_s)
NativeGyroInterval(start_us, end_us, integral_dt_us, calibration_count)
MappedGyroInterval(start_s, end_s, native_gap_us, anchor_id)
```

No general clock abstraction is required.

## 5. Required pure helpers

At minimum:

```text
deduplicate_timing_anchors()
map_px4_timestamp_to_ros_time()
map_ros_query_to_px4_timestamp()
build_native_gyro_intervals()
build_independently_mapped_intervals()
interval_gap_statistics()
continuous_native_support()
classify_time_consistency()
```

All helpers fail closed on nonmonotonic or conflicting provenance.

## 6. Timing-anchor diagnostics

For each accepted timing mapping compute:

```text
b = mapped_time_s - px4_timestamp_us * 1e-6
```

Report summary for:

```text
b
delta b
native anchor period
mapped anchor period
(mapped anchor delta - native anchor delta)
```

Count:

```text
conflicting duplicate anchor timestamps
PX4 timestamp monotonic violations
mapped-time monotonic violations
```

## 7. SensorCombined interval diagnostics

For every valid SensorCombined message:

```text
end_us = timestamp
start_us = timestamp - gyro_integral_dt
```

Require positive timestamp and integral dt, finite gyro, zero clipping for the frozen contract.

For native consecutive intervals report:

```text
positive gap count
positive gap duration summary
overlap count
overlap duration summary
exact/within-2us continuous count
```

Build the independently mapped ROS-time interval family with the same latest-prior PX4-anchor rule used in the failed qualification and report equivalent metrics.

For every mapped positive gap >2 us, classify it as:

```text
native_gap
anchor_jump
```

using the exact corresponding native interval pair.

## 8. Image-query -> PX4-native mapping

Reuse the frozen P0 runtime windows only for their frame query times.

For each query `t_q`:

1. choose the latest timing anchor with `mapped_time_s <= t_q`;
2. compute `tau_q_us = tau_anchor_us + (t_q - mapped_anchor_s)*1e6`;
3. reject if no causal anchor exists or the result is nonfinite/nonpositive;
4. do not round until interval comparisons; preserve float microseconds internally.

For each runtime window, test continuous native gyro interval support from every historical frame query to the current frame query. A window passes only if all requested frame-to-current intervals are supported and calibration count does not change.

## 9. Frozen thresholds

```text
FLOAT_INTERVAL_TOLERANCE_US = 2.0
MIN_MAPPING_COVERAGE        = 0.99
MIN_NATIVE_WINDOW_COVERAGE  = 0.99
DOMINANCE_FRACTION          = 0.80
```

These values are fixed by the plan and must not be modified after seeing the design output.

## 10. Required regression tests

At minimum cover:

1. timing anchor deduplication accepts identical duplicates;
2. conflicting duplicate timing anchor fails;
3. PX4->ROS latest-prior mapping correctness;
4. ROS->PX4 latest-prior causal inverse correctness;
5. no future anchor is selected;
6. native adjacent 4 ms intervals have zero gap;
7. true native missing interval is detected;
8. anchor offset jump creates mapped gap while native remains continuous;
9. negative offset jump creates mapped overlap;
10. 2 us boundary handling;
11. calibration transition rejects a queried window;
12. missing query timing support rejects a window;
13. continuous native query coverage passes synthetic windows;
14. incomplete native support fails coverage;
15. `>=99%` mapping boundary;
16. `>=99%` native-window boundary;
17. `>=80%` native-gap dominance classification;
18. `>=80%` anchor-jump dominance classification;
19. mixed classification;
20. basic provenance-invalid precedence;
21. evaluator source has no GT loader call;
22. evaluator source has no CA solver/scorer call;
23. CLI has no held-out argument/path.

## 11. Execution order

```text
A. implement evaluator + regression + CTest registration
B. targeted regression + git diff --check
C. execute exactly once on frozen combined_s1
D. freeze one classification
E. write result/provenance evidence
F. synchronize SYSTEM_OVERVIEW / NEXT_DEVELOPMENT_PLAN / DATA_PROVENANCE /
   OPERATIONS / docs index / root README / package README
G. full workspace build/test + git diff --check
H. commit completed diagnosis
```

## 12. Planned reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_sensor_combined_gyro_image_time_consistency.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Output must be one JSON object containing:

```text
frozen thresholds
anchor diagnostics
native interval diagnostics
independently mapped interval diagnostics
mapped-gap attribution
P0 query mapping/native coverage
GT accessed=false
CA accessed=false
held_out_accessed=false
one frozen conclusion string
```

## 13. Final workspace validation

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
