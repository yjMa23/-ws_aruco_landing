# SensorCombined Gyro PX4-Native-Time / Image-Time Consistency Diagnosis Plan

## 1. Goal

Resolve the provenance blocker frozen by:

```text
SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH
```

without evaluating attitude accuracy, Ground Truth, or the CA solver.

The previous source qualification showed:

```text
SensorCombined raw rate             ~= 250 Hz
gyro_integral_dt                    = 4 ms
mapped endpoint P95 period          = 4.110 ms
mapped endpoint max period          = 8 ms
P0 runtime windows                  = 981
mapped-domain G1 continuous windows = 0 / 981
```

This stage determines whether the support gaps are caused by:

1. genuine missing/discontinuous gyro intervals in PX4 native sample time;
2. discontinuities introduced when every gyro endpoint is independently mapped into ROS/image time using changing odometry-timing anchors;
3. or a remaining ambiguity that prevents a causal native-time query contract.

## 2. Frozen evidence boundary

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Do not access/capture rigid held-out data.

No Ground Truth loader, attitude integration, CA solve, source-quality scoring, timing-offset search, gap-tolerance tuning, gain/bias fitting, smoothing or source blending is allowed.

## 3. Frozen inputs

Use only recorded runtime/provenance information:

```text
/landing/deck_motion_shadow/replay_provenance/odometry_timing
/fmu/out/sensor_combined
raw-image/P0 runtime frame query times already produced by the frozen raw-image runtime loader
```

The odometry timing payload parser remains exactly the existing `_parse_timing_mapping()` contract.

## 4. Time representations

### 4.1 PX4 native sample time

For each SensorCombined sample:

```text
t_px4 = timestamp * 1e-6
```

Its recorded gyro interval is:

```text
[t_px4 - gyro_integral_dt, t_px4]
```

### 4.2 Existing independent ROS-time mapping

For any PX4 timestamp `tau`, use the latest causal odometry timing anchor whose PX4 timestamp is `<= tau`:

```text
anchor = (tau_a, t_a)
t_ros(tau) = t_a + (tau - tau_a) * 1e-6
```

This is the mapping used by the failed source qualification.

### 4.3 Causal image-query -> PX4-native mapping

For a runtime image/frame query time `t_q`, use the latest odometry timing anchor whose mapped ROS/sample time is `<= t_q`:

```text
anchor = (tau_a, t_a)
tau_q = tau_a + (t_q - t_a) * 1e6
```

No future timing anchor may be used. This inverse is only a time representation; it does not alter gyro values or integrate attitude.

## 5. Frozen diagnostics

### 5.1 Timing-anchor offset continuity

For each odometry timing anchor:

```text
b_j = t_ros,j - tau_px4,j * 1e-6
```

Report:

```text
anchor count
b mean/P50/P95/min/max/range
consecutive delta-b mean/P50/P95/max-abs
native-anchor delta vs mapped-anchor delta residual
```

### 5.2 Native gyro interval continuity

For consecutive SensorCombined samples report:

```text
native endpoint delta
recorded previous/current gyro_integral_dt
native uncovered gap = max(0, current_start - previous_end)
native overlap        = max(0, previous_end - current_start)
```

Use a fixed numerical tolerance only for floating-point comparison:

```text
2 us
```

This is not a tunable support tolerance.

### 5.3 Existing mapped-domain interval continuity

Apply the frozen independent endpoint mapping and compute the same gap/overlap metrics in ROS/image time.

For every positive mapped gap, classify it as:

```text
native_gap=true   if the corresponding native intervals also have a >2 us gap
anchor_jump=true  if native intervals are continuous but mapped intervals have a >2 us gap
```

### 5.4 P0 image-query native-domain coverage

Generate the complete frozen P0 runtime family without GT.

For every historical/current frame query time:

1. causally map the image/frame time to PX4 native sample time via the latest prior timing anchor in ROS/sample time;
2. test whether the required `[historical_query, current_query]` interval is continuously covered by native SensorCombined gyro intervals;
3. do **not** integrate attitude.

Report:

```text
P0 runtime windows
image-query mapping availability
native-domain continuous-support windows
native-domain coverage
mapping failure count
native support-gap rejection count
calibration-change rejection count
```

## 6. Frozen gates

Native query contract is considered structurally usable only if all hold:

```text
odometry timing anchor count > 0
SensorCombined interval count > 0
anchor PX4 timestamps strictly increasing
anchor mapped times strictly increasing
SensorCombined native timestamps strictly increasing
valid gyro_integral_dt = 100%
gyro clipping = 0
calibration change within queried windows = 0
image-query -> PX4-native mapping availability >= 99%
native-domain continuous-support window coverage >= 99%
```

No physical accuracy gate exists in this stage.

## 7. Frozen classification

Apply in order:

```text
basic timestamp/anchor monotonicity or payload contract fails
-> SENSOR_COMBINED_GYRO_IMAGE_TIME_DIAGNOSIS_PROVENANCE_INVALID

native-domain continuous-support coverage < 99%
AND >=80% of mapped positive-gap events are already native gaps
-> SENSOR_COMBINED_GYRO_NATIVE_STREAM_GAP_DOMINANT

native-domain continuous-support coverage >= 99%
AND >=80% of mapped positive-gap events occur with native-continuous intervals
-> SENSOR_COMBINED_GYRO_ANCHOR_MAPPING_DISCONTINUITY_DOMINANT_NATIVE_QUERY_SUPPORTED

native-domain continuous-support coverage >= 99%
but mapped-gap attribution is mixed (<80% either way)
-> SENSOR_COMBINED_GYRO_NATIVE_QUERY_SUPPORTED_MAPPING_CAUSE_MIXED

otherwise
-> SENSOR_COMBINED_GYRO_IMAGE_TIME_CONSISTENCY_UNRESOLVED
```

The `80%` attribution threshold and `99%` coverage threshold are frozen before implementation.

## 8. Consequence rules

If classification contains `NATIVE_QUERY_SUPPORTED`, the next stage may separately pre-register a native-domain SensorCombined gyro historical-relative-attitude source qualification. It must use image queries mapped causally into PX4 native time and perform the SO(3) integration entirely in native time.

If native-domain coverage is below `99%`, SensorCombined route closes on this capture; do not relax gap tolerance or interpolate through missing gyro intervals. The next direction becomes `VehicleAngularVelocity` DDS export/capture or a broader attitude-estimator architecture audit.

## 9. Safety boundary

This stage cannot authorize:

- Ground Truth runtime use;
- CA execution;
- production SensorCombined subscription;
- production attitude-source switch;
- Landing Window/state-machine changes;
- future horizontal twist production use;
- dynamic relative/final descent;
- touchdown/contact;
- `NAV_LAND`;
- automatic Disarm.

## 10. Stage completion

Before implementation, commit this plan with matching theory/reference and build/validation documentation.

After exactly one frozen design diagnosis:

1. freeze exactly one classification;
2. synchronize result/provenance/system/operations/README/next-plan docs;
3. run targeted regression, full workspace build/test and `git diff --check`;
4. commit the completed diagnosis stage.
