# SensorCombined Gyro PX4-Native-Time / Image-Time Consistency Diagnosis Result

## 1. Frozen conclusion

The pre-registered time-only diagnosis freezes:

```text
SENSOR_COMBINED_GYRO_ANCHOR_MAPPING_DISCONTINUITY_DOMINANT_NATIVE_QUERY_SUPPORTED
```

The raw SensorCombined gyro stream is almost completely continuous in PX4 native sample time. The apparent pervasive support gaps are introduced when each high-rate gyro endpoint is independently mapped into ROS/image time using changing odometry-timing anchors. Mapping image queries causally back into PX4 native time restores `977/981 = 99.592%` continuous runtime-window coverage and passes the frozen `>=99%` structural gate.

No Ground Truth, attitude integration or CA solver was used.

## 2. Evidence boundary

Plan/reference/build checkpoint:

```text
00d5fc7 plan sensor combined gyro image time diagnosis
```

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

No rigid held-out access/capture and no new SITL run occurred.

## 3. Timing-anchor diagnostics

Accepted odometry timing anchors:

```text
count                                  = 4600
PX4 timestamp monotonic violations     = 0
mapped-time monotonic violations       = 0
```

Local clock-offset relation:

```text
b_j = mapped_time_s - px4_timestamp_us * 1e-6
```

Observed offset variation:

```text
offset range                           = 1.84608 ms
delta-offset RMSE                      = 0.106966 ms
delta-offset P50                       = -0.081642 ms
delta-offset P95                       = +0.114815 ms
delta-offset max absolute              = 0.305143 ms
```

Thus the latest-prior anchor family is monotonic but not a single constant-offset mapping. Adjacent high-rate samples can select different anchors whose local offsets differ by O(0.1 ms).

## 4. PX4-native gyro interval continuity

Raw SensorCombined:

```text
records                                = 11731
native interval pairs                  = 11730
within-2us continuous pairs            = 11729
positive native gap events             = 1
native gap duration                    = 4000 us
overlap events                         = 0
native timestamp monotonic violations  = 0
gyro clipping                          = 0
calibration count                      = {1:11731}
```

Therefore only one actual 4 ms measurement interval is missing from the entire native gyro stream.

## 5. Independently mapped ROS/image-time interval continuity

After applying the previous per-endpoint latest-prior timing-anchor mapping:

```text
mapped interval pairs                  = 11548
within-2us continuous pairs            = 6948
positive mapped gaps                   = 2245
overlap events                         = 2355
```

Positive mapped gap distribution:

```text
mean                                   = 108.919 us
P50                                    = 105.755 us
P95                                    = 118.629 us
max                                    = 4000 us
```

Overlap distribution:

```text
mean                                   = 102.223 us
P50                                    = 99.524 us
P95                                    = 105.110 us
max                                    = 305.143 us
```

Mapped-gap attribution:

```text
native-gap attribution                 = 1 / 2245 = 0.0445%
anchor-jump attribution                = 2244 / 2245 = 99.9555%
anchor-change positive gaps            = 2244
same-anchor positive gaps              = 1
```

The pre-registered dominance threshold was `80%`; anchor mapping discontinuity exceeds it by a very large margin.

## 6. Causal image-query -> PX4-native coverage

Frozen P0 runtime family:

```text
eligible raw-image origins             = 984
P0 W=0.15 s runtime windows            = 981
frame queries                          = 4904
```

Using only the latest timing anchor with `mapped_time <= image_query_time`:

```text
mapped frame queries                   = 4904 / 4904 = 100%
mapping-failed windows                 = 0
native continuous-support windows      = 977 / 981
native window coverage                 = 99.5923%
native support-gap rejected windows    = 4
calibration-change rejected windows    = 0
invalid-query windows                  = 0
```

The frozen gate required:

```text
query mapping coverage >= 99%
native window coverage >= 99%
```

Both pass.

## 7. Interpretation

The previous `SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH` is now explained structurally. The failure came from representing every 250 Hz gyro endpoint in ROS/image time and then treating the native `gyro_integral_dt` as an interval in that mapped domain. Changing timing-anchor offsets introduce approximately 0.1 ms artificial gaps/overlaps at many anchor transitions.

The causal representation that preserves interval semantics is instead:

```text
image/frame query time
-> latest-prior timing anchor in mapped-time order
-> PX4 native query timestamp
-> integrate recorded SensorCombined intervals entirely in PX4 native time
```

This diagnosis does not prove the gyro-integrated attitude is physically accurate. It only proves the time/provenance contract is structurally valid enough for a separately pre-registered native-domain physical source qualification.

## 8. Consequence

The next stage may pre-register one native-domain SensorCombined gyro historical-relative-attitude candidate using:

```text
production current attitude endpoint anchor
+ image queries mapped causally to PX4 native time
+ raw SensorCombined gyro intervals
+ right-multiplicative backward SO(3) integration entirely in native time
```

The four windows crossing the single genuine native 4 ms gap must fail closed; no interpolation through that gap is allowed.

No free timing offset, gap-tolerance expansion, gyro gain/bias, smoothing or source blend is authorized.

## 9. Safety boundary

```text
ground_truth_accessed        = false
attitude_integration_accessed= false
ca_solver_accessed           = false
held_out_accessed            = false
```

No production subscriber/source switch, estimator/controller/Landing Window change, dynamic descent/contact, `NAV_LAND` or automatic Disarm is authorized.

## 10. Regression validation

Targeted regression:

```text
23/23 PASS
```

Fresh full-workspace validation after result/document synchronization:

```text
colcon build                       PASS
colcon test-result                 532 tests, 0 errors, 0 failures, 0 skipped
git diff --check                   PASS
```

No production runtime path changed in this diagnosis.

## 11. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_sensor_combined_gyro_image_time_consistency.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Expected conclusion:

```text
SENSOR_COMBINED_GYRO_ANCHOR_MAPPING_DISCONTINUITY_DOMINANT_NATIVE_QUERY_SUPPORTED
```
