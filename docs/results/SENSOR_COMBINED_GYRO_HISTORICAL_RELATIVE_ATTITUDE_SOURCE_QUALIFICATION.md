# SensorCombined Gyro Historical-Relative-Attitude Source Qualification Result

## 1. Frozen conclusion

The pre-registered source-only qualification freezes:

```text
SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH
```

The recorded SensorCombined gyro stream itself is high-rate, finite, unclipped and calibration-stable, but the frozen ROS/image-time interval construction cannot provide continuous gyro interval support for any of the `981` production runtime windows. The stage therefore stops before physical Ground Truth source scoring and before any CA solver access.

This is a time-domain/provenance failure, not evidence that the gyro values are physically inaccurate.

## 2. Evidence boundary

Plan/reference/build checkpoint:

```text
31ef83f plan sensor combined gyro relative attitude qualification
```

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

No rigid held-out access/capture, new SITL run, source tuning or CA execution occurred.

## 3. Frozen gyro provenance

```text
raw SensorCombined records                = 11731
valid timestamp coverage                  = 100%
finite gyro coverage                      = 100%
nonpositive timestamps                    = 0
nonfinite gyro                            = 0
invalid gyro_integral_dt                  = 0
gyro clipping                             = 0
calibration distribution                  = {1:11731}
raw odometry timing records               = 4600
history-inserted timing records            = 4600
mapped gyro intervals                     = 11549
before timing support                     = 182
mapped-time monotonic violations          = 0
```

Mapped sample-end period:

```text
mean   = 0.00400033 s
RMSE   = 0.00400107 s
P50    = 0.00400000 s
P95    = 0.00410957 s
max    = 0.00800000 s
```

Recorded gyro integration interval:

```text
mean/P50/P95/max = 0.004 / 0.004 / 0.004 / 0.004 s
```

The mapped end-to-end sample spacing therefore contains timing variation larger than the fixed recorded 4 ms gyro integration interval.

## 4. Runtime construction result

Frozen P0 runtime support on this episode:

```text
raw-image eligible origins              = 984
P0 W=0.15 s runtime windows             = 981
```

G1 construction:

```text
G1 accepted origins                     = 0 / 981
G1 runtime coverage                     = 0%
support-gap rejected origins            = 981
calibration-change rejected origins     = 0
other rejected origins                  = 0
```

Every origin failed the pre-registered requirement that each historical-to-current integration interval be continuously covered by recorded mapped gyro intervals without interpolation/extrapolation through gaps.

## 5. Frozen early-stop behavior

Because runtime interval construction failed:

```text
provenance_pass                         = false
physical GT relative-attitude score     = NOT RUN
CA solver                               = NOT RUN
held-out                                = NOT ACCESSED
```

The valid evaluator conclusion is therefore:

```text
SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH
```

## 6. Implementation-correctness note

The first invocation of the newly written evaluator exposed the same `981/981` support-gap construction failure, but the initial implementation incorrectly allowed execution to continue to an empty GT scoring structure and labeled it `SOURCE_NOT_SUPPORTED`. That behavior contradicted the already-committed plan, which classified interval/construction mismatch as provenance failure.

The evaluator was corrected without changing:

```text
input Bag
source fields
causal timestamp mapping rule
gyro interval semantics
integration rule
interval tolerance
source thresholds
```

After the correction, runtime coverage/support-gap status is part of the provenance gate, so the evaluator returns before the GT loader. Targeted regression was extended to lock this behavior. No source parameter was retuned and no performance score was observed/used to alter the rule.

## 7. Interpretation

The current blocker is the relationship between two time representations:

1. SensorCombined gyro intervals are exactly `4 ms` long in the PX4 sample clock;
2. converting each gyro sample endpoint independently into the ROS/image sample-time domain using the latest-prior odometry timing anchor introduces end-to-end spacing variation (P95 approximately `4.110 ms`).

That produces artificial or real uncovered intervals under the frozen continuous-support contract. The next stage must diagnose the clock-domain mapping itself before any gyro accuracy qualification.

The correct next question is whether gyro integration should remain in the native PX4 sample-time domain with image timestamps causally transformed into that domain, or whether the observed gaps represent genuine provenance discontinuities. That decision must be separately pre-registered; simply increasing the gap tolerance is forbidden.

## 8. Safety boundary

No production subscriber/source switch, estimator/controller/Landing Window change, CA solve, dynamic descent/contact, `NAV_LAND` or automatic Disarm was used or authorized.

## 9. Regression validation

Targeted regression after the provenance early-stop correction:

```text
20/20 PASS
```

Fresh full-workspace validation after result/document synchronization:

```text
colcon build                       PASS
colcon test-result                 531 tests, 0 errors, 0 failures, 0 skipped
git diff --check                   PASS
```

No production node, subscription, estimator, controller, Landing Window or descent/contact code changed in this stage.

## 10. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_sensor_combined_gyro_historical_relative_attitude.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Expected conclusion:

```text
SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH
```
