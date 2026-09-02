# SensorCombined Native-Time Gyro Historical-Relative-Attitude Qualification Result

## 1. Frozen conclusion

The pre-registered source-only qualification freezes:

```text
SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED
```

Preserving SensorCombined interval semantics entirely in PX4 native time materially improves historical relative-attitude accuracy versus production P0, but the improvement is not large enough to pass the frozen `<=0.75×` RMSE material gate.

No CA endpoint solve or held-out access occurred.

## 2. Evidence boundary

Plan/reference/build checkpoint:

```text
6f8ad03 plan sensor combined native gyro attitude qualification
```

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

No new SITL, rigid held-out access, free timing offset, gap interpolation, gyro gain/bias, smoothing or source blend was used.

## 3. Runtime provenance

```text
raw SensorCombined records             = 11731
native gyro samples                    = 11731
timing anchors                         = 4600
valid timestamp coverage               = 100%
finite gyro coverage                   = 100%
gyro clipping                          = 0
invalid gyro_integral_dt                = 0
native timestamp monotonic violations  = 0
calibration distribution               = {1:11731}
```

Frozen P0/G2 runtime construction:

```text
eligible P0 W=0.15 s windows           = 981
G2 accepted windows                    = 977
G2 coverage                            = 977/981 = 99.5923%
frame-query mapping                    = 4904/4904 = 100%
mapping-failure origins                = 0
native-gap rejected origins            = 4
calibration-change origins             = 0
nonfinite/other rejected origins       = 0/0
```

The four rejected windows are the windows crossing the single genuine native 4 ms gap identified by the preceding time diagnosis. The gap was not interpolated.

## 4. Physical historical-relative-attitude score

Ground Truth was loaded only after the full common P0/G2 runtime family was complete.

### 4.1 Pooled historical frames

```text
                                  P0 production          G2 native gyro
count                             3907                   3907
mean [rad]                        0.00172736             0.00145165
RMSE [rad]                        0.00208063             0.00178387
P50 [rad]                         0.00150428             0.00124090
P95 [rad]                         0.00383432             0.00348693
max [rad]                         0.00762134             0.00560110
```

G2/P0 pooled RMSE ratio:

```text
0.857372
```

Frozen gate:

```text
<= 0.75
```

Result: `FAIL`.

### 4.2 Oldest-frame-to-current

```text
                                  P0 production          G2 native gyro
count                             977                    977
mean [rad]                        0.00273008             0.00228772
RMSE [rad]                        0.00301092             0.00257522
P50 [rad]                         0.00277277             0.00229728
P95 [rad]                         0.00458807             0.00415320
max [rad]                         0.00762134             0.00560110
```

G2/P0 oldest RMSE ratio:

```text
0.855291
```

Frozen gate:

```text
<= 0.75
```

Result: `FAIL`.

## 5. Invariants

```text
GT missing origins                    = 0
current-anchor mismatch max           = 0 rad
camera-position mutation count        = 0
raw-pixel mutation count              = 0
camera-relative PnP-init mutation     = 0
pooled P95 <= P0 P95                  = PASS
```

Thus the improvement is a real historical-relative-attitude effect, but its magnitude is insufficient for promotion.

## 6. Frozen gate outcome

```text
runtime coverage                      PASS
query mapping coverage                PASS
GT common support                     PASS
current anchor                        PASS
non-attitude invariants               PASS
pooled RMSE <= 0.75 * P0              FAIL
pooled P95 <= P0 P95                  PASS
oldest RMSE <= 0.75 * P0              FAIL
```

Therefore:

```text
source gate                           FAIL
CA solver                             NOT RUN
held-out                              NOT ACCESSED
```

## 7. Interpretation

Correcting the time representation was necessary and beneficial: the native-time route improves pooled/oldest RMSE by roughly `14.3–14.5%`, whereas direct `VehicleAttitude` was essentially identical to production and the previous independently mapped gyro representation could not even construct valid windows.

However, the frozen research bar deliberately requires at least a `25%` RMSE reduction before carrying a new runtime source into the CA endpoint stage. G2 does not meet that bar.

The SensorCombined route is therefore closed on this capture. The next source should not be another post-hoc tuning of SensorCombined. Before enabling/capturing PX4 `VehicleAngularVelocity`, the project should first audit its actual upstream provenance in the local PX4 source to determine whether it contains independent bias-corrected rotational information or merely republishes a source already evaluated here.

## 8. Safety boundary

No production SensorCombined subscriber/source switch, estimator/controller/Landing Window change, future horizontal twist, dynamic relative/final descent, touchdown/contact, `NAV_LAND` or automatic Disarm is authorized.

## 9. Regression validation

Targeted regression:

```text
23/23 PASS
```

Fresh full-workspace validation after result/document synchronization:

```text
colcon build                       PASS
colcon test-result                 533 tests, 0 errors, 0 failures, 0 skipped
git diff --check                   PASS
```

No production runtime path changed in this qualification.

## 10. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_sensor_combined_native_time_gyro_relative_attitude.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Expected conclusion:

```text
SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED
```
