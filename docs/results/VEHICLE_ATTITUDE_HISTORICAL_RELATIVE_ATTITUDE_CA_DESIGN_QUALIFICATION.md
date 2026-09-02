# VehicleAttitude Historical-Relative-Attitude + CA Design Qualification Result

## 1. Frozen conclusion

The pre-registered design-only qualification freezes:

```text
VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED
```

`VehicleAttitude.q` was fully causal, complete and valid on the new clean design capture, but its historical relative camera-attitude accuracy was essentially identical to the production `VehicleOdometry.q` history rather than materially better. The frozen `0.75×` source-quality gate therefore failed before the CA endpoint solve.

## 2. Evidence boundary

Plan/reference/build checkpoint:

```text
da306c3 plan vehicle attitude relative history qualification
```

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

No rigid held-out episode was opened or generated. `SensorCombined` was not used by the candidate.

## 3. Runtime source provenance

The P0/V1 runtime histories were completely generated before physical Ground Truth was loaded.

```text
raw VehicleAttitude records                = 2346
valid timestamp_sample coverage            = 100%
valid quaternion coverage                  = 100%
nonpositive timestamp                      = 0
nonfinite/invalid quaternion               = 0 / 0
quat reset distribution                    = {1: 2346}
raw odometry timing records                = 4600
history-inserted timing records             = 4600
causally mapped VehicleAttitude samples     = 2310
before-timing-support samples               = 36
mapped-time monotonic violations            = 0
sample period P50/P95                       = 0.020000 / 0.020227 s
approximate mapped rate                     = 50.0 Hz
```

The 36 early records occurred before the first accepted odometry timing provenance sample and were rejected rather than back-extrapolated. They did not reduce the frozen image-window cohort:

```text
P0 runtime windows                         = 981
V1 runtime windows                         = 981
V1 runtime coverage                        = 100%
attitude-support unavailable origins       = 0
reset-crossing origins                     = 0
GT common origins                          = 981 / 981
```

## 4. Frozen construction invariants

V1 preserves the production current camera-attitude anchor and imports only the VehicleAttitude historical relative rotation:

```text
R_i^V1 = R_k^P (R_k^V)^T R_i^V
```

Measured invariants:

```text
current-anchor mismatch mean/RMSE/P95/max  = 0 / 0 / 0 / 0 rad
camera-position mutation count             = 0
raw-pixel mutation count                   = 0
camera-relative PnP-init mutation count    = 0
reset-crossing origin count                = 0
```

## 5. Historical relative-attitude score

### 5.1 Pooled historical frames

```text
                                  P0 production          V1 VehicleAttitude
count                             3923                   3923
mean [rad]                        0.0017296361           0.0017281090
RMSE [rad]                        0.0020826022           0.0020809502
P50 [rad]                         0.0015070130           0.0015001945
P95 [rad]                         0.0038365870           0.0038316008
max [rad]                         0.0076213423           0.0076251745
```

V1/P0 pooled RMSE ratio:

```text
0.9992067685
```

Frozen requirement:

```text
<= 0.75
```

Result: `FAIL`.

### 5.2 Oldest frame in the trailing window

```text
                                  P0 production          V1 VehicleAttitude
count                             981                    981
mean [rad]                        0.0027334730           0.0027316423
RMSE [rad]                        0.0030134665           0.0030117588
P50 [rad]                         0.0027740823           0.0027618773
P95 [rad]                         0.0045796262           0.0045778776
max [rad]                         0.0076213423           0.0076251745
```

V1/P0 oldest-frame RMSE ratio:

```text
0.9994333326
```

Frozen requirement:

```text
<= 0.75
```

Result: `FAIL`.

## 6. Frozen source gate

```text
runtime coverage             PASS
GT common support            PASS
timestamp validity           PASS
quaternion validity          PASS
reset crossing               PASS
current anchor               PASS
non-attitude invariants      PASS
pooled RMSE ratio            FAIL
pooled P95 non-worsening     PASS
oldest RMSE ratio            FAIL
```

Therefore:

```text
source gate                  FAIL
V1 CA endpoint solve         NOT RUN
held_out_accessed            false
SensorCombined candidate     NOT RUN
```

## 7. Interpretation

The result strongly suggests that the recorded `VehicleAttitude.q` and production `VehicleOdometry.q` represent effectively the same PX4 attitude-estimator information for this purpose. The direct 50 Hz attitude stream changes relative-rotation error by less than one tenth of one percent, while the previously frozen H1 oracle requires a much larger historical-relative-attitude improvement to recover the CA endpoint source.

This closes the direct-attitude-message route on the current design data. It does not invalidate the historical-relative-attitude mechanism itself: H1 remains a strong positive oracle. The next independent already-recorded source is `SensorCombined.gyro_rad` at approximately 250 Hz, which must be evaluated under a new pre-registered source-quality plan rather than used as an unplanned rescue branch here.

## 8. Regression validation

Targeted regression:

```text
21/21 PASS
```

Fresh full-workspace validation after implementation/result/document synchronization:

```text
colcon build                       PASS
colcon test-result                 530 tests, 0 errors, 0 failures, 0 skipped
git diff --check                   PASS
```

## 9. Safety and leakage boundary

No production subscription, estimator, controller, Landing Window, setpoint, state-machine or descent/contact code changed. Physical GT was used only after runtime histories were complete and only for offline scoring.

This result does not authorize held-out access, a production attitude-source switch, dynamic descent/contact, `NAV_LAND`, automatic Disarm or threshold/timing retuning.

## 10. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_vehicle_attitude_historical_relative_attitude_ca.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Expected conclusion:

```text
VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED
```
