# VehicleOdometry Angular-Rate-Assisted Camera-Attitude History Qualification Result

## 1. Frozen conclusion

The pre-registered design-only qualification freezes:

```text
VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SOURCE_NOT_SUPPORTED
```

The runtime-observable R0 candidate had complete causal angular-rate support and preserved the current production camera attitude exactly, but its historical relative-camera-rotation error was materially worse than the production P0 orientation history. Per the pre-registered stage gate, R0 therefore stopped before the downstream constant-acceleration endpoint-velocity solve and the reserved rigid held-out episode was not accessed.

## 2. Evidence boundary

Plan/reference/build checkpoint:

```text
45dfdda plan angular rate assisted camera attitude history qualification
```

The execution read only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

It did not read:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL run, seed change, time-offset search, angular-rate gain/bias fit, smoothing, horizon sweep, camera-extrinsic change, production source switch, Landing Window change or descent/contact change was performed.

## 3. Runtime provenance

The frozen runtime family was generated before any Ground Truth loader was called.

```text
raw VehicleOdometry records           = 4679
raw odometry timing records            = 4670
history-inserted timing records         = 4670
mapped sample timestamps               = 4670
mapped angular-rate samples             = 4659
unmapped VehicleOdometry records        = 20
invalid pose-frame records              = 0
nonfinite quaternion records            = 0
nonfinite angular-rate records          = 0
pose frame distribution                 = {1: 4679}  # POSE_FRAME_NED
reset counter distribution              = {12: 4679}
VELOCITY_FRAME_BODY_FRD constant        = 3
```

The original velocity-assisted CA runtime family reproduced:

```text
raw-image eligible origins              = 984
P0 W=0.15 s runtime windows              = 980
window-insufficient origins             = 4
camera-trajectory unavailable origins   = 0
R0 reconstructed origins                = 980
R0 origin coverage                      = 100%
R0 angular-rate support failure         = 0
```

## 4. P0 provenance reproduction

Before evaluating R0 physical source quality, P0 reproduced the frozen predecessor exactly:

```text
candidate count                         = 980 / 980
coverage                                = 100%
horizontal endpoint velocity RMSE       = 0.1678360101727201 m/s
horizontal endpoint velocity P95        = 0.2832221245566771 m/s
best lag                                = 0.00 s
reprojection P95                        = 0.6108756897117246 px
solver failure                          = 0
```

The frozen provenance tolerance was `±0.0005 m/s`, so the baseline provenance gate passed exactly.

## 5. Historical relative-attitude source score

R0 was built by anchoring the current body/camera attitude to the production value and integrating recorded body-FRD angular rate backward with the frozen right-multiplicative Lie-group midpoint rule. Ground Truth was loaded only after all P0/R0 runtime histories were complete.

### 5.1 Pooled historical-frame-to-current error

```text
                                  P0 production          R0 angular-rate-assisted
count                             3920                   3920
mean [rad]                        0.0017084043           0.0020433293
RMSE [rad]                        0.0020592914           0.0025309729
P50 [rad]                         0.0014598268           0.0016678237
P95 [rad]                         0.0039100406           0.0049654675
max [rad]                         0.0066828719           0.0090593807
```

R0/P0 pooled RMSE ratio:

```text
1.2290504044
```

The pre-registered gate required `<= 0.75`; it failed.

### 5.2 Oldest-frame-to-current error

```text
                                  P0 production          R0 angular-rate-assisted
count                             980                    980
mean [rad]                        0.0027036696           0.0032277823
RMSE [rad]                        0.0029826282           0.0036601665
P50 [rad]                         0.0026995248           0.0031329360
P95 [rad]                         0.0047981250           0.0059560304
max [rad]                         0.0066828719           0.0090593807
```

R0/P0 oldest-frame RMSE ratio:

```text
1.2271614986
```

The pre-registered gate again required `<= 0.75`; it failed.

### 5.3 Endpoint-anchor identity

```text
current-anchor mismatch mean/RMSE/P95/max = 0 / 0 / 0 / 0 rad
```

Therefore the negative result cannot be explained by accidentally changing the current production attitude anchor.

## 6. Frozen gate outcome

```text
coverage                         PASS
angular-rate support             PASS
nonfinite                        PASS
current-anchor identity          PASS
pooled RMSE <= 0.75 * P0         FAIL
pooled P95 <= P0 P95             FAIL
oldest RMSE <= 0.75 * P0         FAIL
```

Hence:

```text
source gate = FAIL
R0 CA endpoint solve = NOT RUN BY PRE-REGISTERED RULE
held_out_accessed = false
```

## 7. Interpretation

The predecessor `VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT` result remains valid: replacing the complete camera-attitude history with physical Ground Truth was sufficient to make the frozen CA endpoint source pass. This qualification narrows that result further: simply anchoring the current production attitude and integrating the already-recorded PX4 body angular rate backward does **not** recover the useful attitude-history channel. It actually increases relative-rotation RMSE by about `22.9%` pooled and `22.7%` at the oldest frame.

Therefore the project must not tune the same rate integrator, add gain/bias fitting, search timing offsets, change the history horizon or promote this source to production. The next causal question is whether the A1 recovery is dominated by the absolute current-attitude anchor, by a Ground-Truth-quality historical relative-motion trajectory, or by their interaction. That question requires a separately pre-registered offline oracle decomposition.

## 8. Safety and leakage boundary

This stage did not modify production detector, estimator, controller, setpoint, Landing Window or state-machine code. Ground Truth remained offline scoring/oracle evidence only. Dynamic descent/contact, future horizontal twist production use, sequence-controller authority, `NAV_LAND` and automatic Disarm remain unauthorized.

## 9. Regression validation

Targeted regression:

```text
18/18 PASS
```

Fresh full-workspace validation after implementation/document synchronization:

```text
colcon build                       PASS
colcon test-result                 526 tests, 0 errors, 0 failures, 0 skipped
git diff --check                   PASS
```

The first full-test attempt used a stale example `RELATIVE_MPC_PREFIX` that does not exist on this host and produced two dry-run dependency failures. Re-running the same full workspace test with the installed prefix `$HOME/.local/p8b-mpc/osqp-1.0.0-osqpeigen-0.11.2` passed all 526 tests; no code change was used to mask those environment-only failures.

## 10. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_vehicle_odometry_angular_rate_assisted_camera_attitude_history.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Expected conclusion:

```text
VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SOURCE_NOT_SUPPORTED
```
