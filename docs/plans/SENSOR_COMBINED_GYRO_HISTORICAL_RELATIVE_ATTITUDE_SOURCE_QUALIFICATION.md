# SensorCombined Gyro Historical-Relative-Attitude Source Qualification Plan

## 1. Goal

Qualify the newly recorded high-rate PX4 `SensorCombined.gyro_rad` stream as an independent causal runtime source for trailing-window historical relative camera attitude.

The route is justified by two frozen facts:

```text
VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT
VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED
```

The first proves that historical relative attitude has sufficient endpoint-velocity headroom. The second shows that the direct `VehicleAttitude.q` message contains essentially the same information as the production `VehicleOdometry.q` history. `SensorCombined.gyro_rad` is the remaining independent rotational source already captured on the same clean design Bag.

This stage evaluates only physical relative-attitude source quality. It does not run the CA endpoint solver.

## 2. Frozen evidence boundary

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

No new SITL run and no rigid held-out access/capture.

No gain/bias fit, timing-offset search, smoothing, filtering, source blending, VehicleAttitude fusion, camera-extrinsic modification or CA tuning is allowed.

## 3. Frozen source contract

Use only:

```text
/fmu/out/sensor_combined
```

Relevant fields:

```text
timestamp              PX4 gyro sample timestamp [us]
gyro_rad[3]            average FRD-body angular rate over the last gyro sample period [rad/s]
gyro_integral_dt       gyro averaging/integration period [us]
gyro_clipping          clipping bitmask
gyro_calibration_count calibration-change counter
```

The capture already established:

```text
messages = 11731
approximate rate = 250 Hz
gyro clipping = 0 / 11731
calibration count distribution = {1:11731}
```

These capture facts are prerequisites, not performance evidence.

## 4. Causal time mapping

Use the same frozen PX4-sample-clock mapping rule as the VehicleAttitude qualification.

For each SensorCombined timestamp `t_g`, select the latest accepted odometry timing mapping `(t_m,s_m)` satisfying `t_m <= t_g` and map:

```text
s_g = s_m + (t_g - t_m) * 1e-6.
```

Never use a future mapping pair. Never fit clock scale/offset. Samples before first timing support are unavailable.

## 5. Gyro interval semantics

Each valid SensorCombined record defines one average angular-rate interval:

```text
I_j = [s_j - gyro_integral_dt_j * 1e-6, s_j]
omega_j = gyro_rad_j
```

Require:

```text
gyro_integral_dt > 0
gyro_clipping = 0
finite gyro_rad
same gyro_calibration_count throughout an integration window
```

No bias subtraction other than what is already present in the recorded SensorCombined value is allowed.

## 6. Frozen integration rule

For each P0 runtime image window, preserve the production current camera attitude endpoint exactly.

Convert the production current camera rotation to body rotation with the frozen camera extrinsic:

```text
R_NB,k = R_NC,k^P R_BC^T
```

For each historical image time `t_i`, integrate backward from current time `t_k` over the recorded gyro interval support. For every chronological subinterval of duration `dt` carrying body-FRD average rate `omega`, use the right-multiplicative body kinematics backward step:

```text
R_NB(t_left) = R_NB(t_right) Exp(-omega * dt)
```

Partial first/last gyro intervals are integrated proportionally using the same recorded average rate. A gap in gyro interval coverage fails the whole origin; do not bridge gaps by interpolation or zero-order extrapolation beyond recorded interval support.

Then:

```text
R_NC,i^G1 = R_NB,i R_BC
```

The current camera attitude must remain the production P0 value exactly.

## 7. Non-attitude invariants

G1 changes only historical camera rotation. Preserve exactly:

```text
camera position
raw image corners
camera-relative PnP initialization
current production camera-attitude anchor
```

Use the existing camera-pose replacement helper for PnP-seed transport.

## 8. Runtime/GT generation order

Before any physical Ground Truth loader call:

1. generate the complete production P0 runtime windows;
2. load/map/validate SensorCombined gyro intervals;
3. build the complete G1 historical attitude windows;
4. verify current-anchor/non-attitude invariants.

Only after all runtime candidate construction is complete may physical UAV GT be loaded for offline source scoring.

## 9. Frozen source-quality metric

Use the same metric as H1, angular-rate R0 and VehicleAttitude V1:

```text
DeltaR_est(i,k) = R_i^T R_k
DeltaR_gt(i,k)  = R_i,gt^T R_k,gt
error = geodesic(DeltaR_est, DeltaR_gt)
```

Report pooled historical frames and oldest-frame summaries for P0 and G1.

## 10. Frozen source-quality gate

Require all:

```text
G1 runtime origin coverage >= 0.99
GT common-origin support = 100%
SensorCombined timestamp validity = 100%
finite gyro coverage = 100%
gyro clipping count = 0
gyro integral dt invalid count = 0
mapped sample-time monotonic violation = 0
gyro calibration change within accepted window = 0
gyro support-gap rejected origins = 0
G1 current-anchor mismatch vs P0 <= 1e-7 rad
non-attitude mutation count = 0
G1 pooled relative-rotation RMSE <= 0.75 * P0 pooled RMSE
G1 pooled relative-rotation P95 <= P0 pooled P95
G1 oldest-frame RMSE <= 0.75 * P0 oldest-frame RMSE
```

The `0.75×` material threshold is frozen before GT scoring and is identical to the preceding runtime attitude-source gates.

## 11. Frozen classification

Apply in order:

```text
provenance/interval/construction mismatch
-> SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH

source gate FAIL
-> SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED

source gate PASS
-> SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_FOR_CA_DESIGN_QUALIFICATION
```

No CA solver is called in this stage even if the source passes.

## 12. Required diagnostics

Report at minimum:

```text
raw/mapped SensorCombined counts
timestamp validity and before-support count
gyro sample-period and gyro_integral_dt summaries
finite/clipping counts
gyro calibration-count distribution
mapped-time monotonic violations
P0/G1 runtime origin counts and coverage
support-gap/calibration-change rejected origins
current-anchor mismatch
non-attitude mutation counts
P0/G1 pooled relative-rotation mean/RMSE/P50/P95/max
P0/G1 oldest-frame mean/RMSE/P50/P95/max
G1/P0 RMSE ratios
all source gate booleans
GT accessed only after runtime construction
held_out_accessed=false
CA solver accessed=false
one conclusion string
```

## 13. Stop rule

If this source gate fails, do not tune the integration rule, timing, gain, bias, smoothing or blend with VehicleAttitude on this design Bag. The current recorded runtime source family is then exhausted. The next step must be a separately planned `VehicleAngularVelocity` DDS export/capture or a higher-level attitude-estimation architecture decision.

## 14. Safety boundary

No production source switch, subscription, controller/estimator/Landing Window change, future horizontal twist use, sequence-controller authority, relative/final descent, contact, `NAV_LAND` or automatic Disarm is authorized.

## 15. Completion rule

Before implementation, commit this plan together with matching theory/reference and build/validation documents. After exactly one frozen design execution, synchronize evidence/docs, run targeted/full regression, and commit the completed source qualification.
