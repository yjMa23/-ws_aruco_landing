# VehicleOdometry Angular-Rate-Assisted Camera-Attitude History Qualification Plan

## 1. Goal

Test the highest-value runtime-observable consequence of the frozen conclusion:

```text
VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT
```

The previous oracle proved that replacing only camera attitude/history with physical GT is sufficient to make the frozen `W=0.15 s` velocity-assisted CA endpoint source pass. This stage asks whether the already-recorded PX4 `VehicleOdometry.angular_velocity` can reconstruct a more physically consistent historical body/camera attitude trajectory without Ground Truth, while keeping the current production attitude as the endpoint anchor.

This is a design-only qualification. It does not authorize a production attitude-source switch or held-out access.

## 2. Frozen evidence boundary

Read only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Do not open:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL run, no seed change, no timing-offset search, no rate gain/bias fit, no smoothing search and no parameter sweep are allowed.

## 3. Frozen predecessor provenance

The immediately preceding diagnosis froze:

```text
VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT
```

with common-cohort endpoint-velocity scores:

```text
B0 runtime attitude/history RMSE/P95 = 0.1678360 / 0.2832221 m/s
A1 GT attitude/history RMSE/P95      = 0.0866997 / 0.1472864 m/s
S0 full physical RMSE/P95            = 0.0131756 / 0.0210972 m/s
```

The candidate in this stage must preserve every B0 input except historical camera rotation.

## 4. Frozen PX4 data semantics

The locally installed `px4_msgs/msg/VehicleOdometry.msg` defines:

```text
q:
  body-to-world passive/Hamilton quaternion relative to pose_frame

pose_frame:
  require POSE_FRAME_NED

angular_velocity:
  rad/s, fixed VELOCITY_FRAME_BODY_FRD, body-fixed frame

timestamp_sample:
  estimator sample timestamp used by the existing PX4->ROS time mapper
```

The production node already interprets the same field as:

```text
uav_angular_velocity_body_frd_radps
```

This stage must not reinterpret the angular-rate frame.

## 5. Runtime candidates

### P0 — production attitude history

Use the exact B0 camera-attitude history from the predecessor:

- production mapped image-time body/camera orientation;
- frozen camera extrinsic;
- velocity-assisted historical camera translation;
- raw Board corners;
- preserved camera-relative PnP initialization;
- frozen CA solver.

P0 is the source-quality comparison baseline.

### R0 — angular-rate-assisted historical attitude

For each image-space CA origin `t_k`:

1. use the production body orientation at `t_k` as the exact endpoint anchor;
2. use only mapped `VehicleOdometry.angular_velocity` samples with sample time `<= t_k`;
3. reconstruct body orientation backward to every historical image time `t_i` in the frozen CA window;
4. compose with the frozen body-to-camera extrinsic;
5. preserve the same velocity-assisted historical camera positions, raw corners and camera-relative PnP initialization as P0.

The current orientation must be identical by construction:

```text
R_NB^R0(t_k) = R_NB^P0(t_k)
```

so this stage tests historical relative attitude consistency, not a GT-derived current-attitude correction.

## 6. Frozen integration rule

Use exactly the CA window:

```text
W = 0.15 s
```

No second history horizon is evaluated.

For every interval `[t_a,t_b]` between a historical image time and the current origin, construct a causal knot sequence from:

- interval endpoints;
- mapped angular-rate sample times strictly within the interval.

At each subinterval midpoint, linearly interpolate body-FRD angular velocity from the recorded mapped samples and perform right-multiplicative Lie-group midpoint integration backward:

```text
R_NB(t_j)
= R_NB(t_{j+1}) Exp(-omega_B(t_mid) * dt)
```

where `R_NB` maps body FRD into local NED. No gain, bias, clipping, filtering or GT correction is allowed.

## 7. Source-level physical scoring

Ground Truth may be loaded only after complete P0/R0 runtime history families are generated.

For every historical frame in every eligible origin, compare the relative camera rotation from that frame to the current origin:

```text
DeltaR_est(t_i,t_k) = R_NC(t_i)^T R_NC(t_k)
DeltaR_gt (t_i,t_k) = R_NC_gt(t_i)^T R_NC_gt(t_k)
```

Score geodesic error:

```text
e_R = Log(DeltaR_est^T DeltaR_gt) angle [rad]
```

Report P0 and R0 RMSE/P50/P95/max, per-origin endpoint-oldest-frame error and all-frame pooled error.

This relative metric intentionally removes the current absolute attitude anchor, because R0 is not allowed to alter the endpoint attitude.

## 8. Frozen source gate

R0 source is physically supported only if all hold:

```text
origin coverage >= 0.99
mapped angular-rate support failure = 0 for accepted origins
nonfinite angular-rate/orientation = 0
current-anchor rotation mismatch <= 1e-12 rad
R0 pooled relative-rotation RMSE <= 0.75 * P0 RMSE
R0 pooled relative-rotation P95 <= P0 P95
R0 oldest-frame relative-rotation RMSE <= 0.75 * P0 oldest-frame RMSE
```

No absolute GT attitude correction is part of this gate.

## 9. Frozen CA endpoint qualification

Only if R0 passes the source gate, feed R0 camera rotations into the same predecessor CA branch with:

```text
velocity-assisted historical translation
+ R0 historical camera attitude
+ raw Board corners
+ preserved camera-relative PnP initialization
+ W = 0.15 s
+ unchanged CA solver
```

Score with the unchanged frozen gate:

```text
coverage >= 0.90
nonfinite = 0
horizontal endpoint velocity RMSE <= 0.10 m/s
horizontal endpoint velocity P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

P0 CA score must reproduce the predecessor within:

```text
abs(R_P0 - 0.1678360101727201) <= 0.0005 m/s
```

## 10. Frozen classification

Apply in order:

```text
P0 provenance mismatch
-> VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_BASELINE_PROVENANCE_MISMATCH

angular-rate support/source gate FAIL
-> VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SOURCE_NOT_SUPPORTED

source gate PASS + CA endpoint gate FAIL
-> VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_DESIGN_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED

source gate PASS + CA endpoint gate PASS
-> VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SUPPORTED_FOR_HELDOUT_QUALIFICATION
```

If R0 source improves relative attitude but CA still fails, do not add a GT current-anchor correction in this stage. A current-attitude-anchor vs historical-motion interaction diagnosis requires a later separately committed plan.

## 11. Required diagnostics

Report at minimum:

```text
raw VehicleOdometry count
pose-frame distribution
reset-counter distribution
mapped angular-rate count
unmapped/timing-invalid count
nonfinite angular-rate count
eligible origin count
R0 accepted origin count / coverage
current-anchor mismatch RMSE/P95/max
P0/R0 pooled relative-rotation RMSE/P50/P95/max
P0/R0 oldest-frame relative-rotation RMSE/P50/P95/max
R0/P0 RMSE ratios
P0/R0 CA candidate count / coverage
P0/R0 endpoint velocity RMSE/P50/P95/max
N/E signed endpoint error
best lag + lag-grid RMSE
reprojection RMSE/P95
acceleration summaries
solver nfev summaries
all source/CA gate booleans
```

## 12. Leakage and safety boundary

Forbidden:

- rigid held-out access;
- GT-derived angular-rate gain/bias/scale;
- GT current-attitude correction;
- timing-offset search;
- changing `W`;
- angular-rate smoothing/filter tuning;
- camera extrinsic change;
- CA loss/bounds/tolerance/regularization changes;
- production `VehicleOdometry` orientation/source switch;
- Landing Window changes;
- future horizontal twist production use;
- sequence-controller shadow;
- dynamic descent/contact;
- `NAV_LAND`;
- automatic Disarm.

## 13. Stage completion

Before implementation, commit this plan with matching theory/reference and build/validation documentation.

After exactly one frozen `combined_s1` design execution:

1. freeze exactly one classification;
2. synchronize result/provenance/system/operations/README/next-plan docs;
3. run full workspace build/test and `git diff --check`;
4. commit the completed qualification stage.
