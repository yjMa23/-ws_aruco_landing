# VehicleAttitude Historical-Relative-Attitude + CA Design Qualification Plan

## 1. Goal

Qualify the newly recorded PX4 `VehicleAttitude.q` stream as a causal runtime-observable source for the historical relative camera-attitude trajectory that was isolated by:

```text
VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT
```

The immediately preceding clean capture established only source availability:

```text
RUNTIME_VEHICLE_ATTITUDE_SOURCE_CAPTURE_READY_FOR_DESIGN_QUALIFICATION
```

This stage must answer two ordered questions on the new design Bag:

1. Does `VehicleAttitude` produce materially better historical relative camera rotation than the production `VehicleOdometry.q` history?
2. Only if that physical source-quality gate passes, does that source recover the already-frozen velocity-assisted `W=0.15 s` CA endpoint-velocity gate?

This is design-only. It does not authorize held-out access or a production source switch.

## 2. Frozen evidence boundary

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Do not open or generate a rigid held-out episode in this stage.

No new SITL run, seed change, timing-offset search, attitude bias/gain fit, smoothing, angular-rate integration, multi-source blend, camera-extrinsic change, CA window/loss/bounds/tolerance change or production subscription is allowed.

## 3. Frozen runtime baseline

Reuse the existing velocity-assisted CA runtime source exactly:

```text
velocity-assisted historical camera translation
+ production VehicleOdometry attitude/history
+ raw Planar Board corners
+ camera-relative PnP initialization
+ W = 0.15 s
+ frozen constant-acceleration joint image-space solver
```

Call the production attitude branch `P0`.

## 4. VehicleAttitude time contract

`VehicleAttitude.timestamp_sample` and `VehicleOdometry.timestamp_sample` share the PX4 sample-time domain. The existing read-only topic:

```text
/landing/deck_motion_shadow/replay_provenance/odometry_timing
```

provides accepted mappings:

```text
VehicleOdometry timestamp_sample_us -> ROS/image sample_time_s
```

For each `VehicleAttitude` sample at PX4 time `t_a`, map it causally using the latest accepted timing mapping `(t_m, s_m)` with `t_m <= t_a`:

```text
s_a = s_m + (t_a - t_m) * 1e-6
```

Rules:

- never use a future timing mapping to map an attitude sample;
- no fixed offset search;
- no fitted clock scale;
- no GT-assisted timing correction;
- reject samples before the first valid timing mapping;
- report source age/gap diagnostics.

This is a clock-domain conversion only; rotational values are not modified.

## 5. VehicleAttitude rotation contract

PX4 contract:

```text
VehicleAttitude.q = Hamilton wxyz rotation FRD body -> NED earth
```

Using the frozen body-FRD -> camera-optical extrinsic, construct direct camera rotations:

```text
R_NC^V(t) = R_NB^V(t) R_BC
```

Interpolate `VehicleAttitude` rotations to every image/window timestamp with the project SO(3) interpolation convention. Interpolation must stay within recorded support and must not cross `quat_reset_counter` discontinuities.

## 6. V1 branch: relative history only

To match the already-frozen H1 causal intervention, preserve the production current camera-attitude endpoint exactly and import only the `VehicleAttitude` historical relative rotation:

```text
R_i^V1 = R_k^P (R_k^V)^T R_i^V
```

Therefore:

```text
R_k^V1 = R_k^P
(R_i^V1)^T R_k^V1 = (R_i^V)^T R_k^V
```

All non-attitude channels must be identical to P0:

```text
camera position
raw image corners
camera-relative PnP initialization
CA window/solver configuration
```

## 7. Runtime/GT generation order

Before any physical Ground Truth loader is called:

1. load/generate the complete P0 runtime window family;
2. load `VehicleAttitude` + timing provenance;
3. map and validate all VehicleAttitude samples causally;
4. build the complete V1 runtime window family;
5. verify current-anchor and non-attitude invariants.

Only afterward may physical UAV Ground Truth be loaded for offline source scoring.

## 8. Source-quality metric

Use exactly the historical relative-camera-rotation metric from the previous angular-rate qualification and H1 decomposition.

For every common origin and every historical frame:

```text
DeltaR_est(i,k) = R_i^T R_k
DeltaR_gt(i,k)  = R_i,gt^T R_k,gt
error = geodesic(DeltaR_est, DeltaR_gt)
```

Report pooled and oldest-frame summaries for both P0 and V1.

## 9. Frozen source-quality gate

Require all:

```text
runtime V1 origin coverage >= 0.99
GT common-origin support = 100%
VehicleAttitude timestamp_sample validity = 100%
VehicleAttitude quaternion validity = 100%
VehicleAttitude reset-crossing window count = 0
V1 current-anchor mismatch vs P0 <= 1e-7 rad
non-attitude mutation count = 0
V1 pooled relative-rotation RMSE <= 0.75 * P0 pooled RMSE
V1 pooled relative-rotation P95 <= P0 pooled P95
V1 oldest-frame RMSE <= 0.75 * P0 oldest-frame RMSE
```

The `0.75×` material gate is frozen before reading GT scores and matches the previous runtime attitude-source qualification standard.

If this gate fails, stop. Do not run the V1 CA endpoint solve and do not retune timing/interpolation.

## 10. Frozen CA endpoint gate

Only after the source gate passes, solve the V1 windows with the unchanged frozen CA solver.

PASS requires all:

```text
coverage >= 0.90
nonfinite = 0
horizontal endpoint velocity RMSE <= 0.10 m/s
horizontal endpoint velocity P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

Do not introduce a second CA window or threshold.

## 11. Frozen classification

Apply in order:

```text
runtime/provenance/construction mismatch
-> VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH

source-quality gate FAIL
-> VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED

source-quality PASS + CA endpoint FAIL
-> VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED

source-quality PASS + CA endpoint PASS
-> VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION
```

## 12. Required diagnostics

Report at minimum:

```text
P0/V1 runtime origin counts and coverage
VehicleAttitude raw/mapped sample counts
mapping-before-support count
mapped sample-time monotonicity violations
sample period/rate and timing-gap summaries
quat reset-counter distribution
reset-crossing rejected windows
P0/V1 current-anchor mismatch
non-attitude mutation counts
P0/V1 pooled relative-rotation mean/RMSE/P50/P95/max
P0/V1 oldest-frame relative-rotation mean/RMSE/P50/P95/max
V1/P0 RMSE ratios
all source gate booleans
V1 CA candidate count/coverage
endpoint RMSE/P50/P95/max
N/E signed endpoint errors
lag grid/best lag
reprojection summary
acceleration and solver summaries
all CA gate booleans
held_out_accessed=false
one frozen conclusion string
```

## 13. Safety boundary

Forbidden in this stage:

- rigid held-out access/capture;
- production `VehicleAttitude` subscription;
- Ground Truth runtime correction;
- timing-offset search;
- bias/gain fit;
- smoothing or source blending;
- `SensorCombined` rescue branch;
- camera-extrinsic changes;
- CA tuning;
- Landing Window/state-machine changes;
- future horizontal twist production use;
- sequence-controller authority;
- relative/final descent or contact;
- `NAV_LAND`;
- automatic Disarm.

## 14. Completion rule

Before implementation, commit this plan with matching theory/reference and build/validation documentation.

After exactly one design execution:

1. freeze exactly one classification;
2. synchronize result/provenance/system/operations/README/next-plan docs;
3. run targeted regression + full workspace build/test + `git diff --check`;
4. commit the completed qualification stage.
