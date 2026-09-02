# VehicleAttitude Historical-Relative-Attitude + CA Design Qualification Theory

## 1. Problem statement

The frozen H1 oracle proved that the failing velocity-assisted CA endpoint source can recover if only the trailing-window historical relative camera rotation is corrected, while the current production camera-attitude anchor is kept unchanged. The newly captured `VehicleAttitude.q` stream provides a direct causal body-attitude estimate independent from the production `VehicleOdometry` message path.

This stage therefore evaluates `VehicleAttitude` specifically as a source of relative attitude history, not as a new absolute current-attitude anchor.

## 2. Frames and quaternion semantics

PX4 `VehicleAttitude.q` uses Hamilton `wxyz` ordering and represents:

```text
R_NB : FRD body -> NED earth
```

The frozen camera extrinsic is:

```text
R_BC : camera optical -> FRD body
```

so:

```text
R_NC = R_NB R_BC.
```

The source-quality quantity is the historical-to-current camera relative rotation:

```text
DeltaR_i,k = R_NC(t_i)^T R_NC(t_k).
```

A constant world-frame left rotation cancels from this quantity. This is why the V1 construction can preserve the production current anchor while importing only VehicleAttitude relative history.

## 3. Causal time mapping

`VehicleAttitude.timestamp_sample` lives in the same PX4 sample-time clock domain as `VehicleOdometry.timestamp_sample`. Existing recorder provenance already supplies accepted mappings from VehicleOdometry sample timestamps into the ROS/image sample-time domain.

For an attitude sample at PX4 timestamp `t_a`, use the latest already-observed mapping pair `(t_m,s_m)` satisfying:

```text
t_m <= t_a
```

and propagate only the clock delta:

```text
s_a = s_m + (t_a - t_m) * 1e-6.
```

This avoids using a future mapping point. It also avoids estimating a new scale, lag or offset. The operation assumes both PX4 message families share the same microsecond sample clock, which is part of their PX4 contract.

Samples before the first accepted timing mapping are unavailable rather than extrapolated backward.

## 4. SO(3) interpolation

The 50 Hz attitude stream will generally not land exactly on image timestamps. Interpolation must be performed on SO(3), not component-wise in quaternion coordinates.

For bracketing rotations `R0,R1` and interpolation fraction `alpha`:

```text
R(alpha) = R0 Exp(alpha Log(R0^T R1)).
```

The interpolation is allowed only if:

- query time lies inside recorded support;
- both bracketing samples have the same `quat_reset_counter`;
- rotations are finite and valid.

A reset boundary makes the corresponding query unavailable. No smoothing or temporal offset search is part of interpolation.

## 5. V1 isolation construction

Let:

```text
R_i^P = production camera rotation at historical frame i
R_k^P = production camera rotation at current frame k
R_i^V = VehicleAttitude-derived camera rotation at frame i
R_k^V = VehicleAttitude-derived camera rotation at current frame k
```

Define:

```text
R_i^V1 = R_k^P (R_k^V)^T R_i^V.
```

Then:

```text
R_k^V1 = R_k^P
```

and:

```text
(R_i^V1)^T R_k^V1
= (R_i^V)^T R_k^V.
```

Thus V1 changes exactly one logical channel relative to P0: the historical relative attitude trajectory.

## 6. PnP-seed invariance

Changing camera rotation changes the NED representation of an existing PnP seed unless the seed is transported with the camera frame. As in the previous oracle work, use the project camera-pose replacement helper so these camera-relative quantities remain invariant:

```text
R_NC^T (p_init_N - p_camera_N)
R_NC^T R_init_ND.
```

Raw corners and camera positions are bitwise unchanged.

## 7. Why source quality is gated before CA

The CA endpoint solver is nonlinear and can hide a weak attitude source behind optimizer behavior. Therefore the source must first improve the physical relative-rotation metric independently of the image-space solve.

The material criterion is:

```text
RMSE_V1 <= 0.75 RMSE_P0
```

for both pooled historical frames and the oldest frame in the frozen trailing window, with P95 non-worsening. This is the same standard used for the immediately preceding runtime attitude-source route and prevents a post-hoc “slight improvement” from being called a supported source.

## 8. Why the current anchor stays production

The C1 oracle showed that correcting only current absolute attitude did not improve CA endpoint accuracy, while H1 did. Replacing the current anchor with VehicleAttitude would therefore confound the causal question and introduce an unneeded second source change.

V1 intentionally leaves the current production anchor unchanged even if VehicleAttitude current attitude differs slightly.

## 9. CA endpoint interpretation

If V1 passes the independent source-quality gate, it is inserted into the already-frozen velocity-assisted translation + raw-corner + CA pipeline.

A CA PASS means the runtime-observable relative-attitude source is strong enough on this design Bag to recover the practical endpoint-velocity requirement. It does not itself justify production use because the independent rigid held-out episode has not yet been captured or evaluated with this source contract.

## 10. Failure interpretation

- source gate failure: direct VehicleAttitude relative history does not materially improve the physical attitude trajectory; do not tune timing or blend gyro data on this same design Bag;
- source PASS / CA FAIL: VehicleAttitude improves physical relative attitude but not enough to recover endpoint velocity under the frozen solver;
- source + CA PASS: evidence is sufficient only to authorize a separately planned held-out qualification.

## 11. Leakage and safety boundary

Physical Ground Truth is loaded only after P0/V1 runtime history generation. It is used solely to score relative rotation and endpoint velocity offline.

`SensorCombined` remains diagnostic and cannot become an unplanned rescue branch. No production node subscribes to VehicleAttitude in this stage. Dynamic descent/contact and all terminal actions remain outside the authorization boundary.
