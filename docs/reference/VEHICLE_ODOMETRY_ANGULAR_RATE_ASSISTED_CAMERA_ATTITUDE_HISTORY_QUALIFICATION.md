# VehicleOdometry Angular-Rate-Assisted Camera-Attitude History Qualification Theory

## 1. Motivation

The frozen residual oracle result is unusually specific:

```text
A1 GT camera attitude/history only: PASS
I1 ideal image corners only:       FAIL
P1 GT pose initialization only:    FAIL
S0 full physical oracle:            PASS
```

Therefore the remaining endpoint-velocity error is not primarily a raw-corner residual, PnP initialization issue, or intrinsic limitation of the constant-acceleration image-space solver. The next question is whether a runtime-observable camera-attitude history can reproduce the useful part of the A1 oracle.

PX4 already records both body orientation and body-fixed angular velocity in the same `VehicleOdometry` stream. The previous translation stage showed that differentiating/interpolating recorded position was inferior to integrating the corresponding recorded velocity. The analogous rotational hypothesis is:

```text
production orientation history
may be less temporally/dynamically consistent than
current orientation anchor + integrated body angular rate history.
```

This stage tests that hypothesis without changing the current endpoint attitude.

## 2. Coordinate contract

Project conventions remain:

```text
world/local: NED
body: FRD
camera: optical
R_NB: body FRD -> local NED rotation matrix
R_BC: camera -> body composition used by the frozen project extrinsic convention
R_NC = R_NB R_BC
```

The locally installed PX4 message contract states:

```text
pose_frame = POSE_FRAME_NED
q = body attitude relative to the pose reference frame
angular_velocity = body-fixed FRD angular velocity [rad/s]
```

The production landing node independently uses the same field as `uav_angular_velocity_body_frd_radps`, so no frame conversion ambiguity is introduced by this diagnosis.

## 3. Why endpoint anchoring matters

Let the current image/CA origin be `t_k`. The runtime candidate fixes:

```text
R_NB^R0(t_k) = R_NB^production(t_k)
```

and reconstructs only prior orientations. Consequently any CA improvement cannot come from an offline absolute GT attitude correction at the endpoint.

This distinction is essential because the preceding A1 oracle replaced the complete camera rotation history, including the current frame. A1 proves the attitude/history channel is sufficient, but it does not prove whether the recoverable component is:

- historical relative rotation;
- current absolute attitude;
- or an interaction of both.

R0 isolates the first runtime-observable mechanism.

## 4. Body-rate kinematics

For a body-to-world rotation `R_NB` and body-fixed angular velocity `omega_B`, the continuous kinematics are:

```text
dR_NB/dt = R_NB [omega_B]_x
```

where `[.]_x` is the skew-symmetric matrix.

Forward over a short interval:

```text
R_NB(t + dt) ~= R_NB(t) Exp(omega_B dt)
```

and therefore backward from a known later anchor:

```text
R_NB(t) ~= R_NB(t + dt) Exp(-omega_B dt).
```

Because the rate is expressed in the rotating body frame, the increment multiplies on the right. Left multiplication would correspond to a world-frame angular-rate convention and is not allowed here.

## 5. Frozen numerical integration

The raw PX4 rates are discrete and sample-time mapped. Over every subinterval bounded by image/rate knots, interpolate the rate linearly and evaluate it at the subinterval midpoint:

```text
omega_mid = interp(angular_rate_samples, (t_j+t_{j+1})/2)
R_j = R_{j+1} Exp(-omega_mid * (t_{j+1}-t_j)).
```

The integration proceeds from `t_k` backward to the requested historical image time. This Lie-group midpoint rule:

- preserves orthonormality by construction;
- uses only causal samples released at or before the current origin;
- introduces no Euler-angle singularity;
- requires no gain/bias/filter parameter;
- is second-order for smooth angular-rate trajectories under the frozen interpolation approximation.

Only `W=0.15 s` is used, so there is no horizon selection after observing results.

## 6. Camera attitude reconstruction

For every historical body attitude:

```text
R_NC^R0(t_i) = R_NB^R0(t_i) R_BC.
```

Camera position remains the previously frozen velocity-assisted translation. The Board corner observations remain raw. The camera-relative PnP seed is preserved when the solver camera rotation is replaced, exactly as in the prior oracle decomposition.

Thus P0 and R0 differ in one runtime-observable input channel only:

```text
historical camera rotation trajectory.
```

## 7. Relative-rotation scoring

Since the endpoint attitude is deliberately identical between P0 and R0, source quality must be scored on relative motion rather than absolute attitude:

```text
DeltaR_est(t_i,t_k) = R_NC_est(t_i)^T R_NC_est(t_k)
DeltaR_gt (t_i,t_k) = R_NC_gt(t_i)^T R_NC_gt(t_k)
```

The physical error is the SO(3) geodesic angle:

```text
e_R = ||Log(DeltaR_est^T DeltaR_gt)||.
```

This metric directly measures whether the solver sees a more correct camera rotation trajectory through the trailing window while factoring out current absolute attitude bias.

Two views are required:

1. pooled all-frame relative-rotation error, measuring total image-space history quality;
2. oldest-frame-to-current error, measuring the full-window accumulated rotation error most relevant to temporal derivative leverage.

## 8. Why a material-ratio gate is used

The preceding runtime camera-motion diagnosis reported a small absolute relative-rotation error, yet A1 produced a large endpoint-velocity recovery. Therefore an arbitrary absolute angular threshold would not be physically justified here.

Instead, the source qualification asks whether R0 materially improves the same physical quantity relative to production:

```text
R0 pooled RMSE <= 0.75 * P0 pooled RMSE
R0 pooled P95 <= P0 pooled P95
R0 oldest-frame RMSE <= 0.75 * P0 oldest-frame RMSE.
```

The ratio threshold is fixed before execution and mirrors the earlier material-improvement logic used for translational motion. The downstream CA endpoint gate remains the decisive thesis-relevant accuracy gate.

## 9. CA endpoint test

If R0 passes the source-level gate, the image-space state estimator is otherwise unchanged:

```text
velocity-assisted camera translation
+ R0 camera rotation history
+ raw Planar Board corners
+ existing camera-relative PnP initialization
+ frozen W=0.15 s CA solver.
```

If this passes the existing endpoint gate, a real runtime-observable mechanism has reproduced enough of A1 to justify a separately planned held-out qualification.

If relative attitude improves but the endpoint gate still fails, the conservative inference is not to tune the rate integration. Instead, the remaining mechanism likely includes current absolute attitude or its interaction with image-space initialization, which requires a separate oracle diagnosis.

## 10. Timing and causality

Angular-rate sample time must use the same recorded PX4 `timestamp_sample` mapping/provenance contract already validated for `VehicleOdometry` position/velocity. Bag receipt/write order must never be used as the physical sample timestamp.

For an origin `t_k`, no sample with mapped sample time `> t_k` may enter R0. Interpolation may only use rate support that is causally available at the origin according to the frozen recorded mapping.

## 11. Reset and validity behavior

A candidate fails closed if:

- pose frame is not NED;
- angular velocity is nonfinite;
- required mapped angular-rate support is unavailable at an interval endpoint;
- a reset-counter discontinuity occurs inside the reconstructed history;
- an integrated rotation becomes nonfinite or non-orthonormal outside numerical tolerance.

No zero substitution is allowed for missing angular rate.

## 12. Safety meaning

A successful R0 result would only support an offline/design conclusion that body-rate integration is a viable camera-attitude-history source. It would not authorize:

- GT attitude use;
- online source switching;
- dynamic descent;
- Landing Window changes;
- or contact behavior.

Production promotion remains gated behind a separately committed held-out qualification and all later dynamic-readiness safety stages.
