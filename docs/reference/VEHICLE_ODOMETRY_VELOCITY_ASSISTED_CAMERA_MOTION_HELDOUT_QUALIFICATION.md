# VehicleOdometry Velocity-Assisted Camera-Motion Held-Out Qualification Theory

## 1. Purpose

The frozen design diagnosis showed that PX4 `VehicleOdometry.velocity` contains materially better short-window horizontal translation information than differencing `VehicleOdometry.position` over the same `0.20 s` interval. This stage tests whether that information can improve the historical camera trajectory used by raw-image Planar Board motion estimation without changing the production endpoint anchor or attitude path.

The key restriction is structural: use velocity only to reconstruct **historical translation relative to the newest production position**, never to drift an absolute camera trajectory forward over time.

## 2. Frames

Use project-standard frames:

```text
N = local_ned
B = base_link_frd
C = camera_optical
D = deck_landing_up
```

Frozen camera extrinsic:

```text
T_B_C = [R_B_C, p_B_C]
```

Production mapped body pose:

```text
T_N_B,prod(t) = [R_N_B,prod(t), p_N_B,prod(t)]
```

## 3. Endpoint-anchored historical body translation

For a causal estimator origin `t_k`, keep the production position at the newest frame:

```text
p_N_B,assist(t_k) = p_N_B,prod(t_k)
```

For historical frame `t_i <= t_k`, integrate the mapped NED PX4 velocity over the already-recorded causal interval:

```text
Delta_p_v(t_i,t_k)
= integral_{t_i}^{t_k} v_N_B,PX4(tau) d tau
```

and reconstruct:

```text
p_N_B,assist(t_i)
= p_N_B,prod(t_k) - Delta_p_v(t_i,t_k)
```

This construction has three important properties:

1. the current endpoint remains exactly equal to production position;
2. a constant local-origin offset in PX4 position cancels from historical relative motion;
3. velocity integration is limited to at most the frozen short image-history window and does not create long-horizon dead reckoning drift.

## 4. Attitude and camera pose

Do not alter the production attitude path:

```text
R_N_B,assist(t_i) = R_N_B,prod(t_i)
```

Then:

```text
p_N_C,assist(t_i)
= p_N_B,assist(t_i) + R_N_B,prod(t_i) p_B_C

R_N_C,assist(t_i)
= R_N_B,prod(t_i) R_B_C
```

Thus only the body translation component differs from the existing camera trajectory. Rotation, extrinsic convention, and lever-arm propagation remain frozen.

## 5. Velocity integration

Mapped `VELOCITY_FRAME_NED` samples are linearly interpolated in the same controller/ROS sample-time basis used by the raw-image runtime support.

For arbitrary interval `[a,b]`, insert endpoint velocities and all interior mapped samples, then use component-wise trapezoidal integration:

```text
Delta_p_v
= sum_j 0.5 (v_j + v_{j+1}) (t_{j+1}-t_j)
```

The interval is valid only if the velocity trajectory brackets both endpoints and all values are finite.

No smoothing, bias fit, gain correction, timing shift, covariance weighting, or position/velocity blend is applied.

## 6. Motion-layer scoring

For the frozen `H=0.20 s`, production camera displacement is:

```text
Delta_p_C,prod(t)
= p_N_C,prod(t) - p_N_C,prod(t-H)
```

Velocity-assisted displacement at origin `t` is:

```text
Delta_p_C,assist(t)
= p_N_C,assist(t) - p_N_C,assist(t-H)
```

Because `p_N_B,assist(t)=p_N_B,prod(t)`, the historical body translation is reconstructed from the velocity integral while current camera position remains production anchored.

Offline GT reference:

```text
Delta_p_C,GT(t)
= p_N_C,GT(t) - p_N_C,GT(t-H)
```

Horizontal motion-equivalent error:

```text
e_v = ||(Delta_p_candidate - Delta_p_GT)_NE|| / H
```

This metric directly measures false camera translation that would be attributed to deck motion over the image-history window.

## 7. Motion-layer materiality

The assisted trajectory must be both absolutely adequate and materially better than production position-difference motion:

```text
coverage >= 0.99
RMSE <= 0.10 m/s
P95 <= 0.20 m/s
RMSE_assist / RMSE_prod <= 0.75
nonfinite = 0
```

On design, production RMSE must reproduce the already-frozen `0.11596116988765744 m/s` within `5e-4 m/s`.

The same absolute/materiality gates apply to held-out; held-out baseline magnitude itself is not a tuning target.

## 8. Adapting CornerFrame camera poses

Existing raw-corner frames contain:

```text
camera pose T_N_C,prod(t_i)
current-frame PnP-derived deck initialization T_N_D,init(t_i)
```

When replacing the camera pose for an offline candidate, preserve the PnP-relative camera-to-deck initialization:

```text
T_C_D,init(t_i)
= T_N_C,prod(t_i)^-1 T_N_D,init(t_i)
```

Then rebuild:

```text
T_N_D,init,assist(t_i)
= T_N_C,assist(t_i) T_C_D,init(t_i)
```

This changes only the assumed camera trajectory and does not re-run or alter current-frame image-space PnP measurements.

## 9. Constant-acceleration joint image-space model

After the design motion layer passes, reuse the previously frozen endpoint model unchanged:

```text
p_D(tau) = p0 + v0 tau + 0.5 a0 tau^2
R_D(tau) = Exp(omega0 tau) R0
```

with:

```text
x = [delta_p0, delta_theta0, v0, a0, omega0]
```

The reprojection objective uses the velocity-assisted camera pose for each historical raw-corner frame. GT does not enter the residual.

All optimizer settings, bounds, evidence requirements, initialization semantics, lag grid, and source-quality gates are inherited unchanged from the frozen constant-acceleration qualification.

## 10. Window selection and held-out isolation

Design may evaluate only:

```text
W = 0.15 s
W = 0.20 s
```

If both pass, select minimum design endpoint-velocity RMSE; exact tie chooses shorter W.

Held-out is inaccessible until:

1. design camera-motion layer passes;
2. at least one design CA image-space window passes;
3. the selected W is frozen.

Held-out then receives exactly the same motion architecture and selected W. No held-out-driven parameter change is allowed.

## 11. Interpretation

A camera-motion PASS alone establishes that the velocity-assisted historical camera trajectory generalizes. It does not prove that raw-corner deck endpoint velocity is sufficiently accurate.

A CA endpoint PASS on design and held-out establishes only that this runtime-observable camera trajectory removes enough nuisance UAV motion for a later **CA velocity-observation qualification**. It still does not authorize production estimator integration.

## 12. Safety boundary

Ground Truth remains offline scoring-only. This stage changes no production code/config and cannot authorize Landing Window changes, future horizontal twist, sequence control, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
