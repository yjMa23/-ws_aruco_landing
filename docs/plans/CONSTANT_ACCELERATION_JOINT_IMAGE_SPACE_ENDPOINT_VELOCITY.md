# Constant-Acceleration Joint Image-Space Endpoint-Velocity Qualification Plan

## 1. Goal

Test whether the time-semantics bottleneck proven by `CONSTANT_TWIST_MIDPOINT_SEMANTICS_AND_CA_ENDPOINT_HEADROOM_SUPPORTED` can be removed with a runtime-observable raw-image model that estimates **newest-frame deck velocity directly**.

This stage is offline source qualification only. It does not modify the production ArUco detector, DeckMotionEstimator, Relative MPC, Landing Window, state machine, descent/contact logic, PX4 command path, `NAV_LAND`, or Disarm.

## 2. Frozen evidence and split

Design episode and the only episode allowed to select a candidate window:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Held-out episode:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

The held-out episode must not be opened until a design window passes all frozen gates. No new SITL, seed, sensor-noise change, threshold change, or rerun is allowed in this stage.

## 3. Frozen model

For a causal trailing window ending at newest raw-image time `t_k`, optimize a newest-frame state:

```text
x = [delta_p0(3), delta_theta0(3), v0(3), a0(3), omega0(3)]
```

where:

- `p0` is deck origin in local NED at `t_k`;
- `R0` is deck orientation in local NED at `t_k`;
- `v0` is **endpoint/current** deck linear velocity in local NED;
- `a0` is constant translational acceleration in local NED across the trailing window;
- `omega0` is constant angular velocity in local NED across the trailing window.

For each earlier frame with `tau=t_i-t_k<=0`:

```text
p_D(t_i) = p0 + v0 tau + 0.5 a0 tau^2
R_D(t_i) = Exp(omega0 tau) R0
```

Each frame uses its own recorded sample-time PX4 body pose plus the saved camera extrinsic. Board metric geometry and detected raw corners are identical to the previous joint image-space evaluator.

Ground Truth is forbidden in candidate construction.

## 4. Frozen candidate windows

The only design candidate windows are:

```text
W in {0.15, 0.20} s
```

Rationale: the prior constant-twist qualification already tested `0.10/0.15/0.20 s`; endpoint-time diagnosis proved the `0.20 s` model-class benefit, while a translational acceleration state needs more temporal support than the shortest `0.10 s` candidate. No window outside `{0.15,0.20}` may be tried in this stage.

Evidence requirements per origin:

```text
minimum frames = 4
minimum span = 0.10 s
minimum corner observations = 32
```

Startup origins that lack history count against coverage.

## 5. Frozen optimizer semantics

Initialization:

```text
p0,R0 = current-frame production-style Planar Board PnP transformed to local NED
v0     = constant-twist joint solution on the same window when available, otherwise 0
a0     = 0
omega0 = constant-twist joint solution on the same window when available, otherwise 0
pose perturbation = 0
```

Optimization:

```text
scipy.optimize.least_squares
method = trf
loss = linear
max_nfev = 80
xtol = 1e-8
ftol = 1e-8
gtol = 1e-8
```

Hard parameter bounds, relative to initialization/current local coordinates:

```text
position perturbation component: [-1.0, +1.0] m
rotation perturbation component: [-0.8, +0.8] rad
linear velocity component:       [-2.0, +2.0] m/s
linear acceleration component:   [-3.0, +3.0] m/s^2
angular velocity component:      [-2.0, +2.0] rad/s
```

There is no robust loss, smoothing, gain correction, acceleration prior, post-hoc bias fit, clipping of the returned velocity, centered/future frame, or Ground-Truth correction in V1.

## 6. Design qualification

For each frozen W on `combined_s1`, report:

```text
eligible origin count
candidate count
coverage
solver failure count
nonfinite count
final reprojection RMSE/P95
horizontal endpoint-velocity RMSE/P95
fixed-grid best lag
horizontal acceleration magnitude diagnostics
solver nfev diagnostics
```

Fixed lag grid remains:

```text
{0.00,0.05,0.10,0.15,0.20,0.25,0.30} s
```

A design candidate passes only if all hold:

```text
coverage >= 90%
nonfinite count = 0
horizontal endpoint-velocity RMSE <= 0.10 m/s
horizontal endpoint-velocity P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

The tighter `0.05 s` lag gate is intentional: this architecture is specifically justified by correcting endpoint-time semantics.

If more than one candidate passes, choose the one with the lowest design horizontal endpoint-velocity RMSE; exact ties choose shorter W.

If none passes, freeze:

```text
CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_NOT_SUPPORTED
```

and stop before held-out access.

## 7. Held-out promotion

Only after design selection, score exactly the selected W on `rigid_body_motion_s1` with the same model, bounds, initialization rules, and absolute gates.

No held-out retuning is allowed.

If the held-out candidate passes, freeze:

```text
CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_SUPPORTED_FOR_CA_OBSERVATION_QUALIFICATION
```

Otherwise freeze NOT_SUPPORTED and stop this route.

## 8. Safety and anti-leakage boundary

Forbidden:

- GT in raw-corner generation or optimization;
- future/centered images;
- hidden additional windows;
- held-out selection or tuning;
- changing camera/PnP semantics;
- runtime source switching;
- CA filter observation injection in this stage;
- Landing Window/state-machine changes;
- dynamic descent/contact;
- `NAV_LAND` or automatic Disarm.

## 9. Stage completion

This plan, the exact theory/reference, and build/validation document must be committed before implementation. After qualification, synchronize `SYSTEM_OVERVIEW`, `DATA_PROVENANCE`, `OPERATIONS`, root/package README, docs index and `NEXT_DEVELOPMENT_PLAN`, run full workspace regression, and commit the stage before any CA-observation qualification.
