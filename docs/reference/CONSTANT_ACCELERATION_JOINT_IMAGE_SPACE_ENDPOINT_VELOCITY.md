# Constant-Acceleration Joint Image-Space Endpoint-Velocity Theory

## 1. Purpose

The frozen constant-twist endpoint-time diagnosis showed that a causal trailing constant-twist fit can be geometrically accurate while returning a window-average/midpoint velocity instead of the newest-frame velocity. On the frozen `W=0.20 s` ideal-corner + GT-camera cohort, the constant-twist output matched trailing-window average velocity far better than current velocity, while a causal quadratic position fit had explicit endpoint-velocity headroom.

This stage tests the smallest runtime-observable image-space model that can represent that missing translational curvature directly. It estimates newest-frame deck pose, newest-frame linear velocity, constant translational acceleration, and constant angular velocity jointly from raw Planar Board corners plus recorded runtime camera motion.

The candidate is offline-only. A positive result can authorize only a later CA-observation qualification; it cannot modify production estimation, Landing Window logic, descent, contact, `NAV_LAND`, or Disarm.

## 2. Frames and legal inputs

Use project-standard frames:

```text
N = local_ned
B = base_link_frd
C = camera_optical
D = deck_landing_up
```

For every already-recorded image timestamp `t_i`, saved runtime/config evidence provides:

```text
T_N_B(t_i)
T_B_C
camera intrinsics K,D
Planar Board metric corner geometry P_D
raw detected image corners u_obs
```

Therefore:

```text
T_N_C(t_i) = T_N_B(t_i) T_B_C
```

Only those recorded runtime quantities may enter candidate generation. Ground Truth is forbidden until scoring after the complete candidate sequence has been generated.

## 3. Causal trailing-window state

For an origin at newest raw-image time `t_k`, define:

```text
tau_i = t_i - t_k <= 0
```

The newest-frame state is parameterized by:

```text
x = [delta_p0(3), delta_theta0(3), v0(3), a0(3), omega0(3)]
```

with:

```text
p0 = p_init + delta_p0
R0 = Exp(delta_theta0) R_init
```

where:

- `p0` is deck origin position in local NED at `t_k`;
- `R0` is deck orientation in local NED at `t_k`;
- `v0` is deck linear velocity in local NED at the endpoint `t_k`;
- `a0` is constant translational acceleration in local NED over the trailing window;
- `omega0` is constant spatial/world-frame angular velocity in local NED over the trailing window.

The motion model is:

```text
p_D(t_i) = p0 + v0 tau_i + 0.5 a0 tau_i^2
R_D(t_i) = Exp(omega0 tau_i) R0
```

The key semantic difference from the previous constant-twist source is explicit:

```text
d/dtau p_D(tau) | tau=0 = v0
```

so the returned `v0` is, by model definition, a newest-frame endpoint velocity rather than a trailing-window average velocity.

## 4. Initialization

At `t_k`, use current-frame production-style Marine Planar Board PnP to obtain:

```text
T_C_D,init
T_N_D,init = T_N_C(t_k) T_C_D,init
```

which defines `p_init,R_init`.

For the same causal window, run the already-qualified constant-twist joint image-space solver only as an initialization helper:

```text
v0_init     = constant-twist joint linear velocity, else 0
omega0_init = constant-twist joint angular velocity, else 0
a0_init     = 0
delta_p0    = 0
delta_theta0= 0
```

The previous solver result is not a measurement gate and does not change the frozen candidate family. If its initialization is unavailable, zero velocity/angular-rate initialization is used exactly as pre-registered.

## 5. Image-space prediction

For a deck-frame metric corner `P_D` at historical sample `t_i`:

```text
P_N = R_D(t_i) P_D + p_D(t_i)
```

Given known sample-time camera pose:

```text
T_N_C(t_i) = [R_N_C(t_i), p_N_C(t_i)]
```

transform to camera coordinates:

```text
P_C = R_N_C(t_i)^T [P_N - p_N_C(t_i)]
```

The state is invalid for the solve when any predicted point is nonfinite or has nonpositive camera depth.

Project with the recorded camera model:

```text
u_hat = project(P_C; K,D)
```

and define ordinary pixel residual:

```text
r = u_hat - u_obs
```

The objective is the unweighted sum of squared corner reprojection residuals across all frames in the causal window:

```text
min_x sum_i sum_j ||r_ij(x)||_2^2
```

No Ground Truth, future image, future camera state, robust loss, acceleration prior, bias correction, smoothing, or post-fit gain enters this objective.

## 6. Frozen candidate windows and evidence

The only candidate windows are:

```text
W in {0.15, 0.20} s
```

At origin `t_k`, only frames satisfying:

```text
t_k - W <= t_i <= t_k
```

may be included.

A candidate solve requires:

```text
minimum frames               = 4
minimum temporal span        = 0.10 s
minimum corner observations  = 32
```

Startup origins without enough history remain in the eligible-origin denominator and therefore reduce coverage.

No other window may be evaluated in this stage.

## 7. Frozen nonlinear optimizer

Use SciPy `least_squares`:

```text
method   = trf
loss     = linear
max_nfev = 80
xtol     = 1e-8
ftol     = 1e-8
gtol     = 1e-8
```

Bounds are component-wise and fixed before design evaluation:

```text
delta_p0          in [-1.0,+1.0] m
delta_theta0      in [-0.8,+0.8] rad
v0                 in [-2.0,+2.0] m/s
a0                 in [-3.0,+3.0] m/s^2
omega0             in [-2.0,+2.0] rad/s
```

A solve is candidate-valid only if:

- solver reports success;
- all state entries are finite;
- all final residuals are finite;
- current deck pose is physically visible from the current camera;
- all returned velocity and acceleration entries are finite.

Solver failure or nonfinite output fails closed and reduces coverage.

## 8. Reprojection and acceleration diagnostics

After optimization, each observed corner contributes scalar pixel error:

```text
sqrt(dx^2 + dy^2)
```

Report pooled reprojection RMSE/P95.

Also report acceleration magnitude diagnostics from the generated candidates:

```text
||a_NE||
||a_NED||
```

using at least count/mean/P95/max. These diagnostics do not create additional tuning knobs or promotion gates in V1; they are recorded to expose bound saturation or physically implausible curvature.

Report solver `nfev` diagnostics for the same reason.

## 9. Endpoint-velocity scoring

Ground Truth is loaded only after candidate generation for a design window is complete.

At candidate time `t`:

```text
e_v(t) = ||v_candidate_NE(t) - v_GT_NE(t)||_2
```

Report horizontal endpoint-velocity RMSE/P95.

Use the frozen lag grid:

```text
{0.00,0.05,0.10,0.15,0.20,0.25,0.30} s
```

For each lag, compare candidate at `t` with GT velocity at `t-lag`; `best lag` is the lag with minimum horizontal vector RMSE. Since this model exists specifically to correct endpoint-time semantics, promotion requires `best lag <= 0.05 s`.

## 10. Coverage definition

Eligible-origin denominator is the number of current raw Board observations that have:

- valid camera_info;
- valid mapped sample-time VehicleOdometry/camera pose;
- valid current-frame production-style Planar Board PnP initialization.

Candidate numerator is the subset that additionally has sufficient trailing-window evidence and a valid bounded joint solve.

This definition keeps startup insufficiency and optimization failure visible rather than silently removing them.

## 11. Design selection and held-out isolation

Design episode:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

For each frozen `W`, PASS requires:

```text
coverage >= 90%
nonfinite count = 0
horizontal endpoint-velocity RMSE <= 0.10 m/s
horizontal endpoint-velocity P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

If both windows pass, choose the one with lowest design horizontal endpoint-velocity RMSE; exact ties choose shorter `W`.

Only if a design candidate passes may the selected window be applied once to:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

with identical settings and absolute gates. Held-out data cannot select windows, bounds, loss, regularization, initialization, or any other degree of freedom.

## 12. Interpretation of outcomes

Design failure freezes:

```text
CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_NOT_SUPPORTED
```

without held-out access.

Design + held-out PASS freezes:

```text
CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_SUPPORTED_FOR_CA_OBSERVATION_QUALIFICATION
```

That positive label means only that a runtime-observable raw-image endpoint-velocity source is accurate/timely enough to justify a separate CA-observation qualification. It does not authorize production source replacement or downstream safety-critical behavior.

## 13. Safety boundary

This qualification must not change:

- production ArUco detector behavior;
- DeckMotionEstimator inputs or filter math;
- Relative MPC/controller behavior;
- predictive Landing Window decisions;
- state-machine transitions;
- relative/final descent or touchdown/contact;
- PX4 command path;
- `NAV_LAND` or automatic Disarm.

Ground Truth remains scoring-only. Dynamic descent/contact remains forbidden regardless of the offline outcome.
