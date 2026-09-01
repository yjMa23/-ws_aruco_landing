# Joint Image-Space Planar Board Pose/Twist Theory

## 1. Purpose

The previous raw-image source reconstructed an independent deck pose per frame and differentiated the resulting position sequence. It achieved zero apparent lag but insufficient horizontal velocity precision. The next admissible structure removes the explicit numerical differentiation layer and estimates short-window motion directly from image-space corner consistency.

The estimator is offline-only in this stage.

## 2. Frames

Use project-standard frames:

```text
N = local_ned
B = base_link_frd
C = camera_optical
D = deck_landing_up
```

Saved runtime/config evidence gives:

```text
T_N_B(t)
T_B_C
```

therefore:

```text
T_N_C(t) = T_N_B(t) T_B_C
```

The Planar Board metric geometry gives each observed marker corner `P_D` in deck coordinates.

## 3. Current-pose initialization

At current origin time `t_k`, use only the current raw frame to compute the same legal Marine planar-board pose used in the previous raw-image qualification:

```text
T_C_D,init
```

Then:

```text
T_N_D,init = T_N_C(t_k) T_C_D,init
```

This is initialization only. The joint objective is defined directly on all raw corner reprojection residuals in the trailing window.

## 4. Constant spatial twist model

Let current deck state at `t_k` be:

```text
p_k in R^3
R_k in SO(3)
v_N in R^3
omega_N in R^3
```

For historical sample `t_i`:

```text
tau_i = t_i - t_k <= 0
p_i = p_k + v_N tau_i
R_i = Exp(omega_N tau_i) R_k
```

`v_N` and `omega_N` are spatial/world-frame constant velocities over the short window.

The local optimization parameterization is:

```text
p_k = p_init + delta_p
R_k = Exp(delta_theta) R_init
x = [delta_p, delta_theta, v_N, omega_N]
```

The zero vector is the deterministic initial guess.

## 5. Camera prediction

For an observed metric corner `P_D` at sample `t_i`:

```text
P_N = R_i P_D + p_i
```

Known camera pose is:

```text
T_N_C(t_i) = [R_N_C, p_N_C]
```

so:

```text
P_C = R_N_C^T (P_N - p_N_C)
```

The candidate is invalid when any predicted corner has nonfinite coordinates or nonpositive camera depth.

Using the recorded camera model `(K,D)`, OpenCV projection gives predicted pixel:

```text
u_hat = project(P_C; K,D)
```

Observed corner is `u_obs`. Residual is:

```text
r = u_hat - u_obs
```

The optimization objective is ordinary unweighted sum of squared pixel residuals over all included frames and corners:

```text
min_x sum ||r||_2^2
```

No Ground Truth enters this residual.

## 6. Causality

At origin `t_k`, the solve may only contain image observations satisfying:

```text
t_k - W <= t_i <= t_k
```

No future raw image, future corner, centered derivative, future odometry measurement, future GT, or future production estimate may enter the source.

Offline bracketing interpolation of the recorded higher-rate VehicleOdometry gives the sample-time camera pose for each already-recorded image timestamp. The same production-recorded timing provenance is used to map PX4 sample timestamps into the controller's ROS/simulation-time basis.

## 7. Window family

Frozen candidate windows:

```text
0.10 s
0.15 s
0.20 s
```

The set is deliberately small. The design episode is allowed to select among these candidates; held-out data is not.

Each candidate requires:

```text
>= 3 observation frames
>= 0.06 s observation span
>= 24 observed corners total
```

At least two unique Board markers remain required per included raw frame.

## 8. Nonlinear solver contract

The qualification uses SciPy `least_squares` with fixed settings:

```text
method   = trf
loss     = linear
max_nfev = 50
xtol     = 1e-8
ftol     = 1e-8
gtol     = 1e-8
```

There is no manually weighted motion prior, robust loss, covariance tuning, parameter clipping, GT-derived scale, or second-stage smoothing.

A solve is candidate-valid only when:

- the solver reports success;
- all estimated state values are finite;
- final residuals are finite;
- current pose remains physically valid relative to the current camera;
- the reported velocity is finite.

## 9. Reprojection diagnostic

After optimization, compute all final scalar pixel residual magnitudes:

```text
sqrt(dx^2 + dy^2)
```

Report pooled RMSE/P95. The promotion gate requires P95 <= 2.0 px. This is a fit-quality sanity gate; it cannot compensate for failing velocity error.

## 10. Velocity scoring

Ground Truth is read only after candidate generation completes.

At candidate time `t`:

```text
e_v(t) = ||v_candidate_NE(t) - v_GT_NE(t)||_2
```

Report RMSE/P95.

Use frozen lag grid:

```text
{0.00,0.05,0.10,0.15,0.20,0.25,0.30} s
```

Candidate at `t` is compared with GT at `t-lag`; best lag minimizes horizontal velocity vector RMSE.

## 11. Coverage

Eligible origin denominator is the number of current raw Board observations with valid camera_info, valid sample-time camera pose, and valid current-frame initialization PnP.

Candidate numerator is the number of eligible origins that also satisfy trailing-window data requirements and return a valid joint solve.

Startup/window insufficiency and solver failures therefore reduce coverage instead of disappearing from the denominator.

## 12. Promotion meaning

A PASS means only that direct image-space joint pose/twist estimation is sufficiently accurate and timely to justify a later **separate CA velocity-observation qualification**.

It does not authorize production source replacement, future horizontal twist use, Landing Window changes, dynamic descent, contact, `NAV_LAND`, or automatic Disarm.
