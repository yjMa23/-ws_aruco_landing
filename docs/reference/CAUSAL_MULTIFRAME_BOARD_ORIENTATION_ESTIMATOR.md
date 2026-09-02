# Causal Multi-Frame Raw-Image Board-Orientation Estimator Theory

## 1. Problem definition

The current design evidence shows that the dominant visual-inertial degradation is not the current Board-orientation endpoint, a common historical bias, a slow linear drift, or a reliably detectable scalar bad-frame condition. The remaining failure mechanism is framewise/higher-frequency variation in historical raw Planar-Board orientation estimates.

The estimator defined here is an offline-qualified candidate for a future runtime source. Its job is limited to estimating a smoother causal historical Board-orientation sequence from the same raw corner observations while preserving the current raw Board endpoint.

It does not estimate full deck 6-DoF state and does not directly control the vehicle.

## 2. Frames and notation

Use the existing project frames:

- `N`: local NED.
- `C_i`: camera optical frame at image sample `t_i`.
- `D_i`: deck frame at image sample `t_i`.

Rotations use the convention:

```text
R_AB maps vectors expressed in B into A.
```

Thus:

```text
R_NC,i : camera -> local NED
R_CD,i : deck -> camera
R_ND,i : deck -> local NED
```

and:

```text
R_ND,i = R_NC,i R_CD,i.
```

The endpoint is `t_k`; historical samples satisfy `t_i <= t_k`.

## 3. Inputs

For every causal raw corner frame:

```text
t_i
K_i, distortion_i
X_D,ij        known Board object point j
u_ij          measured raw corner pixel
R_NC,i        production/P0 camera rotation
p_CD,i^raw    raw same-frame PnP camera-relative translation
R_CD,i^raw    raw same-frame PnP Board orientation
```

Only the endpoint raw Board orientation is used as a hard orientation anchor:

```text
R_ND,k = R_NC,k R_CD,k^raw.
```

Historical raw `R_CD,i^raw` values are not used as direct orientation measurements inside the objective.

## 4. State

The only optimized state is one constant deck angular velocity in local NED:

```text
omega_N in R^3 [rad/s].
```

No endpoint orientation correction is estimated.

No deck position, linear velocity, acceleration, camera correction, per-frame orientation correction, scale factor, noise gain or robust weight is estimated.

This 3-state structure is intentionally minimal.

## 5. Temporal model

For each frame:

```text
tau_i = t_i - t_k <= 0.
```

The deck orientation trajectory is:

```text
R_ND,i(omega_N)
= Exp(omega_N tau_i) R_ND,k.
```

This uses the same left-multiplicative local-NED angular-velocity convention already used by the existing joint image-space solver.

At the endpoint:

```text
R_ND,k(omega_N) = R_ND,k
```

for every `omega_N`, so the current raw endpoint orientation is preserved exactly.

## 6. Camera-relative orientation prediction

For each historical frame:

```text
R_CD,i(omega_N)
= R_NC,i^T R_ND,i(omega_N).
```

The same-frame raw PnP translation is held fixed:

```text
p_CD,i = p_CD,i^raw.
```

This isolates the orientation fit from an additional translational state search.

## 7. Image-space residual

For Board object point `X_D,ij`:

```text
X_C,ij(omega_N)
= R_CD,i(omega_N) X_D,ij + p_CD,i^raw.
```

A candidate is invalid if any required point is nonfinite or behind the camera.

Project with the frozen camera model:

```text
u_hat_ij(omega_N)
= Pi(K_i, distortion_i, X_C,ij(omega_N)).
```

Pixel residual:

```text
r_ij(omega_N)
= u_hat_ij(omega_N) - u_ij.
```

Stack all residual components in the causal window:

```text
r(omega_N) = [r_11^T ... r_ij^T ...]^T.
```

## 8. Objective

The estimator solves ordinary nonlinear least squares:

```text
omega_N*
= argmin ||r(omega_N)||_2^2.
```

Frozen optimization semantics:

```text
initial omega_N = 0
loss            = linear
method          = trust-region reflective
no residual weights
no frame weights
no robust loss
no GT prior
```

Numerical tolerances and maximum function evaluations reuse the existing joint image-space solver constants rather than introducing an independently tuned optimizer configuration.

## 9. Causality

For an endpoint `t_k`, only frames satisfying:

```text
t_k - 0.15 s <= t_i <= t_k
```

are permitted.

No future image, future camera state, future G2 sample, future deck state or later Ground Truth can enter candidate construction.

Ground Truth is loaded only after all runtime candidates for the episode are built.

## 10. Output

For each accepted endpoint, output:

```text
omega_N*
R_CD,i* for every frame in the causal window
pixel residual summary
solver iteration count
```

The endpoint orientation must satisfy:

```text
R_CD,k* = R_CD,k^raw
```

within the existing rotation-invariant numerical tolerance.

Historical raw PnP translations and all raw corners remain unchanged.

## 11. Relationship to P0 and G2

The orientation bundle itself uses the production/P0 camera rotation history because the goal is to denoise historical Board orientation independently of G2.

G2 is deliberately excluded from the bundle objective. This avoids the identity:

```text
R_CD,i = G_i R_CD,k D_i,k^T
```

which would make a later camera-relative reconstruction collapse algebraically back to G2 and provide no independent information.

After the orientation bundle is complete, the candidate `R_CD,i*` sequence is passed into the unchanged VI0 reconstruction together with the frozen G2 relative camera factors. That downstream step asks whether the denoised visual sequence adds useful information beyond G2.

## 12. Why current endpoint is fixed

The frozen current-vs-history oracle decomposition found:

```text
C0/B0 pooled RMSE  = 0.94279
C0/B0 oldest RMSE  = 0.95165
H0/B0 pooled RMSE  = 0.59948
H0/B0 oldest RMSE  = 0.73310
```

Only historical orientation correction was material. Therefore adding a current endpoint orientation state would add freedom not supported by the causal diagnosis.

## 13. Why constant angular velocity is fixed

The previous exact-input model oracle found that over `W=0.15 s`, the single constant deck-rate model had very large headroom when its orientation factors were physically correct:

```text
model-oracle pooled RMSE  ~ 6.84e-05 rad
model-oracle oldest RMSE  ~ 8.02e-05 rad
```

Therefore model complexity is not currently the dominant limitation. A higher-order angular model would add unsupported degrees of freedom.

## 14. Why translation is fixed

The target of this stage is historical Board orientation. Per-frame raw PnP translations are retained as nuisance inputs rather than optimized states because:

1. current evidence isolates orientation as the dominant VI0 channel;
2. adding independent translation states would greatly increase dimension;
3. translation optimization could absorb orientation reprojection error and weaken interpretability;
4. downstream camera-history qualification only needs evidence that the orientation sequence improves materially.

If this minimal candidate fails, translation coupling may be reconsidered only under a new plan.

## 15. Observability and failure conditions

The estimator can be poorly conditioned when:

- the Board is nearly fronto-parallel;
- image corner spread is small;
- the causal window has too few frames or too little time span;
- camera rotation history is inaccurate;
- same-frame PnP translation error couples strongly into orientation reprojection;
- the true deck angular motion violates the constant-rate approximation.

These are diagnosis boundaries, not reasons to tune the frozen model after seeing results.

Candidate generation fails closed on:

- insufficient frame/span/corner evidence;
- nonfinite input;
- improper rotation;
- invalid projection depth;
- optimizer failure;
- nonfinite state/residual;
- endpoint-anchor mismatch.

## 16. Source-quality metric

For a candidate historical frame, physical Board orientation is computed offline from GT camera and deck poses:

```text
R_CD,i^GT = R_NC,i^GT^T R_ND,i^GT.
```

Geodesic error:

```text
e_i = ||Log(R_CD,i*^T R_CD,i^GT)||.
```

Report RMSE/P50/P95/max over the exact frozen historical occurrence cohort.

The raw baseline uses `R_CD,i^raw` on the same occurrences.

## 17. Downstream VI0 metric

The candidate visual sequence is inserted into the unchanged frozen VI0 fitted branch. The resulting historical camera-relative rotation is scored against physical camera motion using the already-established geodesic metric.

This downstream metric is required because a Board-orientation improvement that does not recover the actual camera-history source is not useful for the current readiness bottleneck.

## 18. Safety and production boundary

This estimator is offline-only in the current stage.

It may not:

- subscribe in a production ROS node;
- alter detector/PnP output;
- replace P0 or G2 in production;
- change Landing Window decisions;
- alter setpoints;
- enable dynamic descent or contact;
- use GT at runtime.

A successful source qualification only authorizes a later downstream CA/readiness qualification plan.
