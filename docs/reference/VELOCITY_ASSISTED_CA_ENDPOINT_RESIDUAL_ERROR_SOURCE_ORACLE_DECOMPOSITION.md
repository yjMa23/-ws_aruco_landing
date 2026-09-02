# Velocity-Assisted CA Endpoint Residual Error-Source Oracle Decomposition Theory

## 1. Problem statement

The velocity-assisted camera-history construction materially improves short-window UAV/camera translation, yet the unchanged constant-acceleration image-space estimator still misses its endpoint-velocity accuracy gate. The remaining error can arise from several interacting quantities that enter the reprojection model differently:

```text
camera translation history
camera attitude history
image/corner measurements
current deck-pose initialization
CA model/optimizer
```

The predecessor stage already reduced the first item with a runtime-observable source. This diagnosis freezes that improvement and asks which remaining channel is sufficient to recover endpoint velocity when replaced by an offline physical oracle.

## 2. Coordinate/time contract

All solver quantities remain in the existing project convention:

```text
world/local motion: local NED
body: FRD
camera: optical
image timestamps: raw image header sample time
```

The frozen causal window is:

```text
W = 0.15 s
```

For every origin `t_k`, only raw frames with `t_i <= t_k` and `t_k-t_i <= W` enter the solver. Runtime velocity integration remains causal over `[t_i,t_k]`.

## 3. Frozen B0 model

Let `p_B,k` be the production mapped body position at current image time `t_k`. For a historical image `t_i`, the velocity-assisted body position is:

```text
p_B^assist(t_i;t_k)
= p_B,k - integral_{t_i}^{t_k} v_B^PX4(tau) d tau
```

where the integral is the already-qualified piecewise-linear mapped NED VehicleOdometry velocity integral.

With production body attitude `R_NB(t_i)` and frozen body-to-camera extrinsic `(R_BC,p_BC)`, historical camera pose is:

```text
R_NC^B0(t_i) = R_NB(t_i) R_BC
p_C^B0(t_i;t_k) = p_B^assist(t_i;t_k) + R_NB(t_i) p_BC
```

Raw detected corner pixels and existing PnP-derived pose initialization are unchanged.

## 4. Reprojection model

For deck origin position `p_D(t)` and deck rotation `R_ND(t)`, each deck-frame corner `X_D` projects through:

```text
X_C(t)
= R_NC(t)^T [ p_D(t) + R_ND(t) X_D - p_C(t) ]
```

The CA solver parameterizes endpoint deck state around `t_k` as:

```text
p_D(t) = p_D,k + v_D,k tau + 0.5 a_D,k tau^2
R_ND(t) = Exp(omega_k tau) R_ND,k

tau = t - t_k <= 0
```

with the same 15-D state, bounds, linear pixel residual, and trust-region solver already frozen in the predecessor implementation.

## 5. Why camera attitude is a separate channel

A camera rotation error is not equivalent to a camera translation error. For a board several metres below the vehicle, a small angular error rotates every corner ray and can produce an apparent lateral motion proportional to scene depth. Therefore the fact that B0 short-window translational displacement passes does not prove the full historical camera pose is sufficiently accurate for a multi-frame image-space derivative.

A1 replaces only `R_NC(t_i)` with physical GT while keeping `p_C^B0`, raw pixels, and the original camera-relative pose initialization. Any recovery is therefore attributable to camera attitude/history rather than horizontal translation.

## 6. Why corner observation is a separate channel

Subpixel corner noise can have modest per-frame reprojection error while still corrupting a second-order temporal derivative. The CA solver is especially sensitive because acceleration and endpoint velocity can trade against one another over a short trailing window.

I1 generates ideal corner pixels from the physical GT deck-camera geometry:

```text
u_ideal(t_i) = Project(K,D,T_C_D^GT(t_i),X_D)
```

but keeps the B0 solver camera pose and B0 initialization. Thus only the measurement values are idealized.

## 7. Why pose initialization is a separate channel

The nonlinear solve is expressed as a local perturbation around the current frame's PnP-derived deck pose. Constant-twist initialization also uses the same current pose reference. A local planar-PnP error may therefore alter the optimizer basin even when the reprojection residual eventually becomes subpixel.

P1 keeps B0 camera poses and raw pixels but replaces:

```text
p_init(t_i), R_init(t_i)
```

with physical GT deck pose. If P1 alone passes, the dominant issue is initialization/basin selection rather than measurement value or camera history.

## 8. S0 solver/model sanity

S0 supplies all three diagnosed channels from physical GT:

```text
camera pose = GT
corner pixels = ideal GT projection
pose initialization = GT deck pose
```

while leaving the CA model and numerical optimizer unchanged.

If S0 cannot pass the same frozen endpoint-velocity gate, then blaming any runtime input channel is unjustified. The conservative conclusion becomes model/solver limited.

## 9. Common-cohort requirement

Oracle branches must be compared on identical origins. A branch-specific missing GT sample or invalid ideal projection cannot simply disappear from that branch's denominator because that would change the motion regime distribution.

Therefore the oracle cohort is the intersection of origins for which every A1/I1/P1/S0 frame transformation is valid. B0 is rescored on that same cohort, while its full-cohort predecessor reproduction remains a separate provenance check.

## 10. Interpretation logic

The diagnosis asks a sufficiency question rather than fitting an error budget:

```text
Does replacing exactly one channel make the frozen source-quality gate pass?
```

If one single-channel oracle passes and S0 passes, that channel is sufficient and is classified dominant for the current architecture.

If several single-channel replacements pass, multiple independent recoveries exist and no unique dominant channel is claimed.

If no single-channel branch passes but S0 passes, the error is mixed/interacting. Pairwise combinations are deliberately deferred to a separately planned stage instead of being selected post hoc.

## 11. Safety meaning

All GT replacements are diagnostic upper bounds only. A positive oracle result does not authorize GT or an inferred correction in production. It only identifies which runtime-observable subsystem should be investigated next.

No result from this stage can authorize Landing Window threshold changes, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
