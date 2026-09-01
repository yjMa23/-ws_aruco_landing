# Constant-Twist Endpoint-Time Semantics Theory

## 1. Why a trailing constant-velocity fit can be time-shifted

Consider a 1-D accelerating trajectory over a causal window ending at `t=0`:

```text
p(tau) = p0 + v0 tau + 0.5 a tau^2,
-W <= tau <= 0
```

A constant-velocity least-squares approximation instead fits:

```text
p_hat(tau) = c + v_const tau
```

For uniformly weighted samples on a symmetric interval around the temporal midpoint `-W/2`, the slope of the best linear approximation equals the instantaneous velocity at approximately that midpoint:

```text
v_const ~= v(-W/2) = v0 - a W/2
```

Thus, even with perfect image measurements and perfect camera motion, a trailing constant-twist estimator can return a physically accurate **window-average/midpoint velocity** while being semantically wrong when labeled as the newest-frame velocity.

## 2. Midpoint reference

For frozen `W=0.20 s`:

```text
v_mid(t) = v_GT(t - 0.10 s)
```

If the O3 constant-twist estimate is substantially closer to `v_mid` than to `v_GT(t)`, the observed `0.10 s` best lag has a direct model interpretation rather than being a sensor transport delay.

## 3. Average-velocity reference

The exact average translational velocity over the trailing window is:

```text
v_avg(t) = [p_GT(t) - p_GT(t-W)] / W
```

For constant acceleration:

```text
v_avg(t) = v_GT(t-W/2)
```

For smooth nonconstant acceleration they remain close but not identical. Comparing both M0 and A0 avoids over-interpreting the exact sinusoidal deck motion as constant acceleration.

## 4. Endpoint constant-acceleration model

A second-order causal position model anchored at the newest sample is:

```text
p(tau) = p0 + v_end tau + 0.5 a tau^2
```

where `tau<=0`. Ordinary least squares over GT positions at the same raw-image timestamps estimates `p0`, `v_end` and `a`. The derivative at `tau=0` is explicitly the endpoint velocity:

```text
v(t=0) = v_end
```

If this model gives low current-time velocity error on the exact same causal timestamp geometry, it establishes structural headroom for an image-space constant-acceleration model without yet claiming that noisy image observations can support the extra degrees of freedom.

## 5. Separation from sensor-layer diagnosis

The previous O1/O2 oracle decomposition could not formally classify sensor dominance because O3 itself failed a strict numerical/model sanity gate. This stage removes that ambiguity by asking only whether the O3 mismatch is explained by velocity time semantics.

No claim about PX4 camera-motion quality is promoted here. Even if midpoint semantics are confirmed, the earlier O1/O2 directional evidence remains diagnostic-only until a runtime-observable endpoint model is separately qualified.

## 6. Causal and safety meaning

All references and polynomial fits are computed offline from GT solely to characterize model class. Future samples beyond the newest raw-image origin are forbidden. A positive result authorizes only a new offline model plan, never production GT use or descent authorization.
