# DeckMotion Velocity-Assisted Acceleration Observer Theory

## 1. Motivation

The production translation CA-KF estimates `[p,v,a]` from position measurements only. Frozen evidence shows that its acceleration state K0 is much cleaner than the quadratic-fit acceleration override, but K0 has a stable lag-dominant error component of at least roughly 0.30 s within the tested diagnostic grid.

The estimator already computes a causal quadratic-fit velocity over the recent position window. Unlike fitted acceleration, this velocity signal has previously been useful as the production velocity estimate and is expected to have substantially lower differentiation noise. The minimal architecture hypothesis is therefore to use `v_fit` as a direct measurement of a separate `[v,a]` observer rather than using `a_fit` as an output override.

## 2. State model

For each horizontal N/E axis:

```text
x_k = [v_k, a_k]^T
x_{k+1} = F(dt) x_k + w_k
```

with

```text
F(dt) = [[1, dt],
         [0,  1]]
```

and continuous white jerk spectral density `sigma_j^2`, giving

```text
Q(dt) = sigma_j^2 *
        [[dt^3/3, dt^2/2],
         [dt^2/2, dt]]
```

The candidate reuses the already frozen production `linear_jerk_std_mps3`; no new process-noise tuning is introduced.

## 3. Velocity measurement

The measurement is

```text
z_k = v_fit,k = H x_k + n_k
H = [1, 0]
```

with measurement variance taken directly from the fitted kinematic covariance already produced by the quadratic position fit:

```text
R_k = Var(v_fit,k)
```

The candidate never treats fitted acceleration as a measurement. Acceleration is inferred through the dynamic coupling between velocity and acceleration.

## 4. Why this may reduce lag

A position-only CA-KF can infer acceleration only after position residuals accumulate through two integrations, producing phase delay. A direct velocity measurement supplies one derivative order closer to acceleration. Repeated velocity innovations therefore update acceleration through the cross-covariance `P_av`, potentially reducing phase lag without exposing noisy second derivatives directly.

## 5. Initialization

At the first fit-valid query:

```text
v0 = v_fit
a0 = K0
```

Using K0 for the initial acceleration avoids creating an artificial startup advantage or disadvantage. The initial velocity variance is the fitted velocity variance and acceleration variance is the existing configured `initial_acceleration_std_mps2^2`.

## 6. Isolation

VA0 exists only in offline replay/scoring. Production `DeckMotionEstimator`, Landing Window and controller outputs remain byte-for-byte governed by the existing path. Ground Truth is used only after the causal VA0 estimate is generated, for offline accuracy/lag/shared-control-set scoring.
