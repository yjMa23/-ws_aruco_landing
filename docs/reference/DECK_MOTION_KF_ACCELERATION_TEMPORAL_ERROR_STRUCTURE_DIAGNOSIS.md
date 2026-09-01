# DeckMotionEstimator KF Acceleration Temporal Error Structure Diagnosis Theory

## 1. Problem

The underlying CA-KF acceleration state K0 is materially more accurate than the 0.30 s quadratic-fit override, but a direct causal jerk extrapolation from recent K0 history fails. Before changing estimator architecture, the remaining error must be decomposed into interpretable temporal components.

## 2. Lag interpretation

If a causal filter is dominated by phase delay, the state published at current time `t` can approximate an earlier physical value:

```text
a_K0(t) ≈ a_true(t-L)
```

The fixed lag grid therefore scores `a_K0(t)` against offline GT at `t-L`. This is a diagnostic alignment only; runtime estimation never receives GT and no future value is used to construct K0.

A stable nonzero lag with a large RMSE reduction indicates that recent-history jerk extrapolation fails partly because it differentiates an already delayed state rather than estimating the underlying disturbance dynamics.

## 3. Amplitude interpretation

If direction is correct but magnitude is attenuated, a scalar diagnostic gain can explain much of the residual:

```text
g* = argmin_g Σ || g a_K0 - a_true ||²
```

The gain is not a production calibration. It only tests whether the low-order failure is primarily response magnitude rather than phase/direction.

## 4. Direction

Vector direction cosine separates amplitude error from sign/phase error:

```text
cosθ = (a_K0 · a_true) / (||a_K0|| ||a_true||)
```

High cosine plus strong gain correction supports an amplitude-response interpretation. Weak or inconsistent cosine means scalar amplitude correction is not sufficient.

## 5. Safety and causality

Ground Truth is used only after replay has produced the K0 timeline. The estimator, replay update ordering, controller, Landing Window and runtime topics are unchanged. Lag/gain results cannot authorize runtime source switching, control authority or descent.