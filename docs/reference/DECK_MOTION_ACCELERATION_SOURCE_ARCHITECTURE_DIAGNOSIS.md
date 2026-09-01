# DeckMotionEstimator Acceleration Source Architecture Diagnosis Theory

## 1. Existing architecture

Translation state is a 9-state constant-acceleration Kalman model:

```text
[p_N,p_E,p_D,v_N,v_E,v_D,a_N,a_E,a_D]
```

However `DeckMotionEstimator::make_estimate()` currently overrides velocity and acceleration whenever the causal 0.30 s quadratic position fit is valid:

```text
selected velocity     = fitted_deck_velocity
selected acceleration = fitted_deck_acceleration
```

The predictor then propagates the selected acceleration as constant across the trajectory.

## 2. Diagnostic separation

This stage separates two internal sources without changing estimator behavior:

```text
K0 = translation_state_[6:9]          # underlying CA-KF acceleration
F0 = fitted_deck_acceleration_ned_mps2 # quadratic-fit acceleration
```

Production selected acceleration remains exactly unchanged.

## 3. Why current-state scoring is sufficient for this diagnosis

This stage does not claim K0 solves the 0.20 s forecast problem. It only asks whether the large current acceleration error is introduced mainly by the fit override or already present in the KF state.

Therefore the primary metric is current horizontal acceleration vector error against offline GT. Current-acceleration ZOH shared-control overlap is reported only as command-feasibility context.

## 4. No Ground Truth leakage

The C++ estimator/replay exposes only internal state already computed from production inputs. Ground Truth is read only by the offline Python scorer and never enters replay state updates, source selection, controller, Landing Window, or runtime topics.

## 5. Interpretation

- If K0 is consistently much better than F0, the fit override is the dominant acceleration-error layer and a later stage may test K0-based causal evolution.
- If K0 is not materially better, the acceleration estimator architecture itself requires redesign; switching the production output source is not justified.
