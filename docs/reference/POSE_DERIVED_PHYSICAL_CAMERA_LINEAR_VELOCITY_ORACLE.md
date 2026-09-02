# Pose-Derived Physical Camera Linear-Velocity Oracle

## Purpose

This document defines an offline-only physical current camera linear-velocity oracle derived from recorded UAV Ground Truth pose. It exists solely to validate runtime-observable camera/body linear-velocity sources after the recorded Ground Truth Odometry twist fields were found to be identically zero.

It is not a runtime estimator and is forbidden from entering production control, DeckMotion, Landing Window, state-machine logic, or held-out promotion.

## Frames and symbols

```text
N : local North-East-Down frame
B : UAV body FRD frame
C : camera optical frame
T_BC : frozen body-to-camera extrinsic
p_NB(t) : physical UAV body origin position in NED
R_NB(t) : physical body attitude in NED
r_BC^B : camera origin translation from B expressed in B
p_NC(t) : physical camera origin position in NED
```

Recorded simulator UAV pose is converted from world ENU / body FLU into the project's NED / body FRD convention using the existing validated conversion.

The camera position is composed as:

```text
p_NC(t) = p_NB(t) + R_NB(t) r_BC^B
```

This position-level construction already includes camera lever-arm displacement caused by body rotation. The oracle therefore differentiates `p_NC(t)` directly and does not need a separate angular-rate correction term.

## Why recorded Odometry twist is not used

The frozen `combined_s1` audit found:

```text
GT pose records              = 2362
zero linear twist records    = 2362
zero angular twist records   = 2362
```

Hence those twist fields are not physical velocity truth. The pose sequence remains usable physical evidence.

## Current-time derivative estimator

For each visual query time `t_q`, choose exactly five GT camera-position samples with:

```text
>=2 strictly before t_q
>=2 strictly after t_q
full support span <= 0.100 s
max sample distance to query <= 0.060 s
```

The five samples are the nearest admissible samples in absolute time distance, with deterministic tie-breaking by timestamp. They are finally sorted by time before fitting.

Center time at the query:

```text
tau_i = t_i - t_q
```

For each NED axis independently solve the unregularized least-squares quadratic:

```text
p_i = a0 + a1 tau_i + a2 tau_i^2
```

The oracle current-time camera velocity is:

```text
v_NC(t_q) = [a1_N, a1_E, a1_D]^T
```

No weights, regularization, smoothing, gain, bias or learned parameter are used.

## Fit residual

For every selected five-sample fit compute Euclidean camera-position residuals:

```text
e_i = ||p_i - p_hat_i||_2
```

All residuals across all qualified queries are pooled for P95/max sanity gates.

## Independent local chord sanity reference

For each query independently find the nearest GT camera-position sample on or before the query and the nearest sample on or after the query, requiring distinct timestamps and:

```text
0 < t_hi - t_lo <= 0.025 s
```

Then:

```text
v_chord = (p_NC(t_hi) - p_NC(t_lo)) / (t_hi - t_lo)
```

Only horizontal N/E error between the quadratic current derivative and the local chord is used for sanity scoring:

```text
e_v = ||(v_quad - v_chord)_NE||_2
```

The chord is not the promoted oracle. It is an independent first-order local check with a stricter support contract.

## Time semantics

The oracle measurement time is exactly the visual query/current-image time `t_q`. It is offline physical truth and may use future GT pose samples for symmetric derivative estimation. This future use is allowed only inside offline Ground Truth scoring and must never be confused with runtime causality.

Runtime sources scored in a later stage must remain causal and may not use this future information.

## Frozen qualification gates

```text
visual-origin oracle coverage             >= 99%
finite produced velocity                  = 100%
support span P95                          <= 0.090 s
support span max                          <= 0.100 s
position-fit residual P95                 <= 0.005 m
position-fit residual max                 <= 0.015 m
quad-vs-chord horizontal RMSE             <= 0.10 m/s
quad-vs-chord horizontal P95              <= 0.20 m/s
quad-vs-chord common coverage             >= 95%
chronological blocks                      = 5/5
worst block quad-vs-chord RMSE            <= 0.12 m/s
```

## Failure conditions

The oracle fails closed for:

- fewer than five admissible GT camera poses;
- fewer than two samples on either side of the query;
- non-monotonic/duplicate selected timestamps;
- support span or query distance beyond the frozen limits;
- nonfinite positions, fit coefficients or velocity;
- rank-deficient quadratic design matrix;
- mandatory qualification gate failure.

## Safety boundary

Ground Truth remains offline-only. Passing this oracle qualification authorizes only a separately planned design-Bag runtime source comparison. It does not authorize rigid held-out access, a production source switch, new descent/contact, `NAV_LAND`, or automatic Disarm.
