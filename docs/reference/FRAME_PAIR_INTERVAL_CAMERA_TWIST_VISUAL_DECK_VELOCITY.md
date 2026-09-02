# Frame-Pair Interval Camera-Twist Visual Deck-Velocity

## 1. Problem

The adjacent-frame KLT observation is a finite interval measurement over `[t_0,t_1]`. The preceding instantaneous source compensated that interval with one latest-prior camera twist at `t_1`; residual oracle evidence showed that a current-endpoint angular twist is not a valid positive control for the trailing optical-flow quantity.

This architecture therefore uses a camera twist averaged over exactly the same image interval. It does **not** reconstruct a historical absolute camera pose and does **not** finite-difference two camera poses.

## 2. Frames and symbols

```text
N : local NED
B : body FRD
C : camera optical
R_NB : body-to-NED rotation
R_BC : camera-to-body rotation used by the existing project convention
R_NC = R_NB R_BC
t_BC^B : body-origin to camera-origin translation expressed in B
v_B^N : VehicleOdometry body-origin linear velocity in NED
omega_B^B : VehicleOdometry body angular velocity in body FRD
```

For every accepted VehicleOdometry record `i`, the instantaneous physical camera twist is

```text
v_C,i^N = v_B,i^N + R_NB,i ( omega_B,i^B x t_BC^B )
omega_C,i^N = R_NB,i omega_B,i^B
```

The angular velocity is first expressed in NED so all samples can be averaged in one common frame.

## 3. Causal interval support

For one image pair, define

```text
t_0 = previous image sample time
t_1 = current image sample time
dt = t_1 - t_0
```

The existing frozen image-pair gate remains

```text
0.020 s <= dt <= 0.050 s
```

Only VehicleOdometry records satisfying all of the following may support the pair:

- record receipt/effective release is not later than the current image receipt;
- mapped sample time is not later than `t_1`;
- `POSE_FRAME_NED` and `VELOCITY_FRAME_NED`;
- finite quaternion, velocity and angular velocity;
- one reset-counter epoch over the interval;
- maximum neighboring motion support gap `<= 0.024 s`.

No record after `t_1` may be used to close the current boundary.

### 3.1 Start boundary

At `t_0`, if no exact sample exists, use the nearest released samples bracketing `t_0` **provided the upper sample is still <= t_1 and already released by the current image**. Interpolate:

- body velocity linearly;
- body angular rate linearly;
- body attitude by quaternion slerp.

This is causal at candidate release time `t_1`; it does not use information after the current image.

### 3.2 Current boundary

At `t_1`, use latest-prior hold from the latest valid released VehicleOdometry sample with sample time `<=t_1`. Do not interpolate using a future sample.

The held age must be `<=0.024 s`.

## 4. Interval-average camera twist

Construct ordered motion knots

```text
t_0 = tau_0 < tau_1 < ... < tau_m = t_1
```

and compute `v_C^N(tau_j)` and `omega_C^N(tau_j)` from the same record/interpolated state.

The frozen average is piecewise-linear trapezoidal integration:

```text
bar(v_C^N)
= 1/dt * sum_j 0.5 * [v_C^N(tau_j)+v_C^N(tau_{j+1})] * Delta tau_j

bar(omega_C^N)
= 1/dt * sum_j 0.5 * [omega_C^N(tau_j)+omega_C^N(tau_{j+1})] * Delta tau_j
```

No gain, bias, time offset or post-hoc smoothing is permitted.

For the image equation, express the averaged camera angular velocity in the **current camera frame** using the frozen runtime current camera rotation already associated with the current Board geometry:

```text
bar(omega_C^C) = R_NC(t_1)^T bar(omega_C^N)
```

The averaged camera linear velocity remains in NED for final deck-velocity recovery.

## 5. Image-motion equation

Current PnP metric Board geometry and adjacent same-corner KLT remain unchanged.

For current camera-frame Board corner `P_i^C`, Board origin `o^C`, lever `r_i=P_i^C-o^C`, normalized image coordinate `q_i`, and first-order projection Jacobian `J_i`, define

```text
qdot_i = [q_i(t_1)-q_i(t_0)] / dt
```

The unknown interval-average deck motion is

```text
x = [ bar(u_D/C^C), bar(omega_D^C) ] in R^6
```

where `bar(u_D/C^C)` is the deck translational velocity relative to the camera, expressed in the current camera frame.

The frozen linearized equation is

```text
qdot_i + J_i [ bar(omega_C^C) x P_i^C ]
= J_i [ I , -[r_i]_x ] x
```

Stack all corners and solve one unregularized least-squares system. Keep the existing gates:

```text
rank = 6
column-scaled condition <= 1e3
>= 8 tracks
>= 2 markers
```

## 6. Deck-velocity recovery

Recover the interval-average deck velocity in NED as

```text
bar(v_D^N)
= bar(v_C^N) + R_NC(t_1) bar(u_D/C^C)
```

The angular output, if reported diagnostically, is

```text
bar(omega_D^N) = R_NC(t_1) bar(omega_D^C)
```

## 7. Timestamp semantics

Because both the optical flow and camera twist represent the same finite interval, freeze

```text
measurement sample time = (t_0+t_1)/2
release time            = t_1
```

The estimator must regard the measurement as delayed by approximately `dt/2`; release time remains causal and current.

## 8. Failure rules

Fail closed on any of:

- image-pair dt outside frozen range;
- missing image receipt provenance;
- future receipt/sample-time use;
- missing start support;
- current latest-prior age >24 ms;
- support gap >24 ms;
- reset crossing;
- invalid frame/quaternion/nonfinite motion;
- invalid current camera rotation;
- insufficient tracks/markers;
- rank !=6 or scaled condition >1e3;
- nonfinite solve/output/residual.

No fallback to pose differencing or current-time instantaneous twist is allowed inside this candidate.

## 9. Design qualification

Design data only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Runtime candidate generation and provenance must finish before Ground Truth is loaded.

Frozen design gates:

```text
candidate coverage                       >= 99%
future receipt/sample usage              = 0
max current-boundary held age            <= 0.024 s
horizontal velocity RMSE                 <= 0.10 m/s
horizontal velocity P95                  <= 0.20 m/s
abs(best lag)                            <= 0.05 s
pixel-equivalent residual P95            <= 2 px
chronological blocks                     = 5/5
worst-block horizontal RMSE              <= 0.12 m/s
```

All must pass. A design failure forbids opening the reserved rigid held-out episode.

## 10. Safety and scope

This stage authorizes only an offline evaluator and deterministic regression. Ground Truth remains offline scoring only. No production source switch, estimator/Landing Window/state-machine change, new SITL, dynamic descent/contact, `NAV_LAND`, or automatic Disarm is authorized.
