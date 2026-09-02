# Instantaneous Camera-Twist Compensated Visual Deck Velocity

## 1. Problem

The adjacent-frame tracked Board source has adequate KLT and linear-solve conditioning, but its deck-velocity error is dominated by camera-motion compensation. Full physical camera motion recovers the source, while runtime reconstruction of a historical camera SE(3) pose from VehicleOdometry velocity/angular-rate integration makes the result worse.

This architecture therefore never reconstructs a previous camera pose. It treats camera **instantaneous twist** as a known runtime input to the image-motion equation and solves the deck motion directly from the same adjacent-frame tracked correspondences.

## 2. Runtime inputs

At current image sample/release time `t1`:

- previous/current raw image and frozen KLT same-Board-corner correspondence;
- current Planar Board PnP only for metric Board plane/origin;
- one latest-prior VehicleOdometry motion sample that was released before the current image;
- frozen body-FRD to camera-optical extrinsic.

VehicleOdometry contract:

```text
position / attitude frame     = local NED / body FRD
velocity                      = NED m/s
angular_velocity              = body FRD rad/s
```

The selected motion record must satisfy:

```text
sample_time <= t1
receipt_time <= current-image receipt
sample age <= 0.024 s
POSE_FRAME_NED
VELOCITY_FRAME_NED
finite quaternion / velocity / angular rate
valid timing-map provenance
```

No sample after `t1` may be used. No interpolation requiring a future sample is allowed. The latest-prior record is held as the instantaneous motion sample.

## 3. Extrinsic convention

The existing project convention is

```text
R_NC = R_NB R_BC
p_C^N = p_B^N + R_NB t_BC^B
```

where `R_BC` maps camera-coordinate vectors into body FRD and `t_BC^B` is the vector from body origin to camera origin expressed in body FRD.

Thus

```text
R_CB = R_BC^T
omega_C^C = R_CB omega_B^B
v_C^N = v_B^N + R_NB (omega_B^B x t_BC^B)
```

The lever-arm term is mandatory; translation and rotation are not allowed to come from different records.

## 4. Current Board geometry

For each accepted tracked current pixel, use the existing undistortion and current PnP Board plane intersection to obtain metric point

```text
P_i^C
```

and current Board-origin translation

```text
t_CD^C.
```

Define the lever from Board origin to the point in camera coordinates:

```text
r_i^C = P_i^C - t_CD^C.
```

No historical PnP pose is differentiated. No previous camera position/orientation is required by the model.

## 5. Image-motion equation

Let the unknown deck-origin translational velocity relative to camera, expressed in camera axes, be

```text
u^C = R_CN (v_D^N - v_C^N)
```

and deck angular velocity expressed in camera axes be

```text
omega_D^C = R_CN omega_D^N.
```

For a rigid Board point:

```text
dP_i^C/dt
= u^C
  + omega_D^C x r_i^C
  - omega_C^C x P_i^C

= u^C
  - [r_i^C]_x omega_D^C
  - [omega_C^C]_x P_i^C.
```

For normalized perspective projection `pi(P)=[X/Z,Y/Z]`, let `J_i` be the usual `2x3` projection Jacobian at `P_i^C`.

The adjacent-frame normalized optical flow is

```text
qdot_i = (q_i,current - q_i,previous) / dt.
```

Move the known camera-rotation contribution to the right-hand side:

```text
qdot_i + J_i (omega_C^C x P_i^C)
= J_i [ I  -[r_i^C]_x ] [ u^C ; omega_D^C ].
```

Stack all accepted tracks:

```text
A xi = b
xi = [u_x^C,u_y^C,u_z^C,omega_Dx^C,omega_Dy^C,omega_Dz^C]^T.
```

Solve exactly one unregularized linear least-squares problem. No gain, bias, smoother, prior, robust-loss tuning or historical state is introduced.

## 6. Deck velocity output

After solving `u^C`, recover deck-origin velocity in local NED:

```text
v_D^N = v_C^N + R_NC u^C.
```

Optional deck angular velocity is

```text
omega_D^N = R_NC omega_D^C.
```

The velocity candidate sample time and release time are both frozen to the **current image time `t1`**. This deliberately treats adjacent-frame flow as a backward endpoint derivative and avoids requiring a midpoint camera attitude or a future bracketing odometry sample. The frozen lag gate below will reject endpoint semantics if it introduces material delay.

## 7. Causality

Candidate generation must complete before any Ground Truth loader is called.

For every candidate report:

```text
current image sample/release time
selected VehicleOdometry sample time/receipt
motion-sample age
future receipt usage count
future sample-time usage count
track/marker count
rank and scaled condition
pixel-flow residual
```

Required:

```text
future receipt usage = 0
future sample-time usage = 0
motion sample age <= 0.024 s
```

## 8. Fail-closed conditions

Reject the candidate if any holds:

- frame-pair `dt` outside `[0.020,0.050] s`;
- fewer than 8 KLT tracks or 2 markers;
- current PnP/plane geometry unavailable;
- no causal latest-prior VehicleOdometry motion record;
- motion sample age > 0.024 s;
- invalid NED pose/velocity frame;
- nonfinite attitude, velocity or angular rate;
- nonfinite lever-arm camera velocity;
- stacked matrix rank != 6;
- column-scaled condition > `1e3`;
- nonfinite solve/output.

## 9. Frozen design qualification

Design episode only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Reserved rigid held-out is inaccessible unless every design gate passes.

Frozen gates:

```text
candidate coverage                     >= 99%
future receipt/sample-time usage       = 0
motion sample age                      <= 0.024 s for every candidate
horizontal deck-velocity RMSE          <= 0.10 m/s
horizontal deck-velocity P95           <= 0.20 m/s
abs(best lag)                          <= 0.05 s
exact normalized/image residual P95    <= 2 px equivalent
5 chronological blocks                all evaluable
worst-block horizontal RMSE            <= 0.12 m/s
```

The lag grid remains `{-0.10,-0.05,0,+0.05,+0.10} s` for comparability with predecessor visual velocity sources.

No design failure may be rescued by changing timestamp semantics, age limit, track thresholds, optical-flow parameters, matrix conditioning, gain/bias, or by opening held-out data.

## 10. Distinction from closed routes

This architecture is not:

- per-frame PnP pose differentiation;
- joint multi-frame pose/twist optimization;
- previous/current camera pose finite difference;
- translation-only camera-motion substitution;
- attitude-only camera-motion substitution;
- VehicleOdometry v+omega SE(3) interval integration.

Its defining primitive is **instantaneous camera twist inside the image-motion equation**, followed by direct relative-to-absolute deck velocity composition.

## 11. Safety boundary

Offline evaluator/test only. Ground Truth is scoring-only. No production source switch, new SITL/Bag, Landing Window/state-machine change, dynamic descent/contact, `NAV_LAND`, or automatic Disarm is authorized by this document.
