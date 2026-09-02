# Coherent Runtime Camera Relative-Motion Source

## 1. Purpose

The tracked Board optical-flow velocity candidate failed with runtime camera-motion compensation, while the full physical camera-motion oracle passed strongly. Translation-only and rotation-only physical substitutions each improved B0 but both failed the frozen material gate. The next admissible source therefore has to reconstruct translation and rotation as one camera SE(3) frame-pair motion, not replace either component independently.

This document freezes that source before implementation.

## 2. Runtime inputs and frames

For one `px4_msgs/msg/VehicleOdometry` sample, require:

```text
pose_frame                     = POSE_FRAME_NED
velocity_frame                 = VELOCITY_FRAME_NED
velocity                       = v_NB^N [m/s]
angular_velocity               = omega_B [rad/s], body-fixed FRD
timestamp_sample               = PX4 sample timestamp
reset_counter                  = estimator reset epoch
```

The existing committed source audits already establish these semantics for the current dataset. Velocity and angular rate must be taken from the **same VehicleOdometry record**; separate reconstructed streams are forbidden for this candidate.

Frames:

```text
N  local_ned
B  base_link_frd
C  camera_optical
```

Frozen extrinsic:

```text
T_BC = (R_BC, r_BC^B)
```

Current endpoint anchor comes from the same B0 runtime camera/body pose already used by the tracked optical-flow evaluator. The new source reconstructs only the previous endpoint over the adjacent image interval.

## 3. Image-pair time semantics

For adjacent accepted raw-image frames:

```text
t0 = previous image header sample time
t1 = current image header sample time
dt = t1 - t0
```

Keep the existing tracked-source interval contract:

```text
0.020 s <= dt <= 0.050 s
```

The motion estimate represents the frame-pair interval and is released only when the current image is available. The tracked deck-velocity measurement time remains the midpoint `(t0+t1)/2`; release time remains the current image time/receipt.

## 4. Causal PX4-time mapping and release contract

A mapped motion record is valid only after both its `VehicleOdometry` message and its `odometry_timing` history-inserted mapping have been observed.

For each record store:

```text
PX4 timestamp_sample
mapped ROS/image-domain sample time
effective receipt/release order = max(odometry receipt, timing-map receipt)
velocity NED
angular velocity body-FRD
reset counter
```

At current image release, a source sample is usable only when:

```text
effective receipt <= current image receipt
mapped sample time <= t1
```

Therefore a later-arriving or sample-time-future odometry record cannot be used merely because the complete Bag is available offline.

The offline implementation may pre-index the Bag for efficiency, but eligibility must reproduce this sequential-release rule exactly.

## 5. Coherent backward body-motion integration

Let the B0 current body pose be:

```text
p_NB(t1), R_NB(t1)
```

### 5.1 Translation

Reconstruct previous body position from NED velocity:

```text
p_NB(t0) = p_NB(t1) - integral[t0,t1] v_NB^N(t) dt
```

Use piecewise-linear trapezoidal integration over the released VehicleOdometry samples. For interval boundaries, interpolation may use samples inside `[t0,t1]` because the measurement is released at `t1`; no sample with sample time greater than `t1` is allowed. If the final source sample precedes `t1`, hold its velocity constant to `t1` rather than using a future sample.

### 5.2 Rotation

`angular_velocity` is body-fixed FRD. Reconstruct previous attitude with the existing right-multiplicative SO(3) convention:

```text
R_NB(t_lower) = R_NB(t_upper) Exp(-omega_B(t_mid) Delta t)
```

Applied backwards over all source subintervals in `[t0,t1]`.

The angular-rate value at each subinterval midpoint is linearly interpolated from same-reset VehicleOdometry records already released by `t1`. No gain, bias, timing offset, low-pass filter, or smoothing is introduced.

## 6. Support and reset contract

Freeze:

```text
maximum motion-sample support gap = 0.024 s
```

Rationale: the committed VehicleOdometry source is approximately 125 Hz with P50/P95 period `8/16 ms`; 24 ms is three nominal 8 ms periods and is a source-continuity gate, not a parameter selected from deck-velocity error.

Reject the entire image-pair candidate if any of the following occurs:

```text
missing timing mapping
unsupported pose/velocity frame
nonfinite v or omega
sample time nonmonotonicity
source support gap > 0.024 s
reset_counter change across support
no causal boundary support
integration failure
```

No partial-axis fallback is allowed.

## 7. Camera composition and lever arm

After reconstructing both body endpoints, compose the camera poses with the same frozen extrinsic:

```text
R_NC(t) = R_NB(t) R_BC
p_NC(t) = p_NB(t) + R_NB(t) r_BC^B
```

This is the critical coherence property. Camera translation caused by body rotation about the nonzero camera lever arm is created naturally by the same reconstructed attitude; it is not added later as an independent `omega x r` correction.

Current camera pose is required to match the B0 current endpoint exactly. Only the previous camera pose changes.

## 8. Distinction from closed routes

This source is not:

- two mapped VehicleOdometry poses differenced over the image pair;
- the previously supported velocity-only camera translation source, because attitude was then kept from the historical pose path;
- the previously failed angular-rate-only attitude-history source, because camera translation was then kept from the historical pose path;
- a new angular-rate gain/bias/timing/window sweep.

The new primitive is the **joint body SE(3) interval reconstructed from v and omega belonging to the same VehicleOdometry records and the same causal integration support**, followed by one camera-extrinsic composition.

The old 0.15 s angular-rate-history negative result remains valid. This architecture is justified only because the current diagnosis found translation/rotation interaction on the much shorter 20–50 ms image-pair interval. Failure of the new frozen candidate closes this VehicleOdometry v+omega interaction route; it does not authorize retuning the old angular-rate route.

## 9. Camera-motion-equivalent physical metric

Candidate generation is runtime-only. After its complete sequence is frozen, offline GT may construct the existing full-camera oracle C0 for scoring.

For the same B0 origin/correspondence/current-PnP cohort, run the unchanged tracked twist solve twice:

```text
v_coherent = output using coherent runtime previous camera pose
v_C0       = output using full physical C0 previous/current camera motion
```

Define camera-motion-equivalent horizontal error:

```text
e_cam = || (v_coherent - v_C0)_NE ||_2
```

This metric isolates the remaining camera-motion contribution while preserving the exact nonlinear interaction of translation, rotation, lever arm, Board geometry, and the existing twist solve. It does not treat translation and rotation as separable scalar errors.

The current B0 camera-motion baseline for the ratio gate is defined identically:

```text
e_cam_B0 = || (v_B0 - v_C0)_NE ||_2
```

No GT quantity enters `v_coherent` or `v_B0`.

## 10. Frozen design gates

Before held-out access, on the committed `combined_s1` design cohort require:

```text
B0 origin replay exact                     PASS
origin coverage                            >= 99%
future image/motion receipt usage          = 0
source sample-time > t1 usage              = 0
reset-cross/nonfinite output               = 0 accepted
camera-motion-equivalent RMSE              <= 0.08 m/s
camera-motion-equivalent P95               <= 0.14 m/s
RMSE / B0 camera-motion-equivalent RMSE    <= 0.70
```

Then feed the coherent camera pose into the unchanged tracked Board optical-flow source. Require all existing source-quality gates:

```text
horizontal deck-velocity RMSE <= 0.10 m/s
horizontal deck-velocity P95 <= 0.20 m/s
abs(best lag) <= 0.05 s
pixel residual P95 <= 2.0 px
5/5 chronological blocks evaluable
worst block RMSE <= 0.12 m/s
```

If any design gate fails, freeze `COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_DESIGN_NOT_SUPPORTED` and do not access reserved rigid held-out.

## 11. Safety boundary

Ground Truth is scoring/oracle-only after runtime candidates are frozen. This architecture changes no production subscription, controller, Landing Window, state machine, descent logic, contact logic, `NAV_LAND`, or Disarm behavior.
