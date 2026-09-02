# VehicleOdometry Translational-Motion Source Consistency Theory

## 1. Purpose

The raw-image estimator needs the UAV/camera displacement between historical image samples. The current reconstruction obtains this displacement from interpolated PX4 local-NED position. The preceding camera-motion diagnosis showed that this body translation path contributes about `0.116 m/s` motion-equivalent horizontal error over `0.20 s`, while fixed timing offset and camera extrinsic propagation do not explain it.

PX4 `VehicleOdometry` also records a velocity estimate. This stage asks whether that field contains better short-window motion information than differencing the position field.

## 2. Frames and timing

Use only records with:

```text
pose_frame = POSE_FRAME_NED
velocity_frame = VELOCITY_FRAME_NED
```

The PX4 `timestamp_sample` is paired with the existing odometry-timing provenance mapping to controller/ROS sample time. No new clock model is estimated.

All comparisons are made on relative motion, so the approximately constant local-origin difference between PX4 local NED and Gazebo/world GT cancels.

## 3. P0 position-derived source

For image origin `t` and frozen horizon `H=0.20 s`:

```text
v_P0(t) = [p_rec(t) - p_rec(t-H)] / H
```

where `p_rec` is the same linearly interpolated mapped `VehicleOdometry.position` trajectory used by the runtime camera-pose reconstruction.

The GT reference uses the same interval:

```text
v_GT_avg(t) = [p_GT(t) - p_GT(t-H)] / H
```

Thus the horizontal vector error is:

```text
e_P0(t) = v_P0,NE(t) - v_GT_avg,NE(t)
```

This must reproduce the previous body motion-equivalent RMSE because the two quantities are algebraically identical.

## 4. V0 velocity-integrated source

Let mapped NED velocity samples be `(t_i,v_i)`. For interval `[a,b]=[t-H,t]`, insert linearly interpolated endpoint velocities `v(a),v(b)` and include all recorded samples strictly inside the interval. Sort by mapped time and apply trapezoidal integration:

```text
delta_p_V0 = sum_i 0.5 [v_i + v_{i+1}] (t_{i+1}-t_i)
```

Then:

```text
v_V0_avg = delta_p_V0 / H
```

and:

```text
e_V0(t) = v_V0_avg,NE(t) - v_GT_avg,NE(t)
```

This construction is causal with respect to the interval endpoint in the offline diagnosis: it uses only velocity records whose mapped sample times are within the already-recorded trailing interval. It does not use GT to generate V0.

## 5. Why interval-average velocity is the primary quantity

The image-space camera-motion compensation depends on camera displacement across the same image history, not merely the instantaneous UAV velocity at the endpoint. Comparing integrated velocity with GT interval displacement therefore tests the exact translational quantity needed to reconstruct historical camera poses.

A current-velocity score could be useful later, but adding it here would introduce a separate timing/lag question. This stage deliberately tests one structural substitution only: position-difference motion versus integrated PX4 velocity motion over the same frozen `0.20 s` interval.

## 6. Runtime-only consistency metric

Without Ground Truth, compare:

```text
d_PV(t) = ||v_P0,NE(t) - v_V0,NE(t)||_2
```

A large disagreement demonstrates that the two fields are not dynamically equivalent over the image-history horizon. GT scoring then determines which one is closer to physical motion.

## 7. Availability

A V0 interval is valid only when:

- mapped NED velocity samples bracket both interval endpoints;
- all integrated velocity values are finite;
- sample times are strictly increasing after de-duplication;
- the integration covers the complete `H=0.20 s` interval.

Missing/non-NED/nonfinite velocity support reduces coverage. It cannot be silently removed from the denominator.

## 8. Provenance and diagnostics

The diagnosis reports:

- pose-frame and velocity-frame distributions;
- mapped/unmapped records;
- nonfinite velocity records;
- reset-counter distribution;
- quality statistics;
- velocity variance statistics.

These fields are not used to tune or filter V0. They exist only to identify whether a positive or negative result depends on malformed PX4 provenance.

## 9. Frozen materiality criteria

V0 is considered a materially better motion source only if it is both absolutely adequate and substantially better than P0:

```text
coverage >= 99%
RMSE <= 0.10 m/s
P95 <= 0.20 m/s
RMSE_V0 / RMSE_P0 <= 0.75
```

The ratio gate requires at least 25% RMSE reduction. P0 must first reproduce the prior body-motion result within `5e-4 m/s`; otherwise the diagnosis is invalidated into the conservative both-limited classification.

## 10. Interpretation

A positive V0 result would not justify directly feeding PX4 velocity into production. It would only establish that a runtime-observable velocity field contains enough short-window translational information to merit a separately pre-registered held-out camera-motion qualification.

A negative result means both position and velocity fields are insufficient at this stage and moves the diagnosis upstream toward PX4 estimator/local-frame source quality rather than ArUco geometry or camera timing.

## 11. Safety boundary

GT remains offline scoring-only. This stage changes no production node/config and authorizes no Landing Window modification, future horizontal twist use, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
