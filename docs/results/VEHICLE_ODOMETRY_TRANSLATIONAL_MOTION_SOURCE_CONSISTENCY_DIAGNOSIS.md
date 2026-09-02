# VehicleOdometry Translational-Motion Source Consistency Diagnosis

## 1. Frozen outcome

```text
VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION
```

On the frozen `combined_s1` design cohort, integrating the mapped PX4 `VehicleOdometry.velocity` field over the same trailing `H=0.20 s` image-history interval produced materially more accurate horizontal UAV motion than differencing the mapped `VehicleOdometry.position` field.

This result authorizes only a separately pre-registered rigid-body held-out qualification of a runtime-observable velocity-based camera-motion source. It does **not** authorize a production source switch, ArUco/DeckMotionEstimator modification, Landing Window change, future-horizontal-twist use, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.

## 2. Plan-only checkpoint and evidence

Plan/reference/build checkpoint:

```text
0c9ec8a plan vehicle odometry motion source diagnosis
```

Design episode only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Reserved held-out:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

was not accessed by this evaluator.

No new SITL run was performed.

## 3. Frozen source semantics

Image-time cohort:

```text
eligible raw-image/Planar-Board origins = 984
motion window H                        = 0.20 s
```

P0 position-derived interval-average motion:

```text
v_P0(t) = [p_rec(t) - p_rec(t-H)] / H
```

where `p_rec` is the exact mapped/interpolated position trajectory already used by the raw-image camera-motion reconstruction.

V0 velocity-integrated interval-average motion:

```text
delta_p_V0 = integral_{t-H}^{t} v_PX4(tau) d tau
v_V0(t)    = delta_p_V0 / H
```

using only mapped, finite `VELOCITY_FRAME_NED` VehicleOdometry velocity samples and piecewise-linear trapezoidal integration.

Ground Truth UAV pose was loaded only after complete P0/V0 candidate generation and was used only for offline scoring.

## 4. Provenance and runtime support

```text
raw VehicleOdometry messages          = 4679
odometry timing records               = 4670
history-inserted timing records       = 4670
unique mapped sample timestamps       = 4670
mapped position-eligible records      = 4659
mapped NED velocity-eligible records  = 4659
unmapped VehicleOdometry records      = 20
invalid pose-frame records            = 0
invalid velocity-frame records        = 0
nonfinite position records            = 0
nonfinite velocity records            = 0
```

Frame distributions:

```text
pose_frame     = 1 for 4679/4679 records = POSE_FRAME_NED
velocity_frame = 1 for 4679/4679 records = VELOCITY_FRAME_NED
```

All records had `reset_counter=12`; `quality=0` for this PX4 message stream. These fields were diagnostic-only and were not used to filter the source.

Velocity variance summaries:

```text
N mean/P95 = 0.00456 / 0.00739 (m/s)^2
E mean/P95 = 0.00414 / 0.00538 (m/s)^2
D mean/P95 = 0.00329 / 0.00422 (m/s)^2
```

Variance was not tuned or used as a confidence gate.

## 5. P0 provenance reproduction

P0 was required to reproduce the preceding camera-motion body translation metric:

```text
reference RMSE = 0.1158798109535646 m/s
tolerance      = 0.0005 m/s
```

Observed:

```text
coverage        = 984/984 = 100%
RMSE            = 0.11587981095356462 m/s
P95             = 0.19831152363864663 m/s
reference error = 1.39e-17 m/s
provenance gate = PASS
```

This exact reproduction confirms that the current diagnosis preserved the frozen image-time, mapped-sample-time, frame and position-interpolation semantics.

P0 axis errors:

```text
North RMSE = 0.08777 m/s
East  RMSE = 0.07567 m/s
```

## 6. V0 design result

V0 integrated velocity source:

```text
coverage = 984/984 = 100%
RMSE     = 0.0804354 m/s
P95      = 0.1282892 m/s
max      = 0.2129761 m/s
```

Axis errors:

```text
North RMSE = 0.05932 m/s
East  RMSE = 0.05432 m/s
```

Relative to P0:

```text
RMSE ratio V0/P0 = 0.694128
RMSE reduction   = 30.59%
```

Runtime-only P0-vs-V0 disagreement on all `984` common origins:

```text
RMSE = 0.11254 m/s
P95  = 0.18730 m/s
```

Therefore the velocity field is not merely numerically duplicating the position-difference trajectory; it contains materially different short-window translational information.

## 7. Frozen gate evaluation

Pre-registered gates:

```text
P0 provenance reproduction                 PASS
V0 coverage >= 99%                         100% PASS
V0 horizontal RMSE <= 0.10 m/s            0.08044 PASS
V0 horizontal P95 <= 0.20 m/s             0.12829 PASS
V0 RMSE / P0 RMSE <= 0.75                  0.69413 PASS
```

All promotion gates pass, so the design classification is:

```text
VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION
```

## 8. Interpretation

The evidence chain now supports a narrower diagnosis than before:

1. raw-image constant-twist midpoint semantics were real, but correcting them with a CA endpoint model did not rescue real-input velocity quality;
2. fixed camera-motion timing offset was not dominant;
3. camera lever-arm/extrinsic propagation added essentially no extra short-window horizontal error relative to body motion;
4. the PX4 body **position-derived** motion path had about `0.116 m/s` RMSE;
5. the already-recorded PX4 body **velocity** field reduces that same interval-motion RMSE to about `0.080 m/s` without GT, filtering, gains or bias correction.

This strongly supports a velocity-assisted runtime camera-motion reconstruction candidate, but only after held-out qualification. The current design result must not be used to modify production camera poses or image-space deck velocity directly.

The next admissible stage is a separately committed **VehicleOdometry velocity-assisted camera-motion held-out qualification**. It must freeze the exact reconstruction architecture before reading `rigid_body_motion_s1`: integrate/interpolate the recorded NED velocity field to reconstruct historical camera translation while retaining production position as the endpoint anchor and retaining the existing recorded attitude/extrinsic path. Design parameters may not be retuned using held-out data.

## 9. Regression evidence

Before the design run:

```text
21 targeted Python tests PASS
git diff --check PASS
```

The regression set covers position/velocity interpolation, constant/linear trapezoidal integration, causality, endpoint support, duplicate handling, timing payload parsing, GT isolation, P0 reproduction gate, V0 promotion boundaries, P0/V0 common-origin pairing and absence of held-out CLI input.

Final full-workspace regression after documentation synchronization:

```text
3 packages build PASS
523 tests, 0 errors, 0 failures, 0 skipped
git diff --check PASS
```

## 10. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_vehicle_odometry_translational_motion_source_consistency.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Expected frozen conclusion:

```text
VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION
```
