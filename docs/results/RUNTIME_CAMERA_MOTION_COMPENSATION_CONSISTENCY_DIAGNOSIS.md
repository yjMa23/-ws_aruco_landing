# Runtime Camera-Motion Compensation Consistency Diagnosis

## 1. Frozen outcome

```text
TIMING_NOT_DOMINANT
```

The pre-registered fixed timing-offset grid did not produce a material reduction in short-window camera-motion error. The best offset was `-0.025 s`, but camera horizontal motion-equivalent velocity RMSE improved only from `0.11596 m/s` to `0.11220 m/s` (`0.96755×`, about `3.24%` reduction), far short of the frozen `<=0.70×` materiality gate.

The reserved rigid-body held-out episode was not accessed. No production timing, estimator, controller, Landing Window, descent/contact, `NAV_LAND`, or Disarm behavior was changed.

## 2. Plan-only checkpoint and evidence

Plan/reference/build checkpoint:

```text
66b165c plan runtime camera motion consistency diagnosis
```

Design episode only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Raw-image cohort reconstructed from the frozen episode:

```text
raw images                    = 1426
eligible image origins        = 984
camera_info missing           = 0
VehicleOdometry missing       = 15
board observation/init miss   = 427
```

Runtime support topic counts:

```text
camera_info                    = 1426
VehicleOdometry                = 4679
odometry timing provenance     = 4670
```

All offset candidates were generated from recorded runtime odometry and saved camera extrinsic without Ground Truth input. GT UAV/camera pose was used only for offline scoring.

## 3. Frozen diagnostic settings

```text
offset grid = {-100,-75,-50,-25,0,+25,+50,+75,+100} ms
motion window H = 0.20 s
material ratio gate = 0.70
absolute motion-equivalent RMSE gate = 0.10 m/s
minimum material offset = 0.025 s
```

No finer timing search or alternate horizon was evaluated.

## 4. Primary timing result

Camera horizontal motion-equivalent velocity RMSE over the frozen `0.20 s` window:

| Offset | RMSE (m/s) | Coverage |
|---:|---:|---:|
| `-0.100 s` | `0.16439` | `100%` |
| `-0.075 s` | `0.13941` | `100%` |
| `-0.050 s` | `0.12081` | `100%` |
| `-0.025 s` | **`0.11220`** | `100%` |
| `0.000 s` | `0.11596` | `100%` |
| `+0.025 s` | `0.13128` | `100%` |
| `+0.050 s` | `0.15480` | `99.90%` |
| `+0.075 s` | `0.18324` | `99.80%` |
| `+0.100 s` | `0.21446` | `99.70%` |

Frozen selection:

```text
E0                 = 0.115961 m/s
best offset        = -0.025 s
Ebest              = 0.112199 m/s
Ebest/E0           = 0.967554
classification     = TIMING_NOT_DOMINANT
```

The selected nonzero offset satisfies the minimum-offset condition, but it satisfies neither the `<=0.70×` material improvement criterion nor the `<=0.10 m/s` absolute source-quality level. A fixed sample-time offset therefore cannot explain or rescue the practical camera-motion error floor.

## 5. Zero-offset body-vs-camera decomposition

At the actual recorded timing (`offset=0`):

### Horizontal motion-equivalent velocity error

```text
body   RMSE/P95 = 0.115880 / 0.198312 m/s
camera RMSE/P95 = 0.115961 / 0.197311 m/s
```

The camera/body RMSE difference is only about `8.1e-05 m/s`. Therefore camera lever-arm/extrinsic propagation adds essentially no horizontal short-window error relative to the body trajectory on this design episode.

### Relative rotation-increment error over 0.20 s

```text
body   RMSE/P95 = 0.004385 / 0.007006 rad
camera RMSE/P95 = 0.004385 / 0.007006 rad
```

Equivalent approximate angles are about `0.251° RMSE / 0.401° P95`. This is much smaller than the translational motion-equivalent error and is identical for body/camera because the camera extrinsic rotation is fixed.

At the selected `-25 ms` offset, relative-rotation RMSE worsens to `0.01513 rad`; timing shift therefore does not simultaneously improve translational and rotational consistency.

## 6. Absolute-pose diagnostics and frame-origin caution

At zero offset, absolute body/camera position error is approximately `12.01 m`. This is dominated by a constant local-origin/frame-offset difference between the PX4 local-NED trajectory and the Gazebo/world GT trajectory and must **not** be interpreted as 12 m physical tracking error.

The short-window relative-motion metric cancels this constant origin offset and is the primary metric for the image-space velocity problem. Absolute orientation error at zero offset is about:

```text
RMSE = 0.03138 rad (~1.80°)
P95  = 0.05127 rad (~2.94°)
```

while relative rotational increment error is much smaller, confirming that absolute frame alignment and short-window motion consistency are distinct quantities.

## 7. Interpretation

The diagnosis rules imply:

1. **Fixed timing offset is not dominant.** The frozen grid yields only a `3.24%` best improvement.
2. **Camera extrinsic/lever-arm propagation is not the main short-window horizontal error source.** Body and camera horizontal motion-equivalent RMSE are nearly identical.
3. **The remaining practical camera-motion compensation error is already present in the recorded PX4 body translation-motion path.** The body path alone contributes about `0.116 m/s` RMSE over the same `0.20 s` horizon.
4. **Short-window attitude motion is comparatively consistent.** Relative rotation increment error is small and is worsened by the selected translation-optimal timing shift.

Combined with the previous image-space oracle evidence, the next admissible diagnosis should therefore focus on **runtime VehicleOdometry translational-motion value/source consistency** rather than another fixed timing-offset search or camera-extrinsic tuning.

The next stage should pre-register a decomposition of recorded body horizontal displacement/velocity against the physical UAV trajectory, including the available PX4 velocity field versus position-derived motion, while preserving local-origin cancellation and GT scoring-only semantics. Any runtime correction requires a separate later qualification.

## 8. Regression evidence

Before design execution:

```text
16 targeted Python tests PASS
git diff --check PASS
```

Tests cover rotation geometry, lever-arm composition, exact trajectory consistency, translation-bias cancellation, synthetic timing-offset recovery, frozen tie rules, exact classification boundaries, coverage accounting, GT isolation, exact offset grid, and absence of a held-out evaluator/CLI input.

Final full-workspace regression after documentation synchronization:

```text
3 packages build PASS
522 tests, 0 errors, 0 failures, 0 skipped
git diff --check PASS
```

## 9. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_runtime_camera_motion_compensation_consistency.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Expected frozen classification:

```text
TIMING_NOT_DOMINANT
```
