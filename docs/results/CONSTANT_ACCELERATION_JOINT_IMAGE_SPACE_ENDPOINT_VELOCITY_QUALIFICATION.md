# Constant-Acceleration Joint Image-Space Endpoint-Velocity Qualification

## 1. Frozen outcome

```text
CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_NOT_SUPPORTED
```

The design episode failed the pre-registered endpoint-velocity accuracy gates. Per the frozen plan, held-out `rigid_body_motion_s1` was **not accessed for promotion** and no alternate window, loss, bound, regularizer, smoothing rule, or retry was evaluated.

This result closes the V1 constant-acceleration joint raw-image route. It does not authorize any production estimator change, future-horizontal-twist use, Landing Window change, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.

## 2. Evidence and frozen split

Plan/reference/build checkpoint:

```text
21e212e plan constant acceleration endpoint velocity qualification
```

Design episode:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Held-out episode reserved by the plan:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

The evaluator returned `held_out_accessed_for_promotion=false`, so the held-out episode was not loaded after design failure.

No new SITL run was performed.

## 3. Frozen candidate

The candidate jointly optimized newest-frame:

```text
pose + linear velocity + translational acceleration + angular velocity
```

with causal motion model:

```text
p(tau) = p0 + v0*tau + 0.5*a0*tau^2
R(tau) = Exp(omega0*tau) R0
tau <= 0
```

Only two pre-registered windows were evaluated:

```text
W = 0.15 s
W = 0.20 s
```

Ground Truth was excluded from candidate generation and used only in the separate scoring pass.

## 4. Design source reconstruction

Raw-image reconstruction on `combined_s1` produced:

```text
raw images                         = 1426
eligible Planar-Board origins      = 984
camera_info missing                = 0
VehicleOdometry missing            = 15
board observation/init missing     = 427
```

Board-marker count distribution across raw frames:

```text
0 markers = 425
1 marker  = 2
2 markers = 23
4 markers = 961
```

Both frozen windows had:

```text
candidate count          = 980
coverage                 = 980/984 = 99.5935%
insufficient history     = 4
solver failures          = 0
nonfinite candidates     = 0
best lag                 = 0.00 s
```

Thus the candidate removed the previously diagnosed `W/2` endpoint-time lag behavior on the design data, but that timing correction did not translate into sufficient velocity accuracy.

## 5. Design metrics

| Metric | `W=0.15 s` | `W=0.20 s` | Frozen gate |
|---|---:|---:|---:|
| coverage | `99.5935%` | `99.5935%` | `>=90%` |
| horizontal endpoint-velocity RMSE | `0.17588 m/s` | `0.18045 m/s` | `<=0.10 m/s` |
| horizontal endpoint-velocity P95 | `0.28717 m/s` | `0.29543 m/s` | `<=0.20 m/s` |
| best lag | `0.00 s` | `0.00 s` | `<=0.05 s` |
| reprojection P95 | `0.61081 px` | `0.61964 px` | `<=2.0 px` |
| solver failures | `0` | `0` | fail closed |
| nonfinite candidates | `0` | `0` | `=0` |

Gate result:

```text
W=0.15: coverage PASS, nonfinite PASS, RMSE FAIL, P95 FAIL, lag PASS, reprojection PASS
W=0.20: coverage PASS, nonfinite PASS, RMSE FAIL, P95 FAIL, lag PASS, reprojection PASS
```

No design candidate passed, therefore no design window was selected.

## 6. Acceleration/solver diagnostics

These values were diagnostic-only and did not affect promotion.

### `W=0.15 s`

```text
horizontal acceleration mean/P95 = 0.97845 / 1.85715 m/s^2
3-D acceleration mean/P95         = 1.36497 / 2.39187 m/s^2
solver nfev mean/P95/max          = 7.58 / 14 / 18
```

### `W=0.20 s`

```text
horizontal acceleration mean/P95 = 0.86804 / 1.57241 m/s^2
3-D acceleration mean/P95         = 0.98663 / 1.67875 m/s^2
solver nfev mean/P95/max          = 7.20 / 13 / 16
```

The low reprojection residuals and zero solver failures show that numerical convergence/image fit was not the design gate bottleneck. The failure is specifically endpoint-velocity source quality under real raw corners plus recorded runtime camera motion.

## 7. Interpretation relative to prior evidence

The preceding constant-twist endpoint-time diagnosis established that ideal-corner + GT-camera constant twist was semantically a trailing-window average/midpoint velocity and that a quadratic endpoint model had model-class headroom.

This stage removes that specific time-semantic limitation: both practical CA candidates have best lag `0.00 s`. However, their real-input RMSE/P95 remain worse than the frozen source-quality gates and are also not an improvement over the earlier practical joint constant-twist source (`0.15157/0.24528 m/s`).

Therefore the project must not continue by densifying the window grid or tuning the CA optimizer. The strongest unresolved evidence remains the earlier oracle direction:

```text
real corners + GT camera motion  -> 0.03959 / 0.06006 m/s
ideal corners + recorded PX4 camera motion -> 0.22198 / 0.25446 m/s
```

After the endpoint-time inconsistency has now been isolated separately, the next admissible investigation is the runtime-observable camera-motion compensation path itself: timestamp mapping, pose interpolation, frame/extrinsic semantics, and motion-consistency error. That diagnosis must be pre-registered and design-only before any held-out use or production change.

## 8. Regression evidence

Before design evaluation:

```text
18 targeted Python tests PASS
git diff --check PASS
```

The tests cover synthetic constant acceleration, zero-acceleration reduction, angular-rate recovery, endpoint-vs-midpoint semantics, moving-camera compensation, causality, evidence gates, exact residuals, depth failure, solver/nonfinite failure, exact optimizer bounds, GT isolation, design selection, held-out isolation, and diagnostic non-influence.

Final full-workspace regression after documentation synchronization:

```text
3 packages build PASS
521 tests, 0 errors, 0 failures, 0 skipped
git diff --check PASS
```

## 9. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_constant_acceleration_joint_image_space_endpoint_velocity.py \
  --design results/raw_visual_safe_altitude_capture_20260901/combined_s1 \
  --held-out results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

Expected process conclusion is NOT_SUPPORTED with exit code `2`; that nonzero code denotes a failed promotion gate, not a runtime crash.
