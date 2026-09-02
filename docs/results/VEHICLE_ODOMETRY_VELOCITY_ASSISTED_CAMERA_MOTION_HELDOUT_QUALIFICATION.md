# VehicleOdometry Velocity-Assisted Camera-Motion Held-Out Qualification Result

## 1. Frozen conclusion

This qualification freezes:

```text
VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_DESIGN_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED
```

The design motion layer passed all pre-registered gates, but neither frozen constant-acceleration image-space endpoint-velocity candidate passed the design CA accuracy gate. Therefore the reserved rigid held-out episode was not opened and no production source switch is authorized.

## 2. Provenance

Plan/reference/build checkpoint:

```text
038f45b plan velocity assisted camera motion qualification
```

Design evidence only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Reserved held-out:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

was not accessed because design CA selection returned `null`.

Ground Truth entered only after runtime-observable motion/CA candidate generation for offline scoring. The runtime candidate uses the production image-time endpoint position anchor, mapped NED `VehicleOdometry.velocity` integrated backward over each historical interval, the production attitude path, the frozen camera extrinsic, raw detected Board corners, and the unchanged constant-acceleration joint image-space solver.

No gain, bias, smoothing, timing offset, alternate window, held-out tuning, source blend, new SITL run, controller change, Landing Window change, descent/contact path, `NAV_LAND`, or automatic Disarm was introduced.

## 3. Targeted regression before evidence access

The evaluator regression was expanded to cover the pre-registered causal/integration/gating boundary before the design run:

```text
23 tests, PASS
git diff --check = PASS
```

The implementation reuses the already-frozen `integrate_piecewise_linear_velocity(...)` helper from the VehicleOdometry translational-motion diagnosis rather than introducing a second integration rule.

## 4. Design motion-layer result

Frozen horizon:

```text
H = 0.20 s
eligible image origins = 984
candidate count = 984
coverage = 100%
unavailable = 0
nonfinite = 0
```

Production camera-motion provenance reproduced exactly:

```text
production horizontal motion-equivalent RMSE = 0.11596116988765744 m/s
production P95                              = 0.19731053897716933 m/s
reference RMSE error                       = 0
```

Velocity-assisted historical camera translation achieved:

```text
assisted horizontal motion-equivalent RMSE = 0.08141937157282908 m/s
assisted P95                               = 0.13049482444988470 m/s
assisted / production RMSE ratio           = 0.702126165609641
```

All frozen design motion gates passed:

```text
coverage >= 0.99     PASS
nonfinite = 0        PASS
RMSE <= 0.10 m/s     PASS
P95 <= 0.20 m/s      PASS
RMSE ratio <= 0.75   PASS
production reproduce PASS
```

Relative-rotation increment remained the production path and was diagnostic only:

```text
RMSE = 0.004384597168978207 rad
P95  = 0.007006247398293072 rad
```

This independently confirms that mapped PX4 NED velocity contains materially better short-window translational-motion information than position differencing for the camera-history use case.

## 5. Design constant-acceleration image-space result

Only the two frozen windows were evaluated:

```text
W = 0.15 s
W = 0.20 s
```

Both produced:

```text
candidate count = 980 / 984
coverage        = 99.5935%
insufficient history = 4
camera trajectory unavailable = 0
solver failure = 0
nonfinite = 0
best lag = 0.00 s
```

### W = 0.15 s

```text
horizontal endpoint-velocity RMSE = 0.16783601017272010 m/s
horizontal endpoint-velocity P95  = 0.28322212455667706 m/s
reprojection P95                   = 0.61087568971172460 px
solver nfev P95                    = 14
```

Gate result:

```text
coverage             PASS
nonfinite            PASS
endpoint RMSE        FAIL   (> 0.10 m/s)
endpoint P95         FAIL   (> 0.20 m/s)
best lag             PASS
reprojection P95     PASS
```

### W = 0.20 s

```text
horizontal endpoint-velocity RMSE = 0.17254289504305909 m/s
horizontal endpoint-velocity P95  = 0.29100252488590006 m/s
reprojection P95                   = 0.61918344273595340 px
solver nfev P95                    = 13
```

Gate result:

```text
coverage             PASS
nonfinite            PASS
endpoint RMSE        FAIL   (> 0.10 m/s)
endpoint P95         FAIL   (> 0.20 m/s)
best lag             PASS
reprojection P95     PASS
```

No design window passed, so:

```text
selected_window_s = null
held_out_accessed = false
```

## 6. Interpretation

Replacing only historical camera translation with integrated `VehicleOdometry.velocity` is a real improvement at the camera-motion layer, but that improvement does not propagate into a thesis-grade endpoint-velocity source under the frozen CA image-space estimator.

Compared with the prior production-translation CA result, the RMSE improves only modestly:

```text
W=0.15: 0.1758805 -> 0.1678360 m/s
W=0.20: 0.1804476 -> 0.1725429 m/s
```

while P95 remains approximately `0.28-0.29 m/s`. Reprojection remains sub-pixel and best lag remains zero. Therefore the remaining error is not explained by a simple historical horizontal camera-translation deficiency or endpoint-time lag alone.

The next high-value diagnosis must decompose the remaining CA endpoint error with the same frozen design cohort and solver, isolating at minimum image/corner observation, camera attitude/history, and pose-initialization contributions. It must remain GT-offline/oracle-only and must not access rigid held-out unless a separately pre-registered runtime-observable candidate first passes design.

## 7. Safety boundary

This result does not authorize:

- runtime `VehicleOdometry.velocity` camera-history source switch;
- new CA observation in the production DeckMotionEstimator;
- future horizontal twist production use;
- Landing Window threshold/gate changes;
- sequence-controller shadow;
- dynamic descent or contact;
- `NAV_LAND`;
- automatic Disarm.

The frozen `0.15 m / 0.15 m/s / 1.00 s` Landing Window readiness criteria remain unchanged.

## 8. Final repository regression

Fresh post-documentation workspace regression:

```text
524 tests, 0 errors, 0 failures, 0 skipped
git diff --check = PASS
```
