# Coherent Runtime Camera Relative-Motion Source Architecture

## Conclusion

```text
COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION
```

The camera-motion interaction diagnosis supports one further runtime-only architecture: reconstruct the previous camera pose for each adjacent image pair by jointly integrating translation and rotation from the **same VehicleOdometry records**, anchored at the current B0 body/camera pose, then compose the fixed camera extrinsic once.

This architecture is materially different from the closed translation-only and angular-rate-only routes. It does not finite-difference two mapped poses and does not independently splice a replacement translation or attitude history. Instead it reconstructs one body SE(3) interval from NED velocity and body-FRD angular rate with one timing/reset/support contract, so camera lever-arm motion is coupled consistently.

Frozen source contract:

```text
image pair dt                         = 0.020–0.050 s
VehicleOdometry pose frame            = NED
VehicleOdometry velocity frame        = NED
VehicleOdometry angular rate frame    = body FRD
current endpoint                      = committed B0 runtime pose
translation                           = causal piecewise velocity integral
rotation                              = backward right-multiplicative SO(3) integration
max source support gap                = 0.024 s
reset crossing                        = fail closed
future receipt/sample-time usage      = forbidden
camera extrinsic                      = existing frozen T_BC
```

The committed evidence motivating the architecture remains asymmetric: VehicleOdometry NED velocity integration previously passed its translation-motion source gate, while the longer 0.15 s angular-rate-only attitude-history route failed. This does **not** reopen the angular-only route. The new candidate is allowed only because the latest adjacent-frame oracle showed that translation and rotation errors interact and neither isolated oracle is sufficient.

The later design qualification is pre-registered on `combined_s1` only. Runtime candidates must be frozen before GT/C0 access. Camera-motion-equivalent error is defined by comparing unchanged tracked-twist output under the coherent runtime camera motion against the physical C0 output on the same B0 origin/correspondence cohort. Frozen camera-motion gates are coverage>=99%, future-use=0, RMSE/P95<=`0.08/0.14 m/s`, and RMSE ratio<=0.70 versus the B0 camera-motion-equivalent error. The unchanged tracked deck-velocity gates remain `0.10/0.20 m/s`, `|best lag|<=0.05 s`, 5/5 blocks, worst-block<=0.12 m/s.

If design fails, this exact VehicleOdometry v+omega interaction source is closed and reserved rigid held-out remains unread. No tuning, new SITL, production source switch, Landing Window change, descent/contact, `NAV_LAND`, or Disarm is authorized by this architecture checkpoint.
