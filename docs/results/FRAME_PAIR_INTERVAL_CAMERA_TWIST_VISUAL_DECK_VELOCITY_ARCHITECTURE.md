# Frame-Pair Interval Camera-Twist Visual Deck-Velocity Architecture

## Conclusion

```text
FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION
```

## Frozen architecture

The source aligns camera-motion compensation with the same `[t_prev,t_cur]` interval measured by adjacent-frame KLT. It does not reconstruct previous absolute camera pose and does not finite-difference two mapped poses.

For each already-released VehicleOdometry knot, use the same-record body attitude, NED linear velocity and body-FRD angular rate with the frozen camera extrinsic to form instantaneous camera linear/angular velocity in NED. Average both quantities over the image interval with trapezoidal integration. The current endpoint is latest-prior hold only; no post-current sample is allowed.

The averaged angular velocity is then expressed in the current camera frame and enters the existing first-order image-motion equation. The solved relative deck translation is combined with the averaged camera linear velocity to recover interval-average deck velocity in NED.

Timestamp semantics are frozen as:

```text
measurement sample time = frame-pair midpoint
release time            = current image
```

## Frozen provenance and safety

```text
VehicleOdometry pose frame              = NED
VehicleOdometry velocity frame          = NED
angular velocity frame                  = body FRD
max support gap                         = 0.024 s
max current latest-prior hold age       = 0.024 s
future receipt/sample use               = 0
reset crossing                          = fail closed
Ground Truth candidate input            = forbidden
production source switch                = forbidden
new SITL                                = forbidden
dynamic descent/contact                 = disabled
NAV_LAND / automatic Disarm             = forbidden
```

## Frozen design gates

Design uses only `results/runtime_attitude_source_capture_20260902/combined_s1` and must generate the complete runtime candidate sequence before GT scoring.

```text
coverage                         >= 99%
horizontal RMSE/P95              <= 0.10 / 0.20 m/s
abs(best lag)                    <= 0.05 s
pixel residual P95               <= 2 px
5/5 chronological blocks
worst-block RMSE                 <= 0.12 m/s
```

Any design failure forbids reserved rigid held-out access. Passing design only authorizes a separately planned held-out qualification.

## Why this remains admissible

The previous current-time instantaneous source improved RMSE to `0.105894 m/s` but residual oracle positive control failed because current-endpoint angular twist was not temporally consistent with trailing frame-pair optical flow. The new source changes only that temporal primitive: camera twist is averaged over the exact same image interval. It does not tune thresholds, gains, bias, KLT/PnP parameters or output smoothing.
