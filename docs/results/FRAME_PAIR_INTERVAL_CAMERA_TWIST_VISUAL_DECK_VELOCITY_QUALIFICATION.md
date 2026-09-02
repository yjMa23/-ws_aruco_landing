# Frame-Pair Interval Camera-Twist Visual Deck-Velocity Qualification

## Conclusion

```text
FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED
```

The frame-pair interval-aligned camera-twist source satisfies all runtime provenance, causality, support and numerical gates on the frozen design episode, but strongly fails the physical deck-velocity accuracy/stability gates. Reserved rigid held-out promotion therefore remains forbidden.

## Provenance

Architecture plan:

```text
5be51f5 plan frame pair interval camera twist visual velocity
```

Theory/build checkpoint:

```text
d24835c define frame pair interval camera twist visual velocity
```

Implementation/qualification plan:

```text
d0103f9 plan frame pair interval camera twist qualification
```

Design input only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

No new SITL/Bag, production source switch, Landing Window or descent/contact change was made.

The first CLI invocation stopped before candidate generation because the shell had not sourced ROS Humble / px4_msgs (`rosbag2_py` unavailable). The official run then sourced the project-required environments and re-ran the identical evaluator, Bag and frozen gates. The environment-only failure is not a design observation and was not hidden by a code or parameter change.

## Frozen runtime source

The candidate averages camera twist over the exact same previous/current image interval used by KLT:

```text
start boundary       = released bracket interpolation
current boundary     = latest-prior hold only
camera-twist frame   = NED during averaging
integration          = piecewise trapezoidal
measurement time     = frame-pair midpoint
release time         = current image
max support/hold     = 24 ms
```

Observed runtime provenance:

```text
eligible origins                         = 983
candidate origins                        = 983
candidate coverage                       = 100%
future image / odometry use              = 0 / 0
future receipt / sample-time use         = 0 / 0
missing image receipt                    = 0
interval-dt failure                      = 0
start-support failure                    = 0
support-gap failure                      = 0
current-hold failure                     = 0
reset crossing                           = 0
average-twist failure                    = 0
twist solve/output failure               = 0
mapped VehicleOdometry samples           = 4600
```

Support timing:

```text
current hold age mean/P95/max            = 5.672 / 13.942 / 14.597 ms
support gap mean/P95/max                 = 14.526 / 15.909 / 15.962 ms
```

Therefore the negative result is not caused by source availability, stale input, future leakage, reset crossing, gap failure or solver coverage.

## Frozen physical score

```text
horizontal velocity RMSE                 = 0.2191685701 m/s
horizontal velocity P95                  = 0.3649865518 m/s
best lag                                 = 0.00 s
pixel-equivalent residual P95            = 0.2237670713 px
5-block RMSE                             = 0.178058 / 0.212748 / 0.225756 / 0.237541 / 0.236430 m/s
worst-block RMSE                         = 0.2375405972 m/s
```

Frozen gates:

| Gate | Requirement | Result |
| --- | --- | --- |
| coverage | >=99% | PASS |
| future receipt/sample use | 0 | PASS |
| current hold age | <=24 ms | PASS |
| support gap | <=24 ms | PASS |
| RMSE | <=0.10 m/s | **FAIL** |
| P95 | <=0.20 m/s | **FAIL** |
| abs(best lag) | <=0.05 s | PASS |
| pixel residual P95 | <=2 px | PASS |
| chronological blocks | 5/5 | PASS |
| worst-block RMSE | <=0.12 m/s | **FAIL** |

## Interpretation

The result is materially worse than the committed latest-prior instantaneous source:

```text
instantaneous current-twist RMSE          = 0.105894 m/s
frame-pair interval-twist RMSE            = 0.219169 m/s
```

Thus the residual-oracle observation that a physical current-time angular twist was not a valid all-ideal positive control does **not** imply that simply interval-averaging both camera linear and angular twist is a viable source. With the current first-order current-geometry image model, averaging the whole camera twist over the frame pair creates a large state-estimation error despite perfect causal support.

This exact architecture is closed. It must not be rescued on the same design episode by changing the 24 ms gate, integration convention, measurement timestamp, gain/bias, KLT/PnP/rank/condition thresholds, or output smoothing.

## Next admissible diagnostic

The next high-value offline step is a separately planned **runtime subchannel ablation** using the already frozen instantaneous source and this interval source. Keep the image/KLT/PnP/solve model unchanged and compare:

```text
B0: current linear + current angular camera twist
L1: interval-average linear + current angular
A1: current linear + interval-average angular
I1: interval-average linear + interval-average angular
```

This can determine whether the strong degradation comes from averaging camera linear motion, averaging camera angular motion, or their interaction before another architecture is proposed. The ablation must be planned and committed separately; no held-out or production change is authorized by this result.

## Validation

```text
targeted regression = 11/11 PASS
instantaneous predecessor regression = 10/10 PASS
fresh workspace regression = 548 tests, 0 errors, 0 failures, 0 skipped
git diff --check = PASS
```

## Safety boundary

```text
held_out_accessed_for_promotion = false
production source switch        = forbidden
new SITL / seed                  = forbidden
Ground Truth runtime use         = forbidden
Landing Window/state machine     = unchanged
dynamic descent/contact          = disabled
NAV_LAND                         = forbidden
automatic Disarm                 = forbidden
```
