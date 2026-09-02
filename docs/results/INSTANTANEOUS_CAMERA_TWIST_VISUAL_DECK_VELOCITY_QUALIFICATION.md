# Instantaneous Camera-Twist Visual Deck-Velocity Qualification

## Conclusion

```text
INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED
```

The frozen instantaneous camera-twist formulation materially improves the predecessor tracked visual source but does not clear every pre-registered design gate. The design episode therefore stops here; reserved rigid held-out promotion remains forbidden.

## Provenance

Theory/build checkpoint:

```text
2d952f9 define instantaneous camera twist visual velocity
```

Implementation/qualification plan:

```text
1e91654 plan instantaneous camera twist qualification
```

Design input only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

No new SITL/Bag or production source/config change was made.

## Runtime source contract

The candidate never reconstructs a historical camera pose. It uses current Board metric geometry + adjacent KLT flow and one latest-prior VehicleOdometry record for body attitude, NED velocity and body-FRD angular rate.

Observed provenance:

```text
eligible origins                         = 983
candidate origins                        = 983
candidate coverage                       = 100%
future image / odometry usage            = 0 / 0
future receipt / sample-time usage       = 0 / 0
motion sample age mean                   = 0.005672 s
motion sample age P95                    = 0.013942 s
motion sample age max                    = 0.014597 s < 0.024 s
missing image receipt                    = 0
motion sample failure                    = 0
camera-twist construction failure        = 0
twist solve failure                      = 0
pixel residual failure                   = 0
nonfinite output                         = 0
mapped VehicleOdometry motion samples    = 4600
invalid quaternion                       = 0
```

Thus the failure is not a coverage, causality, stale-source or numerical-conditioning failure.

## Frozen performance

```text
horizontal velocity RMSE                 = 0.1058939898 m/s
horizontal velocity P95                  = 0.1906898839 m/s
best lag                                 = 0.00 s
pixel-equivalent residual P95            = 0.223767 px
5-block RMSE                             = 0.121140 / 0.113997 / 0.089162 / 0.105921 / 0.096011 m/s
worst-block RMSE                         = 0.1211397821 m/s
```

Frozen gates:

| Gate | Requirement | Result |
| --- | --- | --- |
| coverage | >=99% | PASS |
| future receipt/sample use | 0 | PASS |
| all motion age | <=0.024 s | PASS |
| RMSE | <=0.10 m/s | **FAIL** (`0.105894`) |
| P95 | <=0.20 m/s | PASS (`0.190690`) |
| abs(best lag) | <=0.05 s | PASS (`0`) |
| pixel residual P95 | <=2 px | PASS |
| chronological blocks | 5/5 | PASS |
| worst-block RMSE | <=0.12 m/s | **FAIL** (`0.121140`) |

The result is close to the fixed limits but the gates are pre-registered. They are not rounded or relaxed after observing the score.

## Comparison with predecessor

The direct instantaneous-twist architecture is substantially better than both closed historical-camera-motion paths:

```text
original tracked KLT source RMSE         = 0.172329 m/s
coherent SE(3) interval source RMSE       = 0.217277 m/s
instantaneous camera-twist RMSE           = 0.105894 m/s
```

It also removes the predecessor `+0.10 s` best-lag issue: best lag is now `0.00 s`.

This is positive architecture evidence, but not enough to authorize held-out access or production promotion.

## Stop rule

Do not rescue this exact design by:

- relaxing `0.10 m/s` or `0.12 m/s` gates;
- changing current-image timestamp semantics after scoring;
- tuning 24 ms motion age;
- gain/bias fitting VehicleOdometry twist;
- changing KLT/PnP/rank/condition thresholds;
- smoothing the output on the same design episode.

The next admissible step is a separately planned offline residual oracle decomposition. It should keep the frozen candidate/visual model and independently replace camera linear twist, camera angular twist and/or visual relative-flow information with physical oracle quantities to identify the remaining error channel before another architecture is proposed.

## Regression closeout

```text
targeted instantaneous regression = 10/10 PASS
tracked-velocity predecessor       = 12/12 PASS
fresh full workspace               = 546 tests, 0 errors, 0 failures, 0 skipped
git diff --check                   = PASS
```

## Safety boundary

```text
reserved rigid held-out access    = 0
production source switch          = forbidden
new SITL / seed                    = forbidden
Ground Truth runtime use          = forbidden
Landing Window change             = forbidden
dynamic descent/contact           = disabled
NAV_LAND                           = forbidden
automatic Disarm                  = forbidden
```
