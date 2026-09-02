# Tracked Board Optical-Flow Deck-Velocity Error-Source Oracle Decomposition

## Conclusion

```text
TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_ERROR_DOMINANT
```

The frozen tracked Board optical-flow source fails design velocity accuracy, but the offline oracle decomposition shows that the dominant recoverable error is the runtime camera-motion compensation channel rather than raw KLT correspondence, current Board metric geometry, or the first-order midpoint rigid-twist model itself.

This is an offline diagnosis only. It does not authorize Ground Truth, a production source switch, Landing Window changes, dynamic descent, contact, `NAV_LAND`, or automatic Disarm.

## Provenance and data boundary

Plan commit:

```text
69a4626 plan tracked optical flow velocity error source diagnosis
```

Only the frozen design episode was read:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Reserved rigid held-out data was not accessed.

Ground Truth was loaded only after authoritative B0 runtime candidate/source generation and after the rich runtime replay was checked against the committed B0 candidate sequence.

## B0 provenance replay

The committed baseline was reproduced on exactly the expected cohort:

```text
origin count                         = 983
authoritative candidate count        = 983
max measurement-time mismatch        = 0.0 s
max candidate-velocity mismatch      = 0.0 m/s
horizontal RMSE                      = 0.17232922190618263 m/s
horizontal P95                       = 0.2999514589865171 m/s
best lag                             = +0.10 s
worst 5-block RMSE                   = 0.18542490963034516 m/s
```

The frozen provenance gate therefore PASSes.

## Oracle branches

All branches preserve the B0 origin/track identity cohort and unchanged first-order midpoint 6-state twist solve.

| Branch | Replacement | RMSE (m/s) | P95 (m/s) | RMSE/B0 | best lag (s) | worst block RMSE (m/s) | Material gate |
| --- | --- | ---: | ---: | ---: | ---: | ---: | --- |
| B0 | Runtime tracked corners + runtime camera + current PnP | 0.172329 | 0.299951 | 1.0000 | +0.10 | 0.185425 | baseline FAIL |
| T0 | Exact physical previous same-corner observation, B0 runtime camera/current geometry retained | 0.265412 | 0.454635 | 1.5401 | +0.10 | 0.279063 | FAIL |
| C0 | Physical GT previous/current camera motion, raw correspondence/current relative PnP geometry retained | 0.036964 | 0.052177 | 0.2145 | 0.00 | 0.052569 | PASS |
| P0 | Physical current Board geometry/origin re-anchored into the B0 runtime camera/local-NED frame | 0.282341 | 0.474558 | 1.6384 | +0.10 | 0.298189 | FAIL |
| M0 | Physical Board geometry + exact physical correspondence + physical GT camera through unchanged model | 0.013319 | 0.021359 | 0.0773 | 0.00 | 0.015514 | sanity PASS |

All branches retained `983/983=100%` coverage relative to B0, with zero oracle support/construction failures in the final scoring run.

## M0 model/time-semantics sanity

M0 passes the pre-registered positive-control gate:

```text
RMSE                              = 0.0133194 <= 0.03 m/s
P95                               = 0.0213592 <= 0.06 m/s
abs(best lag)                     = 0.00 <= 0.05 s
```

Therefore the short two-sample first-order midpoint rigid-motion model has sufficient physical headroom on this design cohort. The B0 failure must not be attributed to model/time semantics alone.

## Single-channel classification

The material-recovery gate requires:

```text
coverage vs B0                    >= 99%
RMSE / B0                         <= 0.70
P95                               <= B0 P95
abs(best lag)                     <= 0.05 s
worst block RMSE                  <= 0.12 m/s
```

Only C0 passes all gates:

```text
coverage                           = 100%
RMSE/B0                            = 0.214494
P95                                = 0.052177 m/s
best lag                           = 0.00 s
worst block RMSE                   = 0.052569 m/s
```

T0 and P0 do not recover the source and instead worsen error. Therefore the frozen strict-precedence conclusion is:

```text
TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_ERROR_DOMINANT
```

## P0 implementation correction

The first P0 implementation directly combined Gazebo GT absolute local-NED position with PX4 local-NED absolute position. Those local frames do not share an authorized absolute origin, producing a physically meaningless very large velocity result.

That intermediate score was rejected and never used for classification. A deterministic regression was added first, then P0 was corrected to preserve only camera-relative physical Board geometry and re-anchor it into the B0 runtime local-NED camera frame. The corrected P0 result above is the only accepted P0 result.

This correction changed no frozen gates, B0 candidates, T0/C0/M0 definitions, Bag, or production code.

## Implication for next work

The highest-value next diagnosis is not another visual correspondence or Board-geometry estimator. It is a camera-motion subchannel decomposition that separates at least:

```text
runtime camera translation history
runtime camera attitude/relative-rotation history
```

The next stage must determine which subchannel reproduces the C0 recovery before any runtime replacement architecture is proposed. Existing evidence from earlier CA endpoint work already suggests camera attitude/history can be important, but this exact two-frame optical-flow architecture must be diagnosed independently rather than inheriting that conclusion.

## Regression

```text
oracle targeted regression             = 6/6 PASS
tracked-velocity predecessor regression = 12/12 PASS
fresh full-workspace regression         = 543 tests, 0 errors, 0 failures, 0 skipped
git diff --check                        = PASS
```

## Safety boundary

Still forbidden:

```text
Ground Truth in runtime candidate/controller        = forbidden
production source switch                            = forbidden
Landing Window threshold/dwell change               = forbidden
new SITL / new seed                                  = forbidden
dynamic relative/final descent                      = disabled
contact                                              = disabled
NAV_LAND                                             = forbidden
automatic Disarm                                     = forbidden
```
