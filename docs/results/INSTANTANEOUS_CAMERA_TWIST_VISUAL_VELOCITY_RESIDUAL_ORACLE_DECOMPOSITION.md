# Instantaneous Camera-Twist Visual Velocity Residual Oracle Decomposition

## Conclusion

```text
INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_ORACLE_MODEL_INCONSISTENT
```

The frozen B0 runtime source is reproduced exactly, but the all-ideal current-time physical-twist / exact-flow positive control does not satisfy the pre-registered sanity gate. Therefore the planned single-channel dominance classification is not valid and the stage stops at model/time-semantics inconsistency.

## Provenance

Plan commits:

```text
9ab8264 plan instantaneous camera twist residual diagnosis
1de47a7 freeze instantaneous residual oracle construction
```

Only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

was read. Reserved rigid held-out was not accessed. Ground Truth was loaded only after the complete B0 runtime cohort and candidate values were frozen and exact replay passed.

## B0 exact replay

```text
rich origin count                 = 983
authoritative candidate count     = 983
measurement-time max mismatch     = 0.0 s
velocity max mismatch             = 0.0 m/s
B0 RMSE/P95                       = 0.10589398982189309 / 0.1906898839081743 m/s
B0 best lag                       = 0.00 s
B0 worst-block RMSE               = 0.12113978209077894 m/s
```

This reproduces the committed instantaneous source to the frozen `1e-9` tolerance.

## Frozen physical oracle support

Physical camera instantaneous twist used the pre-registered nearest bracketing GT camera poses around the current image time with total span `<=0.025 s`.

Observed bracket statistics:

```text
usable physical-twist origins     = 782 / 983 = 79.5524%
bracket span mean                 = 0.0199437 s
bracket span P95                  = 0.0200000 s
bracket span max                  = 0.0240000 s
physical-twist support failures   = 201
physical-flow failures            = 0
branch solve failures             = 0
```

Because every planned oracle branch depends on the physical camera-twist support, L0/A0/F0/I0 coverage is `79.55%`, below the frozen `>=99%` requirement.

A read-only implementation check on the 782 supported origins found no simple angular-rate sign/scale failure: runtime and physical camera angular-rate magnitude distributions are close, with runtime/physical magnitude medians about `0.469/0.469 rad/s`, direction cosine median `0.9986`, and physical-vs-runtime angular-rate difference median about `0.0379 rad/s`. Thus the observed A0/I0 degradation is not explained by an obvious frame flip.

## Frozen branch scores

| Branch | Meaning | Coverage | RMSE (m/s) | P95 (m/s) | RMSE/B0 | best lag | worst block | Gate |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| B0 | runtime instantaneous twist + measured KLT flow | 100% | 0.105894 | 0.190690 | 1.000 | 0.00 | 0.121140 | baseline |
| L0 | physical camera linear twist only | 79.55% | 0.070974 | 0.141744 | 0.67024 | 0.00 | 0.082671 | FAIL: coverage |
| A0 | physical camera angular twist only | 79.55% | 0.263134 | 0.472245 | 2.48488 | 0.00 | 0.284749 | FAIL |
| F0 | physical same-corner flow only | 79.55% | 0.114158 | 0.213551 | 1.07804 | 0.00 | 0.130082 | FAIL |
| I0 | physical linear + angular twist + physical flow | 79.55% | 0.275372 | 0.497369 | 2.60045 | 0.00 | 0.305987 | sanity FAIL |

L0 is a positive diagnostic trend on the supported subset, but the frozen gate requires coverage `>=99%`; it therefore cannot be promoted to `CAMERA_LINEAR_TWIST_ERROR_DOMINANT`.

## Interpretation

The strongest consistent interpretation is a time-semantics mismatch between the current-time instantaneous camera angular twist and the adjacent-frame trailing image-flow quantity. The image displacement covers the previous-to-current frame interval, whereas A0/I0 inject a physical angular twist evaluated at the current endpoint. The large degradation under A0/I0, despite good physical/runtime angular direction agreement, indicates that the exact current-time angular value is not a valid positive-control replacement for the interval-averaged rotational contribution represented by the optical flow.

This means the current oracle cannot cleanly attribute the remaining B0 error to linear twist, angular twist, or KLT flow in isolation. The planned dominance classification is invalid by its own positive-control precedence.

A new architecture/diagnosis may only proceed after separately freezing an interval-consistent camera-twist formulation that directly matches the frame-pair flow interval without reconstructing historical camera pose. One admissible direction is a causal frame-pair averaged camera twist computed from already-released VehicleOdometry motion samples and inserted directly into the image-motion equation. This must be a separately planned stage; it is not a parameter rescue of the failed current-time instantaneous source.

## Regression closeout

```text
residual-oracle targeted regression = 6/6 PASS
instantaneous predecessor           = 10/10 PASS
fresh full workspace                = 547 tests, 0 errors, 0 failures, 0 skipped
git diff --check                    = PASS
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
