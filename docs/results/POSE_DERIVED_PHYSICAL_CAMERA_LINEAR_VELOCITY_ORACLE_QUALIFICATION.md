# Pose-Derived Physical Camera Linear-Velocity Oracle Qualification

## Conclusion

```text
POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_NOT_SUPPORTED
```

The fixed five-pose quadratic derivative is numerically strong and reaches full visual-origin coverage, but the pre-registered independent 25 ms chord common-coverage gate fails. By the frozen stop rule, the oracle is not promoted and runtime VehicleOdometry/VLP accuracy remains unscored.

## Provenance

```text
640554a plan pose derived camera velocity oracle
d4fd481 define pose derived camera velocity oracle
693808d plan pose derived camera velocity qualification
```

Formal design input only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Reserved rigid held-out was not accessed. The evaluator has no held-out argument and does not score runtime velocity sources.

## Frozen estimator

```text
physical signal                    = camera position from UAV GT pose + frozen T_BC
support samples                    = 5
minimum strictly before / after    = 2 / 2
polynomial order                   = 2
weights / regularization           = none / none
max full support span              = 100 ms
max sample distance to query       = 60 ms
measurement time                   = current visual image time
```

Recorded zero UAV GT twist is not used.

## Formal source coverage

```text
visual origins                     = 983
oracle candidates                  = 983
oracle coverage                    = 100%
finite velocity coverage           = 100%
support / fit / nonfinite failure  = 0 / 0 / 0
```

Physical camera-pose source:

```text
raw GT pose count                  = 2362
invalid count                      = 0
approx rate                        = 50 Hz
sample period P50/P95/max          = 20 / 20 / 24 ms
```

## Five-pose support

```text
support span mean                  = 79.882 ms
support span P50/P95/max           = 80 / 80 / 84 ms
max query-distance P50/P95/max     = 44 / 48 / 52 ms
```

All frozen support gates pass.

## Quadratic fit sanity

Pooled physical camera-position residual:

```text
count                              = 4915
mean                               = 0.0346 mm
RMSE                               = 0.1744 mm
P95                                = 0.0359 mm
max                                = 3.2641 mm
```

Frozen residual gates:

```text
P95 <= 5 mm                        PASS
max <= 15 mm                       PASS
```

## Independent <=25 ms chord sanity

The nearest strict before/after physical camera-position chord was available for:

```text
782 / 983 origins = 79.5524%
```

Chord span:

```text
P50/P95/max                        = 20 / 20 / 24 ms
```

On those 782 common origins, quadratic-vs-chord horizontal velocity error is:

```text
RMSE                               = 0.028317 m/s
P95                                = 0.014561 m/s
worst chronological block RMSE     = 0.057316 m/s
5 chronological blocks             = 5/5
```

Thus the local derivative agreement is strong wherever the independent chord exists. However the pre-registered common-coverage requirement was `>=95%`, and the actual value is only `79.5524%`.

## Frozen gate table

| Gate | Result |
| --- | --- |
| oracle coverage >=99% | PASS |
| finite velocity coverage =100% | PASS |
| support P95 <=90 ms | PASS |
| support max <=100 ms | PASS |
| fit residual P95 <=5 mm | PASS |
| fit residual max <=15 mm | PASS |
| quad-vs-chord RMSE <=0.10 m/s | PASS |
| quad-vs-chord P95 <=0.20 m/s | PASS |
| chord common coverage >=95% | **FAIL** (`79.5524%`) |
| chronological blocks =5/5 | PASS |
| worst block RMSE <=0.12 m/s | PASS |

No gate is relaxed after seeing the design result.

## Interpretation

The five-pose quadratic derivative itself has substantial evidence of numerical quality: full oracle coverage, tiny position-fit residual, and excellent agreement with the strict local chord wherever that chord is available. The formal failure is specifically the independent-sanity **coverage contract**, not a derivative accuracy threshold.

Nevertheless the frozen stage decision is NOT_SUPPORTED. Runtime source scoring is forbidden in this stage and no VehicleOdometry/VLP conclusion is drawn.

## Next admissible direction

Per the pre-registered stop rule, define a new Ground Truth velocity capture contract rather than changing the derivative/chord gate after scoring. The new contract should record an explicit physical UAV/camera twist or another simulator-native velocity source with known frame semantics and >=99% visual-origin coverage, then qualify that capture before using it to compare runtime sources.

## Validation

```text
targeted oracle regression         = 11/11 PASS
predecessor audit regression       = 9/9 PASS
fresh workspace regression         = 551 tests, 0 errors, 0 failures, 0 skipped
git diff --check                   = PASS
```

## Safety boundary

```text
runtime source accuracy scored     = false
reserved rigid held-out access     = 0
production source switch           = forbidden
new SITL in this stage              = forbidden
Landing Window change              = forbidden
dynamic descent/contact             = disabled
NAV_LAND                            = forbidden
automatic Disarm                    = forbidden
```
