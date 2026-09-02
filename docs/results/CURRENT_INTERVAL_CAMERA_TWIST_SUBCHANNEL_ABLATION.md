# Current-vs-Interval Camera-Twist Runtime Subchannel Ablation

## Conclusion

```text
CURRENT_INTERVAL_CAMERA_TWIST_ANGULAR_AVERAGING_DOMINANT
```

The committed frame-pair interval source degrades primarily because averaging camera angular velocity over the previous-to-current image interval is incompatible with the frozen current-geometry first-order image-motion formulation. Timestamp change, camera-rotation anchor change and camera linear-velocity averaging are not material degradations under the pre-registered gate.

## Provenance

Plan checkpoints:

```text
7c670e8 plan current interval camera twist ablation
9ae329a freeze camera twist ablation rotation anchor
36f1f90 freeze single io camera twist ablation provenance
```

Design input only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

The first formal invocation exceeded the tool time limit before any score because it redundantly ran two authoritative evaluators plus a third Bag reconstruction. The single-I/O amendment was committed before any admissible branch score. The later formal run used one common runtime origin/support reconstruction and reproduced the committed B0/I1 scalar references within `1e-9`.

## Runtime provenance

```text
runtime origins                       = 983
runtime components                    = 983
B0/T0/R1/L1/A1/I1 candidates          = 983 each
missing receipt                       = 0
current motion failure                = 0
current twist failure                 = 0
interval support failure              = 0
interval twist failure                = 0
all branch solve failures             = 0
held-out accessed                     = false
```

Reference reproduction:

```text
B0 RMSE/P95                            = 0.1058939898 / 0.1906898839 m/s
B0 best lag                           = 0.00 s
I1 RMSE/P95                            = 0.2191685701 / 0.3649865518 m/s
I1 best lag                           = 0.00 s
provenance pass                        = true
```

## Frozen branches

```text
B0 = current linear + current angular, latest-prior odometry camera anchor, current timestamp
T0 = B0 values/anchor, midpoint timestamp only
R1 = current linear + current angular, current-image runtime camera anchor, midpoint timestamp
L1 = interval linear + current angular, current-image runtime camera anchor, midpoint timestamp
A1 = current linear + interval angular, current-image runtime camera anchor, midpoint timestamp
I1 = interval linear + interval angular, current-image runtime camera anchor, midpoint timestamp
```

Release time remains the current image for all branches.

## Scores

| Branch | RMSE m/s | P95 m/s | Best lag s | Worst block RMSE m/s |
| --- | ---: | ---: | ---: | ---: |
| B0 | 0.105894 | 0.190690 | 0.00 | 0.121140 |
| T0 | 0.105563 | 0.188531 | 0.00 | 0.119179 |
| R1 | 0.105642 | 0.187878 | 0.00 | 0.119295 |
| L1 | 0.106951 | 0.199788 | 0.00 | 0.118844 |
| A1 | 0.206629 | 0.349188 | 0.00 | 0.224348 |
| I1 | 0.219169 | 0.364987 | 0.00 | 0.237541 |

## Material degradation gate

A factor is material only when both are true:

```text
RMSE ratio >= 1.25
RMSE increase >= 0.02 m/s
```

Results:

```text
timestamp T0/B0                         ratio=0.99688, delta=-0.000331 m/s, FAIL
rotation anchor R1/T0                   ratio=1.00074, delta=+0.000079 m/s, FAIL
linear averaging L1/R1                  ratio=1.01240, delta=+0.001310 m/s, FAIL
angular averaging A1/R1                 ratio=1.95593, delta=+0.100987 m/s, PASS
full interval I1/T0                     ratio=2.07618, delta=+0.113605 m/s, PASS
```

Exactly one single factor is material, so the pre-registered classification is `CURRENT_INTERVAL_CAMERA_TWIST_ANGULAR_AVERAGING_DOMINANT`.

## Interpretation

The timestamp-only branch slightly improves B0 and moves the worst block below the frozen `0.12 m/s` stability gate. Switching to the current-image runtime camera rotation anchor is effectively neutral. Averaging camera linear velocity is also nearly neutral and does not explain the interval-source collapse.

The collapse appears when interval-average angular velocity is inserted into the current-geometry first-order optical-flow equation: A1 nearly doubles RMSE relative to R1 and reproduces most of the full I1 degradation. Therefore the frame-pair angular average is closed as a rescue path for this model.

This diagnosis does not make L1 or T0 a qualified source. T0/R1/L1 still remain above the frozen `0.10 m/s` design RMSE gate, so rigid held-out remains locked.

## Next admissible work

The strongest remaining evidence is the earlier physical linear-twist-only oracle, which reached `0.070974/0.141744 m/s` on its supported subset, while current angular compensation should be retained. The next stage should therefore diagnose or construct a higher-quality **causal current-image camera linear-velocity source** without changing the current angular-rate treatment. Before implementing a new source, freeze its exact theory/build and provenance gate in a new committed plan.

## Validation

```text
current ablation regression              = 8/8 PASS
frame-pair interval predecessor          = 11/11 PASS
instantaneous predecessor                = 10/10 PASS
fresh full workspace regression          = 549 tests, 0 errors, 0 failures, 0 skipped
git diff --check                         = PASS
```

## Safety boundary

```text
reserved rigid held-out access          = 0
production source switch                = forbidden
new SITL / seed                         = forbidden
Ground Truth runtime use                = forbidden
Landing Window change                   = forbidden
dynamic descent/contact                 = disabled
NAV_LAND                                = forbidden
automatic Disarm                        = forbidden
```
