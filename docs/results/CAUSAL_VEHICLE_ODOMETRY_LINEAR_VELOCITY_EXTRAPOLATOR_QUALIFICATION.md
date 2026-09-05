# Causal VehicleOdometry Linear-Velocity Extrapolator Qualification Result

## Frozen conclusion

```text
CAUSAL_VEHICLE_ODOMETRY_LINEAR_EXTRAPOLATOR_NOT_SUPPORTED
```

No pre-registered E3/E5/E9 extrapolator improves corrected physical camera-linear source RMSE over the latest-prior H0 baseline. The extrapolators reduce downstream timing lag and P95 somewhat, but they do not satisfy the source-quality gate and remain above the deck worst-block gate.

## Scope

Formal design scoring used only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag was generated, rigid held-out was not accessed, and production code/configuration was not changed.

Plan checkpoint:

```text
docs/plans/CAUSAL_VEHICLE_ODOMETRY_LINEAR_VELOCITY_EXTRAPOLATOR_QUALIFICATION.md
commit 2b4b1f2
```

## Frozen candidates

```text
H0 = latest-prior VehicleOdometry velocity hold
E3 = latest 3 causal samples, linear velocity extrapolation
E5 = latest 5 causal samples, linear velocity extrapolation
E9 = latest 9 causal samples, linear velocity extrapolation
L0 = corrected physical camera-linear positive control
```

E3/E5/E9 use only released VehicleOdometry samples in the same reset segment. A dimensionless normalized time basis is used for numerical conditioning; this is algebraically equivalent to the pre-registered `v=beta0+beta1(t-t0)` fit and does not alter the candidate family.

## Provenance replay

```text
runtime origins                         = 982
missing image receipt                   = 0
missing VehicleOdometry                 = 0
missing native GT                       = 0
native-GT frame validation              = PASS
corrected reference-point qualification = PASS
H0 source/deck replay                   = PASS
L0 corrected positive-control replay    = PASS
H0 reconstructed candidate max mismatch = 0 m/s
```

Frozen H0 replay:

```text
source RMSE/P95 = 0.0830023430 / 0.1289937064 m/s
deck RMSE/P95/worst = 0.1057151098 / 0.2099790035 / 0.1240035651 m/s
best lag = -0.05 s
```

Frozen L0 replay:

```text
deck RMSE/P95/worst = 0.0631551324 / 0.1349026817 / 0.0701861566 m/s
best lag = 0 s
```

## Candidate construction diagnostics

All E3/E5/E9 candidates have:

```text
coverage             = 100%
construction failure = 0
future use           = 0
source-age P95       = 0.0139087262 s
```

### E3

```text
history span mean/RMS/P95/max = 0.019249 / 0.019621 / 0.023999 / 0.024064 s
condition mean/RMS/P95/max    = 3.1348 / 3.1363 / 3.2549 / 3.2569
```

### E5

```text
history span mean/RMS/P95/max = 0.039993 / 0.039994 / 0.040037 / 0.040197 s
condition mean/RMS/P95/max    = 3.5762 / 3.5801 / 3.8990 / 3.9046
```

### E9

```text
history span mean/RMS/P95/max = 0.079993 / 0.079994 / 0.080067 / 0.086966 s
condition mean/RMS/P95/max    = 3.9200 / 3.9210 / 4.0905 / 4.0952
```

The candidate failure is therefore numerical/physical performance, not rank, condition, staleness, reset, or causality support.

## Corrected source scoring

| Branch | Coverage | RMSE m/s | P95 m/s | Source gate |
| --- | ---: | ---: | ---: | --- |
| H0 | 100% | 0.0830023 | 0.1289937 | FAIL (`RMSE>0.08`) |
| E3 | 100% | 0.0835959 | 0.1365121 | FAIL |
| E5 | 100% | 0.0837532 | 0.1360774 | FAIL |
| E9 | 100% | 0.0842333 | 0.1344803 | FAIL |

Every extrapolator increases corrected source RMSE:

```text
E3-H0 = +0.0005936 m/s
E5-H0 = +0.0007508 m/s
E9-H0 = +0.0012309 m/s
```

Thus:

```text
any source RMSE improvement vs H0 = false
selected_candidate = null
```

## Measured-KLT downstream scoring

| Branch | RMSE m/s | P95 m/s | Worst-block m/s | Best lag | Deck gate |
| --- | ---: | ---: | ---: | ---: | --- |
| H0 | 0.1057151 | 0.2099790 | 0.1240036 | -0.05 s | FAIL |
| E3 | 0.1034395 | 0.1985442 | 0.1244448 | 0 s | FAIL |
| E5 | 0.1035633 | 0.1985575 | 0.1246153 | 0 s | FAIL |
| E9 | 0.1040760 | 0.1994606 | 0.1251379 | 0 s | FAIL |
| L0 | 0.0631551 | 0.1349027 | 0.0701862 | 0 s | PASS |

E3/E5/E9 all remove the `-0.05 s` best-lag preference and bring P95 below `0.20 m/s`, but RMSE remains above `0.10 m/s` and worst-block remains above `0.12 m/s`.

The contrast is important: short-history extrapolation changes timing behavior in the expected direction but does not reduce corrected physical source error. Therefore the remaining source error is not explained by a simple latest-prior hold delay alone.

## Interpretation

The current evidence now rules out three easy routes:

```text
VehicleOdometry -> VLP switch       not supported
latest-prior -> linear extrapolation not supported
KLT/detector replacement             already closed
```

The next design question should isolate whether VO and VLP errors are sufficiently independent for causal fusion, and whether same-stream smoothing can reduce the approximately `0.083 m/s` source RMSE without reintroducing timing lag. The next plan should pre-register only a small set of runtime-only fusion/smoothing candidates and score their corrected physical source error before downstream use.

## Formal scoring note

The first frozen invocation exceeded the interactive tool execution window before emitting output. No score was produced. The evaluator was then optimized to select the maximum causal history once per image and slice E3/E5/E9 from that same frozen history; candidate definitions, gates, data, and scoring mathematics were unchanged. The successful formal rerun produced the values above.

## Verification status

The original five unit checks passed. An added invalid-angular-rate regression first failed, then passed after the common sample validity gate was corrected. E3/E5 history selection now remains independent of E9 availability after reset. A chained tie regression also reproduced a selection-order bug: the shortest history must be chosen within `1e-6 m/s` of the global minimum, not successive pairwise ties. Selection now uses that global minimum. Reapplying final selection/classification to the saved scores reproduces the frozen null selection and negative result. Seven targeted checks pass; the test executable is registered in CMake and included in the full workspace run.

A fresh isolated build of all three packages passed; `colcon test-result --verbose` reports **568 tests, 0 errors, 0 failures, 0 skipped**. No production algorithm or dependency changed. Compiler warnings in existing code remain outside this change.

After these fixes, the design-only evaluator was rerun on the identical Bag. The complete parsed JSON equals the earlier scoring output, including all provenance, source/deck scores and classifications. The checked-in [structured result](CAUSAL_VEHICLE_ODOMETRY_LINEAR_VELOCITY_EXTRAPOLATOR_QUALIFICATION.json) preserves that output. Reproduction commands are in [Operations](../guides/OPERATIONS.md#相机线速度外推离线资格化).

## Safety boundary

This result does not authorize held-out access or a production estimator. Ground Truth remains offline-only. Landing Window authority, dynamic descent/contact, `NAV_LAND`, and automatic Disarm remain locked.
