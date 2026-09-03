# Corrected-Oracle Runtime Camera-Twist Decomposition

## Conclusion

```text
CORRECTED_CAMERA_TWIST_LINEAR_DOMINANT
```

With measured KLT differential and runtime PnP metric geometry fixed, replacing only runtime camera linear velocity with the corrected physical camera linear velocity reduces horizontal deck-velocity RMSE from:

```text
B0 = 0.105715 m/s
```

to:

```text
L0 = 0.063155 m/s
```

and L0 passes all frozen absolute and material gates. Neither physical angular rate alone nor physical rotation anchor alone provides material recovery.

Therefore the remaining camera-twist blocker is localized to the runtime camera **linear-velocity** subchannel.

## Frozen provenance

Plan checkpoint:

```text
398d87b plan corrected oracle camera twist decomposition
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag was generated. Reserved rigid held-out was not accessed.

Frozen cohort:

```text
origin count = 982
```

All branches have 100% coverage and zero construction/solve failures.

Runtime B0 exact replay:

```text
RMSE             = 0.10571510980393603 m/s
P95              = 0.20997900353908514 m/s
best lag         = -0.05 s
worst-block RMSE = 0.12400356513940498 m/s
```

Fully corrected C0 exact replay of the prior M0 result:

```text
RMSE             = 0.061107049321673455 m/s
P95              = 0.1043212403857938 m/s
best lag         = 0 s
worst-block RMSE = 0.06838898217147261 m/s
```

Reconstructed B0 candidate max velocity mismatch is exactly `0 m/s`. Native-GT frame validation passes.

## Direct camera-twist subchannel errors

Runtime versus corrected physical camera linear velocity, horizontal:

```text
RMS/P95/max = 0.083002 / 0.128994 / 0.238894 m/s
```

Camera angular-rate error:

```text
RMS/P95/max = 0.011579 / 0.022716 / 0.037174 rad/s
```

Camera rotation-anchor error:

```text
RMS/P95/max = 0.019020 / 0.033598 / 0.042212 rad
```

Descriptive magnitude correlations:

```text
linear vs angular  =  0.066
linear vs rotation =  0.310
angular vs rotation= -0.096
```

The linear error is the largest subchannel discrepancy in the units relevant to translational compensation and matches the branch-level attribution.

## Branch scores

### B0 — all runtime

```text
RMSE/P95/worst = 0.105715 / 0.209979 / 0.124004 m/s
lag            = -0.05 s
absolute       = FAIL
material       = FAIL
```

### L0 — corrected physical linear only

```text
RMSE/P95/worst = 0.063155 / 0.134903 / 0.070186 m/s
lag            = 0 s
absolute       = PASS
material       = PASS
```

Relative to B0:

```text
L0/B0 RMSE ≈ 0.597
B0-L0       ≈ 0.04256 m/s
```

Both frozen material gates pass strongly.

### A0 — corrected physical angular only

```text
RMSE/P95/worst = 0.104473 / 0.174326 / 0.122366 m/s
lag            = -0.05 s
absolute       = FAIL
material       = FAIL
```

Angular correction improves P95 but does not materially reduce RMSE and still misses the worst-block gate.

### R0 — corrected physical rotation anchor only

```text
RMSE/P95/worst = 0.104447 / 0.207863 / 0.121173 m/s
lag            = 0 s
absolute       = FAIL
material       = FAIL
```

Rotation anchor alone is not material.

### LA0 — physical linear + angular

```text
RMSE/P95/worst = 0.061855 / 0.105012 / 0.068658 m/s
lag            = 0 s
absolute       = PASS
material       = PASS
```

### LR0 — physical linear + rotation

```text
RMSE/P95/worst = 0.062306 / 0.138241 / 0.069992 m/s
lag            = 0 s
absolute       = PASS
material       = PASS
```

Both pair branches pass because they contain the already-dominant corrected linear subchannel. They do not supersede the single-channel L0 classification.

### AR0 — physical angular + rotation

```text
RMSE/P95/worst = 0.103271 / 0.175863 / 0.119638 m/s
lag            = -0.05 s
absolute       = FAIL
material       = FAIL
```

Without corrected linear velocity, angular+rotation still does not materially recover B0.

### C0 — full corrected camera twist

```text
RMSE/P95/worst = 0.061107 / 0.104321 / 0.068389 m/s
lag            = 0 s
absolute       = PASS
material       = PASS
```

C0 is the expected fully corrected positive control.

## Frozen classification

Single-channel supported recoveries:

```text
L0 = true
A0 = false
R0 = false
```

Classification precedence therefore selects:

```text
CORRECTED_CAMERA_TWIST_LINEAR_DOMINANT
```

## Interpretation

The corrected-oracle causal chain is now:

```text
KLT measurement itself: not dominant
camera angular rate:     not dominant
rotation anchor:         not dominant
camera linear velocity:  dominant
```

The highest-value next task is not a new visual tracker and not an angular/attitude repair. It is a corrected-oracle re-qualification of available **runtime-only current camera linear-velocity sources**.

The existing VehicleOdometry-derived camera linear source and VehicleLocalPosition-derived alternative were previously evaluated against an oracle whose pose/point-velocity reference contract was not yet corrected. Those historical absolute source-accuracy numbers cannot be reused as the final source-selection decision.

The next stage must re-score available recorded runtime linear-velocity sources against the corrected camera point-velocity oracle, then inject each runtime-only candidate into the same measured-KLT branch. Only a candidate passing frozen design accuracy/causality/stability gates may receive a separately planned held-out qualification.

## Verification

```text
new decomposition tests        = 5/5 PASS
corrected re-baseline tests     = 5/5 PASS
native-GT predecessor tests     = 4/4 PASS
fresh full workspace            = 566 tests, 0 errors, 0 failures, 0 skipped
git diff --check               = PASS
```

## Safety boundary

No Ground Truth entered production. No rigid held-out, new SITL/Bag, KLT/ArUco/PnP tuning, production source switch, Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm was enabled.
