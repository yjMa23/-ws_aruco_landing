# Corrected Physical-Flow Measured Differential Re-baseline

## Conclusion

```text
CORRECTED_PHYSICAL_FLOW_KLT_MEASUREMENT_NOT_DOMINANT
```

Using the corrected authoritative offline oracle, the previous conclusion that measured KLT differential flow was the dominant blocker no longer holds.

On the same 982-origin design cohort, corrected physical P0 scores:

```text
RMSE/P95/worst = 0.059452 / 0.105579 / 0.068219 m/s
```

while the same measured seed-to-KLT differential with corrected physical camera twist, M0, scores:

```text
RMSE/P95/worst = 0.061107 / 0.104321 / 0.068389 m/s
```

The RMSE increase from physical P0 to measured KLT M0 is only `0.001655 m/s`, far below the frozen `0.02 m/s` material gate. The old measured-flow attribution was therefore materially contaminated by the earlier pose/twist reference-point inconsistency.

Detector-to-detector is not a rescue. Diagnostic D0 degrades to `0.067325 m/s RMSE`, and runtime-only RD0 degrades from B0 `0.105715 m/s` to `0.109274 m/s`, while also failing the absolute runtime accuracy gates.

## Frozen provenance

Plan checkpoint:

```text
6b59656 plan corrected physical flow measured differential rebaseline
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag was generated. Reserved rigid held-out was not accessed.

Frozen cohort:

```text
origins    = 982/982
identities = 15536/15536
```

All current detector identities matched accepted tracks exactly by `(marker_id, corner_index)`.

## Predecessor replay

Corrected physical controls replay exactly:

```text
P0 corrected F0 RMSE/P95 = 0.05945189295361377 / 0.10557927329160083 m/s
R0 corrected RMSE/P95    = 0.05943049215684219 / 0.10518273814175351 m/s
```

Aligned absolute detector projection also replays:

```text
RMS = 0.7886220059568877 px
```

Runtime B0 replays the historical 982-origin result within the documented `1e-6` tolerance:

```text
RMSE             = 0.1057151098 m/s
P95              = 0.2099790035 m/s
best lag         = -0.05 s
worst-block RMSE = 0.1240035651 m/s
```

Native-GT frame validation passes. Provenance therefore passes before interpreting the new branches.

## Corrected differential statistics

Measured KLT minus corrected physical differential:

```text
pixel RMS/P95/max = 0.110091 / 0.235591 / 0.530475 px
```

Detector minus corrected physical differential:

```text
pixel RMS/P95/max = 0.281146 / 0.492671 / 0.868445 px
```

The corrected KLT differential discrepancy is much smaller than the previous uncorrected-oracle result of approximately `0.500 px RMS`. Detector-to-detector remains worse than KLT.

## Branch scores

### P0 — corrected physical positive control

```text
coverage = 100%
RMSE     = 0.0594519 m/s
P95      = 0.1055793 m/s
worst    = 0.0682187 m/s
lag      = 0 s
```

All absolute gates pass.

### R0 — corrected current-anchor physical reference

```text
coverage = 100%
RMSE     = 0.0594305 m/s
P95      = 0.1051827 m/s
worst    = 0.0681579 m/s
lag      = 0 s
```

This exact replay confirms the corrected physical reference remains coherent.

### M0 — measured KLT differential + corrected camera twist

```text
coverage = 100%
RMSE     = 0.0611070 m/s
P95      = 0.1043212 m/s
worst    = 0.0683890 m/s
lag      = 0 s
```

Frozen KLT-material condition requires:

```text
P0/M0 <= 0.80
M0-P0 >= 0.02 m/s
```

Actual values are approximately:

```text
P0/M0 = 0.973
M0-P0 = 0.001655 m/s
```

Both material conditions fail strongly.

### D0 — detector differential + corrected camera twist

```text
coverage = 100%
RMSE     = 0.0673248 m/s
P95      = 0.1145986 m/s
worst    = 0.0724329 m/s
lag      = 0 s
```

D0 is worse than M0 and does not satisfy the detector material-improvement gate.

### B0 — existing runtime KLT baseline

```text
coverage = 100%
RMSE     = 0.1057151 m/s
P95      = 0.2099790 m/s
worst    = 0.1240036 m/s
lag      = -0.05 s
```

B0 remains just outside the frozen runtime envelope in RMSE, P95, and worst-block stability.

### RD0 — runtime detector candidate

```text
coverage = 100%
RMSE     = 0.1092742 m/s
P95      = 0.2132662 m/s
worst    = 0.1299387 m/s
lag      = -0.05 s
```

RD0 is worse than B0 and fails the frozen absolute runtime gates. It is not eligible for held-out qualification.

## Material attribution

```text
KLT measurement material                         = false
detector diagnostic improvement                  = false
detector runtime improvement                     = false
RD0 runtime eligible                             = false
```

The classification precedence therefore selects:

```text
CORRECTED_PHYSICAL_FLOW_KLT_MEASUREMENT_NOT_DOMINANT
```

## Interpretation

The corrected oracle changes the causal diagnosis substantially.

The measured KLT flow itself has enough design-set headroom when paired with the corrected physical camera twist: M0 is only about `1.7 mm/s` worse in RMSE than the fully physical P0. Therefore further KLT-threshold tuning or detector replacement is not the highest-value direction.

The remaining gap is now the difference between:

```text
M0 measured KLT + corrected physical camera twist = 0.061107 m/s
B0 measured KLT + runtime camera twist             = 0.105715 m/s
```

with the visual measurement and runtime metric geometry otherwise held in the same family. This moves the next causal question back to runtime camera ego-motion/twist, but now under the corrected pose-origin and point-velocity contract. Historical camera-twist conclusions derived before that correction must be re-baselined rather than reused unchanged.

The next task is therefore a corrected-oracle runtime camera-twist decomposition that holds the measured KLT differential fixed and separates runtime camera linear velocity, angular rate, attitude/rotation anchor, and their interactions against the corrected physical camera twist.

## Verification

```text
new re-baseline tests             = 5/5 PASS
corrected reference-point tests   = 5/5 PASS
detector-vs-KLT predecessor tests = 5/5 PASS
offline alignment tests           = 5/5 PASS
fresh full workspace              = 565 tests, 0 errors, 0 failures, 0 skipped
git diff --check                  = PASS
```

## Safety boundary

No Ground Truth entered production. No rigid held-out, new SITL/Bag, KLT/ArUco/PnP tuning, production source switch, Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm was enabled.
