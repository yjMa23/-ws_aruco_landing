# Instantaneous Visual-Flow Detector-vs-KLT Differential-Flow Diagnosis

## Conclusion

```text
INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_NOT_MATERIAL
```

Replacing the current KLT observation with the identity-matched current-frame ArUco subpixel detector corner does not recover the remaining differential-flow or deck-velocity error. The detector-to-detector branch is fully supported but is slightly worse than the frozen seed-to-KLT branch.

Therefore KLT propagation from the previous detector seed to the current frame is not the dominant remaining differential-flow error source. The current KLT observation should remain the preferred measured current endpoint for the next diagnosis.

## Frozen provenance

Plan-only checkpoint:

```text
4da68cb plan detector vs klt differential flow diagnosis
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag was generated. Reserved `rigid_body_motion` was not accessed.

## Test-first implementation and regression

The initial targeted test failed because the new diagnostic module did not exist. The implementation then reused the existing raw-image detector/KLT/PnP path and only retained the already-computed current detector seeds in the offline `OracleOrigin`; no detector, KLT or PnP behavior was changed.

Targeted regression:

```text
detector-vs-KLT differential diagnosis      5/5 PASS
tracked-board oracle predecessor             6/6 PASS
endpoint semantics predecessor               4/4 PASS
endpoint decomposition predecessor           2/2 PASS
```

Fresh workspace verification after documentation synchronization:

```text
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON  PASS
colcon test + colcon test-result --verbose                                   559 tests, 0 errors, 0 failures, 0 skipped
git diff --check                                                              PASS
```

## Provenance replay

Authoritative runtime replay:

```text
rich origins             = 982
runtime candidates       = 982
max measurement-time err = 0 s
max velocity mismatch    = 0 m/s
aggregate RMSE/P95/lag   = exact replay
```

Coherent-C0 predecessor replay:

```text
candidate count       = 982
max time mismatch     = 0 s
max velocity mismatch = 0 m/s
RMSE/P95/best lag     = 0.1282414207 / 0.2023113677 m/s / 0 s
metric replay         = PASS
```

F0 predecessor replay:

```text
candidate count       = 982
max time mismatch     = 0 s
max velocity mismatch = 0 m/s
RMSE/P95/best lag     = 0.0732238204 / 0.1208305396 m/s / 0 s
absolute quality      = PASS
material recovery     = PASS
```

Previous detector seed provenance also replays exactly:

```text
max previous seed/KLT previous pixel mismatch = 0 px
missing identity                               = 0
duplicate identity                             = 0
```

## Detector identity support

Exact `(marker_id, corner_index)` matching gives:

```text
eligible origins          = 982
supported origins         = 982
origin support ratio      = 100%
pooled accepted KLT tracks= 15536
matched detector tracks   = 15536
pooled identity ratio     = 100%
C0/D0/F0 candidate cover  = 100% / 100% / 100%
```

All support failures are zero:

```text
missing current identity  = 0
duplicate current identity= 0
insufficient-track origin = 0
insufficient-marker origin= 0
undistort failure         = 0
physical geometry failure = 0
physical projection fail  = 0
C0/D0/F0 solve failure    = 0
```

Thus the detector branch is fully qualified for causal interpretation.

## Differential-flow comparison

### Frozen C0 — previous detector seed to current KLT

Measured-vs-physical differential error:

```text
normalized RMS/P95/max = 0.00092594 / 0.00143183 / 0.00259767
pixel RMS/P95/max      = 0.499946 / 0.773099 / 1.402578 px
```

### D0 — previous detector seed to current detector corner

Measured-vs-physical differential error:

```text
normalized RMS/P95/max = 0.00103786 / 0.00170950 / 0.00291841
pixel RMS/P95/max      = 0.560377 / 0.923023 / 1.575756 px
```

Relative to KLT:

```text
detector/KLT differential RMS ratio = 1.120875
KLT - detector RMS decrease          = -0.060431 px
```

Both pre-registered differential material requirements fail:

```text
ratio <=0.80             FAIL
absolute decrease>=0.10  FAIL
```

The detector and KLT current observations themselves differ by:

```text
RMS/P95/max = 0.254642 / 0.471812 / 0.825856 px
```

The detector replacement therefore adds differential error rather than removing it.

## Deck-velocity scores

### C0 — seed-to-KLT

```text
RMSE             = 0.1282414207 m/s
P95              = 0.2023113677 m/s
best lag         = 0 s
worst-block RMSE = 0.1454353859 m/s
```

### D0 — detector-to-detector

```text
RMSE             = 0.1325009447 m/s
P95              = 0.2075549837 m/s
best lag         = 0 s
worst-block RMSE = 0.1486440601 m/s
D0/C0 ratio      = 1.0332148846
C0-D0 decrease   = -0.0042595240 m/s
absolute quality = FAIL
material recovery= FAIL
```

Five chronological D0 block RMSE values are:

```text
0.10369 / 0.13770 / 0.14647 / 0.14864 / 0.12062 m/s
```

### F0 — physical differential positive control

```text
RMSE             = 0.0732238204 m/s
P95              = 0.1208305396 m/s
best lag         = 0 s
worst-block RMSE = 0.0878695659 m/s
absolute quality = PASS
material recovery= PASS
```

The positive control remains strong, so the D0 failure is interpretable rather than a model-headroom failure.

## Frozen classification

```text
provenance pass        = true
source support pass    = true
F0 positive control    = true
D0 deck material pass  = false
D0 differential pass   = false
```

The pre-registered classification is therefore:

```text
INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_NOT_MATERIAL
```

## Interpretation

The current KLT endpoint is not the main source of the remaining approximately `0.50 px RMS` differential-flow error. Replacing it with a fresh current-frame ArUco detector corner increases both image differential error and deck-velocity error.

This closes the simple detector-vs-KLT localization route. The next diagnosis must instead address interaction between the measured two-frame differential flow and the camera-motion/current-geometry first-order model. In particular, the remaining error can arise even when individual image observations are locally reasonable if the differential measurement, current metric geometry and camera-motion compensation are not mutually consistent over the frame interval.

No detector/KLT threshold tuning, blending or post-hoc correction is authorized by this result.

## Safety boundary

This stage:

- did not access held-out data;
- did not generate a new Bag;
- did not modify production perception, tracking, estimation or control;
- did not change ArUco/KLT/PnP/rank/condition parameters;
- did not tune gain, bias, lag or smoothing;
- did not enable Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
