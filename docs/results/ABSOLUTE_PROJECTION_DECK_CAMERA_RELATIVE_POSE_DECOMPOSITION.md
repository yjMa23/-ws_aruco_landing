# Absolute Projection Deck-Camera Relative-Pose Decomposition

## Conclusion

```text
ABSOLUTE_PROJECTION_RELATIVE_TRANSLATION_DOMINANT
```

The frozen native-GT absolute projection bias is dominated by the deck-to-camera relative translation, not relative rotation. Replacing only the relative translation with the runtime PnP translation reduces detector reprojection RMS from about `7.50 px` to `0.409 px`, while replacing only relative rotation leaves the error unchanged at about `7.52 px`.

## Frozen provenance

Plan-only checkpoint:

```text
d799f0e plan absolute projection relative pose decomposition
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag was generated. Reserved `rigid_body_motion` was not accessed.

## Provenance and support

```text
origins                                = 982/982
accepted identities                    = 15536
current detector identity support      = 100%
runtime-current semantic max mismatch  = 1.14439e-16 normalized
native-GT frame validation             = PASS
G0 KLT physical replay RMS             = 7.5012799095 px
expected predecessor RMS               = 7.5012799095 px
```

The predecessor absolute physical projection is therefore replayed before decomposition.

## Relative-pose difference

Native-GT-derived and runtime PnP deck-to-camera relative poses differ by:

```text
rotation-angle RMS/P95/max = 0.003961 / 0.006382 / 0.020824 rad
translation norm RMS/P95/max = 0.245844 / 0.249261 / 0.266527 m
```

Absolute translation-component RMS values are:

```text
x = 0.005243 m
y = 0.004853 m
z = 0.245740 m
```

Thus almost all relative-translation disagreement lies in the camera/deck relative-z component.

## Detector-corner projection branches

### G0 — native-GT rotation + native-GT translation

```text
RMS/P95/max = 7.50152 / 13.05737 / 27.94228 px
worst-block RMS = 10.39179 px
```

### R0 — runtime PnP rotation + native-GT translation

```text
RMS/P95/max = 7.52137 / 13.09965 / 28.12512 px
worst-block RMS = 10.46641 px
material recovery = FAIL
```

Replacing relative rotation alone does not recover the absolute projection.

### T0 — native-GT rotation + runtime PnP translation

```text
RMS/P95/max = 0.40894 / 0.60768 / 1.49740 px
worst-block RMS = 0.43439 px
T0/G0 ratio = 0.05451
G0-T0 decrease = 7.09259 px
material recovery = PASS
```

Translation-only substitution almost completely restores projection consistency.

### P0 — runtime PnP rotation + runtime PnP translation

```text
RMS/P95/max = 0.39350 / 0.59070 / 0.90516 px
worst-block RMS = 0.40223 px
positive control = PASS
```

P0 satisfies all frozen positive-control gates.

## Classification

```text
R0 material recovery = false
T0 material recovery = true
P0 positive control  = true
```

Therefore the pre-registered classification is:

```text
ABSOLUTE_PROJECTION_RELATIVE_TRANSLATION_DOMINANT
```

## Interpretation

The approximately `7.5 px RMS` absolute native-GT projection bias is not explained by relative rotation. It is almost entirely removed when the runtime PnP deck-to-camera translation is used while retaining the native-GT relative rotation.

The relative-translation discrepancy is itself almost purely along relative z: approximately `0.246 m RMS`, versus only about `5 mm` in x/y. The next highest-value diagnosis must therefore audit the **deck/camera relative-z origin contract**: camera optical origin / camera lever arm, deck reference origin, Board plane/marker z reference and any simulator/model origin offsets. No numerical calibration repair is authorized yet.

## Verification

```text
absolute relative-pose decomposition unit tests = 5/5 PASS
current-anchor predecessor tests                = 5/5 PASS
detector-vs-KLT predecessor tests               = 5/5 PASS
endpoint-semantics predecessor tests            = 4/4 PASS
fresh full workspace                            = 561 tests, 0 errors, 0 failures, 0 skipped
git diff --check                                = PASS
```

## Safety boundary

This stage did not access held-out data, generate a new Bag, modify production perception/control, tune camera extrinsics or Board calibration, switch production sources, or unlock Landing Window, dynamic descent/contact, `NAV_LAND` or automatic Disarm.
