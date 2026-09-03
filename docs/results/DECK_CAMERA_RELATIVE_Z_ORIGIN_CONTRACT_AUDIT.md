# Deck-Camera Relative-Z Origin Contract Audit

## Conclusion

```text
DECK_CAMERA_RELATIVE_Z_UAV_BODY_ORIGIN_MISMATCH_DOMINANT
```

The approximately `0.246 m` native-GT-vs-runtime-PnP deck-camera relative-z discrepancy is dominated by the UAV pose-origin contract. The native simulator GT odometry pose and the project legacy UAV GT body pose differ by approximately `0.238 m` in NED z on the same 982-origin cohort. Replacing the native UAV pose with the legacy project body pose reduces relative-z error against runtime PnP from `0.245740 m RMS` to `0.006296 m RMS`.

## Frozen provenance

Plan-only checkpoint:

```text
a234c9e plan deck camera relative z origin audit
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag was generated. Reserved held-out data was not accessed.

## Static source/config/model contracts

All frozen contract assertions passed:

```text
production camera extrinsic z lever arm = 0.14 m
legacy UAV body offset model            = 0.24 m
marine vessel->landing_deck z offset    = 1.8 m
landing_deck attached to vessel_body    = true
far Board marker plane z                = 0.002 m
```

`/simulation/deck/ground_truth_raw` is not recorded in this Bag, so no unrecorded raw deck pose was reconstructed.

## Support and predecessor replay

```text
runtime origins                = 982
supported origins              = 982
coverage                       = 100%
native-GT empirical frame gate = PASS
native relative-z RMS replay   = 0.2457403324 m
expected predecessor           = 0.2457403324 m
```

The predecessor relative-z discrepancy therefore replays exactly before source attribution.

## Native vs legacy UAV pose origin

Body-position difference `native - legacy`:

```text
x RMS/P95/max = 0.02138 / 0.03956 / 0.05055 m
y RMS/P95/max = 0.02049 / 0.03946 / 0.06923 m
z RMS/P95/max = 0.23817 / 0.23993 / 0.24000 m
z mean        = 0.23816 m
```

Body-orientation disagreement is tiny:

```text
RMS = 0.000155 rad
P95 = 0.000178 rad
```

After applying the same frozen production camera extrinsic, the camera-origin difference remains essentially identical in z:

```text
camera z RMS/P95/max = 0.23817 / 0.23993 / 0.24000 m
```

This is the expected signature of a pose-origin offset rather than an attitude or camera-extrinsic rotation issue.

## Relative-z error against runtime PnP

Using native simulator GT odometry as UAV body pose:

```text
mean = -0.245725 m
RMS  =  0.245740 m
P95  =  0.249119 m
max  =  0.265929 m
```

Using the project legacy UAV GT body pose with the same camera extrinsic and deck GT:

```text
mean = -0.005683 m
RMS  =  0.006296 m
P95  =  0.009095 m
max  =  0.025941 m
```

Frozen UAV-origin material gates all pass:

```text
native-vs-legacy body z RMS >=0.20 m               PASS
legacy/native relative-z RMS ratio <=0.25           PASS
native-relative-z decrease >=0.15 m                 PASS
```

## Board-plane contribution

The fixed far-Board plane `z=0.002 m` contributes in camera-relative z:

```text
RMS = 0.001978 m
P95 = 0.001999 m
max = 0.002000 m
```

Frozen material threshold is `>=0.05 m`, so Board-plane attribution is strongly FAIL.

## Interpretation

The native simulator GT odometry stream is useful for velocity/twist validation, but its recorded pose origin is not numerically equivalent to the project legacy `base_link` body pose contract used by the camera extrinsic and visual relative-pose chain. The approximately `0.24 m` discrepancy matches the project `uav_body_offset_model` scale and explains essentially all of the prior `0.246 m` relative-z projection bias.

This stage does **not** authorize changing production camera extrinsics or Board calibration. The next task is to document and implement an **offline GT pose-origin alignment contract** for oracle evaluation, then re-qualify the absolute physical projection and downstream differential-flow oracle using the corrected body-origin semantics. Native GT velocity/twist qualification remains a separate validated use case and must not be conflated with pose-origin semantics.

## Verification

```text
relative-z origin audit tests          = 5/5 PASS
absolute projection predecessor tests  = 5/5 PASS
simulator GT contract tests            = 9/9 PASS
fresh full workspace                   = 562 tests, 0 errors, 0 failures, 0 skipped
git diff --check                       = PASS
```

## Safety boundary

No Ground Truth entered production. No held-out data, new SITL/Bag, calibration tuning, production source switch, Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm was enabled.
