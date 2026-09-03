# Offline GT Pose-Origin Alignment Oracle Re-qualification

## Conclusion

```text
OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ABSOLUTE_ORACLE_SUPPORTED_DOWNSTREAM_REQUALIFICATION_LIMITED
```

The fixed offline native-GT pose-origin alignment is strongly supported, and it repairs the absolute Board projection oracle. However, the same corrected pose semantics do not preserve the previously strong frame-pair physical-flow/current-anchor velocity branches. The remaining blocker is therefore downstream consistency between corrected pose-origin geometry and the existing camera-twist/velocity composition, not the absolute z-origin itself.

## Frozen provenance

Plan checkpoint:

```text
757876d plan offline GT pose origin alignment
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag was generated. Reserved rigid held-out data was not accessed.

## Offline alignment contract

The committed project legacy body pose applies the Gazebo-model offset:

```text
uav_body_offset_model = [0, 0, +0.24] m
```

The equivalent FRD body-origin shift used by this offline evaluator is fixed from model/frame semantics, not fitted from image error:

```text
r_OB^B = [0, 0, -0.24] m
p_NB_aligned = p_NO_native + R_NB * r_OB^B
R_NB_aligned = R_NB
```

Native GT velocity/twist is not shifted or re-derived in this stage. Only offline pose geometry receives this correction.

## Provenance replay

All predecessor invariants passed before interpreting aligned results:

```text
runtime origins                         = 982
absolute supported origins              = 982
accepted identities                     = 15536
runtime current semantic max mismatch   = 1.14439e-16
native KLT absolute projection RMS      = 7.5012799095 px
native relative-z RMS                   = 0.2457403324 m
F0 predecessor replay                   = PASS
R0 predecessor replay                   = PASS
native-GT frame validation              = PASS
```

The original strong frame-pair branches replay exactly:

```text
F0 predecessor RMSE/P95/worst = 0.073224 / 0.120831 / 0.087870 m/s
R0 predecessor RMSE/P95/worst = 0.063610 / 0.108392 / 0.072393 m/s
```

## A0 — pose-origin alignment qualification

Unaligned native pose against the project legacy body pose:

```text
position norm mean/RMS/P95/max
= 0.240003 / 0.240003 / 0.240012 / 0.240158 m
```

After applying the fixed `-0.24 m` FRD origin shift:

```text
aligned position norm mean/RMS/P95/max
= 0.0000556 / 0.0001857 / 0.0000900 / 0.002164 m

aligned x RMS = 0.0001086 m
aligned y RMS = 0.0001504 m
aligned z RMS = 0.00000674 m
orientation RMS = 0.0001547 rad
aligned/unaligned norm RMS ratio = 0.0007735
coverage = 982/982 = 100%
```

All frozen A0 gates pass by a large margin. The native pose alignment is therefore semantically equivalent to the existing project body/base-link oracle on this cohort.

## A1 — absolute Board projection re-qualification

Using the corrected offline pose origin and the unchanged production camera extrinsic:

```text
aligned GT vs detector
RMS       = 0.788622 px
P95       = 1.162478 px
worst RMS = 0.793093 px

aligned GT vs KLT
RMS       = 0.787659 px
P95       = 1.158214 px
worst RMS = 0.794191 px
```

Frozen absolute-oracle gates are:

```text
RMS       <= 1.0 px
P95       <= 2.0 px
worst RMS <= 1.5 px
```

All pass.

The unchanged runtime-PnP positive control also remains strong:

```text
RMS/P95/worst = 0.393500 / 0.590704 / 0.402235 px
```

Aligned GT vs runtime PnP relative-pose disagreement is now small:

```text
rotation RMS = 0.003961 rad
translation norm RMS = 0.009546 m
translation x/y/z RMS = 0.005243 / 0.004853 / 0.006331 m
```

Thus the approximately `0.246 m` absolute relative-z bias is removed without tuning camera or Board calibration.

## A2/A3 — downstream frame-pair re-qualification

All candidate coverages remain `982/982 = 100%`, all branch construction/solve failures are zero, and best lag remains `0 s`. Nevertheless, replacing only the native pose-origin geometry with the corrected aligned pose causes both downstream branches to fail the frozen velocity gates:

```text
F0 aligned RMSE/P95/worst
= 0.129212 / 0.205280 / 0.147362 m/s

R0 aligned RMSE/P95/worst
= 0.129463 / 0.205277 / 0.147583 m/s
```

Frozen downstream gates are:

```text
RMSE        <= 0.10 m/s
P95         <= 0.20 m/s
worst block <= 0.12 m/s
coverage    >= 99%
```

Both aligned branches fail accuracy while retaining full support and zero construction failures.

This is an important causal boundary: the corrected absolute pose contract is valid, but a frame-pair oracle that combines corrected point geometry with the existing camera-twist/velocity semantics is not yet self-consistent. The previous native-pose F0/R0 success cannot be retained as a trustworthy physical-flow positive control after the pose-origin correction.

## Interpretation

The project has now separated two issues that were previously entangled:

1. **Absolute pose-origin semantics:** resolved. The fixed model-derived `-0.24 m` FRD shift agrees with the project legacy body pose to sub-millimetre RMS and restores absolute image projection to `<1 px RMS`.
2. **Downstream differential motion consistency:** unresolved. Corrected previous/current physical geometry combined with the existing camera-twist/velocity branch produces approximately `0.129 m/s` velocity RMSE, failing the same frozen quality envelope.

The next task must therefore decompose the downstream inconsistency. The first suspects are the point-velocity reference origin and its angular cross term, the separation between native OdometryPublisher pose origin and native twist reference point, and the interaction between physical endpoint motion and the current camera-twist compensation. No constant image or pose offset should be fitted.

## Verification

Formal design-set scoring completed with:

```text
provenance             = PASS
pose-origin alignment  = PASS
absolute projection    = PASS
downstream F0/R0       = FAIL
```

Repository verification:

```text
offline alignment unit tests        = 5/5 PASS
deck-camera origin predecessor       = 5/5 PASS
absolute projection predecessor      = 5/5 PASS
current-anchor predecessor           = 5/5 PASS
fresh full workspace                 = 563 tests, 0 errors, 0 failures, 0 skipped
git diff --check                     = PASS
```

## Safety boundary

No Ground Truth entered production. No held-out access, new SITL/Bag, camera-extrinsic tuning, Board/deck calibration tuning, production source switch, Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm was enabled.
