# Instantaneous Visual-Flow Current-Anchor Relative-Motion Re-anchoring Diagnosis

## Conclusion

```text
INSTANTANEOUS_VISUAL_FLOW_ABSOLUTE_ORACLE_ALIGNMENT_BIAS_MATERIAL
```

The current-anchor relative-motion branch preserves the measured current KLT/PnP anchor exactly, imports only native-GT frame-pair deck/camera relative motion, remains a strong deck-velocity positive branch, and materially reduces the measured-vs-physical differential discrepancy relative to the absolute physical projection oracle.

Therefore the previously reported measured-vs-physical differential-flow error is materially contaminated by absolute physical projection/oracle alignment bias. The absolute physical endpoint pair is not a sufficiently clean reference for choosing a runtime visual-flow architecture until the offline camera/deck/Board projection alignment is diagnosed.

## Frozen provenance

Plan-only checkpoint:

```text
172daa1 plan visual flow relative motion reanchor diagnosis
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag was generated. Reserved `rigid_body_motion` was not accessed.

## Test-first implementation

The initial targeted test failed because the new re-anchor diagnostic module did not exist. The implementation then added only offline rigid-transform helpers and reused the existing runtime origin, native-GT camera pose, deck pose interpolation, coherent physical C0 camera twist and frozen solver.

Focused unit tests freeze:

- rigid transform composition/inversion;
- deck-relative current-to-previous camera mapping;
- exact current-anchor preservation;
- frozen differential material gate;
- classification precedence.

The implementation does not add a Bag reader, GT convention, runtime subscription or production path.

Targeted regression:

```text
current-anchor re-anchor diagnosis          5/5 PASS
detector-vs-KLT predecessor                 5/5 PASS
endpoint semantics predecessor              4/4 PASS
physical-camera interaction predecessor     4/4 PASS
```

Fresh workspace verification after documentation synchronization:

```text
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON  PASS
colcon test + colcon test-result --verbose                                   560 tests, 0 errors, 0 failures, 0 skipped
git diff --check                                                              PASS
```

## Provenance replay

B0 authoritative replay and aggregate score replay: PASS.

C0 predecessor:

```text
candidate count       = 982
max time mismatch     = 0 s
max velocity mismatch = 3.10e-14 m/s
RMSE/P95/best lag     = 0.1282414207 / 0.2023113677 m/s / 0 s
metric replay         = PASS
```

F0 absolute physical predecessor:

```text
candidate count       = 982
max time mismatch     = 0 s
max velocity mismatch = 0 m/s
RMSE/P95/best lag     = 0.0732238204 / 0.1208305396 m/s / 0 s
metric replay         = PASS
```

Frozen absolute-physical measured differential replay:

```text
endpoint pairs = 15536
RMS/P95        = 0.4999460087 / 0.7730988860 px
replay         = PASS
```

Current measured anchor:

```text
max normalized mismatch = 1.14439e-16
required                 <=1e-12
PASS
```

Thus the new branch starts from exact predecessors and the current KLT/PnP anchor is preserved to machine precision.

## Support

```text
C0 coverage = 100%
F0 coverage = 100%
R0 coverage = 100%
```

All failure counters are zero:

```text
missing image receipt    = 0
missing runtime motion   = 0
missing native GT        = 0
missing deck GT          = 0
nonfinite transform      = 0
physical geometry failure= 0
physical projection fail = 0
re-anchor projection fail= 0
measured endpoint fail   = 0
C0/F0/R0 solve failure   = 0
```

Native-GT empirical frame validation remains PASS.

## Branch definitions

### C0 — measured seed-to-KLT differential

Exact coherent-C0 predecessor.

```text
RMSE             = 0.1282414207 m/s
P95              = 0.2023113677 m/s
best lag         = 0 s
worst-block RMSE = 0.1454353859 m/s
```

### F0 — absolute physical same-corner differential

Uses calibrated Board corner identity independently projected from native-GT deck/camera pose at each endpoint.

```text
RMSE             = 0.0732238204 m/s
P95              = 0.1208305396 m/s
best lag         = 0 s
worst-block RMSE = 0.0878695659 m/s
F0/C0            = 0.570984
C0-F0 decrease   = 0.0550176 m/s
absolute quality = PASS
material recovery= PASS
```

### R0 — current-anchor relative-motion physical differential

The current endpoint is the measured KLT ray and current metric point is the runtime KLT/PnP plane intersection. Only the native-GT frame-pair deck/camera relative transform is used to map this current 3D point back to the previous camera frame.

```text
RMSE             = 0.0636100272 m/s
P95              = 0.1083915152 m/s
best lag         = 0 s
worst-block RMSE = 0.0723930710 m/s
R0/C0            = 0.496018
C0-R0 decrease   = 0.0646314 m/s
absolute quality = PASS
material recovery= PASS
```

R0 is therefore not merely numerically well-defined; it is a stronger positive branch than the absolute physical F0 under the same frozen solver and coherent physical camera twist.

## Differential discrepancy

### Absolute physical F0 reference

Measured minus absolute-physical differential:

```text
normalized RMS/P95/max = 0.00092594 / 0.00143183 / 0.00259767
pixel RMS/P95/max      = 0.499946 / 0.773099 / 1.402578 px
```

### Current-anchor R0 reference

Measured minus re-anchored relative-motion differential:

```text
normalized RMS/P95/max = 0.00072770 / 0.00114133 / 0.00186601
pixel RMS/P95/max      = 0.392912 / 0.616245 / 1.007528 px
```

Frozen material comparison:

```text
R0/F0 differential RMS ratio = 0.785909
F0-R0 RMS decrease            = 0.107034 px
ratio <=0.80                  PASS
absolute decrease>=0.10 px    PASS
```

The re-anchored and absolute physical differentials themselves differ by:

```text
RMS/P95/max = 0.157640 / 0.337356 / 0.907761 px
```

This difference is large enough to materially affect the measured-vs-physical differential diagnosis.

Because R0 keeps the current measurement anchor, its re-anchored previous-vs-measured previous endpoint error equals the R0 differential discrepancy:

```text
RMS/P95/max = 0.392912 / 0.616245 / 1.007528 px
```

## Frozen classification

```text
provenance pass                 = true
source/support pass             = true
F0 absolute positive control    = true
R0 relative-motion model pass   = true
re-anchor differential material = true
```

The pre-registered precedence therefore selects:

```text
INSTANTANEOUS_VISUAL_FLOW_ABSOLUTE_ORACLE_ALIGNMENT_BIAS_MATERIAL
```

## Interpretation

The causal picture changes materially:

1. C0 runtime endpoint semantics are coherent and use the actual measured seed-to-KLT pair.
2. Detector-to-detector replacement does not improve the measured differential, so KLT propagation is not dominant.
3. Absolute native-GT/calibrated-corner projection has approximately `7.5 px RMS` common-mode endpoint offset.
4. Removing that absolute anchor and retaining only physical frame-pair relative motion reduces the measured-vs-physical differential discrepancy by `0.107 px RMS`, enough to pass the frozen material gate.
5. The same re-anchoring improves deck-velocity RMSE from F0 `0.07322` to R0 `0.06361 m/s`.

Therefore the offline absolute projection oracle must be diagnosed before using its endpoint residuals to select or reject runtime image-measurement architectures. This result does not prove the runtime measured differential is already accurate; R0 still differs from measured flow by `0.39291 px RMS`. It proves that at least a material part of the previously attributed `0.49995 px RMS` discrepancy belongs to the absolute oracle/alignment convention rather than to runtime KLT alone.

The next highest-value task is an offline absolute-projection alignment decomposition that isolates camera extrinsic, Board/deck frame/calibration and absolute pose-anchor contributions while preserving the now-qualified current-anchor relative-motion reference.

## Safety boundary

This stage:

- did not access held-out data;
- did not generate a new Bag;
- did not modify production perception, tracking, estimation or control;
- did not tune camera extrinsic or Board calibration;
- did not change KLT/ArUco/PnP parameters;
- did not enable Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
