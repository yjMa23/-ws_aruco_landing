# Corrected-Oracle Runtime Camera Linear-Velocity Source Re-qualification Result

## Frozen conclusion

```text
CORRECTED_CAMERA_LINEAR_RECORDED_RUNTIME_SOURCES_LIMITED
```

The qualified corrected camera-linear oracle confirms the previous decomposition: camera linear velocity is the dominant remaining runtime subchannel, but neither currently recorded runtime source is sufficiently accurate on the frozen design cohort.

## Scope

Formal scoring used only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag was generated, rigid held-out was not accessed, and production source/configuration was not changed.

The stage followed plan:

```text
docs/plans/CORRECTED_ORACLE_RUNTIME_CAMERA_LINEAR_VELOCITY_SOURCE_REQUALIFICATION.md
commit 130a349
```

## Frozen physical reference

The corrected physical camera point velocity is:

```text
v_C^N = v_O^N + R_NB (omega_B x r_OC^B)
r_OC^B = [0, 0, -0.10] m
```

The model-origin/body/camera reference-point qualification remains PASS.

## Provenance

```text
runtime origins                     = 982
missing image receipt               = 0
missing VehicleOdometry             = 0
missing VehicleLocalPosition        = 0
missing native GT                   = 0
VLP mapper coverage                 = 100%
native-GT frame validation          = PASS
corrected reference-point gate      = PASS
VO0 predecessor replay              = PASS
L0 corrected positive-control replay= PASS
runtime camera-velocity replay max  = 0 m/s
```

Frozen predecessor replay:

```text
VO0 RMSE/P95/worst = 0.1057151098 / 0.2099790035 / 0.1240035651 m/s
VO0 best lag       = -0.05 s
L0  RMSE/P95/worst = 0.0631551324 / 0.1349026817 / 0.0701861566 m/s
L0  best lag       = 0 s
```

## Corrected source-accuracy scoring

### VO0 — VehicleOdometry-derived camera linear velocity

```text
coverage       = 100%
source RMSE    = 0.0830023430 m/s
source P95     = 0.1289937064 m/s
source age P95 = 0.0139087262 s
future use     = 0
```

Frozen source gate:

```text
coverage >=99%  PASS
RMSE <=0.08     FAIL
P95 <=0.15      PASS
future use=0    PASS
```

Therefore:

```text
VO0 source-quality = FAIL
```

### VLP0 — VehicleLocalPosition-derived camera linear velocity

```text
coverage       = 100%
source RMSE    = 0.0831923968 m/s
source P95     = 0.1271278009 m/s
source age P95 = 0.0220054913 s
future use     = 0
```

Frozen source gate:

```text
coverage >=99%  PASS
RMSE <=0.08     FAIL
P95 <=0.15      PASS
future use=0    PASS
```

Therefore:

```text
VLP0 source-quality = FAIL
```

VLP does not improve VO materially:

```text
VLP0/VO0 source RMSE ratio ~= 1.0023
VO0-VLP0 source RMSE decrease < 0
material source improvement = FAIL
```

## Measured-KLT downstream qualification

All branches keep the same measured KLT differential, runtime PnP current geometry, runtime angular rate, runtime rotation anchor and instantaneous solver. Only camera linear velocity changes.

### VO0

```text
coverage          = 100%
RMSE              = 0.1057151098 m/s
P95               = 0.2099790035 m/s
worst-block RMSE  = 0.1240035651 m/s
best lag          = -0.05 s
branch failure    = 0
```

Frozen deck gate: FAIL.

### VLP0

```text
coverage          = 100%
RMSE              = 0.1059762974 m/s
P95               = 0.2099790035 m/s
worst-block RMSE  = 0.1236516596 m/s
best lag          = -0.05 s
branch failure    = 0
```

Frozen deck gate: FAIL.

### L0 corrected physical positive control

```text
coverage          = 100%
RMSE              = 0.0631551324 m/s
P95               = 0.1349026817 m/s
worst-block RMSE  = 0.0701861566 m/s
best lag          = 0 s
branch failure    = 0
```

L0 remains a strong positive control, so the solver and measured KLT branch still have sufficient headroom if camera linear velocity is corrected.

## Material comparison

VLP vs VehicleOdometry:

```text
source-error material improvement = FAIL
deck-velocity material improvement = FAIL
combined material improvement = FAIL
```

The two recorded runtime sources are therefore effectively equivalent for the remaining blocker.

## Interpretation

The causal state is now narrower than before:

1. corrected physical pose/reference-point contract is qualified;
2. measured KLT is not dominant;
3. angular-rate and rotation-anchor substitution are not dominant;
4. corrected physical linear-only L0 strongly passes the full deck-velocity envelope;
5. both currently recorded runtime linear sources miss the frozen source RMSE gate and deck-velocity gate;
6. VLP does not rescue VehicleOdometry.

Therefore the next task is not a source switch. It is the smallest runtime-only **causal camera linear-velocity estimator** built from already recorded runtime state, with no Ground Truth input and no held-out tuning. Candidate construction should target the approximately `0.083 m/s` current source error while preserving causal release semantics.

## Verification

Formal design scoring was executed once after unit tests passed.

Targeted regressions:

```text
new source re-qualification = 5/5 PASS
corrected twist predecessor = 5/5 PASS
causal source audit         = 10/10 PASS
simulator GT contract       = 9/9 PASS
```

Fresh workspace verification:

```text
colcon build                = PASS
colcon test-result --verbose= 567 tests, 0 errors, 0 failures, 0 skipped
git diff --check            = PASS
```

## Safety boundary

This result does not authorize held-out access or a production source change. Ground Truth remains offline-only. Landing Window authority, dynamic descent/contact, `NAV_LAND`, and automatic Disarm remain locked.
