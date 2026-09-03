# Corrected Pose-Origin × Camera-Twist Reference-Point Consistency Diagnosis

## Conclusion

```text
CORRECTED_POSE_TWIST_REFERENCE_POINT_MISMATCH_DOMINANT_AND_REPAIRED_OFFLINE_ORACLE
```

The downstream regression after correcting the native GT pose origin was caused by a rigid-body reference-point mismatch in the native linear twist composition. The native decoded linear velocity follows the native Gazebo OdometryPublisher pose origin `O`, while the corrected offline geometry uses the project body/base-link origin `B`. Applying the fixed rigid point-velocity shift

```text
v_NB = v_NO + R_NB (ω_B × r_OB^B)
```

with the already frozen model-derived

```text
r_OB^B = [0, 0, -0.24] m
```

restores both corrected physical-flow and current-anchor branches to strong positive-control quality.

## Frozen provenance

Plan checkpoint:

```text
3a40acc plan corrected pose camera twist reference point
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag was generated. Reserved rigid held-out data was not accessed.

## Frozen geometry contract

```text
model origin O -> project body/base-link B
r_OB^B = [0, 0, -0.24] m

body/base-link B -> camera C
r_BC^B = [0, 0, +0.14] m

model origin O -> camera C
r_OC^B = [0, 0, -0.10] m
```

These values come only from committed model/frame semantics. No endpoint, velocity or image residual was used to fit an offset.

## Provenance replay

All frozen predecessor metrics replayed exactly before new attribution:

```text
origin count                  = 982
absolute supported origins    = 982
accepted identities           = 15536
aligned detector RMS replay   = 0.78862200596 px
native-GT frame validation    = PASS

F0 predecessor RMSE/P95       = 0.07322382043 / 0.12083053957 m/s
R0 predecessor RMSE/P95       = 0.06361002724 / 0.10839151515 m/s
F0 aligned-U0 RMSE/P95        = 0.12921179516 / 0.20527958758 m/s
R0 aligned-U0 RMSE/P95        = 0.12946320183 / 0.20527689802 m/s
```

All branch coverages are `982/982 = 100%`; all branch construction failures are zero.

## Q0 — native twist reference-point qualification

### Native model-origin check

Central-difference native pose origin `O` against decoded native linear velocity:

```text
horizontal RMSE/P95/max
= 0.028483 / 0.051025 / 0.071472 m/s
```

This remains consistent with the previously qualified native twist-frame result.

### Wrong-reference negative control

Central-difference corrected body point `B` against the **uncorrected** native linear velocity:

```text
horizontal RMSE/P95/max
= 0.099418 / 0.178826 / 0.235659 m/s
```

This is the exact reference-point mismatch created by treating `v_NO` as if it were `v_NB`.

### Corrected body velocity

After applying:

```text
v_NB = v_NO + R_NB (ω_B × r_OB^B)
```

central-difference corrected body pose agrees with the shifted velocity:

```text
horizontal RMSE/P95/max
= 0.020432 / 0.037623 / 0.058773 m/s
```

Frozen Q0 gates:

```text
RMSE <= 0.05 m/s   PASS
P95  <= 0.08 m/s   PASS
```

Material recovery relative to the wrong-reference negative control also passes strongly.

### Corrected camera velocity

Using either:

```text
v_NC = v_NB + R_NB(ω_B × r_BC^B)
```

or directly:

```text
v_NC = v_NO + R_NB(ω_B × r_OC^B)
```

gives the same camera velocity. Central-difference corrected camera position versus corrected camera velocity:

```text
horizontal RMSE/P95/max
= 0.024969 / 0.045538 / 0.065972 m/s
```

Both physical consistency gates pass.

The body-origin cross term is material:

```text
|R(ω × r_OB)| horizontal RMS/P95/max
= 0.096000 / 0.172331 / 0.223199 m/s
```

This magnitude is large enough to explain the approximately `0.129 m/s` aligned-U0 downstream regression.

## Algebraic equivalence

Body-then-camera and direct model-origin-to-camera constructions agree to machine precision:

```text
body->camera vs direct max velocity error
= 4.45e-16 m/s
```

Their solved corrected candidate velocities also agree:

```text
B0 vs C0 candidate max velocity error
= 4.48e-16 m/s
```

Frozen equivalence tolerance is `1e-12 m/s`; both pass.

## Downstream re-qualification

### Existing aligned-U0 negative control

Corrected pose geometry combined with uncorrected native linear reference point:

```text
F0 aligned-U0 RMSE/P95/worst
= 0.129212 / 0.205280 / 0.147362 m/s

R0 aligned-U0 RMSE/P95/worst
= 0.129463 / 0.205277 / 0.147583 m/s
```

Both fail the frozen `0.10/0.20/0.12 m/s` quality envelope.

### Corrected O->B->C point velocity

With the pose and twist reference point made consistent:

```text
F0 aligned-B0 RMSE/P95/worst
= 0.059452 / 0.105579 / 0.068219 m/s

R0 aligned-B0 RMSE/P95/worst
= 0.059430 / 0.105183 / 0.068158 m/s
```

Direct O->camera `C0` gives numerically identical results.

Frozen downstream gates:

```text
coverage                  >= 99%      PASS
RMSE                      <= 0.10      PASS
P95                       <= 0.20      PASS
worst 5-block RMSE        <= 0.12      PASS
best |lag|                <= 0.05 s    PASS
branch construction fail  = 0          PASS
```

Material rescue versus aligned-U0 also passes for both F0 and R0.

## Interpretation

The corrected offline physical oracle now has a coherent rigid-body contract:

1. native Gazebo pose and decoded native linear twist refer to model origin `O`;
2. the project camera/body geometry refers to body/base-link origin `B`;
3. offline pose must therefore shift `O -> B` by the frozen `-0.24 m` FRD offset;
4. native linear velocity must be shifted by the matching `R(ω×r_OB)` term before composing body-to-camera velocity;
5. after both pose and point velocity use the same reference point, absolute projection and frame-pair physical-flow oracles are simultaneously valid.

The prior unaligned F0/R0 success is now understood as a compensating inconsistency and must not be treated as the authoritative physical oracle. Future design diagnosis must use the corrected pose-origin and corrected point-velocity contract together.

## Verification

Formal design-set scoring:

```text
provenance replay               = PASS
Q0 physical reference point     = PASS
O->B->C algebraic equivalence   = PASS
F0 corrected downstream         = PASS
R0 corrected downstream         = PASS
```

Repository verification:

```text
reference-point unit tests          = 5/5 PASS
offline pose alignment predecessor  = 5/5 PASS
native-GT camera-twist predecessor  = 4/4 PASS
current-anchor predecessor          = 5/5 PASS
fresh full workspace                = 564 tests, 0 errors, 0 failures, 0 skipped
git diff --check                    = PASS
```

## Safety boundary

No Ground Truth entered production. No held-out access, new SITL/Bag, calibration tuning, production source switch, Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm was enabled.
