# Corrected Pose-Origin × Camera-Twist Reference-Point Consistency Diagnosis Plan

## Goal

Explain why the corrected offline UAV pose-origin contract repairs absolute Board projection but makes the frame-pair physical-flow/current-anchor velocity branches regress from approximately `0.06–0.07 m/s` RMSE to approximately `0.129 m/s` RMSE.

The preceding stage froze:

```text
OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ABSOLUTE_ORACLE_SUPPORTED_DOWNSTREAM_REQUALIFICATION_LIMITED
```

with:

```text
aligned-native vs legacy body pose norm RMS = 0.00018565 m
aligned absolute detector projection RMS     = 0.788622 px
F0 predecessor velocity RMSE                 = 0.073224 m/s
R0 predecessor velocity RMSE                 = 0.063610 m/s
F0 aligned velocity RMSE                     = 0.129212 m/s
R0 aligned velocity RMSE                     = 0.129463 m/s
```

This stage tests whether the remaining regression is caused by mixing a pose corrected from native model origin `O` to project body/base-link origin `B` with a native linear twist that still refers to `O`.

## Frozen data and safety boundary

Read only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag. No rigid held-out access. No production/config/model/calibration modification.

The corrected offline pose-origin contract is frozen and may not be undone:

```text
r_OB^B = [0, 0, -0.24] m
p_NB = p_NO + R_NB r_OB^B
```

The production body-to-camera extrinsic remains:

```text
r_BC^B = [0, 0, +0.14] m
```

Therefore the model-origin-to-camera vector implied by the corrected geometry is:

```text
r_OC^B = r_OB^B + r_BC^B = [0, 0, -0.10] m
```

No value is fitted from endpoint or velocity error.

## Theory contract

### Rigid point-velocity shift

For body-frame angular velocity `ω_B` and a rigid point offset `r_OP^B`, if native linear velocity is the velocity of origin `O` expressed in NED:

```text
v_NP = v_NO + R_NB (ω_B × r_OP^B)
```

Hence the corrected project body/base-link point velocity is:

```text
v_NB = v_NO + R_NB (ω_B × r_OB^B)
```

and the corrected camera-origin linear velocity is equivalently either:

```text
v_NC = v_NB + R_NB (ω_B × r_BC^B)
```

or directly:

```text
v_NC = v_NO + R_NB (ω_B × r_OC^B)
```

The two camera-velocity constructions must agree numerically within `1e-12 m/s`.

### Why the current aligned branch may be inconsistent

The preceding aligned evaluator corrected pose geometry to `B`, but its camera-twist branch intentionally preserved the previously qualified native velocity/twist composition. Existing code treats native body velocity as if it were already `v_NB`, then adds only `ω × r_BC`.

If the native OdometryPublisher linear twist actually corresponds to the native pose origin `O`, that combination omits:

```text
R_NB (ω_B × r_OB^B)
```

which is exactly the reference-point term this stage isolates.

## Provenance replay

Before scoring any new branch, replay:

```text
origin count                         = 982
aligned absolute detector RMS        = 0.7886220059568877 px
F0 predecessor RMSE/P95              = 0.07322382042964068 / 0.12083053957385854 m/s
R0 predecessor RMSE/P95              = 0.06361002723911685 / 0.10839151515111482 m/s
F0 aligned RMSE/P95                  = 0.12921179515562436 / 0.2052795875814653 m/s
R0 aligned RMSE/P95                  = 0.12946320182563573 / 0.20527689801899665 m/s
```

with aggregate tolerance `1e-9`.

Failure:

```text
CORRECTED_POSE_TWIST_REFERENCE_POINT_PROVENANCE_MISMATCH
```

## Q0 — native twist reference-point qualification

Use the full qualified native GT sample series, not only visual origins.

For interior samples, central-difference:

```text
p_NO_native
p_NB_aligned
p_NC_aligned
```

and compare the resulting physical velocities against:

```text
V_O  = native decoded linear velocity
V_B  = V_O + R(ω × r_OB)
V_C  = V_O + R(ω × (r_OB + r_BC))
```

Score horizontal vector-norm RMSE/P95 for:

```text
native pose FD vs V_O
aligned body FD vs V_O          # wrong-reference negative control
aligned body FD vs V_B          # corrected body hypothesis
aligned camera FD vs V_C        # corrected camera hypothesis
```

Also report the material cross-term magnitude:

```text
|R(ω × r_OB)| horizontal RMS/P95/max
```

Frozen physical consistency gates for corrected hypotheses:

```text
RMSE <= 0.05 m/s
P95  <= 0.08 m/s
```

Frozen material-attribution gate:

```text
corrected-body RMSE / uncorrected-body RMSE <= 0.50
and
uncorrected-body RMSE - corrected-body RMSE >= 0.02 m/s
```

The existing native-pose `V_O` validation must still pass its previously committed frame gate.

If corrected body/camera hypotheses do not pass:

```text
CORRECTED_POSE_TWIST_REFERENCE_POINT_HYPOTHESIS_NOT_SUPPORTED
```

## Q1 — aligned endpoint geometry × camera velocity decomposition

Reuse exactly the preceding 982-origin aligned endpoint construction and coherent angular twist. Keep current runtime metric geometry/solver unchanged.

Evaluate four camera-linear-velocity treatments for aligned physical F0 and current-anchor R0:

```text
U0 = existing uncorrected native linear velocity + ω×r_BC
B0 = shift native linear velocity O->B, then + ω×r_BC
C0 = direct native O->camera using r_OC
Z0 = zero only the O->B cross-term as algebraic replay of U0
```

`B0` and `C0` must agree candidate-by-candidate within:

```text
1e-12 m/s
```

`U0` must exactly replay the preceding aligned F0/R0 results.

The branch of interest is corrected `B0/C0`; it must use the same aligned pose geometry, same physical endpoints, same measured current anchor for R0, same angular velocity, same solver and same deck truth.

## Frozen downstream gates

For corrected F0 and R0:

```text
coverage                  >= 99%
horizontal velocity RMSE  <= 0.10 m/s
horizontal velocity P95   <= 0.20 m/s
worst 5-block RMSE        <= 0.12 m/s
best |lag|                <= 0.05 s
branch construction fail  = 0
```

Material rescue relative to aligned U0 additionally requires:

```text
corrected RMSE / aligned-U0 RMSE <= 0.80
and
aligned-U0 RMSE - corrected RMSE >= 0.02 m/s
```

## Classification precedence

1. predecessor replay fails:

```text
CORRECTED_POSE_TWIST_REFERENCE_POINT_PROVENANCE_MISMATCH
```

2. Q0 corrected rigid-point velocity hypothesis fails:

```text
CORRECTED_POSE_TWIST_REFERENCE_POINT_HYPOTHESIS_NOT_SUPPORTED
```

3. Q0 passes but corrected F0/R0 do not materially recover:

```text
CORRECTED_POSE_TWIST_REFERENCE_POINT_NOT_DOWNSTREAM_DOMINANT
```

4. corrected velocity materially improves but one/both branches remain outside absolute gates:

```text
CORRECTED_POSE_TWIST_REFERENCE_POINT_PARTIAL_DOWNSTREAM_RECOVERY
```

5. Q0 and corrected F0/R0 all pass:

```text
CORRECTED_POSE_TWIST_REFERENCE_POINT_MISMATCH_DOMINANT_AND_REPAIRED_OFFLINE_ORACLE
```

This final label authorizes only the corrected offline physical oracle for design diagnosis. It does not authorize a production source switch.

## Test-first implementation

1. Commit this plan before code/scoring.
2. Add unit tests first for:
   - rigid point-velocity shift sign/direction;
   - body-then-camera versus direct O->camera algebraic equivalence;
   - non-level attitude rotation;
   - physical/material gates and classification precedence.
3. Preserve initial module-missing failure.
4. Reuse the preceding alignment evaluator/origin generation and existing scoring functions.
5. Do not duplicate raw image, ArUco, KLT, deck truth or native GT loaders.
6. Run one formal scoring invocation on `combined_s1` after tests pass.
7. Never access rigid held-out regardless of result.
8. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README.
9. Run targeted regression, fresh full workspace build/test and `git diff --check`.
10. Commit completed stage and verify clean.

## Decision boundary after this stage

- If reference-point correction fully repairs the aligned physical oracle, freeze that corrected offline oracle and only then plan the next runtime visual-flow architecture comparison.
- If physical point-velocity validation passes but downstream rescue fails, next isolate angular/image-interaction semantics while preserving corrected pose and corrected point velocity.
- If Q0 fails, audit Gazebo OdometryPublisher twist semantics directly; do not infer another offset from the visual residual.

## Safety boundary

No Ground Truth in production, no held-out, no new SITL/Bag, no camera/Board/deck calibration tuning, no production source switch, no Landing Window authority, no dynamic descent/contact, no `NAV_LAND`, no automatic Disarm.
