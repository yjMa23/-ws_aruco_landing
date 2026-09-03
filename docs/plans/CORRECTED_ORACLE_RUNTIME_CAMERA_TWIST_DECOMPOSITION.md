# Corrected-Oracle Runtime Camera-Twist Decomposition Plan

## Goal

Re-baseline the runtime camera-twist error decomposition using the corrected authoritative physical oracle while holding the now-cleared measured KLT differential and runtime PnP metric geometry fixed.

The preceding stage froze:

```text
CORRECTED_PHYSICAL_FLOW_KLT_MEASUREMENT_NOT_DOMINANT
```

with the same measured KLT endpoints:

```text
B0 runtime camera twist RMSE/P95/worst = 0.1057151 / 0.2099790 / 0.1240036 m/s
C0 corrected physical camera twist     = 0.0611070 / 0.1043212 / 0.0683890 m/s
```

Therefore the remaining design-set gap is approximately:

```text
0.0446 m/s RMSE
```

and is now attributed to the camera-twist/ego-motion side rather than KLT measurement.

This stage identifies which camera-twist interface subchannel causes that gap.

## Frozen data and safety boundary

Read only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag. No rigid held-out access. No production source or parameter modification.

## Authoritative corrected physical camera twist

The corrected offline oracle remains:

```text
pose: native model origin O -> body/base-link B
velocity: native linear velocity at O -> camera point C
```

with:

```text
r_OB^B = [0, 0, -0.24] m
r_BC^B = [0, 0, +0.14] m
r_OC^B = [0, 0, -0.10] m
```

For each current image origin, corrected physical twist provides exactly the three quantities consumed by the instantaneous visual solver:

```text
v_C^N        corrected camera linear velocity in NED
omega_C^C    corrected camera angular velocity in camera frame
R_NC         corrected camera rotation anchor
```

No unaligned native pose or unshifted model-origin velocity is permitted in physical branches.

## Frozen cohort and common visual inputs

Use the same 982-origin cohort.

Every branch must keep identical:

```text
previous measured KLT normalized endpoint
current measured KLT normalized endpoint
runtime current PnP metric corner geometry
runtime current PnP Board origin
same instantaneous solve path
same deck-velocity Ground Truth scoring only after candidate construction
```

Only the camera-twist interface tuple changes.

## Provenance replay

Before branch interpretation, exact replay:

```text
origin count                         = 982
B0 RMSE/P95                         = 0.10571510980393603 / 0.20997900353908514 m/s
B0 best lag/worst                   = -0.05 s / 0.12400356513940498 m/s
C0 corrected RMSE/P95               = 0.061107049321673455 / 0.10432124038579373 m/s
C0 corrected worst/best lag         = 0.06838898217147264 m/s / 0 s
native-GT corrected reference-point = qualified
```

Machine-produced predecessor values use `1e-9` tolerance.

Failure:

```text
CORRECTED_CAMERA_TWIST_DECOMPOSITION_PROVENANCE_MISMATCH
```

## Branches

Let the runtime tuple be:

```text
B = (v_r, omega_r, R_r)
```

and corrected physical tuple be:

```text
P = (v_p, omega_p, R_p)
```

### B0 — all runtime

```text
(v_r, omega_r, R_r)
```

Exact runtime baseline replay.

### L0 — physical linear only

```text
(v_p, omega_r, R_r)
```

Tests camera linear-velocity contribution.

### A0 — physical angular only

```text
(v_r, omega_p, R_r)
```

Tests camera angular-rate contribution.

### R0 — physical rotation anchor only

```text
(v_r, omega_r, R_p)
```

Tests the NED<->camera rotation/output anchor independently of the velocity channels.

### LA0 — physical linear + angular

```text
(v_p, omega_p, R_r)
```

Tests linear-angular interaction while preserving runtime rotation anchor.

### LR0 — physical linear + rotation

```text
(v_p, omega_r, R_p)
```

Tests linear-attitude interaction.

### AR0 — physical angular + rotation

```text
(v_r, omega_p, R_p)
```

Tests angular-attitude interaction.

### C0 — fully corrected physical camera twist

```text
(v_p, omega_p, R_p)
```

Must exact replay previous M0 corrected-camera-twist result.

## Frozen absolute / material gates

A branch is absolute-quality supported only if:

```text
coverage                  >= 99%
RMSE                      <= 0.10 m/s
P95                       <= 0.20 m/s
worst 5-block RMSE        <= 0.12 m/s
best |lag|                <= 0.05 s
construction/solve failure = 0
```

A branch materially recovers B0 only if:

```text
branch_RMSE / B0_RMSE <= 0.80
and
B0_RMSE - branch_RMSE >= 0.02 m/s
```

These gates are frozen before scoring.

## Classification precedence

1. provenance or C0 positive-control failure:

```text
CORRECTED_CAMERA_TWIST_DECOMPOSITION_PROVENANCE_MISMATCH
```

2. one or more single-channel branches among L0/A0/R0 pass both material and absolute gates:

```text
CORRECTED_CAMERA_TWIST_LINEAR_DOMINANT
CORRECTED_CAMERA_TWIST_ANGULAR_DOMINANT
CORRECTED_CAMERA_TWIST_ROTATION_ANCHOR_DOMINANT
CORRECTED_CAMERA_TWIST_MULTIPLE_SINGLE_CHANNELS
```

3. no single channel passes, but one or more pair branches pass material + absolute gates:

```text
CORRECTED_CAMERA_TWIST_LINEAR_ANGULAR_INTERACTION
CORRECTED_CAMERA_TWIST_LINEAR_ROTATION_INTERACTION
CORRECTED_CAMERA_TWIST_ANGULAR_ROTATION_INTERACTION
CORRECTED_CAMERA_TWIST_MULTIPLE_PAIR_INTERACTIONS
```

4. only full corrected C0 passes material + absolute gates:

```text
CORRECTED_CAMERA_TWIST_THREE_WAY_INTERACTION
```

5. C0 itself does not materially recover B0 despite provenance replay:

```text
CORRECTED_CAMERA_TWIST_NOT_MATERIAL
```

No held-out access occurs regardless of classification.

## Diagnostic source-error reporting

Separately from deck-velocity branch scoring, report direct current-image physical-vs-runtime camera-twist subchannel errors on common support:

```text
horizontal camera linear-velocity error RMS/P95/max
camera angular-rate error RMS/P95/max
camera rotation-angle error RMS/P95/max
```

Also report pairwise correlations between scalar error magnitudes descriptively. These diagnostics do not alter classification gates.

## Test-first implementation

1. Commit this plan before code/scoring.
2. Add tests first for:
   - twist tuple branch construction;
   - material gate;
   - absolute gate;
   - single/pair classification precedence;
   - full physical tuple identity.
3. Preserve initial module-missing failure.
4. Reuse the 982-origin runtime source and corrected physical point-velocity helper.
5. Do not recreate raw image/KLT/PnP processing.
6. Run one formal design scoring invocation on `combined_s1`.
7. Do not access rigid held-out.
8. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README.
9. Run targeted regressions, fresh full workspace build/test, `git diff --check`.
10. Commit completed stage and verify clean.

## Decision boundary after this stage

- If a single runtime camera-twist subchannel is dominant, the next plan must audit/construct the nearest runtime-only replacement for that subchannel before any held-out access.
- If a pair interaction dominates, design one runtime-only coherent pair source rather than independently patching components.
- If only C0 passes, diagnose the three-way timestamp/reference/frame interaction before changing production.
- Only a runtime-only candidate that later passes frozen design gates may receive a separately committed rigid held-out qualification plan.

## Safety boundary

No Ground Truth in production, no held-out, no new SITL/Bag, no KLT/ArUco/PnP tuning, no production source switch, no Landing Window authority, no dynamic descent/contact, no `NAV_LAND`, no automatic Disarm.
