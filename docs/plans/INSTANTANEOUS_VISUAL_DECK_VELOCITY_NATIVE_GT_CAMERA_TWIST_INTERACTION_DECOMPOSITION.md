# Instantaneous Visual Deck-Velocity Native-GT Camera-Twist Interaction Decomposition Plan

## Goal

Determine whether the remaining instantaneous visual deck-velocity error is caused by a single camera-motion subchannel, a linear-angular interaction, an attitude/lever-arm interaction, or cancellation between runtime camera-motion errors and the frozen visual-flow/geometry channel.

This is offline diagnosis only. No production source, controller, estimator, KLT/PnP setting, safety gate or descent authority may change.

## Frozen predecessors

On the qualified clean design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

B0 exact replay is:

```text
candidate count       = 982
horizontal RMSE/P95   = 0.1057151 / 0.2099790 m/s
best lag              = -0.05 s
worst-block RMSE      = 0.1240036 m/s
```

Two body-linear-only oracle branches are already closed:

```text
current-image GTL0 RMSE = 0.1321663 m/s
sample-time ST0 RMSE    = 0.1360830 m/s
```

Therefore this stage must not add another body-linear source or timing variant. It tests camera-twist interaction directly.

## Frozen data boundary

Read only the same `combined_s1` Bag. Reserved `rigid_body_motion` remains forbidden.

Native GT reference:

```text
/simulation/uav/ground_truth_odometry
```

The native-GT frame/twist contract is already qualified, but this evaluator must independently require the existing empirical frame-validation PASS before interpreting branches.

## B0 provenance gate

Reconstruct B0 through the existing instantaneous camera-twist evaluator helpers and require:

```text
origin identity exact
per-origin measurement-time mismatch <= 1e-9 s
per-origin horizontal velocity mismatch <= 1e-9 m/s
aggregate RMSE/P95/best-lag mismatch <= 1e-9
```

Stop on provenance failure before oracle interpretation.

## Native-GT support

At every B0 current-image time, obtain one strict native-GT sample by interpolation with:

```text
coverage               >= 99%
finite sample ratio    = 100%
maximum GT bracket span<= 25 ms
empirical frame gate   PASS
```

Interpolate orientation with quaternion slerp and linear/angular twist linearly between bracketing native-GT samples. No unsupported extrapolation.

## Branch definitions

All branches retain the exact same:

- raw same-corner KLT flow;
- current Board PnP/geometry;
- image sample/release timestamp;
- track set;
- rank/condition handling;
- image-motion least-squares solve;
- deck-truth scoring and fixed lag grid.

Only camera-motion quantities differ.

### B0 — all runtime

```text
body linear  = runtime VehicleOdometry
body angular = runtime VehicleOdometry
attitude     = runtime VehicleOdometry
```

### L0 — GT body linear only

Equivalent to the committed current-image GTL0 branch:

```text
body linear  = native GT at image time
body angular = runtime
attitude     = runtime
```

Camera lever-arm translation continues to use runtime angular rate.

### A0 — GT angular equation term only

```text
camera linear velocity = unchanged B0 camera linear velocity
camera angular velocity= native-GT body angular transformed by frozen R_BC
rotation_ned_camera    = runtime
```

This isolates the angular term entering the image-motion equation. It intentionally leaves B0 camera-linear lever-arm contribution unchanged.

### LA0 — joint GT linear + angular, runtime attitude

```text
body linear  = native GT
body angular = native GT
attitude     = runtime
```

Construct:

```text
v_C,LA0^N = v_B,GT^N + R_NB,runtime (omega_B,GT × t_BC)
omega_C,LA0 = R_BC^T omega_B,GT
R_NC,LA0 = R_NC,runtime
```

This tests linear-angular interaction while holding the runtime attitude anchor fixed.

### C0 — physically coherent native-GT current camera twist

Use all native-GT current-image camera-motion quantities:

```text
v_C,C0^N = v_B,GT^N + R_NB,GT (omega_B,GT × t_BC)
omega_C,C0 = R_BC^T omega_B,GT
R_NC,C0 = R_NB,GT R_BC
```

Visual flow and Board geometry remain measured/runtime B0 inputs. C0 therefore tests whether a physically coherent camera twist alone can recover the frozen visual estimator.

## Frozen quality gates

For every branch report:

```text
coverage
horizontal RMSE/P95
best lag
5 chronological blocks
worst-block RMSE
```

Absolute source-quality gates remain:

```text
RMSE              <= 0.10 m/s
P95               <= 0.20 m/s
abs(best lag)     <= 0.05 s
blocks            = 5/5
worst-block RMSE  <= 0.12 m/s
```

Material recovery relative to B0 remains:

```text
branch/B0 RMSE ratio <= 0.80
B0 - branch RMSE     >= 0.02 m/s
```

No branch-specific threshold may be introduced after scoring.

## Interaction classification

Use material recovery first for causal diagnosis; absolute quality is reported separately as sufficiency for the existing source gate.

1. B0 provenance failure:

```text
INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_INTERACTION_PROVENANCE_MISMATCH
```

2. Native-GT support failure:

```text
INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_INTERACTION_SOURCE_INSUFFICIENT
```

3. `L0` material PASS and `A0` material FAIL:

```text
INSTANTANEOUS_NATIVE_GT_CAMERA_LINEAR_CHANNEL_DOMINANT
```

4. `A0` material PASS and `L0` material FAIL:

```text
INSTANTANEOUS_NATIVE_GT_CAMERA_ANGULAR_CHANNEL_DOMINANT
```

5. Both `L0` and `A0` material PASS:

```text
INSTANTANEOUS_NATIVE_GT_CAMERA_MULTIPLE_SINGLE_CHANNELS_RECOVER
```

6. Neither single channel materially recovers, but `LA0` material PASS:

```text
INSTANTANEOUS_NATIVE_GT_CAMERA_LINEAR_ANGULAR_INTERACTION_SUPPORTED
```

7. `LA0` material FAIL but `C0` material PASS:

```text
INSTANTANEOUS_NATIVE_GT_CAMERA_ATTITUDE_ANCHOR_INTERACTION_SUPPORTED
```

8. `C0` material FAIL:

```text
INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_NOT_SUFFICIENT_VISUAL_INTERACTION_REMAINS
```

This last conclusion closes camera-motion-only tuning as the primary route and moves the next diagnosis to measured visual-flow/geometry interaction under a coherent physical camera twist.

## Test-first / implementation sequence

1. Commit this plan before code or scoring changes.
2. Reuse existing B0 runtime-origin helpers, native-GT loader/conversion, branch solver and scoring helpers.
3. Add tests first for:
   - strict full native-GT interpolation including quaternion orientation;
   - A0 changes angular equation term without changing B0 camera linear velocity;
   - LA0 uses GT angular in both lever arm and image angular term while retaining runtime attitude;
   - C0 uses GT attitude for lever arm/output rotation;
   - classification precedence exact boundaries.
4. Preserve the expected initial test failure.
5. Implement one offline diagnostic module and CTest registration only.
6. Run one formal scoring invocation on frozen `combined_s1`.
7. Do not access held-out regardless of result.
8. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README.
9. Run fresh full workspace regression + `git diff --check`.
10. Commit completed stage and verify clean.

## Safety boundary

This stage does not authorize:

- Ground Truth in production;
- VehicleOdometry/VLP source switch;
- gain/bias/lag/smoothing tuning;
- KLT/PnP/rank/condition changes;
- new SITL/Bag;
- held-out access;
- Landing Window authority;
- dynamic descent/contact;
- `NAV_LAND`;
- automatic Disarm.
