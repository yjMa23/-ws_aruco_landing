# Coherent Runtime Camera Relative-Motion Source Architecture Plan

## Goal

The tracked Board optical-flow route is now localized to camera-motion interaction error. Translation-only and rotation-only oracle substitutions both fail, while full physical camera motion passes. This stage must define one coherent causal runtime camera frame-pair SE(3) motion source before any implementation.

## Scope

Theory/build and source-contract audit only. Read committed code/config/docs and existing Bag contracts. Do not implement or score a new estimator in this stage.

Primary runtime inputs to audit:

- `VehicleOdometry.velocity` / `velocity_frame`;
- `VehicleOdometry.angular_velocity` body-frame semantics;
- `VehicleOdometry.timestamp_sample` and existing PX4-to-image-time mapping;
- frozen body-to-camera extrinsic;
- adjacent image-pair timestamps.

Preferred architecture: use current runtime camera pose only as an endpoint anchor, then reconstruct the previous camera pose by backward integrating VehicleOdometry translational velocity and angular velocity over the exact image-pair interval. Do not finite-difference two mapped pose endpoints.

## Theory requirements

Freeze before code:

1. frames and transform direction;
2. velocity/angular-rate frame semantics;
3. SO(3) integration convention;
4. translation integration convention and camera lever-arm handling;
5. image-time to PX4-time query semantics;
6. support/gap/reset fail-closed rules;
7. endpoint anchor and release-time semantics;
8. no-future/no-GT proof.

## Build requirements

Document exact reusable helpers, minimal offline module, provenance counters, deterministic tests, design/held-out order, and frozen gates.

Later design qualification must pre-register at least:

```text
origin coverage >= 99%
future image/motion usage = 0
camera-motion-equivalent RMSE <= 0.08 m/s
camera-motion-equivalent P95 <= 0.14 m/s
RMSE/current-B0 camera-motion error <= 0.70
```

Downstream tracked deck velocity must retain the existing frozen gates:

```text
RMSE <= 0.10 m/s
P95 <= 0.20 m/s
abs(best lag) <= 0.05 s
5/5 blocks
worst-block RMSE <= 0.12 m/s
```

## Stop rules

No code, tuning, Ground Truth runtime correction, reserved rigid held-out, new SITL/Bag, production source switch, Landing Window change, descent/contact, `NAV_LAND`, or automatic Disarm.

## Completion

Produce and commit:

- `docs/reference/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE.md`
- `docs/reference/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_BUILD.md`
- `docs/results/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_ARCHITECTURE.md`

Synchronize `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, and `DATA_PROVENANCE.md`.
