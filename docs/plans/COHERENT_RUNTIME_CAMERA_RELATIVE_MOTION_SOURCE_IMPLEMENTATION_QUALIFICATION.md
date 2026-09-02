# Coherent Runtime Camera Relative-Motion Source Implementation and Qualification Plan

## Goal

Implement the frozen architecture from `8c29381` as an offline-only evaluator and determine whether coherent same-record VehicleOdometry v+omega integration passes the pre-registered `combined_s1` design gates.

## Allowed changes

Only:

```text
scripts/evaluate_coherent_runtime_camera_relative_motion_source.py
src/aruco_precision_landing_cpp/test/test_coherent_runtime_camera_relative_motion_source.py
CTest registration
docs/results/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_QUALIFICATION.md
required documentation synchronization
```

No production code/YAML/topic/SITL change.

## Frozen implementation

Follow exactly:

```text
docs/reference/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE.md
docs/reference/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_BUILD.md
```

Use one same-record motion source, B0 current endpoint anchor, 24 ms max support gap, no future receipt/sample-time records, joint translation/SO(3) backward integration, and one frozen camera extrinsic composition.

## Validation order

1. Write deterministic regression first.
2. Implement minimal evaluator until targeted regression PASS.
3. Run predecessor tracked-velocity/camera-oracle/subchannel tests.
4. Run design only on `results/runtime_attitude_source_capture_20260902/combined_s1`.
5. Generate/freeze B0 and coherent runtime candidates before Ground Truth/C0 access.
6. Apply frozen camera-motion gates: coverage>=99%, future-use=0, e_cam RMSE/P95<=0.08/0.14 m/s, B0 ratio<=0.70.
7. Apply unchanged tracked deck-velocity gates: RMSE/P95<=0.10/0.20 m/s, abs(best lag)<=0.05 s, pixel residual P95<=2 px, 5/5 blocks, worst-block RMSE<=0.12 m/s.
8. If any design gate FAILS, freeze `COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_DESIGN_NOT_SUPPORTED`; reserved rigid held-out must not be accessed.
9. Only if every design gate passes may a later separately committed plan access held-out.

## Stop rules

No tuning of gap, integration convention, timing offset, v/omega gain or bias, filtering, endpoint anchor, KLT, PnP, twist solver, or qualification thresholds. No new Bag/seed, production source switch, Landing Window change, descent/contact, NAV_LAND, or automatic Disarm.

## Completion

Synchronize `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, relevant README if needed, run targeted and full workspace regression, then commit the completed stage.
