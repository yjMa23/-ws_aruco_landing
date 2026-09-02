# Pose-Derived Physical Camera Linear-Velocity Oracle Implementation / Qualification Plan

## Goal

Implement the frozen pose-derived physical camera linear-velocity oracle and qualify it only on the committed `combined_s1` design Bag.

## Predecessor freeze

Required committed theory/build:

```text
640554a plan pose derived camera velocity oracle
d4fd481 define pose derived camera velocity oracle
POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION
```

No derivative parameter may be changed in this stage.

## Allowed implementation

Create only:

```text
scripts/evaluate_pose_derived_physical_camera_linear_velocity_oracle.py
src/aruco_precision_landing_cpp/test/test_pose_derived_physical_camera_linear_velocity_oracle.py
```

plus CTest registration, result documentation and required docs/README sync.

No production C++/YAML/topic/SITL change is authorized.

## Frozen design input

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

The evaluator CLI accepts exactly one design episode. Reserved rigid held-out is not an argument and must not be read.

## Test-first sequence

Before evaluator implementation, create regression coverage for:

1. constant velocity exact recovery;
2. quadratic trajectory exact current derivative;
3. unequal timing exact quadratic recovery;
4. <2 samples before/after fails closed;
5. >100 ms full support fails closed;
6. >60 ms query-distance fails closed;
7. nearest-bracketing chord and 25 ms span rule;
8. nonfinite/rank-deficient input fail-closed;
9. frozen gate boundary behavior;
10. evaluator has no held-out promotion path.

Confirm initial failure because the evaluator module does not yet exist, then implement the minimum code needed to pass.

## Frozen source construction

For every committed visual current-image origin:

```text
physical UAV GT pose
-> existing ENU/FLU to NED/FRD conversion
-> frozen T_BC camera composition
-> exactly five nearest camera-position samples
-> centered unregularized quadratic fit
-> a1 = physical current camera velocity
```

No GT twist field is consumed as velocity truth.

## Frozen qualification gates

Use exactly the gates committed in `d4fd481`:

```text
oracle coverage >= 99%
finite produced velocity = 100%
support span P95/max <= 0.090/0.100 s
position fit residual P95/max <= 0.005/0.015 m
quad-vs-chord horizontal RMSE/P95 <= 0.10/0.20 m/s
chord common coverage >= 95%
5/5 chronological blocks
worst-block quad-vs-chord RMSE <= 0.12 m/s
```

## Stop rule

If any mandatory gate fails, freeze:

```text
POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_NOT_SUPPORTED
```

and do not score VehicleOdometry/VLP.

If every gate passes, freeze:

```text
POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_SUPPORTED
```

but still do not score runtime sources in this stage. A new committed plan is required.

## Validation / closeout

Run targeted test, formal design evaluator, predecessor audit regression, full workspace build/test, `git diff --check`, synchronize result/system/next/provenance/READMEs, commit the stage, and verify clean status.

Safety remains unchanged: no rigid held-out, production source switch, new SITL, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
