# Instantaneous Visual-Flow Endpoint Decomposition

## Conclusion

```text
INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_INTERACTION_SUPPORTED
```

Under the frozen coherent physical C0 camera twist and runtime current Board geometry, neither single-endpoint replacement recovers the instantaneous visual deck-velocity estimate. Replacing only the previous endpoint (P0) or only the current endpoint (Q0) instead creates very large errors, while replacing both endpoints together (F0) exactly reproduces the previously qualified physical-flow recovery.

Therefore the remaining blocker is not independently attributable to one absolute endpoint in isolation. The evidence supports an endpoint-pair interaction: mixing one measured absolute projection with one physical absolute projection is incompatible, while replacing the pair coherently recovers. A subsequent semantic audit confirmed that the runtime current normalized endpoint is already the measured current KLT ray to machine precision; the PnP Board pose is used to lift that ray into metric current geometry, not to create an independent current normalized measurement.

## Frozen provenance

Plan-only checkpoint:

```text
f4b9ae3 plan visual flow endpoint decomposition
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag was generated. Reserved `rigid_body_motion` was not accessed.

## Implementation and focused test

This stage adds one offline diagnostic, one Python unit test file and one CTest registration. Production perception, estimation and control are unchanged.

Targeted regression:

```text
visual-flow endpoint decomposition       2/2 PASS
physical-camera visual interaction       4/4 PASS
native-GT camera-twist predecessor       4/4 PASS
```

Fresh workspace verification after documentation synchronization:

```text
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON  PASS
colcon test + colcon test-result --verbose                                   557 tests, 0 errors, 0 failures, 0 skipped
git diff --check                                                              PASS
```

The tests freeze:

- exact C0/P0/Q0/F0 endpoint selection;
- provenance/source/positive-control classification precedence;
- previous-only, current-only, both-independent and interaction classifications.

The formal evaluator requires the repository-standard ROS Humble + `px4_msgs` environment. The first unsourced invocation stopped before scoring because `rosbag2_py` was unavailable; after sourcing `/opt/ros/humble/setup.bash` and `/home/j/ws_sensor_combined/install/setup.bash`, the unchanged formal invocation completed successfully.

## C0/F0 provenance replay

C0 replay:

```text
candidate count          = 982
max time mismatch        = 0 s
max velocity mismatch    = 0 m/s
committed metric replay  = PASS
RMSE                     = 0.1282414207 m/s
P95                      = 0.2023113677 m/s
best lag                 = 0 s
worst-block RMSE         = 0.1454353859 m/s
```

F0 replay:

```text
candidate count          = 982
max time mismatch        = 0 s
max velocity mismatch    = 0 m/s
committed metric replay  = PASS
RMSE                     = 0.0732238204 m/s
P95                      = 0.1208305396 m/s
best lag                 = 0 s
worst-block RMSE         = 0.0878695659 m/s
```

Thus both mandatory predecessor anchors replay exactly before endpoint interpretation.

## Support and construction

```text
native-GT frame validation = PASS
C0 coverage                = 100%
P0 coverage                = 100%
Q0 coverage                = 100%
F0 coverage                = 100%
missing image receipt      = 0
missing runtime motion     = 0
missing native GT          = 0
missing deck GT            = 0
physical geometry failure  = 0
physical projection fail   = 0
branch solve failures      = 0 for C0/P0/Q0/F0
```

## Branch definitions and results

All branches freeze the same coherent physical C0 camera twist, runtime current Board geometry, track identities, solver and gates.

### C0 — measured KLT previous + measured KLT current through runtime current geometry

```text
RMSE             = 0.1282414207 m/s
P95              = 0.2023113677 m/s
best lag         = 0 s
worst-block RMSE = 0.1454353859 m/s
```

### P0 — physical previous + runtime current

Only the previous normalized endpoint is replaced.

```text
RMSE             = 1.0046839920 m/s
P95              = 1.6715912774 m/s
best lag         = -0.10 s
worst-block RMSE = 1.0923680840 m/s
P0/C0 ratio      = 7.8343173859
C0-P0 decrease   = -0.8764425713 m/s
absolute quality = FAIL
material recovery= FAIL
```

Five chronological block RMSE values are:

```text
1.09237 / 1.00541 / 0.99978 / 1.02941 / 0.88467 m/s
```

A physical previous endpoint is therefore strongly incompatible with the unchanged runtime current endpoint when substituted alone.

### Q0 — measured previous + physical current

Only the current normalized endpoint is replaced.

```text
RMSE             = 0.9176815422 m/s
P95              = 1.5317971329 m/s
best lag         = +0.10 s
worst-block RMSE = 1.0530015596 m/s
Q0/C0 ratio      = 7.1558903277
C0-Q0 decrease   = -0.7894401215 m/s
absolute quality = FAIL
material recovery= FAIL
```

Five chronological block RMSE values are:

```text
1.05300 / 0.91254 / 0.89285 / 0.91605 / 0.79467 m/s
```

A physical current endpoint is likewise strongly incompatible with the unchanged measured previous endpoint when substituted alone.

### F0 — physical previous + physical current

Both endpoints are replaced coherently.

```text
RMSE             = 0.0732238204 m/s
P95              = 0.1208305396 m/s
best lag         = 0 s
worst-block RMSE = 0.0878695659 m/s
F0/C0 ratio      = 0.5709841642
C0-F0 decrease   = 0.0550176003 m/s
absolute quality = PASS
material recovery= PASS
```

Five chronological block RMSE values are:

```text
0.08787 / 0.06946 / 0.07173 / 0.07473 / 0.05935 m/s
```

F0 remains the valid positive control and proves that the first-order formulation can recover when the endpoint pair is internally coherent.

## Frozen classification

```text
P0 material recovery = false
Q0 material recovery = false
F0 material recovery = true
```

With provenance, support and F0 positive-control gates all passing, the pre-registered classification is:

```text
INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_INTERACTION_SUPPORTED
```

## Interpretation

The result rules out the planned single-absolute-endpoint branches as a causal decomposition. The approximately 7–8× RMSE blow-up from either mixed physical/measured endpoint pair shows that the pair carries a large common absolute projection offset that cannot be split safely.

A subsequent frozen diagnosis, `INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_ERROR_CONFIRMED`, established that C0 already uses the same KLT measurement pair and that the solver is anchor-invariant: retaining either measured absolute endpoint while injecting only the physical two-frame differential reproduces F0 to numerical precision. The correct next variable is therefore `dq_measured - dq_physical`, not a separate previous/current absolute endpoint replacement. See [`INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_SEMANTICS_DIFFERENTIAL_ERROR_DIAGNOSIS.md`](INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_SEMANTICS_DIFFERENTIAL_ERROR_DIAGNOSIS.md).

## Safety boundary

This stage:

- did not access held-out data;
- did not generate a new Bag;
- did not modify production perception/estimation/control;
- did not change KLT/PnP/rank/condition parameters;
- did not tune gain, bias, lag or smoothing;
- did not enable Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
