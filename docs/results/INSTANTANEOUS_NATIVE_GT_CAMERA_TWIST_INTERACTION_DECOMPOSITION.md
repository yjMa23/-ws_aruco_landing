# Instantaneous Native-GT Camera-Twist Interaction Decomposition

## Conclusion

```text
INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_NOT_SUFFICIENT_VISUAL_INTERACTION_REMAINS
```

On the qualified clean `combined_s1`, no native-GT camera-motion substitution materially recovers the frozen instantaneous visual deck-velocity estimator. Linear-only, angular-only, joint linear+angular, and fully coherent physical current camera twist all fail the pre-registered material-recovery rule. The fully physical C0 branch is worse than the all-runtime B0 branch.

This closes camera-twist-only source tuning as the primary route. The next diagnosis must test measured visual-flow/geometry interaction under a coherent physical camera twist rather than adding another VehicleOdometry/VLP/GT motion-source variant.

## Frozen provenance

Plan:

```text
51f8063 plan native gt camera twist interaction decomposition
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

Native GT:

```text
/simulation/uav/ground_truth_odometry
```

No new SITL/Bag was generated and reserved `rigid_body_motion` was not accessed.

## Test-first implementation

The new test initially failed because the diagnostic module did not exist:

```text
ModuleNotFoundError: diagnose_instantaneous_native_gt_camera_twist_interaction_decomposition
```

The implemented tests lock:

- strict native-GT interpolation and the 25 ms support ceiling;
- quaternion orientation interpolation;
- L0 channel isolation;
- A0 camera-linear preservation with GT angular equation term;
- LA0 GT linear+angular with runtime attitude;
- C0 GT linear+angular+attitude;
- classification precedence.

After implementation:

```text
interaction decomposition tests     4/4 PASS
sample-time native-GT oracle        3/3 PASS
current-image native-GT oracle      7/7 PASS
historical residual oracle          6/6 PASS
```

Only one offline diagnostic module and CTest registration were added. Production code/config was not modified.

## B0 exact replay

Runtime replay:

```text
origin count                  = 982/982
max measurement-time mismatch = 0 s
max candidate-velocity mismatch = 0 m/s
```

Aggregate replay mismatch:

```text
RMSE     = 0
P95      = 0
best lag = 0
```

Authoritative B0:

```text
RMSE             = 0.1057151 m/s
P95              = 0.2099790 m/s
best lag         = -0.05 s
worst-block RMSE = 0.1240036 m/s
```

Therefore branch interpretation is not confounded by a B0 reconstruction mismatch.

## Native-GT support

The evaluator independently re-ran the empirical GT frame validation:

```text
body-hypothesis horizontal RMSE = 0.0284830 m/s
world-hypothesis horizontal RMSE = 0.0885137 m/s
body/world ratio                = 0.321792
body angular RMSE               = 0.0415058 rad/s
frame validation                = PASS
```

Branch support:

```text
L0 coverage  = 100%
A0 coverage  = 100%
LA0 coverage = 100%
C0 coverage  = 100%
finite ratio = 100% for all branches
GT bracket P95/max = 12/12 ms
all branch solve failures = 0
```

## Branch results

### B0 — all runtime

```text
RMSE             = 0.1057151 m/s
P95              = 0.2099790 m/s
best lag         = -0.05 s
worst-block RMSE = 0.1240036 m/s
```

B0 narrowly misses the frozen `0.10/0.20/0.12 m/s` source gates.

### L0 — GT body linear only

Runtime angular rate and runtime attitude remain unchanged.

```text
RMSE             = 0.1321663 m/s
P95              = 0.2141585 m/s
best lag         = 0 s
worst-block RMSE = 0.1497994 m/s
RMSE ratio/B0    = 1.250212
B0-RMSE decrease = -0.0264512 m/s
```

Absolute quality: FAIL. Material recovery: FAIL.

### A0 — GT angular equation term only

B0 camera linear velocity and runtime attitude remain unchanged.

```text
RMSE             = 0.1044730 m/s
P95              = 0.1743256 m/s
best lag         = -0.05 s
worst-block RMSE = 0.1223656 m/s
RMSE ratio/B0    = 0.988250
B0-RMSE decrease = +0.0012421 m/s
```

A0 improves P95 substantially but changes RMSE by only about `1.2 mm/s` and still misses RMSE/worst-block absolute gates. It is far below the frozen material recovery requirement (`<=0.80×` and `>=0.02 m/s`).

Absolute quality: FAIL. Material recovery: FAIL.

### LA0 — GT body linear + GT angular, runtime attitude

```text
RMSE             = 0.1279516 m/s
P95              = 0.2009612 m/s
best lag         = 0 s
worst-block RMSE = 0.1452480 m/s
RMSE ratio/B0    = 1.210343
B0-RMSE decrease = -0.0222365 m/s
```

Absolute quality: FAIL. Material recovery: FAIL.

### C0 — fully coherent physical current camera twist

GT body linear, GT body angular and GT attitude are used consistently; measured visual flow/current Board geometry remain unchanged.

```text
RMSE             = 0.1282414 m/s
P95              = 0.2023114 m/s
best lag         = 0 s
worst-block RMSE = 0.1454354 m/s
RMSE ratio/B0    = 1.213085
B0-RMSE decrease = -0.0225263 m/s
```

Absolute quality: FAIL. Material recovery: FAIL.

## Classification

Frozen material flags:

```text
L0  = false
A0  = false
LA0 = false
C0  = false
```

Therefore the pre-registered precedence selects:

```text
INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_NOT_SUFFICIENT_VISUAL_INTERACTION_REMAINS
```

## Interpretation

The current data support the following narrower statements:

1. A simple body-linear replacement is not the solution; current-image and same-sample-time variants were already negative, and L0 is again strongly negative here.
2. Replacing only the image-equation angular term reduces P95 but does not materially improve RMSE or block stability.
3. Jointly correcting linear+angular does not recover the estimator.
4. Even a fully coherent physical camera twist C0 is worse than B0 when measured same-corner flow and runtime current Board geometry are retained.

Therefore the residual cannot be attributed primarily to camera-motion source accuracy alone. The fact that imperfect runtime B0 beats physically coherent C0 indicates error cancellation or model inconsistency between the camera-motion term and measured visual-flow/current-geometry term.

The highest-value next experiment is a physical-flow/current-geometry interaction decomposition under C0, using the same frozen origin cohort and no new free parameters. In particular it should distinguish measured flow, physical same-corner flow, runtime current geometry, and physical current geometry while holding coherent native-GT camera twist fixed.

## Safety boundary

This stage:

- did not access held-out data;
- did not generate a new Bag;
- did not modify production C++/YAML;
- did not change VehicleOdometry/VLP selection;
- did not tune gain, bias, lag, smoothing, KLT/PnP, rank/condition or thresholds;
- did not enable Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
