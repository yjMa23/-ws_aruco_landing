# Joint Image-Space Planar Board Pose/Twist Qualification Result

## 1. Frozen conclusion

```text
JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED
```

The joint image-space constant-SE(3)-twist candidate did not pass the pre-registered design source-quality gate on `combined_s1`. Per the committed plan, the rigid held-out episode was not accessed for promotion, no alternate window was tried, and no solver/gain/filter threshold was changed.

## 2. Provenance and frozen split

Plan-only checkpoint:

```text
f3f61dd plan joint image space planar board pose twist
```

Design episode:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Held-out episode reserved but not accessed:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

Candidate generation used only raw image/camera_info, saved detector/controller config, production VehicleOdometry and the recorded production odometry mapped-sample-time provenance. Ground Truth was opened only in a separate scoring pass after candidates were generated.

## 3. Regression before formal design scoring

Targeted regression:

```text
14/14 PASS
```

Covered SO(3) exponential, projection geometry, camera-motion compensation, constant deck translation/angular-rate recovery, causal window exclusion, fail-closed support gates, zero synthetic residual, GT isolation, nonpositive depth rejection, solver/nonfinite failure handling, design-only selection and held-out-loader stop semantics.

`git diff --check` also passed before formal scoring.

## 4. Design source generation

Raw design input:

```text
raw images = 1426
eligible reconstructed origins = 984
camera_info missing = 0
vehicle odometry unavailable = 15
board observation/init unavailable = 427
```

Detected far-board marker-count distribution:

```text
0 markers = 425
1 marker  = 2
2 markers = 23
4 markers = 961
```

For all three frozen windows, only two eligible startup origins lacked sufficient history. Solver failure count and nonfinite candidate count were both zero.

## 5. Frozen design scores

| W (s) | Coverage | Horizontal velocity RMSE (m/s) | Horizontal velocity P95 (m/s) | Best lag (s) | Reprojection P95 (px) | PASS |
| ---: | ---: | ---: | ---: | ---: | ---: | :---: |
| 0.10 | 99.7967% | 0.158613 | 0.255094 | 0.00 | 0.621587 | NO |
| 0.15 | 99.7967% | 0.155809 | 0.251208 | 0.00 | 0.640492 | NO |
| 0.20 | 99.7967% | 0.151570 | 0.245282 | 0.00 | 0.711675 | NO |

Pre-registered gates were:

```text
coverage >= 90%
nonfinite = 0
horizontal velocity RMSE <= 0.10 m/s
horizontal velocity P95 <= 0.20 m/s
best lag <= 0.10 s
reprojection P95 <= 2.0 px
```

Coverage, finiteness, temporal-lag and reprojection gates passed for every candidate. The horizontal velocity RMSE and P95 gates failed for every candidate. Therefore no design window was selected.

## 6. Held-out isolation

Machine-readable result reported:

```text
selected_window_s = null
held_out = null
held_out_accessed_for_promotion = false
```

The evaluator stopped with exit code `2` and conclusion `JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED` exactly as pre-registered. The rigid held-out result was not used to choose or rescue a candidate.

## 7. Interpretation

The best joint image-space result (`W=0.20 s`, RMSE `0.15157 m/s`, P95 `0.24528 m/s`) is essentially at the same error floor as the preceding framewise raw-image Planar-Board velocity qualification (`0.15154/0.24537 m/s`). The joint reprojection optimizer has very small image residuals (`P95 < 0.72 px`), zero detected lag, near-complete coverage, and no solver/nonfinite failures, yet velocity accuracy remains outside the required source-quality gate.

This makes a simple temporal differencing/optimizer formulation failure unlikely. The next useful question is which input layer sets the approximately `0.15 m/s` floor: image/board pose information itself, sample-time UAV pose compensation, or their interaction. That must be separated with an offline oracle decomposition before any further visual-twist architecture is proposed.

## 8. Safety boundary

This result does not authorize any production source switch. No production detector, DeckMotionEstimator, Relative MPC, Landing Window, state machine, descent, contact, `NAV_LAND` or Disarm behavior was modified.

Dynamic `rollpitch`, `combined` and `rigid_body_motion` descent/contact remain forbidden.
