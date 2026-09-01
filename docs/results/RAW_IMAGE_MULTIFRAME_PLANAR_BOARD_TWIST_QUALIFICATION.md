# Raw-Image Multi-Frame Planar Board Twist Qualification Result

## 1. Frozen conclusion

```text
RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED
```

The pre-registered design gate failed on `combined_s1`; therefore `rigid_body_motion_s1` was **not opened or scored for promotion**. No held-out parameter selection, retry, extra seed, or threshold change was performed.

## 2. Provenance and scope

Plan/reference/build checkpoint:

```text
346c1ea plan raw image multiframe planar board twist
```

Design evidence only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Held-out path supplied to the CLI but intentionally not accessed because design selection returned `null`:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

Candidate generation uses only:

- raw camera image;
- camera_info;
- saved detector/Planar Board config;
- saved camera-to-body extrinsic;
- PX4 VehicleOdometry;
- production-recorded odometry timing provenance for the already-causal PX4→ROS sample-time map.

Ground Truth is loaded in a separate scoring pass only after each complete candidate source has been generated.

## 3. Implementation

Added:

```text
scripts/evaluate_raw_image_multiframe_planar_board_twist.py
src/aruco_precision_landing_cpp/test/test_raw_image_multiframe_planar_board_twist.py
```

No production detector, DeckMotionEstimator, controller, Landing Window, state machine, YAML runtime parameter, descent path, `NAV_LAND`, or automatic Disarm behavior was modified.

The evaluator reconstructs the Marine planar board directly from raw images using the saved `DICT_4X4_50` configuration, IDs `4/5/6/7`, production-style IPPE physical checks/continuity scoring/LM refinement, and transforms the accepted camera-frame deck origin through sample-time PX4 odometry into local NED. It then applies the pre-registered causal trailing linear position fit for exactly:

```text
W = 0.08 / 0.12 / 0.16 / 0.20 s
minimum samples = 3
minimum span = 0.06 s
```

## 4. Raw reconstruction evidence

Design episode source reconstruction:

```text
raw images             = 1426
accepted board poses   = 984
camera_info missing    = 0
vehicle odometry miss  = 15
board-pose unavailable = 427
```

Raw-image far-board marker-count distribution after re-detection:

```text
0 markers = 425
1 marker  = 2
2 markers = 23
4 markers = 961
```

Accepted-pose reprojection RMSE:

```text
mean = 0.38917 px
P95  = 0.44337 px
max  = 0.54206 px
```

Thus the negative velocity result is not caused by poor raw-frame coverage or gross PnP reprojection failure.

## 5. Frozen design scores

| W (s) | Coverage | Horizontal velocity RMSE (m/s) | P95 (m/s) | Best lag (s) | Gate |
| ---: | ---: | ---: | ---: | ---: | --- |
| 0.08 | 99.80% | 0.16233 | 0.26425 | 0.00 | FAIL |
| 0.12 | 99.80% | 0.15860 | 0.25505 | 0.00 | FAIL |
| 0.16 | 99.80% | 0.15579 | 0.25127 | 0.00 | FAIL |
| 0.20 | 99.80% | 0.15154 | 0.24537 | 0.00 | FAIL |

Frozen promotion gates were:

```text
coverage >= 95%
RMSE     <= 0.10 m/s
P95      <= 0.20 m/s
best lag <= 0.10 s
```

All candidates pass coverage and temporal-lag gates. All fail both horizontal velocity error gates. Since no design candidate qualifies, no `W` is selected.

## 6. Interpretation

The raw 27–30 Hz stream removes the dominant temporal-lag symptom seen in several earlier DeckMotionEstimator velocity/acceleration routes: every pre-registered candidate has `best lag = 0.00 s` on the design episode. However, differentiating independently reconstructed framewise deck positions remains too noisy for the required first-derivative source quality.

The best pre-registered candidate (`W=0.20 s`) only reduces design horizontal velocity RMSE/P95 to approximately `0.1515/0.2454 m/s`, still materially outside the frozen `0.10/0.20 m/s` source gate. This is also only a modest improvement over the previously rejected derived-pose polynomial visual velocity source, so increasing the trailing window or adding ad-hoc smoothing would be parameter rescue rather than a new information architecture.

Therefore the following are prohibited on these same data as a continuation of this route:

- denser `W` search;
- longer window selected after seeing this result;
- Huber/gain/clipping/smoothing tuned on design output;
- held-out window selection;
- injecting this source into the 9-state CA filter;
- production source switching.

## 7. Next architectural implication

The remaining positive information result is still `IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED`; timely first-derivative information has strong control-headroom value, but independent framewise pose differentiation is insufficiently precise.

The next admissible visual route must therefore change the estimation structure rather than tune this derivative: jointly estimate current board pose and twist directly from multiple raw image-space corner observations over a causal window while explicitly accounting for known camera motion. A separately committed plan/reference/build is required before that implementation.

Dynamic descent/contact, Landing Window hard-threshold changes, future horizontal twist production use, `NAV_LAND`, and automatic Disarm remain unauthorized.
