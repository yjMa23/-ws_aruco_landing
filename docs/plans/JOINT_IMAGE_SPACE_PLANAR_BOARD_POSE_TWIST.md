# Joint Image-Space Planar Board Pose/Twist Qualification Plan

## 1. Goal

Test whether a causal **joint image-space reprojection fit** can extract a sufficiently accurate and timely Marine deck velocity from the same frozen raw camera evidence where framewise PnP differentiation failed.

This is a new estimation structure, not a rescue of the rejected result:

```text
RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED
```

The previous route estimated each frame independently and then differentiated reconstructed deck positions. This stage instead estimates the current deck pose and a constant short-window SE(3) twist jointly from all marker-corner observations while explicitly accounting for known camera motion.

Offline qualification only. No production detector, DeckMotionEstimator, controller, Landing Window, state machine, PX4 command, descent/contact behavior, `NAV_LAND`, or automatic Disarm is modified.

## 2. Frozen data split

Design only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Held-out promotion only after design PASS:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL, seed, threshold, camera setting, detector setting, or rerun is allowed.

## 3. Runtime-observable inputs

Candidate construction may use only:

- raw image;
- camera_info;
- saved Marine Planar Board geometry/dictionary;
- saved camera-to-body extrinsic;
- PX4 VehicleOdometry;
- production-recorded odometry timing provenance for the causal PX4→ROS mapped sample time.

Ground Truth is forbidden from candidate construction. It is loaded only in a separate scoring pass after a complete source is generated.

## 4. Corner observation preparation

For each raw image in chronological header-time order:

1. decode image;
2. use saved `DICT_4X4_50` + `CORNER_REFINE_SUBPIX` detector semantics;
3. keep only unique Marine far-board IDs `4/5/6/7`;
4. require at least two valid far-board markers;
5. retain the exact observed 2D corner coordinates and known metric deck-frame corner coordinates;
6. pair camera_info and interpolate sample-time UAV pose;
7. compose saved camera extrinsic to obtain known `T_N_C(t_i)`.

For the **current/origin frame only**, production-style Planar Board IPPE/LM PnP may be used as initialization for current deck pose. Historical framewise PnP values are not optimization measurements and are not differentiated.

## 5. Joint constant-twist model

For an origin at `t_k`, jointly estimate:

```text
current deck pose T_N_D,k
constant spatial linear velocity v_N
constant spatial angular velocity omega_N
```

For an earlier observation time `t_i <= t_k`, define:

```text
dt_i = t_i - t_k <= 0
p_N_D(t_i) = p_N_D,k + v_N * dt_i
R_N_D(t_i) = Exp(omega_N * dt_i) * R_N_D,k
```

For each known board corner `P_D`, predicted camera coordinate is:

```text
P_N(t_i) = R_N_D(t_i) P_D + p_N_D(t_i)
P_C(t_i) = R_C_N(t_i) [P_N(t_i) - p_N_C(t_i)]
```

and the residual is the OpenCV camera-model reprojection error in pixels.

The optimization variables are a local correction around the current-frame PnP initialization:

```text
x = [delta_p_k(3), delta_theta_k(3), v_N(3), omega_N(3)]
```

with initialization:

```text
x0 = 0
```

and:

```text
p_k = p_init + delta_p_k
R_k = Exp(delta_theta_k) R_init
```

## 6. Frozen candidate family

Only these causal trailing windows are allowed:

```text
W ∈ {0.10, 0.15, 0.20} s
```

Each solve requires:

```text
minimum observation frames = 3
minimum frame span          = 0.06 s
minimum total corner obs    = 24 corners
```

The optimizer is frozen to:

```text
scipy.optimize.least_squares
loss      = linear
method    = trf
max_nfev  = 50
xtol      = 1e-8
ftol      = 1e-8
gtol      = 1e-8
```

No robust-loss tuning, residual weighting by GT/error, smoothing, velocity gain, clipping, centered window, future frame, motion prior, or post-hoc bias correction is allowed.

## 7. Design selection

For each W on `combined_s1`, report:

- candidate coverage;
- optimization success/nonfinite count;
- final image-space residual RMSE/P95 in pixels;
- horizontal velocity vector RMSE/P95 in m/s;
- best lag on frozen grid `0.00:0.05:0.30 s`.

Design gate:

```text
coverage >= 90%
nonfinite candidate count = 0
horizontal velocity RMSE <= 0.10 m/s
horizontal velocity P95 <= 0.20 m/s
best lag <= 0.10 s
final reprojection residual P95 <= 2.0 px
```

If multiple candidates pass, choose lowest horizontal velocity RMSE; ties choose shorter W.

If no candidate passes, freeze:

```text
JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED
```

and do not open the held-out Bag for promotion.

## 8. Held-out promotion

Only the selected design W is scored on `rigid_body_motion_s1`.

Held-out must satisfy exactly the same absolute gates. No held-out retuning or alternate W is allowed.

PASS conclusion:

```text
JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_SUPPORTED_FOR_CA_OBSERVATION_QUALIFICATION
```

Otherwise:

```text
JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED
```

## 9. Anti-overfit / anti-rescue rules

Forbidden:

- adding W after seeing results;
- changing optimizer tolerances/iterations after design result;
- using GT as initialization, constraint, residual, weight, or candidate rejection signal;
- using held-out to select W;
- adding regularization/gain/bias after viewing held-out;
- retrying held-out with another seed;
- CA injection before source promotion;
- production source switching;
- Landing Window/control changes.

## 10. Exit

Before implementation, this plan plus the exact theory/reference and build instructions must be committed. After qualification, synchronize `SYSTEM_OVERVIEW`, `DATA_PROVENANCE`, `OPERATIONS`, READMEs, docs index, and `NEXT_DEVELOPMENT_PLAN`, then commit the stage before any CA observation or runtime work.
