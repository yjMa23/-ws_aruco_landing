# Instantaneous Camera-Twist Compensated Visual Deck Velocity — Build

## Scope

Implement only one offline evaluator, deterministic regression, CTest registration and frozen design qualification. Production code/config stays untouched.

## Reuse

Reuse committed helpers for:

- raw-image loading, current Board detection/PnP and plane lifting;
- KLT forward/backward correspondence and frozen track thresholds;
- projection Jacobian, rank and scaled-condition checks;
- VehicleOdometry timing provenance parsing;
- camera extrinsic composition and quaternion-to-rotation conversion;
- deck Ground Truth post-hoc scoring and chronological blocks.

Do not copy or retune KLT/PnP constants.

## Runtime motion sample

Build a unified latest-prior VehicleOdometry sample containing:

```text
mapped sample time
release/receipt time
R_NB quaternion
v_B^N
omega_B^B
pose_frame
velocity_frame
reset counter
quality
```

At current image release `t1`, select the latest record satisfying sample/release `<=t1`. Require age `<=0.024 s`, NED pose/velocity frames and finite quaternion/velocity/angular-rate. No future bracketing interpolation.

Compute from the same sample:

```text
R_NC = R_NB R_BC
omega_C^C = R_CB omega_B^B
v_C^N = v_B^N + R_NB (omega_B^B x t_BC^B)
```

## Solver

For each accepted current Board point:

```text
r_i^C = P_i^C - t_CD^C
qdot_i = (q_current - q_previous) / dt
A_i = J_i [ I  -[r_i^C]_x ]
b_i = qdot_i + J_i (omega_C^C x P_i^C)
```

Stack and solve unregularized `numpy.linalg.lstsq`. Require rank 6 and the existing column-scaled condition gate `<=1e3`.

Recover:

```text
v_D^N = v_C^N + R_NC u^C
```

Candidate sample/release time is current image time.

## Required regression

Cover at least:

1. stationary camera + translating Board recovers Board velocity;
2. translating camera + stationary Board recovers zero deck velocity after `v_C` composition;
3. rotating camera + stationary Board recovers zero deck velocity after angular-flow compensation;
4. nonzero camera lever arm uses `omega x t_BC` with correct sign;
5. combined camera translation + rotation recovers zero stationary-deck velocity;
6. rank-deficient geometry fails closed;
7. stale motion sample >24 ms fails closed;
8. future receipt/sample record is never selected;
9. invalid frame/nonfinite record fails closed;
10. stage-level design failure leaves held-out inaccessible.

## Design qualification

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Freeze runtime candidates before loading deck Ground Truth. Apply exactly the gates in the theory document:

```text
coverage >=99%
future receipt/sample usage =0
all motion sample ages <=0.024 s
velocity RMSE/P95 <=0.10/0.20 m/s
abs(best lag)<=0.05 s
pixel residual P95<=2 px equivalent
5/5 blocks
worst-block RMSE<=0.12 m/s
```

Design FAIL => `INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`, no held-out access.

Design PASS => `INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_SUPPORTED_FOR_HELDOUT`; held-out still requires a later explicit plan.

## Validation

Before stage completion:

```bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 src/aruco_precision_landing_cpp/test/test_instantaneous_camera_twist_visual_deck_velocity.py
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```
