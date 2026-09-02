# Temporally Persistent Visual Deck-Velocity Measurement Build

## 1. Deliverables and boundary

Implement only an offline source evaluator and tests:

```text
scripts/evaluate_tracked_board_optical_flow_deck_velocity.py
src/aruco_precision_landing_cpp/test/test_tracked_board_optical_flow_deck_velocity.py
docs/results/TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_QUALIFICATION.md
```

Theory source of truth:

```text
docs/reference/TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_MEASUREMENT.md
```

No production ROS node/topic/message/YAML/controller/detector/Landing-Window/descent change is allowed.

## 2. Dependencies and reusable code

No new dependency. Current environment has Python, NumPy, OpenCV 4.5.4, ROS 2 Humble/rosbag2; `calcOpticalFlowPyrLK` and `undistortPoints` are available.

Reuse tested helpers from `evaluate_raw_image_multiframe_planar_board_twist.py`:

```text
CAMERA_INFO_TOPIC, RAW_IMAGE_TOPIC
BoardCalibration, BoardPose, CameraInfoSample, OdomSample
board_marker_object_corners, dictionary_from_name
estimate_planar_board_pose, image_to_gray
interpolate_vehicle_odometry, load_runtime_support, load_static_config
nearest_camera_info, quaternion_to_rotation_matrix
load_deck_truth, numeric_summary
```

Match/reuse `compose_camera_pose` and `deck_init_from_current_pnp` from `evaluate_joint_image_space_planar_board_pose_twist.py`.

Do not modify predecessor evaluators merely to improve this result.

## 3. Recorded inputs

Mandatory runtime evidence:

```text
/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image
/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/camera_info
/fmu/out/vehicle_odometry
/landing/deck_motion_shadow/replay_provenance/odometry_timing
detector_config.yaml
controller_config.yaml
```

The existing raw sensor-input contract must PASS. Ground Truth is forbidden until the full candidate sequence is frozen.

## 4. Runtime-only generation sequence

Process image-header timestamps monotonically. For each current frame:

1. Decode gray image, pair CameraInfo, interpolate mapped VehicleOdometry.
2. Detect the saved Marine ArUco dictionary with current `CORNER_REFINE_SUBPIX` semantics.
3. Compute current production-style >=2-marker Planar Board PnP.
4. Keep the previous raw gray image and previous calibrated detector corners keyed by `(marker_id, corner_index)`.
5. Require `0.020 <= dt <= 0.050 s` plus previous/current camera-pose support.
6. Track previous detector corners `previous -> current` with KLT, then run backward KLT.
7. Accept tracks only when both statuses are valid, coordinates finite/in image, and FB error `<=1.0 px`.
8. Require >=8 tracks from >=2 calibrated markers.
9. Undistort current KLT endpoints and intersect them with the current calibrated Board plane supplied by fixed current PnP.
10. Build the theory's ego-motion-compensated `A,b` system.
11. Require `rank(A)=6`; column-normalize only for conditioning and require `cond2(A_scaled)<=1e3`.
12. Solve raw `A` using `numpy.linalg.lstsq(A,b,rcond=None)` with no regularization/clipping/smoothing.
13. Reconstruct exact previous pixels with recorded `K,D` and store residual diagnostics.
14. Emit twist with sample time `(t_prev+t_cur)/2` and release time `t_cur`.
15. Always store the current detector corners/gray frame as the next pair's deterministic seed, even if current solve failed.

Frozen KLT settings:

```text
winSize=(21,21)
maxLevel=3
criteria=(EPS|COUNT,30,0.01)
flags=0
minEigThreshold=1e-4
FB threshold=1.0 px
```

No alternate flow parameter is evaluated.

## 5. Plane and linear-system implementation

Derive the common far-Board plane height from saved calibration and require:

```text
max(z)-min(z) <= 1e-9 m
```

Do not hard-code `z=0`.

For each tracked current pixel, use `undistortPoints`, intersect its camera ray with the current plane, transform the point to local NED, and form lever arm `r_N` from the current deck origin.

For previous camera pose construct each `2x6` block exactly as theory:

```text
A_i = J_pi(P_C,p,0) R_N_C,p^T [-dt I, dt [r_N]_x]
b_i = q_prev - pi(P_C,p,0)
```

Stack in deterministic marker/corner order. After solving, use:

```text
P_N,p,est = P_N,k - dt (v_N + omega_N x r_N)
```

for exact pixel-residual diagnostics. Do not use this residual to prune tracks in V1; pooled P95 is only a frozen source gate (`<=2.0 px`).

## 6. Machine-readable provenance

Report at least:

```text
raw_image_count
eligible_origin_count / candidate_origin_count / coverage
future_image_usage_count / future_odometry_usage_count
timing_rejected_origin_count
previous_seed_missing_origin_count
klt_insufficient_origin_count
plane_lift_insufficient_origin_count
rank_rejected_origin_count
condition_rejected_origin_count
solve_failure_origin_count / nonfinite_rejected_origin_count
track-count / marker-count distributions
FB-error, scaled-condition, pixel-residual, source-age summaries
```

GT score fields appear only after candidate generation.

## 7. Tests required before physical scoring

The Python regression must cover:

- skew sign and normalized projection Jacobian finite-difference check;
- nonzero-height ray/plane intersection;
- full-rank and degenerate rank/condition behavior;
- static deck/static camera -> zero twist;
- static deck/moving camera -> zero deck twist after ego-motion compensation;
- pure N/E translation, pure rotation, and combined first-order twist recovery;
- finite nonzero-distortion projection;
- FB >1 px rejection, <8 tracks rejection, <2 markers rejection;
- `dt` bounds and exact midpoint/release timestamps;
- design failure prevents held-out physical score;
- GT loader occurs only after runtime candidate generation.

Noiseless synthetic twist recovery target is `<=1e-6` where the generated system is well-conditioned.

## 8. Frozen design/held-out sequence

Design only first:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Apply all theory gates:

```text
raw input PASS
future use = 0
coverage >=95%
finite output =100%
RMSE <=0.10 m/s
P95 <=0.20 m/s
abs(best lag) <=0.05 s
pixel residual P95 <=2.0 px
5/5 chronological blocks evaluable
worst block RMSE <=0.12 m/s
```

If design fails, freeze:

```text
TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED
```

and do not physically score held-out.

Only after design PASS run unchanged implementation on:

```text
/var/tmp/ws_aruco_landing_capture/causal_multiframe_board_orientation_heldout_capture_20260902/rigid_body_motion_s1
```

Held-out uses identical gates and cannot change any source constant. Held-out failure freezes `TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_HELDOUT_NOT_SUPPORTED`; both PASS freeze `TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_SUPPORTED_FOR_DECK_MOTION_QUALIFICATION`.

## 9. Downstream order after a source PASS

Do not switch production source. A separately committed plan must first qualify a DeckMotion velocity observation with:

```text
sample time = frame-pair midpoint
release time = current image time
fixed-lag/OOS semantics = mandatory
initial sigma_v candidate = 0.10 m/s from prior ideal upper bound
```

Only after DeckMotion/readiness offline qualification may a default-off production shadow be considered.

## 10. Validation commands

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_tracked_board_optical_flow_deck_velocity.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_tracked_board_optical_flow_deck_velocity.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

The `--held-out` command is authorized only after design PASS.

## 11. Safety boundary

No new SITL/seeds, production source switch, readiness-threshold change, relative/final descent, contact, `NAV_LAND`, or automatic Disarm is permitted in this offline source stage.
