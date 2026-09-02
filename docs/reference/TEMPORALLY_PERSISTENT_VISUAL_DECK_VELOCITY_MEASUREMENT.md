# Temporally Persistent Visual Deck-Velocity Measurement Theory

## 1. Purpose

The Dynamic Landing Readiness remaining-route audit froze:

```text
NO_ADMISSIBLE_EXISTING_RUNTIME_ROUTE_FOUND
NEXT_ARCHITECTURE = TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_MEASUREMENT
```

The frozen evidence says the remaining bottleneck is timely deck first-derivative information rather than insufficient legal control authority. In particular:

- constrained-oracle control studies show structural headroom;
- about `0.20 s` of sufficiently accurate preview recovers almost all full-future INNER cases;
- an ideal same-sample deck-velocity observation with `0.10 m/s` noise scale materially removes DeckMotion acceleration lag;
- existing 5 Hz GNSS/OOS, per-frame PnP differentiation, joint image-space constant-twist/constant-acceleration, CA/KF/innovation/model retuning, and attitude-history rescue routes are already closed or contract-blocked.

This document defines one new runtime-observable measurement primitive before any implementation:

> Track the same physical Planar-Board image corners across adjacent raw frames, lift the current tracked pixels to the current metric Board plane, remove the camera's measured inter-frame ego motion, and solve one linear instantaneous rigid-body twist from the residual feature motion.

Only the horizontal deck translation velocity in local NED is a downstream measurement target. The rotational part is estimated only to prevent deck rotation from aliasing into translation.

## 2. Why this is a distinct architecture

This architecture is **not** the previously failed raw-image PnP-difference source:

```text
old:
raw frame -> independent full Board PnP -> local-NED deck position
          -> trailing position derivative

new:
raw frame pair -> same physical corner correspondence by KLT
               -> current Board plane supplies metric depth/scale only
               -> camera ego-motion compensation
               -> direct inter-frame image-motion twist inversion
```

It is also **not** the failed joint image-space constant-twist/constant-acceleration family. Those estimators optimized current deck pose and a motion trajectory jointly over all raw corner positions in a `0.10–0.20 s` trailing window. The new source:

- does not optimize current deck pose;
- does not fit a trajectory over a multi-frame window;
- does not use independently redetected historical corner locations in an image-space trajectory objective;
- uses the current PnP only as a fixed metric plane/scale anchor;
- obtains the temporal derivative from the measured displacement of the **same tracked feature** between two adjacent frames;
- performs one unregularized linear least-squares twist solve per eligible frame pair.

Therefore its new information primitive is temporal feature correspondence, not another pose/twist model sweep.

## 3. Coordinate frames

Use the project-standard frames:

```text
N = local_ned
B = base_link_frd
C = camera_optical
D = deck_landing_up
```

Conventions remain:

```text
camera_optical: x right, y down, z forward
base_link_frd:  x forward, y right, z down
local_ned:      x north, y east, z down
```

The saved runtime/config evidence gives at image sample time `t`:

```text
T_N_B(t)
T_B_C
```

and therefore:

```text
T_N_C(t) = T_N_B(t) T_B_C
          = [R_N_C(t), p_N_C(t)]
```

The current production-style Marine Planar Board PnP gives:

```text
T_C_D(t_k) = [R_C_D,k, t_C_D,k]
```

so:

```text
T_N_D(t_k) = T_N_C(t_k) T_C_D(t_k)
```

No Ground Truth enters any of these transforms.

## 4. Runtime inputs and forbidden inputs

### 4.1 Allowed runtime inputs

The source may use only:

```text
raw camera Image
CameraInfo K,D
saved Marine Board calibration / ArUco dictionary
current production-style Planar Board detector/PnP result
mapped sample-time VehicleOdometry pose history
saved camera extrinsic T_B_C
past/current internal KLT track state
```

The exact recorded topics are the existing raw-sensor contract topics:

```text
/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image
/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/camera_info
/fmu/out/vehicle_odometry
/landing/deck_motion_shadow/replay_provenance/odometry_timing
```

Static inputs come from the episode's saved:

```text
detector_config.yaml
controller_config.yaml
```

### 4.2 Forbidden candidate inputs

Candidate generation must not use:

- `/simulation/deck/ground_truth`;
- `/simulation/uav/ground_truth_pose`;
- MotionProfile phase or scenario-specific future motion;
- future images or future VehicleOdometry;
- `/landing/predicted_deck_pose` or future deck-motion trajectory;
- a differentiated sequence of independently solved full Board poses;
- GT-derived scale, bias, gain, threshold, covariance, flow correction, or source blending.

Ground Truth is loaded only after the entire candidate sequence has been frozen for offline scoring.

## 5. Temporal feature correspondence

At frame `k-1`, calibrated far-Board ArUco corners are detected with the same detector and `CORNER_REFINE_SUBPIX` behavior already used by the raw-image evaluators. Each source corner is keyed by:

```text
(marker_id, corner_index)
```

where corner index keeps the project/OpenCV order:

```text
0 = upper-left
1 = upper-right
2 = lower-right
3 = lower-left
```

For the adjacent raw frame `k`, track the previous source pixels with pyramidal Lucas-Kanade optical flow:

```text
cv2.calcOpticalFlowPyrLK
```

Frozen optical-flow settings are:

```text
winSize             = (21, 21)
maxLevel            = 3
criteria             = TERM_CRITERIA_EPS | TERM_CRITERIA_COUNT
criteria.maxCount    = 30
criteria.epsilon     = 0.01
flags                = 0
minEigThreshold      = 1e-4
```

Perform a forward pass `k-1 -> k` and a backward pass `k -> k-1`. A track is accepted only when:

```text
forward status = valid
backward status = valid
all pixel coordinates finite
forward endpoint remains inside image
forward-backward pixel error <= 1.0 px
```

The current-frame detector result is **not** used to overwrite the KLT endpoint. It is used only for current Board PnP/plane anchoring and to provide deterministic corner seeds for the next frame pair. This prevents long-term KLT drift without replacing the measured inter-frame displacement by detector-to-detector jitter.

At least:

```text
8 accepted tracks
from >= 2 unique calibrated far-Board markers
```

are required for a candidate.

## 6. Inter-frame timing contract

Let:

```text
t_p = previous raw-image header time
t_k = current raw-image header time
dt  = t_k - t_p
```

A source pair is timing-valid only when:

```text
0.020 s <= dt <= 0.050 s
```

This admits the expected ~30 Hz camera period but rejects duplicate/nonpositive time and a skipped-frame interval large enough to change the first-order image-motion semantics materially.

The optical-flow/twist output is an interval-average measurement and is assigned the exact sample time:

```text
t_m = (t_p + t_k) / 2
```

Its causal release/receipt time is:

```text
t_release = t_k
```

therefore source age at release is:

```text
age = dt / 2 <= 0.025 s
```

No future frame is required. Downstream code must preserve this sample-time/receipt-time distinction instead of pretending the interval-average velocity was measured at `t_k`.

## 7. Current metric Board plane and tracked-point lifting

The current production-style PnP is used only to obtain the current deck plane and metric scale.

The Marine far Board has a calibrated common plane height `z_plane` in `D` (currently `0.002 m`); implementation must derive the common value from saved calibration rather than hard-code it.

The plane in current camera coordinates has:

```text
n_C = R_C_D,k * e_z
P0_C = t_C_D,k + R_C_D,k * [0, 0, z_plane]^T
```

For an accepted current KLT endpoint pixel `u_k`, undistort with the recorded `K,D`:

```text
(x, y) = undistortPoints(u_k; K,D)
d_C = [x, y, 1]^T
```

Intersect the ray with the current Board plane:

```text
lambda = (n_C^T P0_C) / (n_C^T d_C)
P_C,k = lambda d_C
```

The lift is invalid when the denominator, depth, or resulting point is nonfinite, or when:

```text
lambda <= 0
```

The current point in local NED is:

```text
P_N,k = R_N_C,k P_C,k + p_N_C,k
```

The current deck origin is:

```text
p_N_D,k = p_N_C,k + R_N_C,k t_C_D,k
```

and the tracked point lever arm is:

```text
r_N,k = P_N,k - p_N_D,k
```

This use of current PnP does not differentiate pose. The tracked current pixel determines the actual lifted feature location on the metric plane.

## 8. Camera ego-motion compensation and deck-twist model

The previous sample-time camera pose is known from the same mapped VehicleOdometry interpolation:

```text
T_N_C,p = [R_N_C,p, p_N_C,p]
```

Let the unknown interval-average deck rigid-body twist expressed in local NED be:

```text
xi = [v_N, omega_N] in R^6
```

where:

- `v_N` is deck-origin translation velocity in m/s;
- `omega_N` is deck angular velocity in rad/s.

For the short adjacent-frame interval, use a first-order backward rigid-motion relation around the current tracked point:

```text
P_N,p
≈ P_N,k - dt [v_N + omega_N × r_N,k]
```

Using the skew matrix `[r]_x` with `[r]_x a = r × a`:

```text
omega × r = -[r]_x omega
```

therefore:

```text
P_N,p
≈ P_N,k - dt v_N + dt [r_N,k]_x omega_N
```

Transform into the previous camera:

```text
P_C,p(xi)
= R_N_C,p^T [P_N,p - p_N_C,p]
```

At zero deck motion:

```text
P_C,p,0 = R_N_C,p^T [P_N,k - p_N_C,p]
```

and the 3D perturbation Jacobian is:

```text
dP_C,p / dxi
= R_N_C,p^T [ -dt I_3,  dt [r_N,k]_x ]
```

The known change from `T_N_C,p` to `T_N_C,k` is therefore already contained in the zero-motion prediction. No explicit camera-velocity estimate or Ground Truth ego motion is required.

## 9. Normalized image-motion linear system

For previous-camera point:

```text
P = [X,Y,Z]^T
```

define normalized projection:

```text
pi(P) = [X/Z, Y/Z]^T
```

with Jacobian:

```text
J_pi(P) =
[ 1/Z   0    -X/Z^2 ]
[  0   1/Z   -Y/Z^2 ]
```

Undistort the measured previous source pixel `u_p` to normalized observation `q_p`.

At zero deck motion, the predicted previous normalized point is:

```text
q_0 = pi(P_C,p,0)
```

For one accepted track, first-order linearization gives:

```text
q_p - q_0 ≈ A_i xi
```

where:

```text
A_i
= J_pi(P_C,p,0)
  R_N_C,p^T
  [ -dt I_3, dt [r_N,k]_x ]
```

Stack all accepted tracks:

```text
A xi ≈ b
```

and solve exactly one ordinary unweighted linear least-squares problem:

```text
xi* = arg min ||A xi - b||_2^2
```

using `numpy.linalg.lstsq`.

There is:

```text
no robust loss
no Tikhonov regularization
no velocity prior
no angular-rate prior
no clipping
no gain correction
no smoothing
no multi-window family
no nonlinear refinement
```

The deck horizontal-velocity measurement is:

```text
v_NE = [xi*_N, xi*_E]
```

at sample time `t_m`.

## 10. Observability and numerical fail-closed rules

A candidate requires at least 8 accepted tracks from at least 2 calibrated markers, producing at least 16 scalar equations for 6 unknowns.

The raw solve matrix must satisfy:

```text
rank(A) = 6
```

For geometry-only conditioning diagnostics, form `A_scaled` by normalizing each nonzero column of `A` to unit 2-norm. Require:

```text
all column norms finite and > 0
condition_2(A_scaled) <= 1e3
```

The candidate also fails closed when any of these occurs:

- current Board PnP invalid;
- current/previous camera pose unavailable;
- `dt` outside `[0.020,0.050] s`;
- insufficient previous calibrated Board corners;
- insufficient forward/backward-valid KLT tracks;
- ray-plane intersection invalid;
- any static previous-camera depth nonpositive;
- rank/condition gate fails;
- `lstsq` returns nonfinite state or residual;
- horizontal velocity is nonfinite.

No failed candidate is replaced with zero, previous value, GNSS, PnP derivative, or another estimator.

## 11. Exact pixel-model residual diagnostic

After the linear solve, reconstruct each previous deck point with the same first-order rigid-motion model:

```text
P_N,p,est
= P_N,k - dt [v_N + omega_N × r_N,k]
```

Transform to previous camera and project with recorded `K,D`. Compare against the previous KLT source pixel.

Report pooled exact pixel residual magnitude:

```text
||u_prev,pred - u_prev,tracked||_2
```

This is a model/linearization sanity diagnostic, not a second optimizer. The source gate requires pooled P95:

```text
<= 2.0 px
```

## 12. Candidate coverage definition

An origin at current frame `t_k` is **eligible** when:

- current raw image and valid CameraInfo exist;
- mapped current and previous camera poses exist;
- current production-style >=2-marker Marine Board PnP is valid;
- a previous raw image exists with timing in `[0.020,0.050] s`.

The previous frame is not required to have valid Board corners for the denominator. Lack of previous seed corners, KLT loss, geometry failure, or linear-solve failure therefore reduces source coverage rather than silently shrinking the denominator.

Candidate coverage is:

```text
valid candidate origins / eligible origins
```

## 13. Ground-Truth scoring contract

Candidate generation for the complete episode must finish before Ground Truth is loaded.

For candidate sample time `t_m`, compare against physical deck velocity interpolated at the same sample time:

```text
e_v(t_m)
= ||v_candidate_NE(t_m) - v_GT_NE(t_m)||_2
```

Report:

- horizontal vector RMSE;
- horizontal vector P95;
- count/max;
- candidate coverage;
- KLT forward-backward error distribution;
- accepted track-count / marker-count distribution;
- linear-system rank / scaled condition distribution;
- exact pixel residual RMSE/P95;
- source age distribution.

For time-semantics diagnosis only, use the symmetric GT lag grid:

```text
{-0.10,-0.05,0.00,+0.05,+0.10} s
```

where candidate at `t_m` is compared against GT at `t_m + lag`. Promotion requires:

```text
abs(best lag) <= 0.05 s
```

No lag correction is applied to the candidate itself.

## 14. Frozen source-quality gates

There is one formulation and no design-time parameter family selection.

### 14.1 Design gate

On the frozen design episode require all:

```text
raw sensor-input contract                         PASS
future raw-image / future odometry usage          0
candidate coverage                                >= 95%
all emitted candidate values finite               100%
rank/conditioning failures                        counted fail-closed
horizontal velocity RMSE                          <= 0.10 m/s
horizontal velocity P95                           <= 0.20 m/s
abs(best lag)                                     <= 0.05 s
exact pixel residual P95                          <= 2.0 px
chronological blocks evaluable                    5 / 5
worst 5-block horizontal velocity RMSE            <= 0.12 m/s
```

The `0.10/0.20 m/s` source targets are inherited from the earlier visual velocity qualifications and are also consistent with the ideal deck-velocity upper-bound evidence that used a realistic `0.10 m/s` observation-noise scale. They are not chosen after observing this estimator.

The worst-block `0.12 m/s` gate allows limited temporal variation while still requiring every block to remain materially better than the already-failed ~`0.15–0.17 m/s` visual source family.

If design fails any mandatory gate, held-out data must not be physically scored for promotion.

### 14.2 Held-out gate

If and only if design passes, run the exact unchanged source on the reserved source-complete rigid episode. Require the same:

```text
raw sensor-input contract                         PASS
future usage                                      0
candidate coverage                                >= 95%
finite output                                     100%
horizontal velocity RMSE                          <= 0.10 m/s
horizontal velocity P95                           <= 0.20 m/s
abs(best lag)                                     <= 0.05 s
exact pixel residual P95                          <= 2.0 px
5/5 chronological blocks evaluable
worst block RMSE                                  <= 0.12 m/s
```

No KLT parameter, threshold, detector setting, timing range, condition gate, source blend, or post-fit gain may change after design evaluation.

## 15. Frozen data separation

The intended offline qualification pair is:

```text
design:
results/runtime_attitude_source_capture_20260902/combined_s1

held-out:
/var/tmp/ws_aruco_landing_capture/causal_multiframe_board_orientation_heldout_capture_20260902/rigid_body_motion_s1
```

The held-out episode is not used to choose or revise any parameter.

## 16. Downstream meaning of a PASS

A design+held-out PASS authorizes only a separate **DeckMotion velocity-observation qualification**.

That later stage must preserve the natural measurement timing:

```text
sample time  = midpoint t_m
release time = current image t_k
```

and must evaluate a causal fixed-lag/OOS update because the measurement is released about one-half camera period after its physical sample time. The observation noise scale must be pre-registered independently; the existing ideal upper-bound `sigma_v=0.10 m/s` is the natural first candidate but is not activated by this theory stage.

Only after a separate DeckMotion/readiness qualification passes may a default-off production shadow implementation be considered.

## 17. Classification

```text
design source gate fails
-> TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED

held-out source gate fails
-> TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_HELDOUT_NOT_SUPPORTED

design + held-out source gates pass
-> TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_SUPPORTED_FOR_DECK_MOTION_QUALIFICATION
```

The architecture theory itself is classified:

```text
TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION
```

because it uses a new temporal correspondence primitive, a causal runtime data path, a fixed metric/ego-motion model, and pre-registered gates without reopening a frozen negative estimator family.

## 18. Safety boundary

Regardless of source result:

```text
production velocity source switch       = forbidden in source stage
Landing Window thresholds/dwell         = unchanged
relative descent                        = disabled
final descent                           = disabled
terminal contact                        = disabled
NAV_LAND                                = forbidden
automatic Disarm                        = forbidden
Ground Truth runtime use                = forbidden
```

A visual source PASS is evidence only; it is not dynamic landing authorization.
