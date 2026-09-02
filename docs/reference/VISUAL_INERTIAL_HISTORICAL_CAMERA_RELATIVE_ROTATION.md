# Visual-Inertial Historical Camera Relative-Rotation Reference

## 1. Problem definition

The velocity-assisted image-space CA endpoint estimator is already known to be limited primarily by historical camera relative-attitude error rather than the current camera-attitude anchor. The required runtime quantity is not a new absolute UAV attitude source; it is the camera relative rotation from each historical image time `t_i` to the current image time `t_k` inside the frozen `0.15 s` causal window.

Define:

```text
R_NC(t): camera optical frame C -> local NED frame N
R_ND(t): deck frame D -> local NED frame N
R_CD(t): deck frame D -> camera optical frame C
```

so:

```text
R_CD(t) = R_NC(t)^T R_ND(t)
```

The historical camera relative rotation needed by the CA window is:

```text
DeltaR_C(i,k) = R_NC(t_i)^T R_NC(t_k)
```

The current endpoint `R_NC(t_k)` must remain the production value. The estimator is only allowed to improve `DeltaR_C(i,k)` and thereby reconstruct historical `R_NC(t_i)`.

## 2. Available causal information

The clean design capture `results/runtime_attitude_source_capture_20260902/combined_s1` contains two complementary runtime-observable information channels.

### 2.1 Visual Planar-Board orientation

For every accepted raw image, the Board PnP gives `R_CD(t_i)`. The existing `CornerFrame` stores an equivalent pair:

```text
R_NC^P0(t_i)
R_ND^init(t_i) = R_NC^P0(t_i) R_CD(t_i)
```

Therefore the visual orientation is recovered exactly as:

```text
R_CD(t_i)
= R_NC^P0(t_i)^T R_ND^init(t_i)
```

This algebra removes the absolute production camera orientation from the visual measurement itself.

### 2.2 SensorCombined native-time inertial propagation

The prior native-time qualification established a causal G2 relative camera trajectory with:

```text
origin coverage = 977/981 = 99.5923%
image-query -> PX4-native mapping = 100%
```

For each supported historical frame:

```text
G_i = R_NC^G2(t_i)^T R_NC^G2(t_k)
```

The direct G2 source did not satisfy the frozen `<=0.75×P0` material gate, but it improved P0 and passed the timing/provenance construction gate. In this architecture G2 is not the output; it is used only as a short-term inertial relative-motion factor.

## 3. Cross-modal deck-motion observation

From:

```text
R_CD(t_i) = R_NC(t_i)^T R_ND(t_i)
R_CD(t_k) = R_NC(t_k)^T R_ND(t_k)
```

we obtain the exact identity:

```text
DeltaR_C(i,k)
= R_CD(t_i) DeltaR_D(i,k) R_CD(t_k)^T
```

where:

```text
DeltaR_D(i,k) = R_ND(t_i)^T R_ND(t_k)
```

Substituting the inertial camera relative-motion observation `G_i` yields a causal observed deck relative rotation:

```text
D_i^obs
= R_CD(t_i)^T G_i R_CD(t_k)
```

This is the key architectural change: the inertial channel explains camera motion, the visual Board orientations explain camera-to-deck geometry, and their composition exposes the deck rotation that should vary smoothly across the short image window.

## 4. Frozen local deck-motion model

The first design uses exactly one local model over the existing `W=0.15 s` window: constant deck angular velocity.

Let:

```text
dt_i = t_k - t_i >= 0
omega_D in R^3
```

and define:

```text
D_i^model(omega_D) = Exp(omega_D dt_i)
```

where `Exp` is the SO(3) exponential map.

Fit:

```text
omega_D*
= argmin_omega sum_i || Log( D_i^model(omega)^T D_i^obs ) ||_2^2
```

The current frame has `dt_k=0` and contributes identity consistency only. At least two historical frames are required so the fit is not defined by a single relative observation.

No bias state, angular-acceleration state, robust loss, hand-tuned weight, timing offset or extra smoothing parameter is introduced in the first design.

## 5. Visual-inertial camera relative rotation

After solving `omega_D*`, define:

```text
V_i
= R_CD(t_i)
  Exp(omega_D* dt_i)
  R_CD(t_k)^T
```

By construction:

```text
V_k = I
```

and the absolute historical camera rotations are reconstructed using the unchanged production endpoint anchor:

```text
R_NC^VI0(t_k) = R_NC^P0(t_k)
R_NC^VI0(t_i) = R_NC^P0(t_k) V_i^T
```

Then:

```text
R_NC^VI0(t_i)^T R_NC^VI0(t_k) = V_i
```

exactly, up to numerical roundoff.

## 6. Why this differs from the failed direct gyro routes

The failed VehicleOdometry/SensorCombined direct routes assumed that integrated UAV angular rate itself should be the complete historical camera relative-attitude source.

VI0 instead uses the inertial trajectory only to expose short-window deck relative rotation through the visual Board relation, then fits one deck-motion trajectory across all visual frames and reconstructs camera motion from that jointly constrained geometry.

Therefore the candidate is not a gain change, different gyro topic or smoothing of the same angular-rate signal. It is a cross-modal relative-rotation estimator with an explicit physical nuisance state (`omega_D`).

## 7. Coordinate and multiplication convention

All SO(3) matrices are active coordinate transforms between named frames as written in the subscript convention.

For a vector expressed in deck coordinates:

```text
p_C = R_CD p_D
p_N = R_NC p_C = R_ND p_D
```

hence:

```text
R_ND = R_NC R_CD
```

Historical-to-current relative camera rotation is right-composed in camera coordinates:

```text
DeltaR_C(i,k) = R_NC(t_i)^T R_NC(t_k)
```

The fitter models historical-to-current deck relative rotation with positive `dt_i=t_k-t_i`:

```text
DeltaR_D(i,k) = Exp(omega_D dt_i)
```

Synthetic unit tests must include noncommuting rotations to detect accidental left/right multiplication reversal.

## 8. Time basis

The visual frame time remains the existing ROS/image sample-time basis used by the raw-image CA family.

G2 integration must reuse the frozen causal mapping:

```text
image query time
-> latest valid production timing anchor
-> PX4 native timestamp query
-> native SensorCombined gyro integration
```

The single real native gyro gap remains fail-closed. The fitter receives only complete G2-supported windows and therefore never interpolates across unsupported inertial time.

No future gyro record, future image or future timing anchor is allowed.

## 9. Runtime input/output contract

### Inputs

Per accepted CA window:

```text
historical raw-image Board PnP orientation R_CD(t_i)
G2 inertial camera relative rotations G_i
current production camera attitude R_NC^P0(t_k)
existing camera positions / raw corners / PnP initialization for downstream CA
```

### Output

```text
historical camera rotations R_NC^VI0(t_i)
current endpoint unchanged
runtime availability flag
fit residual diagnostics
```

The first design does not produce a persistent ROS topic or production covariance. It is an offline qualification object only.

## 10. Fail-closed conditions

Reject an origin when any of the following occurs:

- G2 window unavailable because of timing mapping or native support gap;
- fewer than two historical frames;
- insufficient existing CA span;
- visual Board orientation not finite/proper;
- G2 relative rotation not finite/proper;
- least-squares optimizer failure;
- fitted angular velocity nonfinite;
- reconstructed VI0 rotation nonfinite/improper;
- current-anchor identity violated.

Rejected origins do not fall back to P0/G2 under a VI0 label.

## 11. Ground Truth boundary

Ground Truth is forbidden during runtime candidate construction.

The correct execution order is:

```text
load runtime raw visual / timing / SensorCombined evidence
-> construct complete P0/G2/VI0 families and diagnostics
-> freeze origin set and rejection reasons
-> only then load physical UAV/deck Ground Truth for scoring
```

Ground Truth may score relative rotation and downstream endpoint velocity only. It cannot alter `omega_D`, select a window, change support handling or repair a rejected origin.

## 12. Physical source metric

For each historical frame/current pair:

```text
e_R(i,k)
= angle(
    DeltaR_est(i,k)^T
    DeltaR_gt(i,k)
  )
```

Report pooled and oldest-frame statistics.

The material source gate remains:

```text
VI0 pooled RMSE <= 0.75 * P0 pooled RMSE
VI0 pooled P95 <= P0 pooled P95
VI0 oldest RMSE <= 0.75 * P0 oldest RMSE
```

This tests whether the new architecture recovers a substantial fraction of the oracle headroom rather than merely producing a statistically small change.

## 13. Downstream CA semantics

Only after source PASS, replace `rotation_ned_camera` in the existing velocity-assisted CA frames with the VI0 historical rotations while preserving:

```text
camera_position_ned
object_points_deck
image_points_px
camera-relative PnP initialization
W=0.15 s
constant-acceleration solver math
```

The downstream absolute gates remain:

```text
horizontal velocity RMSE <= 0.10 m/s
horizontal velocity P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

## 14. Validity range and known limitations

The constant deck angular-rate assumption is only a local `0.15 s` nuisance model. A positive result would show that cross-modal visual/inertial geometry can recover useful historical camera rotation on the design episode; it would not establish general dynamic-deck validity.

A negative result closes this exact VI0 construction. It does not justify denser optimizer weights, longer windows, bias fitting or timing searches on the same design data.

A positive result still requires a separately pre-registered held-out capture/qualification using the same raw visual + SensorCombined recording contract before any production discussion.

## 15. Safety boundary

VI0 is not a flight-control source in this stage. Production detector/estimator/controller behavior remains unchanged. Dynamic descent/contact, `NAV_LAND` and automatic Disarm remain unauthorized.
