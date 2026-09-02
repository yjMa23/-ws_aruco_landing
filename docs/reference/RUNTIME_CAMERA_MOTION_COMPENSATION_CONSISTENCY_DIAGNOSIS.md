# Runtime Camera-Motion Compensation Consistency Diagnosis Theory

## 1. Purpose

The image-space deck-motion estimator does not observe deck motion directly in an inertial frame. Raw corner motion contains both deck motion and camera/UAV motion. The runtime reconstruction therefore depends on the sample-time camera pose used to remove camera motion.

The previous oracle decomposition showed a large performance gap when recorded camera motion was replaced by GT camera motion. The subsequent constant-acceleration endpoint model removed the separate midpoint/endpoint time-semantic error but did not improve practical velocity accuracy. This diagnosis isolates the camera-motion path itself without changing production behavior.

## 2. Frames

Use project-standard frames:

```text
N = local_ned
B = base_link_frd
C = camera_optical
```

The runtime camera transform is:

```text
T_N_C(t) = T_N_B(t) T_B_C
```

where `T_B_C` is the saved camera extrinsic and `T_N_B(t)` is reconstructed from PX4 VehicleOdometry using the saved odometry timing provenance.

The offline oracle camera transform is:

```text
T_N_C,GT(t) = T_N_B,GT(t) T_B_C
```

using the same frozen extrinsic. Therefore any recorded-vs-GT difference comes from the body pose/timing path and its propagation through the configured extrinsic; GT does not redefine the camera mounting geometry.

## 3. Runtime sample-time reconstruction

The frozen runtime chain is:

```text
PX4 timestamp_sample
-> recorded odometry timing provenance
-> mapped controller/ROS sample time
-> interpolation in local NED
-> body pose T_N_B(t)
```

Position interpolation is linear between adjacent mapped odometry samples. Orientation interpolation uses quaternion SLERP.

For diagnostic offset `delta_t`:

```text
T_N_B,delta(t) = interpolate_runtime_odometry(t + delta_t)
T_N_C,delta(t) = T_N_B,delta(t) T_B_C
```

The offset changes only which already-recorded runtime odometry time is queried. It does not alter GT time, images, camera intrinsics, detector output, or extrinsic parameters.

## 4. Absolute body/camera pose error

At image time `t`, define body position error:

```text
e_pB(t,delta) = ||p_N_B,delta(t) - p_N_B,GT(t)||_2
```

and camera position error:

```text
e_pC(t,delta) = ||p_N_C,delta(t) - p_N_C,GT(t)||_2
```

For rotations `R1,R2`, geodesic rotation error is:

```text
angle(R1,R2) = acos(clamp((trace(R1^T R2)-1)/2,-1,1))
```

so:

```text
e_RB(t,delta) = angle(R_N_B,delta(t), R_N_B,GT(t))
e_RC(t,delta) = angle(R_N_C,delta(t), R_N_C,GT(t))
```

Absolute pose error is useful for frame/bias inspection but is not the primary deck-velocity diagnostic because a constant global pose bias can cancel in short-window motion differences.

## 5. Short-window relative camera motion

The joint visual velocity estimator uses trailing image history. Therefore the primary diagnostic compares camera motion over the same fixed horizon:

```text
H = 0.20 s
```

Recorded camera displacement:

```text
delta_p_C,rec(t,delta) = p_N_C,delta(t) - p_N_C,delta(t-H)
```

GT camera displacement:

```text
delta_p_C,GT(t) = p_N_C,GT(t) - p_N_C,GT(t-H)
```

Horizontal displacement error vector:

```text
e_dp_NE = [delta_p_rec_N-delta_p_GT_N,
           delta_p_rec_E-delta_p_GT_E]
```

and scalar error:

```text
||e_dp_NE||_2
```

The motion-equivalent horizontal velocity error is:

```text
e_v_equiv = ||e_dp_NE||_2 / H
```

This has the same units as the deck horizontal-velocity source-quality gate and directly measures how much false apparent motion can be injected by camera-motion compensation over the estimator window.

## 6. Relative camera rotation

Define camera rotation increment over the same window:

```text
Delta_R_rec = R_N_C,delta(t-H)^T R_N_C,delta(t)
Delta_R_GT  = R_N_C,GT(t-H)^T R_N_C,GT(t)
```

The relative-rotation increment error is:

```text
e_dR = angle(Delta_R_rec, Delta_R_GT)
```

This metric separates short-window angular-motion consistency from an absolute orientation bias.

## 7. Body-vs-camera decomposition

Compute the same short-window displacement and rotation-increment metrics for body pose `T_N_B`.

Because:

```text
p_N_C = p_N_B + R_N_B p_B_C
R_N_C = R_N_B R_B_C
```

camera translation error can contain contributions from both body translation and body attitude acting through the camera lever arm. Comparing body and camera motion metrics therefore provides a deterministic decomposition boundary:

- if body translation motion is already poor, camera translation cannot be trusted regardless of extrinsic propagation;
- if body translation is good but camera translation is worse, attitude/lever-arm propagation is implicated;
- if body angular motion is poor, camera angular motion inherits that error because `R_B_C` is fixed;
- if both body and camera motion are accurate, the remaining deck-velocity error must be sought elsewhere.

This diagnosis cannot by itself prove that the static extrinsic values are physically correct because GT camera pose uses the same saved extrinsic. It can only identify inconsistency introduced by runtime body pose/timing and the mathematical propagation of that frozen extrinsic.

## 8. Frozen offset grid and selection

Evaluate exactly:

```text
{-0.100,-0.075,-0.050,-0.025,0.000,+0.025,+0.050,+0.075,+0.100} s
```

For each offset, compute the horizontal motion-equivalent velocity RMSE.

Let:

```text
E0    = RMSE at delta_t=0
Ebest = minimum RMSE on the frozen grid
```

Tie break:

1. smaller absolute offset;
2. negative offset.

The materiality ratio is:

```text
rho = Ebest / E0
```

Classification:

```text
TIMING_OFFSET_MATERIAL
if |delta_best| >= 0.025 s, Ebest <= 0.10 m/s, rho <= 0.70

TIMING_OFFSET_PARTIAL
if |delta_best| >= 0.025 s, Ebest > 0.10 m/s, rho <= 0.70

TIMING_NOT_DOMINANT
otherwise
```

The `0.10 m/s` absolute level is inherited from the frozen deck horizontal-velocity source-quality RMSE gate. The `30%` reduction criterion prevents small numerical differences from being called a dominant timing mechanism.

## 9. Coverage

An image-time origin is eligible for a given offset only if all required states exist:

```text
runtime odometry at t+delta
runtime odometry at t-H+delta
GT UAV pose at t
GT UAV pose at t-H
```

Coverage is reported against the common zero-offset raw-image origin cohort. Missing shifted-support samples remain visible and cannot be silently removed from the denominator.

## 10. Causality and interpretation

The diagnostic offset is not a production correction. GT is used only after the recorded runtime camera/body trajectory has been reconstructed for each pre-registered offset.

A material nonzero best offset establishes only that a fixed timing alignment error is plausible and large enough to explain a meaningful part of the camera-motion error. Any production timing correction requires a separate plan and held-out qualification using only runtime-observable signals.

A `TIMING_NOT_DOMINANT` result closes fixed-offset rescue and directs the next diagnosis toward body pose value/frame quality or other sensor-layer effects.

## 11. Safety boundary

Nothing in this document authorizes modification of:

- production odometry mapping;
- camera extrinsic;
- ArUco/Planar Board estimator;
- DeckMotionEstimator;
- Relative MPC/controller;
- Landing Window/state machine;
- dynamic descent/contact;
- `NAV_LAND` or automatic Disarm.
