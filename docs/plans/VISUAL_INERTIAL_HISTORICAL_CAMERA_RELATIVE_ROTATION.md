# Visual-Inertial Historical Camera Relative-Rotation Design Qualification Plan

## 1. Goal

The preceding evidence has closed direct reuse of every currently enumerated PX4 rotational topic as a standalone historical camera-attitude source:

```text
VehicleOdometry angular-rate integration          -> NOT SUPPORTED
VehicleAttitude interpolation                     -> NOT SUPPORTED
SensorCombined native-time gyro integration       -> improves but NOT SUPPORTED
VehicleAngularVelocity clean capture contract     -> FAILED
```

At the same time, the frozen oracle decomposition proved:

```text
VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT
```

and showed that replacing only historical relative camera rotation can reduce the frozen CA endpoint horizontal velocity RMSE/P95 from about `0.168/0.283 m/s` to about `0.088/0.147 m/s` while preserving the production current camera-attitude anchor.

This stage therefore tests one higher-level information architecture instead of another topic: use raw Planar-Board visual orientation together with the already-qualified causal SensorCombined native-time gyro propagation to estimate a smoothed historical **camera relative-rotation trajectory** over the frozen `0.15 s` CA window.

This is an offline design-only qualification. It does not authorize a production source switch, Landing Window modification, dynamic descent or contact.

## 2. Frozen evidence boundary

Read only the existing clean design capture:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

This Bag already contains:

- raw camera image + camera_info;
- saved detector / Planar Board configuration;
- VehicleOdometry and its production timing provenance;
- SensorCombined native gyro evidence;
- safe-altitude PIRMPC baseline evidence.

Do not open the historical rigid raw-image held-out episode for promotion in this stage:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

That episode does not contain the same SensorCombined recording contract and cannot be silently reused as a matched held-out cohort. If design passes, held-out acquisition/qualification requires a separate committed plan.

No new SITL run, seed change, gyro bias/gain fit, timing-offset search, history-window sweep, smoothing sweep, solver-weight sweep, camera-extrinsic change or production source switch is allowed.

## 3. Frozen predecessor provenance

The design capture has already frozen the following causal historical-attitude baseline:

```text
P0 pooled relative-rotation RMSE       = 0.00208063 rad
P0 oldest-frame relative RMSE          = 0.00301092 rad
G2 SensorCombined pooled RMSE          = 0.00178387 rad
G2 SensorCombined pooled/P0 ratio      = 0.85737
G2 SensorCombined oldest/P0 ratio      = 0.85529
G2 origin coverage                     = 977/981 = 99.5923%
frame-query PX4-native mapping         = 100%
```

The standalone G2 route failed only because the pre-registered material-recovery requirement was `<=0.75×P0`; its timing/provenance contract itself passed. In the present stage G2 is therefore allowed only as an inertial **relative-motion factor**, not as a promoted output source.

## 4. Frozen candidate

Name the single design candidate:

```text
VI0 = visual-inertial historical camera relative rotation
```

For each G2-supported runtime origin `t_k` in the frozen `W=0.15 s` CA family:

1. Recover each frame's raw-image Planar-Board orientation `R_CD(t_i)` from the already reconstructed Board PnP seed. `R_CD` maps deck coordinates into camera optical coordinates.
2. Reuse G2 to obtain the causal inertial camera relative rotation from historical frame `i` to current frame `k`:

```text
G_i = R_NC^G2(t_i)^T R_NC^G2(t_k)
```

3. Convert that inertial camera motion and the two visual Board orientations into an observed deck relative rotation:

```text
D_i^obs = R_CD(t_i)^T G_i R_CD(t_k)
```

4. Fit exactly one constant deck angular-rate vector over the complete causal window. Let:

```text
dt_i = t_k - t_i >= 0
D_i^model(omega_D) = Exp(omega_D * dt_i)
```

and solve:

```text
omega_D* = argmin sum_i || Log( D_i^model(omega_D)^T D_i^obs ) ||_2^2
```

No robust-loss choice, prior weight or hyper-parameter sweep is allowed. Use ordinary least squares and initialize `omega_D=0`.

5. Reconstruct the visual-inertial camera relative rotation:

```text
V_i = R_CD(t_i) Exp(omega_D* * dt_i) R_CD(t_k)^T
```

6. Keep the current production camera attitude exactly and reconstruct historical absolute camera attitudes only from `V_i`:

```text
R_NC^VI0(t_k) = R_NC^P0(t_k)
R_NC^VI0(t_i) = R_NC^P0(t_k) V_i^T
```

Thus the candidate modifies only historical relative camera rotation. Current camera attitude, camera position trajectory, raw corners and camera-relative PnP initialization remain frozen.

## 5. Raw visual orientation extraction invariant

The existing raw-image frame loader stores:

```text
R_NC^P0
R_ND^init = R_NC^P0 R_CD
```

so the raw PnP orientation must be recovered as:

```text
R_CD = (R_NC^P0)^T R_ND^init
```

This algebraically cancels the production absolute camera orientation. Tests must prove that replacing the stored `R_NC^P0` by another finite rotation while recomposing `R_ND^init` leaves recovered `R_CD` unchanged to numerical precision.

No Ground Truth orientation may be used to generate `R_CD` or `VI0`.

## 6. Frozen time and support rules

Reuse the existing SensorCombined native-time mapping/integration implementation without modification:

- image query time -> PX4 native time uses the frozen causal timing-anchor map;
- native gyro intervals are integrated only when fully supported;
- the existing real native gap remains fail-closed;
- no interpolation across an unsupported native interval;
- no future sample use;
- no manual timing offset.

The VI0 fitter may use only frames present in a G2-supported window. Require:

```text
historical frame count >= 2
window span >= existing CA minimum span
all R_CD finite and proper rotations
all G_i finite and proper rotations
least-squares solve success
all VI0 rotations finite and proper
```

Any violation rejects the origin. It must never fall back to Ground Truth or silently fall back to P0/G2 while claiming VI0 availability.

## 7. Source-level physical scoring

Complete P0/G2/VI0 runtime families before calling any physical Ground Truth loader.

After runtime generation is frozen, score historical-to-current relative camera rotation against physical UAV/camera Ground Truth:

```text
DeltaR_est(t_i,t_k) = R_NC(t_i)^T R_NC(t_k)
DeltaR_gt (t_i,t_k) = R_NC_gt(t_i)^T R_NC_gt(t_k)
e_R = angle( DeltaR_est^T DeltaR_gt )
```

Report for P0, G2 and VI0:

- all-frame pooled count / mean / RMSE / P50 / P95 / max;
- oldest-frame count / mean / RMSE / P50 / P95 / max;
- per-origin visual-inertial fit residual RMSE/P95/max;
- current-anchor mismatch;
- camera-position/raw-pixel/PnP-initialization mutation counts.

## 8. Frozen VI0 source gate

VI0 is supported only if all hold:

```text
runtime origin coverage >= 0.99
query mapping coverage = 1.00
support/mapping/nonfinite/solver failures only reduce coverage fail-closed
current-anchor max mismatch <= 1e-12 rad
camera-position mutation count = 0
raw-pixel mutation count = 0
camera-relative PnP init mutation count = 0
VI0 pooled relative-rotation RMSE <= 0.75 * P0 pooled RMSE
VI0 pooled relative-rotation P95 <= P0 pooled P95
VI0 oldest-frame RMSE <= 0.75 * P0 oldest-frame RMSE
```

The `0.75×` material gate is inherited from the previously frozen historical-attitude source qualifications and must not be relaxed after observing VI0.

## 9. Frozen downstream CA endpoint gate

Only if the VI0 source gate passes, run the unchanged frozen velocity-assisted CA endpoint solver with:

```text
velocity-assisted historical camera translation
+ VI0 historical camera attitude
+ raw Board corners
+ preserved camera-relative PnP initialization
+ W = 0.15 s
+ unchanged constant-acceleration solver
```

Required CA endpoint gates:

```text
coverage >= 0.90
nonfinite = 0
horizontal endpoint velocity RMSE <= 0.10 m/s
horizontal endpoint velocity P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
solver failure = 0
```

If the VI0 source gate fails, the CA endpoint solver must not run.

## 10. Frozen classification

Apply in this order:

```text
P0/G2 predecessor provenance mismatch
-> VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_PROVENANCE_MISMATCH

VI0 runtime support / construction gate fails before GT scoring
-> VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_RUNTIME_SUPPORT_FAILED

runtime construction PASS but source-quality gate FAIL
-> VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_SOURCE_NOT_SUPPORTED

source gate PASS but CA endpoint gate FAIL
-> VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED

source gate PASS and CA endpoint gate PASS
-> VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_SUPPORTED_FOR_HELDOUT_PLAN
```

No threshold rescue is allowed after classification.

## 11. Implementation landing

Add only offline evaluation code and tests:

```text
scripts/evaluate_visual_inertial_historical_camera_relative_rotation.py
src/aruco_precision_landing_cpp/test/test_visual_inertial_historical_camera_relative_rotation.py
```

Register the Python test in the existing package CMake test list.

Reuse rather than duplicate:

- `generate_b0_runtime_windows` / frozen CA solver helpers;
- `runtime_families` from SensorCombined native-time gyro qualification;
- `rotation_geodesic` / SO(3) exponential helpers;
- raw-image Board PnP `CornerFrame` state;
- existing Ground Truth loader/scorer utilities.

Do not modify production C++ nodes, YAML runtime parameters, launch files or recorder topics.

## 12. Required regression tests

At minimum cover:

1. exact visual identity when deck and camera are static;
2. exact synthetic recovery for nonzero constant deck angular rate;
3. exact synthetic recovery with simultaneous camera rotation and deck rotation;
4. current-anchor identity;
5. recovered `R_CD` independence from absolute production camera attitude;
6. improper/nonfinite rotation rejection;
7. insufficient-history rejection;
8. optimizer failure / nonfinite fail-closed behavior;
9. classification precedence;
10. source-gate `0.75×` boundaries;
11. anti-leakage: Ground Truth loader cannot be called during runtime family generation;
12. anti-held-out: evaluator contains no automatic held-out access;
13. anti-CA: downstream CA is not called when source gate fails.

## 13. Validation before completion

Run:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_visual_inertial_historical_camera_relative_rotation.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_visual_inertial_historical_camera_relative_rotation.py \
  results/runtime_attitude_source_capture_20260902/combined_s1

colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

## 14. Safety boundary

This stage remains safe-altitude and offline only. The following remain forbidden:

```text
Ground Truth in runtime estimator/controller
production attitude/source switch
Landing Window/state-machine changes
future horizontal twist production use
sequence-controller authority
relative descent
final descent
touchdown/contact
NAV_LAND
automatic Disarm
```

A positive design result only authorizes a new held-out validation plan; it does not authorize descent or production promotion.
