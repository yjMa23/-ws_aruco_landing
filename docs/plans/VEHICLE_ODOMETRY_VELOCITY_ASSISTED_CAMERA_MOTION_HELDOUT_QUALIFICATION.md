# VehicleOdometry Velocity-Assisted Camera-Motion Held-Out Qualification Plan

## 1. Goal

Qualify whether the already-supported mapped PX4 `VehicleOdometry.velocity` field can replace position differencing **only inside the historical camera-translation reconstruction used by the offline raw-image motion estimator**, while preserving the production endpoint anchor, body attitude, camera extrinsic, raw corners, solver semantics, and all safety boundaries.

This stage remains offline-only. It does not modify production camera poses, the ArUco detector, DeckMotionEstimator, controller, Landing Window, state machine, descent/contact logic, `NAV_LAND`, or Disarm.

## 2. Frozen evidence split

Design episode:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Held-out episode:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

The held-out episode must not be opened until the complete velocity-assisted camera architecture and any image-space window selection have passed the design gates. No held-out retuning is allowed.

No new SITL run or seed is allowed in this stage.

## 3. Frozen camera-translation architecture

For each causal image-space origin `t_k`, current body pose remains the production-recorded mapped/interpolated pose:

```text
p_B,assist(t_k) = p_B,prod(t_k)
R_B,assist(t_i) = R_B,prod(t_i) for every historical frame t_i <= t_k
```

Historical body translation is reconstructed backward from the current production position anchor using mapped NED VehicleOdometry velocity:

```text
p_B,assist(t_i)
= p_B,prod(t_k)
- integral_{t_i}^{t_k} v_B,NED(tau) d tau
```

where the integral uses the exact piecewise-linear/trapezoidal velocity semantics frozen by the previous design diagnosis.

Camera pose is then:

```text
p_C,assist(t_i) = p_B,assist(t_i) + R_N_B,prod(t_i) p_B_C
R_N_C,assist(t_i) = R_N_B,prod(t_i) R_B_C
```

The current endpoint remains exactly anchored to production position. No position/velocity blend, gain, bias, smoothing, clipping, timing offset, or GT correction is allowed.

## 4. Frozen motion-layer horizon and baseline

Primary camera-motion qualification uses exactly:

```text
H = 0.20 s
```

For each eligible image origin compare:

```text
Production camera motion:
  p_C,prod(t) - p_C,prod(t-H)

Velocity-assisted camera motion:
  p_C,assist(t) - p_C,assist(t-H)

GT camera motion:
  p_C,GT(t) - p_C,GT(t-H)
```

GT uses the same frozen camera extrinsic and exists only for offline scoring.

## 5. Design motion-layer gate

On `combined_s1`, the assisted camera-motion layer must satisfy all:

```text
coverage >= 99%
horizontal motion-equivalent RMSE <= 0.10 m/s
horizontal motion-equivalent P95 <= 0.20 m/s
assisted RMSE / production RMSE <= 0.75
nonfinite count = 0
```

The production baseline must reproduce the previous zero-offset camera-motion RMSE within:

```text
abs(R_prod - 0.11596116988765744) <= 0.0005 m/s
```

If this design motion gate fails, freeze NOT_SUPPORTED and stop before any held-out access.

## 6. Frozen image-space candidate family

Only after the design motion-layer gate passes, evaluate the existing constant-acceleration joint image-space endpoint-velocity model using the velocity-assisted camera poses.

The model/solver remains exactly the previously frozen CA candidate:

```text
state = [delta_p0(3), delta_theta0(3), v0(3), a0(3), omega0(3)]
translation = p0 + v0*tau + 0.5*a0*tau^2
rotation    = Exp(omega0*tau) R0
least_squares = trf / linear loss / max_nfev=80 / tol=1e-8
same 15-D parameter bounds
same current-frame Planar Board PnP initialization
same constant-twist initialization helper
```

The only design candidate windows are inherited unchanged:

```text
W in {0.15, 0.20} s
```

No new window is allowed.

## 7. Design image-space gate and selection

For each W on `combined_s1`, PASS requires:

```text
coverage >= 90%
nonfinite count = 0
horizontal endpoint-velocity RMSE <= 0.10 m/s
horizontal endpoint-velocity P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

If both pass, select the lowest design endpoint-velocity RMSE; exact ties choose the shorter W.

If no W passes, freeze:

```text
VELOCITY_ASSISTED_CAMERA_MOTION_CA_ENDPOINT_VELOCITY_NOT_SUPPORTED
```

and stop before held-out access even though the motion layer itself may have design support.

## 8. Held-out execution

Only if both design motion-layer and design image-space gates pass may the evaluator open exactly:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No parameter/window selection is performed on held-out.

### Held-out motion gate

Apply the same absolute gates:

```text
coverage >= 99%
RMSE <= 0.10 m/s
P95 <= 0.20 m/s
assisted RMSE / production RMSE <= 0.75
nonfinite = 0
```

The held-out production baseline is measured but not used for tuning.

### Held-out image-space gate

Score exactly the design-selected W with the same CA model and absolute gates:

```text
coverage >= 90%
nonfinite = 0
RMSE <= 0.10 m/s
P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

## 9. Promotion labels

If design motion PASS but design image-space FAIL:

```text
VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_DESIGN_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED
```

If design gates PASS but held-out motion FAIL:

```text
VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_HELDOUT_NOT_SUPPORTED
```

If held-out motion PASS but held-out CA endpoint FAIL:

```text
VELOCITY_ASSISTED_CAMERA_MOTION_CA_ENDPOINT_VELOCITY_HELDOUT_NOT_SUPPORTED
```

Only if all design and held-out gates PASS freeze:

```text
VELOCITY_ASSISTED_CAMERA_MOTION_CA_ENDPOINT_VELOCITY_SUPPORTED_FOR_CA_OBSERVATION_QUALIFICATION
```

Even this strongest label authorizes only a later CA-observation qualification; it does not authorize production source replacement.

## 10. Causality and anti-leakage

Runtime candidate generation may use only:

- raw images/corners and camera_info;
- mapped VehicleOdometry position at current endpoint;
- mapped NED VehicleOdometry velocity over causal history;
- mapped production body attitude over causal history;
- frozen camera extrinsic and Planar Board config.

Forbidden:

- GT in candidate generation;
- future image or future velocity beyond origin `t_k`;
- held-out-selected window/threshold;
- position/velocity blending;
- timing-offset correction;
- velocity bias/gain fit;
- smoothing, clipping or robust-loss rescue;
- production code/config modification;
- Landing Window/state-machine modification;
- dynamic descent/contact;
- `NAV_LAND` or automatic Disarm.

## 11. Stage completion

Before implementation, commit this plan with exact theory/reference and build/validation documents.

After qualification:

1. freeze the design/held-out result without retry;
2. synchronize `SYSTEM_OVERVIEW`, `DATA_PROVENANCE`, `OPERATIONS`, root/package README, docs index and `NEXT_DEVELOPMENT_PLAN`;
3. run full workspace regression;
4. commit the completed stage.
