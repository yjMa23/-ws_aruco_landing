# Instantaneous Camera-Twist Compensated Visual Deck-Velocity Architecture

## Conclusion

```text
INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION
```

The theory/build stage is complete. The new architecture avoids every closed historical-camera-motion path by solving Board motion directly in the current camera frame and treating runtime camera twist as a known instantaneous input.

## Frozen construction

The visual primitive remains the committed adjacent-frame same-corner KLT track and current PnP metric Board plane. No previous camera pose is reconstructed.

The selected latest-prior VehicleOdometry record provides, from the same timestamp/reset source:

```text
R_NB
v_B^N
omega_B^B
```

with a maximum age of `0.024 s` and release/sample time no later than the current image.

The frozen camera twist is

```text
R_NC = R_NB R_BC
omega_C^C = R_CB omega_B^B
v_C^N = v_B^N + R_NB (omega_B^B x t_BC^B)
```

For each current metric Board point, the normalized image-motion equation is

```text
qdot_i + J_i (omega_C^C x P_i^C)
= J_i [I  -[r_i^C]_x] [u^C ; omega_D^C]
```

and the deck-origin velocity is reconstructed directly as

```text
v_D^N = v_C^N + R_NC u^C.
```

Candidate sample/release time is the current image time. This choice avoids midpoint attitude interpolation and any future bracketing VehicleOdometry sample; the existing lag gate will reject endpoint semantics if it causes material delay.

## Distinction from failed routes

This architecture does not:

- difference per-frame PnP poses;
- optimize a historical pose/twist trajectory;
- finite-difference previous/current camera poses;
- replace translation and rotation independently;
- integrate VehicleOdometry v+omega into a historical camera SE(3) pose.

The camera lever-arm term is computed coherently from the same angular-rate record as the camera angular image-flow compensation.

## Frozen gates

```text
candidate coverage                  >= 99%
future receipt/sample-time usage    = 0
motion sample age                   <= 0.024 s for every candidate
horizontal deck velocity RMSE       <= 0.10 m/s
horizontal deck velocity P95        <= 0.20 m/s
abs(best lag)                       <= 0.05 s
pixel residual P95                  <= 2 px equivalent
chronological blocks                = 5/5 evaluable
worst-block RMSE                    <= 0.12 m/s
rank                                = 6
scaled condition                    <= 1e3
```

Design data is only `results/runtime_attitude_source_capture_20260902/combined_s1`. Runtime candidates must be frozen before Ground Truth scoring. Any design failure blocks reserved rigid held-out access and forbids same-data retuning.

## Safety

No production source, configuration, SITL, Landing Window, state machine, descent/contact, `NAV_LAND`, or automatic Disarm capability changes in this stage.
