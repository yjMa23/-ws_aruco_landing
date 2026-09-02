# Temporally Persistent Visual Deck-Velocity Architecture Result

## Conclusion

```text
TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION
```

The architecture review is complete. The selected source is a two-frame, same-feature optical-flow measurement with fixed current Board-plane metric anchoring and recorded camera ego-motion compensation. It is structurally distinct from both previously failed visual families:

- it does not differentiate independently solved per-frame Board poses;
- it does not jointly optimize a multi-frame Board pose/twist trajectory.

The temporal information primitive is the KLT displacement of the same physical calibrated Board corner across adjacent raw images.

## Frozen formulation

At current image time `t_k`, production-style Planar Board PnP supplies only the current metric Board plane. Previous calibrated Board corners are tracked to the current raw image using fixed forward/backward pyramidal LK. Current tracked pixels are lifted to the metric plane, the known previous/current camera poses remove UAV/camera ego motion, and one unregularized 6-state linear least-squares solve estimates interval-average deck translation/angular velocity in local NED.

Natural measurement timing is frozen as:

```text
sample time  = (t_prev + t_current) / 2
release time = t_current
```

with `0.020 <= dt <= 0.050 s`.

Frozen LK/solve rules include:

```text
winSize=(21,21)
maxLevel=3
criteria=(EPS|COUNT,30,0.01)
minEigThreshold=1e-4
forward-backward threshold=1.0 px
minimum tracks=8
minimum unique markers=2
rank(A)=6
cond2(column-scaled A)<=1e3
```

There is no robust loss, regularization, velocity prior, clipping, smoothing, multi-window search, nonlinear refinement, GT scale, or source blend.

## Frozen source gates

Design and held-out gates are fixed before implementation:

```text
raw sensor-input contract                PASS
future image/odometry use                0
candidate coverage                       >=95%
finite emitted output                    100%
horizontal velocity RMSE                 <=0.10 m/s
horizontal velocity P95                  <=0.20 m/s
abs(best lag)                            <=0.05 s
exact pixel residual P95                 <=2.0 px
chronological blocks                     5/5 evaluable
worst block horizontal RMSE              <=0.12 m/s
```

Design uses only `results/runtime_attitude_source_capture_20260902/combined_s1`. Held-out physical scoring is authorized only after design PASS and then uses the unchanged source on `/var/tmp/ws_aruco_landing_capture/causal_multiframe_board_orientation_heldout_capture_20260902/rigid_body_motion_s1`.

## Existing implementation support

No dependency or runtime recorder change is needed. Existing OpenCV 4.5.4 provides `calcOpticalFlowPyrLK` and `undistortPoints`; existing raw-image, CameraInfo, mapped VehicleOdometry, Board calibration/PnP and camera-extrinsic helpers are reusable.

The complete theory and build contracts are:

- `docs/reference/TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_MEASUREMENT.md`
- `docs/reference/TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_BUILD.md`

## Safety boundary

This result authorizes only an offline evaluator/test implementation. It does not authorize a production source switch, new SITL, Landing Window changes, relative/final descent, contact, `NAV_LAND`, or automatic Disarm.
