# Coherent Runtime Camera Relative-Motion Source Qualification

## Conclusion

```text
COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_DESIGN_NOT_SUPPORTED
```

The pre-registered coherent camera SE(3) source was implemented and evaluated on the design episode only. Runtime provenance, coverage, causality, reset/support and endpoint-anchor contracts all passed, but the reconstructed camera-motion source was materially worse than the committed B0 camera-motion baseline. The design gate therefore failed and the reserved rigid held-out episode was not opened for promotion.

## Provenance

Implementation/qualification plan commit:

```text
0a097ab plan coherent runtime camera motion qualification
```

Theory/build checkpoint:

```text
8c29381 define coherent runtime camera relative motion source
```

Design input only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

No new SITL or Bag was generated. Production code/config, Landing Window, state machine, descent/contact, `NAV_LAND` and automatic Disarm were unchanged.

## Runtime-only source contract

The candidate uses one VehicleOdometry-derived motion stream containing NED velocity and body-FRD angular velocity under one mapped timestamp/reset/release contract. The current B0 body/camera pose is the only endpoint anchor. Translation is reconstructed by causal piecewise integration and attitude by backward right-multiplicative SO(3) integration, then the frozen body-to-camera extrinsic is composed once so camera lever-arm translation and rotation remain coupled.

Frozen source constraints:

```text
maximum support gap                    = 0.024 s
future image usage                     = 0 required
future odometry usage                  = 0 required
future receipt usage                   = 0 required
future sample-time usage               = 0 required
reset crossing                         = fail closed
current endpoint anchor mismatch       = 0 required
```

Observed source provenance:

```text
B0 origin replay                       = 983 / 983 exact
B0 measurement-time max mismatch       = 0.0 s
B0 velocity max mismatch               = 0.0 m/s
eligible origins                       = 983
candidate origins                      = 983
candidate coverage                     = 100%
future image / odometry usage          = 0 / 0
future receipt / sample usage          = 0 / 0
boundary/reset/gap/integration fail    = 0 / 0 / 0 / 0
anchor mismatch position/rotation      = 0 / 0
mapped motion samples                  = 4600
raw VehicleOdometry                    = 4693
history-inserted timing records        = 4600
missing timing-map records             = 93
invalid pose/velocity frame            = 0 / 0
nonfinite velocity/angular rate        = 0 / 0
```

The source rejected later data rather than using it causally: future-receipt and future-sample reference rejection counters were nonzero, while actual future-use counters remained zero.

## Frozen camera-motion score

Pre-registered camera-motion gates:

```text
coverage                               >= 99%
future receipt/sample use              = 0
RMSE                                   <= 0.08 m/s
P95                                    <= 0.14 m/s
RMSE / B0 camera-motion RMSE           <= 0.70
```

Observed:

| Quantity | B0 | Coherent source | Gate |
| --- | ---: | ---: | --- |
| horizontal camera-motion RMSE | 0.171686 m/s | 0.218933 m/s | FAIL |
| horizontal camera-motion P95 | 0.300078 m/s | 0.369085 m/s | FAIL |
| RMSE ratio vs B0 | 1.0 | 1.275192 | FAIL |
| origin coverage | 100% | 100% | PASS |
| future receipt/sample use | 0 / 0 | 0 / 0 | PASS |

Thus coherent interval integration does not reproduce the strong physical C0 oracle recovery. It worsens the camera-motion source relative to B0.

## Unchanged tracked deck-velocity score

The coherent camera motion was then passed through the unchanged tracked Board KLT/PnP/twist path.

```text
horizontal velocity RMSE               = 0.217277 m/s
horizontal velocity P95                = 0.361743 m/s
best lag                               = 0.00 s
exact previous-pixel residual P95      = 0.223071 px
5-block RMSE                           = 0.177600 / 0.210930 / 0.223652 / 0.235633 / 0.233558 m/s
worst-block RMSE                       = 0.235633 m/s
```

Only best-lag, pixel-residual and block-count gates pass. The frozen `0.10/0.20 m/s` accuracy gate and `0.12 m/s` worst-block gate fail strongly.

## Interpretation

This result closes the exact architecture of reconstructing a frame-pair camera SE(3) transform by causally integrating the existing VehicleOdometry NED velocity and body-FRD angular rate and then substituting that integrated historical camera pose into the tracked optical-flow solver.

It does **not** negate the earlier physical C0 oracle result. Instead it shows that the required camera-motion information cannot be recovered accurately enough by this interval-integration construction from the existing runtime signals.

Do not rescue this branch by changing the 24 ms support gap, fitting gain/bias, changing the integration rule, relaxing receipt/sample-time causality, or tuning against the same design episode.

The next architecture, if pursued, must avoid reconstructing a historical camera pose through interval integration. A distinct admissible direction is an **instantaneous camera-twist compensated visual deck-velocity formulation**: use current/midpoint VehicleOdometry linear/angular motion to form instantaneous camera twist (including the camera lever arm) and place that known camera twist directly in the adjacent-frame image-motion equation, solving deck twist without finite-differencing or integrating camera poses.

## Validation

```text
coherent targeted regression          = 10/10 PASS
tracked-velocity predecessor           = 12/12 PASS
git diff --check                       = PASS
fresh full workspace regression        = 545 tests, 0 errors, 0 failures, 0 skipped
```

## Held-out and safety boundary

```text
reserved rigid held-out promotion access = 0
production source switch                  = forbidden
Ground Truth runtime use                  = forbidden
new SITL / seed                            = forbidden
Landing Window change                      = forbidden
dynamic descent/contact                    = disabled
NAV_LAND                                   = forbidden
automatic Disarm                           = forbidden
```
