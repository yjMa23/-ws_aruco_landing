# Runtime Camera Linear-Velocity Source Scoring Against Qualified Native GT

## Conclusion

```text
CURRENT_CAMERA_LINEAR_VELOCITY_RECORDED_SOURCES_LIMITED
```

The newly qualified simulator-native GT odometry closes the previous physical-reference blocker and allows the existing causal runtime camera-linear-velocity audit to score both recorded PX4 sources on the full design cohort. Neither `VehicleOdometry` nor `VehicleLocalPosition` satisfies the pre-registered absolute source-quality gates, and `VehicleLocalPosition` provides no material rescue over `VehicleOdometry`.

This is an offline design result only. No production source was changed and reserved rigid held-out data was not accessed.

## Frozen provenance

Plan:

```text
1328fbc plan runtime camera linear velocity source scoring
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

Offline reference:

```text
/simulation/uav/ground_truth_odometry
```

The Bag is the same clean capture already qualified as:

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING
```

No new SITL or Bag was generated for this stage.

## Minimal evaluator change

The historical audit evaluator previously hard-coded legacy:

```text
/simulation/uav/ground_truth_pose
```

which has zero twist. Test-first regression added an explicit GT-topic selection contract while preserving the legacy default. Before implementation:

```text
10 tests
1 failure
```

The single new failure required an explicit `gt_topic` parameter. The evaluator now supports:

```text
--gt-topic /simulation/uav/ground_truth_odometry
```

while `GT_TOPIC=/simulation/uav/ground_truth_pose` remains the default for historical reproducibility.

After the minimal change:

```text
10/10 unit tests PASS
```

No scoring threshold, causal mapper, lag grid, camera extrinsic, angular-rate treatment, or production path changed.

## Native-GT physical validation inside the scoring evaluator

The scoring evaluator independently revalidated the selected GT rather than trusting the earlier capture validator by declaration.

Cohort:

```text
runtime origins          = 982
physical origins         = 982
physical coverage        = 100%
GT raw count             = 3959
GT invalid count         = 0
frame_id                 = world (3959/3959)
child_frame_id           = x500_mono_cam_down_0/base_link (3959/3959)
```

Empirical frame test:

```text
body-hypothesis horizontal RMSE = 0.0284830 m/s
world-hypothesis horizontal RMSE = 0.0885137 m/s
body/world RMSE ratio            = 0.321792
body angular RMSE                = 0.0415058 rad/s
central-difference span P95      = 24 ms
physical frame/coverage gate     = PASS
```

Thus runtime-source scoring was authorized by the plan's first stop rule.

## VehicleOdometry score

Causal source provenance:

```text
candidate count        = 982/982
coverage               = 100%
source age P50/P95/max = 5.999 / 13.909 / 14.444 ms
source rate approx     = 123.38 Hz
future receipt/sample  = 0 by existing causal selector contract
```

Camera horizontal velocity:

```text
RMSE     = 0.130437 m/s
P95      = 0.201625 m/s
best lag = 0.00 s
```

Chronological block RMSE:

```text
0.121032
0.131046
0.140140
0.140575
0.117721 m/s
```

Worst block:

```text
0.140575 m/s
```

Against the frozen absolute gates:

```text
coverage >= 99%              PASS
RMSE <= 0.10 m/s             FAIL
P95 <= 0.20 m/s              FAIL
abs(best lag) <= 0.05 s      PASS
5/5 chronological blocks     PASS
worst-block RMSE <= 0.12     FAIL
future receipt/sample use=0  PASS
```

Therefore the existing `VehicleOdometry` current camera-linear source is not accurate/stable enough for promotion under this design contract.

## VehicleLocalPosition score

Mapper / causal provenance:

```text
raw VLP               = 2369
valid XY              = 2369
mapped                = 2369
mapper coverage       = 100%
candidate count       = 982/982
runtime coverage      = 100%
source age P50/P95/max= 10.009 / 22.005 / 22.704 ms
source rate approx    = 50.15 Hz
future mapper/sample  = 0 by latest-prior mapper contract
```

Camera horizontal velocity:

```text
RMSE     = 0.130593 m/s
P95      = 0.203054 m/s
best lag = 0.00 s
```

Chronological block RMSE:

```text
0.120187
0.131743
0.140571
0.140783
0.117911 m/s
```

Worst block:

```text
0.140783 m/s
```

Frozen absolute gates:

```text
coverage >= 99%              PASS
RMSE <= 0.10 m/s             FAIL
P95 <= 0.20 m/s              FAIL
abs(best lag) <= 0.05 s      PASS
5/5 chronological blocks     PASS
worst-block RMSE <= 0.12     FAIL
future receipt/sample use=0  PASS
```

Material rescue versus VehicleOdometry:

```text
VehicleOdometry RMSE = 0.130437 m/s
VLP RMSE             = 0.130593 m/s
RMSE ratio           ≈ 1.00119
absolute decrease    < 0 m/s
required ratio       <= 0.80
required decrease    >= 0.02 m/s
material rescue      = FAIL
```

VLP is therefore not a useful independent rescue path in this capture.

## Interpretation

Three points are now supported without tuning:

1. The previous inability to score runtime velocity was caused by the legacy zero-twist GT publisher, not by absence of causal runtime candidates.
2. Both PX4 runtime candidates have full causal coverage and zero best-lag offset, so the current blocker is not missing samples, gross timestamp lag, or VLP clock mapping.
3. Their nearly identical `~0.1305 m/s` camera-horizontal RMSE and similar block structure indicate a shared PX4 state-estimation limitation rather than a source-selection benefit from switching `VehicleOdometry` to `VehicleLocalPosition`.

This does not yet prove that PX4 body-linear velocity is the sole cause of the remaining visual deck-velocity error. The highest-value next diagnosis is a full-coverage native-GT **linear-motion oracle substitution** inside the already frozen instantaneous camera-twist visual deck-velocity estimator: replace only the runtime camera linear-velocity term with qualified native GT while retaining runtime angular rate, image flow, current geometry, timestamps, and all visual source gates. That directly tests whether correcting this shared linear-motion channel is sufficient to close the deck-velocity source gate.

## Safety / anti-tuning boundary

This stage:

- did not access `rigid_body_motion` held-out data;
- did not generate a new Bag;
- did not modify production C++/YAML;
- did not switch VehicleOdometry/VLP into a new production path;
- did not tune gain, bias, lag, smoothing, mapper behavior, angular-rate treatment, KLT/PnP, or thresholds;
- did not enable Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
