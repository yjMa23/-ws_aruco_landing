# Instantaneous Visual Deck-Velocity Native-GT Linear-Motion Oracle

## Conclusion

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_NOT_DOMINANT
```

On the clean qualified `combined_s1` design capture, replacing only the instantaneous estimator's runtime body-origin linear velocity with native-GT body linear velocity at the **current image time** does not recover the visual deck-velocity source. It materially worsens horizontal RMSE while all source-support and B0-provenance gates pass.

This result closes the exact current-image GTL0 substitution branch. It does not authorize a production source switch and it does not prove that PX4 body-linear velocity is irrelevant under all timing/coherence constructions.

## Frozen provenance

Plan commit:

```text
0728475 plan native gt linear motion oracle
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL or Bag was generated. Reserved `rigid_body_motion` was not accessed.

## Test-first implementation

A new deterministic regression was written before the diagnostic module existed. Initial execution stopped with:

```text
ModuleNotFoundError:
diagnose_instantaneous_visual_deck_velocity_native_gt_linear_motion_oracle
```

The implementation then added only an offline diagnostic script plus CTest registration. The test covers:

- strict native-GT body-linear interpolation;
- exact-sample support;
- `25 ms` bracket fail-closed behavior;
- runtime attitude/angular lever-arm preservation when only body linear changes;
- absolute gate boundaries;
- material-recovery and classification precedence.

After implementation:

```text
new oracle regression                         7/7 PASS
predecessor instantaneous residual oracle     6/6 PASS
native-GT runtime source audit               10/10 PASS
```

## B0 exact replay

The diagnostic first rebuilds the existing instantaneous camera-twist estimator without native GT.

Per-origin replay:

```text
rich origins             = 982
authoritative candidates = 982
max time mismatch        = 0 s
max velocity mismatch    = 0 m/s
PASS
```

Aggregate replay against the authoritative existing evaluator:

```text
RMSE mismatch       = 0
P95 mismatch        = 0
best-lag mismatch   = 0
PASS
```

Authoritative B0 on this new clean capture:

```text
candidate coverage    = 100%
finite coverage       = 100%
horizontal RMSE       = 0.1057151 m/s
horizontal P95        = 0.2099790 m/s
best lag              = -0.05 s
worst-block RMSE      = 0.1240036 m/s
```

B0 therefore narrowly fails the same frozen absolute source gates on this capture, but the oracle diagnosis is valid because replay is exact.

## Native-GT support

The selected native GT topic remains:

```text
/simulation/uav/ground_truth_odometry
```

The diagnostic independently reuses the committed empirical frame validation:

```text
GT raw count                         = 3959
GT invalid count                     = 0
body-hypothesis horizontal RMSE      = 0.0284830 m/s
world-hypothesis horizontal RMSE     = 0.0885137 m/s
body/world RMSE ratio                = 0.321792
body angular RMSE                    = 0.0415058 rad/s
frame validation                     = PASS
```

GTL0 support over B0 origins:

```text
candidate count       = 982/982
coverage              = 100%
finite candidate ratio= 100%
GT bracket P95/max    = 12/12 ms
construction failures = 0
source support        = PASS
```

## GTL0 branch semantics

Only the body-origin linear velocity is changed:

```text
v_B,runtime^N
→ v_B,GT^N(current image time)
```

Camera linear velocity is then reconstructed with the **same runtime** attitude and angular-rate lever arm:

```text
v_C,GTL0^N
= v_B,GT^N
+ R_NB,runtime (omega_B,runtime^B × t_BC^B)
```

Unchanged from B0:

- current VehicleOdometry attitude;
- current VehicleOdometry angular rate;
- camera extrinsic;
- same-corner KLT flow;
- Board geometry/PnP;
- image-motion linear system;
- rank/condition handling;
- measurement/release timestamps;
- deck-truth scoring and lag grid.

## GTL0 result

```text
horizontal RMSE          = 0.1321663 m/s
horizontal P95           = 0.2141585 m/s
best lag                 = 0.00 s
worst-block RMSE         = 0.1497994 m/s
GTL0/B0 RMSE ratio       = 1.250212
absolute RMSE decrease   = -0.0264512 m/s
```

Chronological block RMSE:

```text
0.0978151
0.1369983
0.1443084
0.1497994
0.1255875 m/s
```

Frozen gates:

```text
coverage >= 99%             PASS
finite = 100%               PASS
GT bracket max <= 25 ms     PASS
RMSE <= 0.10 m/s            FAIL
P95 <= 0.20 m/s             FAIL
abs(best lag) <= 0.05 s     PASS
5/5 blocks                  PASS
worst-block <= 0.12 m/s     FAIL
RMSE ratio <= 0.80          FAIL
absolute decrease >= 0.02   FAIL
```

Therefore:

```text
absolute_quality_pass = false
material_recovery_pass = false
```

and the pre-registered conclusion is:

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_NOT_DOMINANT
```

## Interpretation

The result rules out the exact hypothesis that a **current-image-time** ideal body-linear value can be substituted into the otherwise unchanged B0 camera-motion state and recover the instantaneous visual source.

It should not be over-interpreted as proof that body-linear quality is irrelevant. B0's camera twist is built from one latest-prior VehicleOdometry record: its body velocity, attitude and angular rate share a sample timestamp. GTL0 intentionally changes only body linear velocity, but uses GT at the current image time while retaining the latest-prior runtime attitude/angular state. Because the selected runtime motion age reaches about `14 ms`, GTL0 is not sample-time-coherent with the retained runtime motion state.

The worsening from `0.1057` to `0.1322 m/s`, together with source scoring that showed VehicleOdometry itself has zero best-lag against native GT, suggests the next useful question is narrower than a new estimator architecture:

> Does native-GT body linear velocity evaluated at the **same selected VehicleOdometry sample time** improve B0 when runtime attitude/angular rate from that same record are retained?

That sample-time-coherent oracle distinguishes a value-quality problem from a mixed-time camera-twist interaction without tuning a lag, smoothing, gain or bias.

## Safety boundary

This stage:

- did not access reserved held-out data;
- did not generate a Bag;
- did not modify production C++/YAML;
- did not inject GT into any controller/estimator;
- did not change angular-rate treatment, KLT/PnP/rank/condition gates or scoring thresholds;
- did not enable Predictive Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
