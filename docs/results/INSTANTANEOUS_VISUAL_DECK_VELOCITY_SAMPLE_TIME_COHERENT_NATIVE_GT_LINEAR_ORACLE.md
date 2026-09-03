# Instantaneous Visual Deck-Velocity Sample-Time-Coherent Native-GT Linear Oracle

## Conclusion

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENCE_NOT_MATERIAL
```

Replacing B0 body-origin linear velocity with native-GT body linear velocity evaluated at the **same selected VehicleOdometry sample time** does not recover the instantaneous visual deck-velocity source and does not explain the previous current-image GTL0 degradation as a mixed-time penalty.

The sample-time-coherent ST0 branch is slightly worse than current-image GTL0 and substantially worse than B0. Therefore the next diagnosis must examine the full camera-twist interaction rather than continue developing a body-linear replacement source.

## Frozen provenance

Plan commit:

```text
3ed40f7 plan sample time coherent native gt linear oracle
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL or Bag was generated. Reserved `rigid_body_motion` was not accessed.

## Test-first implementation

The new test initially failed because the diagnostic module did not exist:

```text
ModuleNotFoundError:
diagnose_instantaneous_visual_deck_velocity_sample_time_native_gt_linear_oracle
```

After implementation:

```text
sample-time oracle regression             3/3 PASS
current-image native-GT oracle            7/7 PASS
instantaneous residual oracle             6/6 PASS
```

The only new semantic freedom is the GT query time:

```text
current-image GTL0: GT query = image_time
sample-time ST0:     GT query = selected VehicleOdometry.sample_time_s
```

No lag/gain/bias/smoothing parameter was added.

## B0 exact replay

The same B0 provenance remains exact:

```text
rich origins             = 982
authoritative candidates = 982
max time mismatch        = 0 s
max velocity mismatch    = 0 m/s
aggregate RMSE mismatch  = 0
aggregate P95 mismatch   = 0
best-lag mismatch        = 0
```

Authoritative B0:

```text
horizontal RMSE      = 0.1057151 m/s
horizontal P95       = 0.2099790 m/s
best lag             = -0.05 s
worst-block RMSE     = 0.1240036 m/s
```

## ST0 construction

For each B0 origin:

1. select exactly the same latest-prior VehicleOdometry record used by B0;
2. query native-GT body-linear velocity at that record's mapped `sample_time_s`;
3. retain the same runtime attitude and angular rate from the selected record;
4. rebuild camera linear velocity as:

```text
v_C,ST0^N
= v_B,GT^N(t_motion)
+ R_NB,runtime(t_motion)
  (omega_B,runtime(t_motion) × t_BC)
```

5. retain B0 angular compensation, KLT flow, Board geometry, solve and image-time output timestamp.

The measured B0 runtime motion age is:

```text
P50 = 5.999 ms
P95 = 13.909 ms
max = 14.444 ms
```

## Native-GT support

```text
raw native GT count       = 3959
invalid native GT         = 0
ST0 candidates            = 982/982
coverage                  = 100%
finite candidate ratio    = 100%
GT bracket P50/P95/max    = 12/12/12 ms
source support            = PASS
```

The empirical GT frame validation remains PASS:

```text
body-hypothesis horizontal RMSE = 0.0284830 m/s
world-hypothesis horizontal RMSE = 0.0885137 m/s
body/world ratio                 = 0.321792
body angular RMSE                = 0.0415058 rad/s
```

## ST0 result

```text
horizontal RMSE          = 0.1360830 m/s
horizontal P95           = 0.2255157 m/s
best lag                 = -0.05 s
worst-block RMSE         = 0.1544334 m/s
ST0/B0 RMSE ratio        = 1.287262
B0 - ST0 RMSE            = -0.0303679 m/s
```

Chronological block RMSE:

```text
0.1007596
0.1407599
0.1484134
0.1544334
0.1295646 m/s
```

Relative to the committed current-image GTL0:

```text
current-image GTL0 RMSE          = 0.1321663 m/s
ST0/current-image GTL0 ratio     = 1.029635
GTL0 - ST0 RMSE                  = -0.0039167 m/s
```

So sample-time coherence does not recover the current-image GTL0 branch.

## Frozen gates

Absolute quality:

```text
RMSE <= 0.10 m/s            FAIL
P95 <= 0.20 m/s             FAIL
abs(best lag) <= 0.05 s     PASS
5/5 blocks                  PASS
worst-block <= 0.12 m/s     FAIL
```

Material recovery versus B0:

```text
ST0/B0 <= 0.80              FAIL
B0-ST0 >= 0.02 m/s          FAIL
```

Mixed-time penalty gate versus current-image GTL0:

```text
ST0/GTL0 <= 0.80            FAIL
GTL0-ST0 >= 0.02 m/s        FAIL
```

Therefore:

```text
absolute_quality_pass             = false
material_recovery_vs_b0_pass      = false
mixed_time_penalty_pass           = false
```

and the pre-registered conclusion is:

```text
INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENCE_NOT_MATERIAL
```

## Interpretation

Two ideal-body-linear substitutions are now closed:

```text
current-image GTL0 RMSE = 0.13217 m/s
same-sample-time ST0     = 0.13608 m/s
B0 runtime               = 0.10572 m/s
```

The failure is therefore not explained by a simple current-image-vs-motion-sample timing mismatch. Replacing only body linear velocity destroys an error interaction already present in B0.

The next highest-value route is a **full current-camera-twist interaction decomposition** using the qualified native GT channel. It should keep the same visual inputs and compare at least:

```text
B0  runtime linear + runtime angular + runtime attitude
L0  GT linear + runtime angular + runtime attitude
A0  runtime linear + GT angular + runtime attitude
LA0 GT linear + GT angular + runtime attitude
C0  physically coherent GT camera twist at the current image time
```

with explicit provenance and support gates. This can distinguish whether the remaining error is caused by angular compensation, attitude/lever-arm coupling, linear-angular interaction, or cancellation between runtime camera-motion errors and visual-flow errors.

## Safety boundary

This stage:

- did not access held-out data;
- did not generate a Bag;
- did not modify production C++/YAML;
- did not inject GT into controller/estimator code;
- did not tune lag/gain/bias/smoothing;
- did not change KLT/PnP/rank/condition or scoring gates;
- did not enable Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
