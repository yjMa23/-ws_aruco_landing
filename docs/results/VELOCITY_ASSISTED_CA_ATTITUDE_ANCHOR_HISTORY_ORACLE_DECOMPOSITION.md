# Velocity-Assisted CA Attitude Anchor/History Oracle Decomposition Result

## 1. Frozen conclusion

The pre-registered design-only oracle decomposition freezes:

```text
VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT
```

The H1 branch, which keeps the production current camera-attitude endpoint exactly and replaces only the historical-to-current relative camera rotation with physical Ground Truth, passes every frozen endpoint source-quality gate. The C1 branch, which corrects the current absolute camera attitude to Ground Truth while preserving production historical relative rotation exactly, remains essentially identical to the failing B0 baseline.

Therefore the recoverable camera-attitude mechanism is the **historical relative-attitude trajectory**, not the current absolute-attitude anchor.

## 2. Evidence boundary

Plan/reference/build checkpoint:

```text
3a2ff98 plan attitude anchor history oracle decomposition
```

Read only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Reserved held-out:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

was not accessed.

No new SITL, seed change, timing-offset search, attitude gain/bias fit, camera-extrinsic change, CA tuning or production source switch was performed.

## 3. B0 provenance

B0 reproduced the frozen velocity-assisted CA endpoint source exactly:

```text
runtime windows                       = 980 / 984
candidate count                       = 980
horizontal endpoint velocity RMSE     = 0.1678360101727201 m/s
horizontal endpoint velocity P95      = 0.2832221245566771 m/s
best lag                              = 0.00 s
reprojection P95                      = 0.6108756897 px
solver failure                        = 0
```

Baseline provenance gate: `PASS`.

## 4. Common cohort and construction invariants

```text
common origins                        = 980 / 980
GT support missing origins/frames     = 0 / 0
H1 current-anchor max mismatch        = 0 rad
H1 GT-relative-history max mismatch   = 0 rad
C1 GT-current-anchor max mismatch     = 0 rad
C1 production-relative max mismatch   = 0 rad
A1 GT-attitude max mismatch           = 0 rad
camera-position mutation count        = 0
raw-pixel mutation count              = 0
camera-relative-init mutation count   = 0
max relative-init position error      = 1.61e-14 m
max relative-init rotation error      = 0 rad
```

All pre-registered construction gates passed.

## 5. Branch scores

| Branch | Attitude semantics | RMSE m/s | P95 m/s | Best lag s | Reproj P95 px | Gate |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| B0 | production current + production history | 0.167836 | 0.283222 | 0.00 | 0.610876 | FAIL |
| H1 | production current + GT relative history | 0.087603 | 0.146596 | 0.00 | 0.613130 | **PASS** |
| C1 | GT current + production relative history | 0.167769 | 0.285369 | 0.00 | 0.610906 | FAIL |
| A1 | GT current + GT history | 0.086700 | 0.147286 | 0.00 | 0.613174 | **PASS** |

All four branches had:

```text
candidate count = 980 / 980
coverage        = 100%
nonfinite       = 0
solver failure  = 0
```

A1 exactly reproduced the predecessor positive control:

```text
RMSE = 0.08669969093019887 m/s
P95  = 0.147286425730337 m/s
```

and passed the frozen A1 reproduction gate.

## 6. Why H1 is decisive

H1 differs from B0 only in historical relative camera rotation. The current production attitude anchor is identical by construction, while camera positions, raw image corners and camera-relative PnP initialization are unchanged. H1 reduces endpoint RMSE from:

```text
0.167836 -> 0.087603 m/s
```

and P95 from:

```text
0.283222 -> 0.146596 m/s
```

which crosses both frozen `0.10/0.20 m/s` accuracy gates.

C1 performs the complementary intervention. It makes the current camera attitude physically exact while preserving the complete production relative attitude history. Its RMSE remains:

```text
0.167769 m/s
```

which is effectively the B0 failure. Therefore current absolute attitude error is not the material source of the recovered CA endpoint accuracy.

## 7. Relation to the failed angular-rate candidate

The immediately preceding runtime qualification froze:

```text
VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SOURCE_NOT_SUPPORTED
```

because backward integration of the recorded `VehicleOdometry.angular_velocity` worsened relative-attitude RMSE by about 23% compared with production orientation history.

The present H1 result proves that the *architecture* still has sufficient headroom if a runtime source can reproduce higher-quality historical relative camera rotation. The next task is therefore not to tune the failed angular-rate integrator or current attitude anchor; it is to inventory and qualify other already-recorded runtime rotational sources/timestamps that could provide a more accurate causal relative-attitude history.

## 8. Safety and leakage boundary

H1/C1/A1 are offline Ground-Truth oracles only. Ground Truth is never used in B0 runtime candidate generation and is not introduced into production code, configuration or ROS topics.

This result does not authorize:

- held-out promotion;
- production attitude/source switching;
- Landing Window changes;
- future horizontal twist production use;
- sequence-controller authority;
- dynamic relative/final descent;
- touchdown/contact;
- `NAV_LAND`;
- automatic Disarm.

## 9. Regression validation

Targeted regression:

```text
15/15 PASS
```

Fresh full-workspace validation after implementation and documentation synchronization:

```text
colcon build                       PASS
colcon test-result                 527 tests, 0 errors, 0 failures, 0 skipped
git diff --check                   PASS
```

## 10. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_velocity_assisted_ca_attitude_anchor_history_oracle.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Expected conclusion:

```text
VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT
```
