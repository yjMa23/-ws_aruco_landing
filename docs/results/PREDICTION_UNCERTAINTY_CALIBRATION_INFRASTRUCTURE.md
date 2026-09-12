# Prediction Uncertainty Calibration Infrastructure Qualification

## 1. Scope

This result closes the implementation/audit substage required before generating new formal calibration captures. It does **not** claim calibrated production uncertainty and does not unlock Dynamic Landing Window production `COMMIT`, terminal descent, or Terminal NMPC.

Frozen implementation inputs are defined in:

- `docs/reference/PREDICTION_UNCERTAINTY_CALIBRATION.md`
- `docs/guides/PREDICTION_UNCERTAINTY_CALIBRATION_BUILD.md`
- `docs/reference/CONTACT_POINT_TERMINAL_DYNAMICS.md`

Historical Marine `seed 1/2/3` remains development evidence only.

## 2. Existing-data reconstructability audit

The replay-observable development dataset

```text
results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07
```

contains all inputs required to reconstruct, at the same production prediction origin:

```text
prediction mean trajectory
production estimator origin state/covariance via strict replay
future deck Ground Truth pose/twist for offline labels
UAV Ground Truth pose used only to reconstruct the fixed prediction origin
```

The following residual quantities are reconstructable without new development capture:

| Quantity | Mean source | Offline GT label | Frame / unit | Development coverage |
| --- | --- | --- | --- | --- |
| deck-center position | production `DeckMotionEstimator` trajectory | simulator deck GT | local NED, m | complete |
| deck contact-reference position | center + `R r_Dc`; current `r_Dc=0` | same GT rigid transform | local NED, m | complete |
| orientation | production trajectory quaternion | simulator deck GT quaternion | SO(3), rad | complete |
| deck normal | production/GT orientation applied to deck +Z | local NED angular separation, rad | complete |
| deck linear velocity | production trajectory twist | simulator deck GT twist | local NED, m/s | complete |
| deck angular velocity | production trajectory twist | simulator deck GT twist | local NED, rad/s | complete |
| four support-point position | rigid-body deck geometry at frozen support offsets | GT deck rigid-body transform | local NED, m | complete |
| support-point velocity | `v + omega x r` | GT rigid-body velocity field | local NED, m/s | complete |
| support-point normal/tangential velocity error | support-point velocity residual projected by GT deck frame | offline GT deck orientation | m/s | complete |

The current dataset does **not** satisfy formal calibration provenance because the seeds are `1/2/3` and have already been used extensively for design/diagnosis.

## 3. Seed namespace qualification

The underlying simulator already accepts the full `uint32` seed range. The prior limitation was only the convenience Marine matrix runner, whose CLI restricted `--seeds` to `{1,2,3}`.

The runner now preserves historical default seeds `1 2 3` but accepts any `uint32` seed unchanged. Therefore no simulator-seed remapping is required:

```text
design seed    = 30000 + 100 * scenario_index + replicate
held-out seed  = 40000 + 100 * scenario_index + replicate
final seed     = 50000 + 100 * scenario_index + replicate
simulator seed = registry seed exactly
```

`50000+` remains prohibited during calibration/tuning.

The first formal capture matrix was pre-registered before generation as:

```text
scenarios: static / rollpitch / combined / rigid_body_motion

design replicate 1..2:
  static:            30001, 30002
  rollpitch (S5):    30501, 30502
  combined (S6):     30601, 30602
  rigid-body (S7):   30701, 30702

held-out replicate 1..2:
  static:            40001, 40002
  rollpitch (S5):    40501, 40502
  combined (S6):     40601, 40602
  rigid-body (S7):   40701, 40702
```

Scenario indexes follow the Phase-A registry exactly: `S0=0`, `S5=5`, `S6=6`, `S7=7`. The calibration evaluator validates the scenario-specific frozen seed formula from `PREDICTION_UNCERTAINTY_CALIBRATION.md`; the exact values used by the capture command must match that registry and are written into each episode manifest. Any discrepancy is a hard evaluator error, not an alias/remap.

## 4. Offline evaluator implementation

Added:

```text
scripts/evaluate_prediction_uncertainty_calibration.py
```

The evaluator is ROS-node-free; it uses rosbag deserialization and the existing production-math C++ replay executable. Ground Truth is consumed only in this offline scoring process.

For each production prediction origin `t0` and horizon `tau`, it computes:

```text
center position residual norm
contact-reference position residual norm
SO(3) geodesic orientation error
normal-angle error
linear-velocity residual norm
angular-velocity residual norm
four-support-point position worst-case residual
four-support-point velocity worst-case residual
four-support-point normal residual
four-support-point tangential residual
```

Orientation score:

```text
e_R = ||Log(R_pred^T R_gt)||_2
```

Normal score:

```text
e_n = acos(clamp(n_pred^T n_gt, -1, 1))
```

Support-point kinematics follow `CONTACT_POINT_TERMINAL_DYNAMICS.md`:

```text
p_i = p_D + R_N^D r_i^D
v_i = v_D + omega_D^N x (R_N^D r_i^D)
```

Normal/tangential residuals are expressed using the Ground-Truth deck frame at the scored future time.

## 5. Existing covariance comparison semantics

The production mean trajectory does not publish propagated covariance at every future point. A new replay-only `STATE_COVARIANCE` query exposes the estimator's complete origin `9x9` translation and rotation covariance without advancing estimator state.

The evaluator propagates those matrices with the same constant-acceleration transition/process-noise model to `prediction_age + tau`, then constructs scalar norm bounds from the largest eigenvalue of the relevant 3x3 marginal.

This output is named only:

```text
existing_covariance_nominal95
```

for comparison. It is **not** called calibrated confidence and must pass held-out coverage before any safety interpretation is allowed.

The legacy replay `COVARIANCE` query remains unchanged for backward compatibility.

## 6. Development replay qualification

The new evaluator was executed read-only on the frozen historical Marine 4x3 development dataset.

Result:

```text
episodes                  = 12
horizon samples           = 154,968
VALID samples             = 154,968
INVALID/STALE samples     = 0 in this frozen development replay
production GT dependencies= 0
dataset SHA256            = 90d6ad6cacabe47308b572a099ffb64fea6d7381f61636cdb293938491d1be22
```

At the 1.00 s horizon, development P95 errors were:

```text
center position                 0.34540 m
contact-reference position      0.34540 m
SO(3) geodesic orientation      0.06357 rad
normal angle                    0.05406 rad
linear velocity                 0.66676 m/s
angular velocity                0.09204 rad/s
support-point position          0.35150 m
support-point velocity          0.67026 m/s
support-point normal velocity   0.19417 m/s
support-point tangential vel.   0.66079 m/s
```

These values are **development diagnostics only** and are not trusted-horizon claims.

## 7. Invalid / stale / tail semantics implemented by evaluator

The scoring path preserves explicit status rather than deleting samples:

```text
VALID
INVALID
STALE
TAIL_OR_OOD
```

Held-out evaluation uses the maximum prediction age frozen from the design artifact. Samples beyond that age are `STALE`, not reinterpreted by shortening horizon. Missing/nonfinite replay/covariance/GT inputs are retained in exclusion/status accounting.

For a calibrated quantity, future production semantics are:

```text
horizon <= trusted horizon and state VALID -> calibrated bound available
horizon > trusted horizon                  -> UNKNOWN, fail closed
INVALID / STALE / TAIL_OR_OOD             -> no safe interpretation, fail closed
```

## 8. Calibration comparison frozen before held-out data

The design artifact freezes, per quantity and horizon:

```text
empirical design P95
split-conformal-style finite-sample 95% quantile bound
```

Held-out comparison then evaluates exactly three representations:

```text
existing estimator covariance-derived nominal-95 bound
empirical design P95 bound
split-conformal 95% bound
```

No hyperparameter or score definition may be changed after held-out results are observed.

Coverage semantics are deliberately limited to held-out **empirical marginal prediction-origin coverage** because temporally adjacent prediction origins are correlated; this substage does not claim an iid/exchangeable conformal theorem for entire episodes. Trusted horizon is the longest **contiguous from tau=0** horizon for which the calibrated split-conformal-style representation satisfies all frozen validity/coverage gates. A channel that fails returns `NOT_CALIBRATED`, not a relaxed threshold.

## 9. Validation completed for this substage

```text
python unit tests: prediction uncertainty calibration = 10/10 PASS
existing deck-motion-shadow Python regression         = 51/51 PASS
aruco_precision_landing_cpp build                     = PASS
aruco_precision_landing_cpp full test result          = 571 tests, 0 errors, 0 failures, 0 skipped
development 12-Bag end-to-end evaluator               = PASS
formal 30000+ seed dry-run passthrough                 = PASS
git diff --check                                      = PASS at qualification point
```

This closes only the calibration-infrastructure substage. Formal design/held-out capture and final uncertainty/trusted-horizon freeze remain pending.
