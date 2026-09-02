# Causal Multi-Frame Board-Orientation Source-Complete Held-Out Qualification

## Conclusion

```text
CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_NOT_SUPPORTED
```

The source-complete rigid held-out capture successfully removed the old missing-SensorCombined blocker, but the frozen causal multi-frame Board-orientation candidate again failed the pre-registered `>=99%` candidate-origin coverage gate. Per gate precedence, no held-out Board/VI0/stability performance result may rescue this failure and the route is closed for downstream CA/readiness promotion.

## Capture and infrastructure provenance

Plan commit: `529733f`.
Storage-only preflight correction commit: `54f360c`.
Infrastructure-recovery plan commit: `839face`.

The repository `/home` volume had only 4.9 GB free while recent raw captures required 5.1–7.5 GB, so before any formal acquisition the frozen output was moved to the root filesystem with 74 GB free:

```text
/var/tmp/ws_aruco_landing_capture/causal_multiframe_board_orientation_heldout_capture_20260902/rigid_body_motion_s1
```

The first formal command exited before episode creation because a pre-existing PX4 process group was detected. Post-failure inspection found the formal output root absent, so this was classified as `SOURCE_COMPLETE_HELDOUT_CAPTURE_INFRASTRUCTURE_FAILED`. After the separately committed recovery plan, only that stale process group was cleared and the frozen command was rerun once.

The usable retry is clean commit `839face9324b3e791e229dcbed5b6db2ac820431`. The episode reports `success=true`, Safety PASS, Planar Board PASS, dynamic GT false-open count `0`, and no relative/final descent, contact, `NAV_LAND`, or automatic Disarm. The generic matrix runner returned nonzero only because its cross-matrix marker-count aggregate did not observe all `{2,3,4}` counts in this one-episode run; that aggregate is not a gate in this pre-registered qualification and no rerun was performed.

## Raw sensor-input contract

`validate_raw_visual_sensor_input_contract.py` returned:

```text
RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS
```

Key evidence:

```text
raw image count                         = 959
raw image effective rate               = 29.8071 Hz
camera_info count                       = 958
image -> camera_info coverage           = 100%
VehicleOdometry count                   = 3148
manifest git_dirty                      = false
Safety / Planar / GT-false-open gates   = PASS / PASS / PASS
descent/contact/NAV_LAND/disarm         = 0 / 0 / 0 / 0
```

## Runtime rotational-source provenance

The source inventory and frozen evaluator both confirm source-complete recording:

```text
SensorCombined raw count                = 7867
SensorCombined rate                     = 250 Hz
valid sample timestamp coverage         = 100%
finite gyro coverage                    = 100%
nonpositive timestamp                   = 0
sample-time monotonic violations        = 0
gyro clipping count                     = 0
invalid gyro_integral_dt count          = 0
calibration count distribution          = {1: 7867}
VehicleOdometry timing count            = 3148
G2 eligible runtime windows             = 501 / 504 = 99.4048%
G2 frame-query mapping                  = 2518 / 2518 = 100%
G2 support-gap rejected                 = 3
```

Therefore the old missing `/fmu/out/sensor_combined` blocker is closed.

## Frozen Board candidate source gate

The estimator and all parameters remained frozen from the design checkpoint:

```text
W                                      = 0.15 s
state                                  = 3D omega_NED
loss                                   = linear least squares
current endpoint                       = raw current Board orientation
translation                            = same-frame raw PnP translation
camera history                         = production/P0
G2 inside optimizer                    = forbidden
```

Held-out candidate generation produced:

```text
eligible origins                       = 514
candidate origins                      = 508
insufficient origins                   = 6
solver failures                        = 0
candidate coverage                     = 98.8326848%
required coverage                      >= 99%
```

This gate FAILS. The frozen evaluator reports the corresponding provenance failure and stops promotion before held-out Board/VI0/stability qualification.

## Gate classification

Applying the source-complete held-out plan precedence:

```text
capture infrastructure usable          = PASS after documented recovery
raw sensor-input/source provenance      = PASS
candidate coverage >=99%               = FAIL (98.8327%)
solver failure count                    = PASS (0)
Board held-out performance gate         = NOT EVALUATED FOR PROMOTION
VI0 held-out gate                       = NOT EVALUATED FOR PROMOTION
5-block held-out stability gate         = NOT EVALUATED FOR PROMOTION
```

Final classification:

```text
CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_NOT_SUPPORTED
```

No estimator retuning, seed change, second usable capture, production source switch, CA integration, Landing Window change, dynamic descent, contact, `NAV_LAND`, or automatic Disarm is authorized by this result.

## Regression

Targeted evaluator regression after qualification:

```text
test_causal_multiframe_board_orientation_estimator.py = 17/17 PASS
```

Fresh full-workspace regression after document synchronization:

```text
541 tests, 0 errors, 0 failures, 0 skipped
git diff --check = PASS
```
