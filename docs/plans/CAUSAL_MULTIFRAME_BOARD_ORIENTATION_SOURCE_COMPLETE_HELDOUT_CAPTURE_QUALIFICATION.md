# Causal Multi-Frame Board-Orientation Source-Complete Held-Out Capture Qualification Plan

## 1. Goal

The previous frozen stage established:

```text
combined_s1 design Board source gate        PASS
combined_s1 downstream VI0 gate             PASS
combined_s1 chronological stability         PASS
old rigid held-out candidate coverage       98.9011% < 99%
old rigid held-out SensorCombined/G2 source missing
```

The estimator itself therefore has strong design evidence, but the old held-out Bag cannot provide a valid downstream VI0 qualification.

This stage is a **single infrastructure acquisition + frozen qualification**, not a model redesign. It asks:

> If the exact frozen rigid-body held-out scenario is captured once with the current source-complete recorder, does the already-frozen causal multi-frame estimator pass the original held-out source, VI0, and chronological-stability gates without any tuning?

## 2. Scientific boundary

This stage is authorized only because the old held-out episode never produced a scoreable downstream VI0 result. It is not allowed to use the new capture to tune or select anything.

Freeze all estimator quantities exactly from checkpoint:

```text
902bef5 plan causal multiframe board orientation estimator
152a295 qualify causal multiframe board orientation estimator
```

Frozen estimator:

```text
history interval W                      = 0.15 s
state dimension                         = 3 (omega_NED)
loss                                    = linear least squares
initial omega                           = [0,0,0]
current Board endpoint orientation      = raw current PnP endpoint
same-frame translation                  = raw PnP translation
camera attitude history                 = production/P0
frame weights                           = none
quality threshold/rejection             = none
G2 inside orientation optimizer         = forbidden
```

No change to any of the above is permitted after acquisition.

## 3. Exactly one acquisition

Run exactly one clean episode:

```text
environment                              = marine
scenario                                 = rigid_body_motion
seed                                     = 1
gnss_profile                             = ideal
tracking_mode                            = PREDICTION_INFORMED_REFERENCE_MPC
rendezvous altitude                      = existing frozen 7.0 m path
velocity feedforward gain                = 0.25
prediction reference lookahead           = 0.45 s
fixed-lag innovation MPC shadow          = disabled
fixed-lag control authority              = disabled
record_camera_debug                      = true
record duration                          = 30 s
relative descent                         = disabled
final descent                            = disabled
terminal contact                         = disabled
NAV_LAND                                 = forbidden
automatic Disarm                         = forbidden
```

Output root is frozen before running. The repository lives on `/home`, which had only 4.9 GB free at the preflight check while recent raw captures require about 5.1–7.5 GB. To avoid consuming the single authorized acquisition with an ENOSPC failure, store this one raw held-out capture on the root filesystem (`/`, 74 GB free at preflight) without changing any experiment parameter:

```text
/var/tmp/ws_aruco_landing_capture/causal_multiframe_board_orientation_heldout_capture_20260902
```

Expected episode path:

```text
/var/tmp/ws_aruco_landing_capture/causal_multiframe_board_orientation_heldout_capture_20260902/rigid_body_motion_s1
```

This is a storage-location-only infrastructure correction made before any formal acquisition. It does not authorize parameter tuning or a second usable capture.

Formal command:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

python3 scripts/run_deck_motion_shadow_experiments.py \
  --output /var/tmp/ws_aruco_landing_capture/causal_multiframe_board_orientation_heldout_capture_20260902 \
  --environment marine \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --gnss-profile ideal \
  --record-camera-debug \
  --require-clean-git \
  --velocity-ff-gain 0.25 \
  --prediction-reference-lookahead 0.45 \
  --scenarios rigid_body_motion \
  --seeds 1 \
  --record-duration 30
```

Before the formal run, execute the exact command with `--dry-run` and verify no descent/contact/fixed-lag authority flag is present.

## 4. Retry rule

This stage authorizes **one formal acquisition attempt only**.

Do not rerun because of:

- candidate coverage failure;
- Planar or raw-input performance failure;
- estimator/VI0 gate failure;
- chronological instability;
- marker-count distribution;
- poor physical score.

A pure infrastructure failure before a usable Bag exists (for example ENOSPC or process launch failure before recording starts) must be documented separately before any retry could be considered. No automatic retry is authorized by this plan.

## 5. Capture provenance gates

The formal capture must satisfy all:

```text
manifest git_dirty                         = false
runner episode success                    = true
Safety Gate                               = PASS
Planar Board Gate                         = PASS
dynamic GT false-open                     = 0
new raw visual sensor-input contract      = PASS
no relative/final descent
no touchdown/contact
NAV_LAND count                            = 0
automatic Disarm count                    = 0
raw image rate                            >= 20 Hz
image -> camera_info coverage             >= 99% within 0.05 s
VehicleOdometry timing provenance         present
/fmu/out/sensor_combined                  present
SensorCombined finite gyro coverage       = 100%
SensorCombined clipping count             = 0
```

The legacy debug-image pairing contract remains diagnostic only and must not override the newer raw sensor-input contract.

## 6. Held-out candidate source gate

Use the exact committed evaluator implementation from `152a295` plus only fail-closed source-contract handling already covered by its tests.

On the new rigid capture require:

```text
candidate origins / eligible origins >= 99%
solver failure count                  = 0
```

Then score historical Board orientation relative to the raw Board baseline from this same capture:

```text
candidate Board RMSE <= 0.75 * raw Board RMSE
candidate Board P95  <= raw Board P95
```

No threshold is changed from the original design/held-out plan.

## 7. Frozen downstream VI0 gate

The new capture must provide the SensorCombined PX4-native-time G2 source required by the already-frozen VI0 evaluator.

Using the same candidate orientation sequence and unchanged G2/VI0 branch require:

```text
candidate VI0 pooled RMSE <= 0.75 * held-out B0 pooled RMSE
candidate VI0 oldest RMSE <= 0.75 * held-out B0 oldest RMSE
candidate VI0 pooled P95  <= held-out B0 pooled P95
```

Any runtime source/provenance failure is a hard qualification failure, not a reason to change the estimator.

## 8. Chronological stability gate

Sort accepted held-out origins by time and split them into five contiguous equal-count blocks.

Require:

```text
5/5 blocks evaluable
worst block candidate/B0 pooled RMSE ratio <= 0.90
```

This is unchanged from the original held-out plan.

## 9. Final classification

Apply in order:

```text
formal capture infrastructure unusable before Bag creation
-> SOURCE_COMPLETE_HELDOUT_CAPTURE_INFRASTRUCTURE_FAILED

capture Safety/raw-input/source provenance failure
-> SOURCE_COMPLETE_HELDOUT_CAPTURE_CONTRACT_FAILED

candidate coverage / Board source gate failure
-> CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_NOT_SUPPORTED

VI0 or 5-block stability gate failure
-> CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_NOT_SUPPORTED

all capture + source + VI0 + stability gates PASS
-> CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_SUPPORTED
```

Only the final PASS classification authorizes a separately committed downstream CA/readiness safe-altitude plan.

## 10. Ground-Truth boundary

Candidate generation must complete before Ground Truth is loaded.

GT is used only for offline Board-orientation and camera-relative-rotation scoring. It must not affect:

- candidate frame membership;
- optimizer initialization;
- weights;
- current endpoint anchor;
- source acceptance;
- controller/setpoint/state machine.

## 11. Stop rule

Do not in this stage:

- change detector/PnP production code;
- change estimator `W`, loss, weights or state dimension;
- add scalar reject/downweight features;
- change G2 timing or gyro calibration;
- change CA endpoint code;
- change TargetStateEstimator / DeckMotionEstimator;
- change Landing Window thresholds;
- enable relative/final descent;
- enable contact;
- use `NAV_LAND` or automatic Disarm;
- run seed2/3;
- run another rigid seed1 after a usable formal Bag exists.

## 12. Validation sequence

1. Commit this plan and return to clean Git status.
2. Run the exact frozen command with `--dry-run`.
3. Run the single formal acquisition with `--require-clean-git`.
4. Validate the new raw visual sensor-input contract.
5. Audit SensorCombined presence/timing/finite/clipping provenance.
6. Run the frozen causal multi-frame estimator on the new held-out episode only.
7. Apply the unchanged Board/VI0/stability gates.
8. Run targeted regression and full `colcon` regression.
9. Synchronize `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, operations/result docs.
10. Commit the completed stage.

## 13. Safety boundary

This is safe-altitude acquisition only. Dynamic descent/contact remains locked regardless of the qualification result.
