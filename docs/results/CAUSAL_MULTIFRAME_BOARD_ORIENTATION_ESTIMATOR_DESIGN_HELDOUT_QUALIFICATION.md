# Causal Multi-Frame Board-Orientation Estimator Design / Held-Out Qualification Result

## 1. Frozen conclusion

The fixed causal multi-frame raw-image Board-orientation estimator produced a strong **design positive result** on `combined_s1`, but the pre-registered held-out promotion could not pass because the frozen held-out Bag does not satisfy the required runtime source contract and its candidate-origin coverage is below the pre-registered threshold.

Freeze the stage as:

```text
CAUSAL_MULTIFRAME_BOARD_ORIENTATION_HELDOUT_NOT_SUPPORTED
```

This conclusion does **not** mean the estimator failed on held-out orientation accuracy. Held-out downstream VI0 accuracy was not scoreable because `/fmu/out/sensor_combined` is absent from the frozen held-out Bag. The design evidence is retained, but promotion to downstream CA/readiness qualification is not authorized by this stage.

## 2. Pre-registered plan checkpoint

Plan/theory/build checkpoint:

```text
902bef5 plan causal multiframe board orientation estimator
```

Design episode:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

First and only authorized held-out episode:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No seed2/3 run, no new SITL Bag, no window/loss/weight tuning, no production change.

## 3. Fixed estimator

The candidate has only one estimated state:

```text
omega_NED in R^3
```

with fixed:

```text
W = 0.15 s
linear least-squares loss
initial omega = [0,0,0]
raw current Board orientation as exact endpoint anchor
raw same-frame camera-relative translation
production/P0 camera rotation history
raw object/image corners
no G2 inside orientation optimizer
```

For every frame, the optimizer reconstructs the historical Board orientation by constant deck angular-rate propagation from the raw current endpoint and minimizes raw image-space corner reprojection residuals.

Ground Truth is loaded only after candidate generation.

## 4. Targeted regression

The evaluator regression passes:

```text
17/17 PASS
```

Fresh full-workspace validation also passes:

```text
colcon build                            PASS
colcon test-result                      541 tests, 0 errors, 0 failures, 0 skipped
git diff --check                       PASS
```

Coverage includes:

- exact endpoint anchor;
- synthetic constant-rate recovery;
- framewise orientation-noise reduction;
- raw translation preservation;
- no G2 dependency inside the orientation optimizer;
- negative-depth / insufficient-evidence fail closed;
- predecessor reproduction gates;
- Board source and VI0 material boundaries;
- 5-block stability boundary;
- design failure blocks held-out;
- identical evaluator for held-out;
- missing held-out runtime source fails closed before GT;
- held-out provenance failure closes promotion;
- no downstream CA solver dependency.

## 5. Design provenance reproduction

The frozen design VI0 family reproduced exactly:

```text
eligible runtime windows                = 981
B0 / VI0 origins                        = 977
query mapping                           = 100%
B0 pooled camera-relative RMSE          = 0.00423212457 rad
B0 oldest camera-relative RMSE          = 0.00406113906 rad
raw historical Board samples            = 3907
raw historical Board RMSE               = 0.00446975310 rad
raw historical Board P95                = 0.00728028689 rad
```

Candidate generation itself produced:

```text
eligible raw-image origins              = 984
candidate origins                       = 982
candidate origin coverage               = 99.7967%
insufficient origins                    = 2
solver failures                         = 0
```

The common frozen VI0 cohort contained all `977` required origins.

## 6. Design Board-orientation source gate

Historical Board-orientation accuracy changed from:

```text
raw RMSE                                = 0.00446975310 rad
candidate RMSE                          = 0.00322966920 rad
candidate/raw RMSE ratio                = 0.722561

raw P95                                 = 0.00728028689 rad
candidate P95                           = 0.00512933087 rad
```

Therefore:

```text
coverage >= 99%                         PASS
candidate RMSE <= 0.75 * raw RMSE       PASS
candidate P95 <= raw P95                PASS
```

The candidate source gate passes.

## 7. Design downstream VI0 recovery

Using the candidate visual-orientation sequence with the **unchanged frozen G2 / VI0 branch** gives:

```text
B0 pooled RMSE                          = 0.00423212457 rad
candidate pooled RMSE                   = 0.00178451656 rad
candidate/B0 pooled ratio               = 0.421660

B0 oldest RMSE                          = 0.00406113906 rad
candidate oldest RMSE                   = 0.00255824995 rad
candidate/B0 oldest ratio               = 0.629934

B0 pooled P95                           = 0.00757332420 rad
candidate pooled P95                    = 0.00347234619 rad
```

All pre-registered VI0 recovery gates pass.

## 8. Design chronological stability

The five contiguous design blocks have candidate/B0 pooled RMSE ratios:

```text
0.34763
0.40673
0.41080
0.46272
0.44942
```

Therefore:

```text
5/5 evaluable                           PASS
worst ratio = 0.46272 <= 0.90           PASS
```

The complete design gate is therefore:

```text
CAUSAL_MULTIFRAME_BOARD_ORIENTATION_DESIGN_SUPPORTED_FOR_HELDOUT
```

and only at this point was held-out access authorized.

## 9. Held-out source contract result

The exact fixed implementation was then run on the single pre-registered held-out episode.

The raw-image orientation candidate itself generated:

```text
raw images                              = 982
eligible origins                        = 546
candidate origins                       = 540
candidate coverage                      = 98.9011%
insufficient origins                    = 6
solver failures                         = 0
```

The held-out source gate already misses the frozen `>=99%` coverage requirement.

More importantly, downstream frozen VI0 construction cannot proceed because the Bag is missing:

```text
/fmu/out/sensor_combined
```

The evaluator now fails this condition closed and reports:

```text
runtime_provenance_pass                 = false
provenance_pass                         = false
design_gate_pass                        = false
runtime_source_error                    = bag is missing native gyro qualification topics: /fmu/out/sensor_combined
```

GT is not loaded after this runtime-source failure.

## 10. Held-out interpretation

No held-out Board-orientation or VI0 performance claim is made from this Bag.

The correct interpretation is:

1. the fixed estimator has strong, temporally stable design evidence;
2. the pre-registered held-out capture is not source-compatible with the frozen downstream VI0 qualification;
3. its raw-image candidate coverage also falls slightly below the pre-registered `99%` gate;
4. therefore this stage cannot promote the estimator downstream.

The design positive result must not be rewritten as a production or held-out validation result.

## 11. Frozen stage result

```text
design provenance                       PASS
design Board source gate                PASS
design VI0 recovery gate                PASS
design chronological stability          PASS
held-out candidate coverage             FAIL (98.9011% < 99%)
held-out SensorCombined/G2 provenance   FAIL
held-out performance scoring             NOT RUN / NOT AVAILABLE
```

Final classification:

```text
CAUSAL_MULTIFRAME_BOARD_ORIENTATION_HELDOUT_NOT_SUPPORTED
```

## 12. Safety boundary

This stage does not authorize:

```text
production detector/PnP modification
production camera-attitude/history switch
CA endpoint use
TargetStateEstimator / DeckMotionEstimator modification
Landing Window or state-machine change
relative/final descent
contact
NAV_LAND
automatic Disarm
```

Dynamic descent remains locked.

## 13. Reproduction

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_causal_multiframe_board_orientation_estimator.py

# Design only
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_causal_multiframe_board_orientation_estimator.py \
  results/runtime_attitude_source_capture_20260902/combined_s1

# Pre-registered held-out path; expected to fail closed on its runtime source contract
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_causal_multiframe_board_orientation_estimator.py \
  results/runtime_attitude_source_capture_20260902/combined_s1 \
  --held-out results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```
