# Raw Visual Safe-Altitude Capture Validation Result

## 1. Frozen conclusion

```text
RAW_VISUAL_SAFE_ALTITUDE_CAPTURE_DEBUG_PAIRING_GATE_FAILED
```

The pre-registered capture stage stopped after `combined seed1` because the raw-image→debug-image pairing gate failed. `rigid_body_motion seed1` was not run, exactly as required by the saved plan.

No gate, seed, camera rate, pairing tolerance, estimator, controller, detector, or safety threshold was changed after observing the failure.

## 2. Provenance

Episode:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Git provenance:

```text
git_commit = 4904237a2d6fc91a4ed8532cb268ae8230d81ba0
git_dirty  = false
record_camera_debug = true
fixed_lag_innovation_mpc_control_authority_enabled = false
```

Bag SHA256:

```text
305dfc69196ca391a72537b2801f0db044a1c85ce9d29e0b1306dccd4913f2d2  bag_0.db3
```

Runtime configuration remained:

```text
environment = marine
scenario = combined
seed = 1
gnss_profile = ideal
tracking_mode = PREDICTION_INFORMED_REFERENCE_MPC
rendezvous_altitude = 7.0 m
velocity_ff_gain = 0.25
prediction_reference_lookahead = 0.45 s
relative/final descent = disabled
```

## 3. Existing safety/evaluation gates

Per-episode manifest:

```text
success = true
evaluation_passed = true
safety_passed = true
planar_board_passed = true
dynamic_landing_window_truth_gate_passed = true
false_open_transition_count = 0
git_dirty = false
```

The matrix runner's outer `passed=false` is not an episode safety failure: a one-scenario run observed board marker counts `{2,4}` rather than the aggregate matrix set `{2,3,4}`. The pre-registered capture plan uses the per-episode Safety/Planar/evaluation gates, all of which passed.

No descent/contact/NAV_LAND/automatic Disarm path was enabled.

## 4. Raw visual capture contract

Raw image:

```text
count = 1426
rate = 30.3037 Hz
backward = 0
duplicate = 0
sequence gate = PASS
```

CameraInfo:

```text
count = 1426
image->camera_info coverage = 100.0%
P95 |dt| = 0.0 s
max |dt| = 0.032 s
required coverage >=99%
result = PASS
```

Debug image:

```text
count = 694
rate = 14.7887 Hz
image->debug coverage = 86.4656%
P95 |dt| = 0.036 s
max |dt| = 0.036 s
required coverage >=95%
result = FAIL
```

Therefore:

```text
RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL
```

## 5. Immediate semantic diagnosis

A read-only code audit of `aruco_detector_node.cpp::handleImage()` confirms `/aruco/debug_image` is a **derived detector output** published after image conversion, ArUco detection, selection, pose-estimation work, and drawing. It does not contain independent sensor information beyond the already-recorded raw image + camera_info. The approximately 14.8 Hz debug stream therefore reflects detector callback/processing throughput, while the camera bridge itself is captured at approximately 30.3 Hz.

This observation is not used to retroactively relax the 95% gate. The current stage remains failed.

## 6. Next allowed work

Before any rerun or visual-twist implementation, save a separate evidence-contract semantics audit/plan that answers whether debug-image pairing is actually required for offline image-space multi-frame reconstruction, or whether raw image + camera_info are the sufficient sensor evidence while detector/debug outputs are diagnostic-only.

The failed combined bag may be used only as diagnosis/design evidence for that contract question. It cannot be relabeled as a passing capture under the current frozen gate. `rigid_body_motion seed1` remains unrun until a new, independently pre-registered contract is committed.

Dynamic descent/contact, future horizontal twist, Landing Window source changes, NAV_LAND and automatic Disarm remain forbidden.

Stage closeout regression=`515 tests, 0 errors, 0 failures, 0 skipped`; `git diff --check=PASS`.
