# Raw Visual Sensor-Input Contract Plan

## 1. Goal

Freeze a new evidence contract for future offline image-space multi-frame ArUco corner/pose-twist estimation. The contract must judge whether an episode preserves the irreducible sensor/runtime/config inputs needed to recompute the estimator without Ground Truth or derived detector outputs.

This stage is separate from the historical raw-visual capture contract. The frozen failure

```text
RAW_VISUAL_SAFE_ALTITUDE_CAPTURE_DEBUG_PAIRING_GATE_FAILED
```

must remain unchanged; the old validator and its `debug pairing >=95%` gate are not modified.

## 2. Inputs and scope

The new validator receives one experiment episode directory containing:

```text
bag/
manifest.json
evaluation.json
detector_config.yaml
controller_config.yaml
```

It validates only:

- raw camera image stream;
- camera_info stream;
- PX4 vehicle odometry runtime state;
- saved detector/controller configuration snapshots;
- clean-commit manifest provenance;
- existing Safety / Planar / dynamic GT false-open gate results;
- no descent/contact/NAV_LAND/Disarm evidence.

`/aruco/debug_image`, `/aruco/pose`, marker counts and reprojection diagnostics may be reported but are never mandatory gates in this new contract.

## 3. Frozen thresholds

Before any held-out rigid capture, freeze:

```text
raw image count > 0
raw image header stamps finite/nonzero and monotonic nondecreasing
raw image effective rate >= 20 Hz
camera_info count > 0
camera_info header stamps finite/nonzero and monotonic nondecreasing
image <-> nearest camera_info coverage >= 99%
nearest-pair tolerance <= 0.05 s
vehicle_odometry count > 0
detector_config.yaml exists and is non-empty
controller_config.yaml exists and is non-empty
manifest git_dirty == false
manifest safety_passed == true
manifest planar_board_passed == true
manifest dynamic_landing_window_truth_gate_passed == true
evaluation counts descent_state/contact/nav_land/disarm == 0
```

No numeric gate may be changed after inspecting held-out `rigid_body_motion seed1`.

## 4. Implementation

Add a separately named validator and regression test:

```text
scripts/validate_raw_visual_sensor_input_contract.py
src/aruco_precision_landing_cpp/test/test_raw_visual_sensor_input_contract.py
```

Reuse the existing ROS-free timestamp/pairing helpers where appropriate, but do not edit `scripts/validate_raw_visual_evidence_capture.py`.

New machine-readable conclusions:

```text
RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS
RAW_VISUAL_SENSOR_INPUT_CONTRACT_FAIL
```

The output must also report debug/pose topic counts when available as optional diagnostics and state explicitly that Ground Truth usage is `none` for contract construction.

## 5. Design evidence

After implementation and regression pass, evaluate only the already captured episode:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Expected interpretation rules:

- it may PASS the new sensor-input contract;
- it must remain FAIL under the old debug-pairing contract;
- no old result file is rewritten;
- no new SITL is run during design validation.

## 6. Held-out capture

Only after the new contract implementation is committed on a clean checkpoint may one held-out capture be run:

```text
scenario = rigid_body_motion
seed = 1
environment = marine
tracking mode = PREDICTION_INFORMED_REFERENCE_MPC
safe altitude only
record_camera_debug = true
```

If held-out new-contract validation fails, stop immediately. Do not add seeds, rerun to erase the failure, tune thresholds, or modify detector throughput.

## 7. Exit gate

This stage exits only when:

1. new plan/reference/build docs exist before implementation;
2. old validator is byte-for-byte unchanged;
3. new validator/test pass regression;
4. combined design evidence passes the new contract while old contract remains FAIL;
5. docs are synchronized and implementation is committed;
6. one clean-commit rigid seed1 capture passes the same frozen contract.

Only then may the next stage save an image-space multi-frame ArUco corner/pose-twist estimator plan/reference/build. Dynamic descent/contact, Landing Window hard-gate changes, future horizontal twist production use, `NAV_LAND`, and automatic Disarm remain unauthorized.
