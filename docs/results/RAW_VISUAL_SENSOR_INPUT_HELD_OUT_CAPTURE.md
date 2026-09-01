# Raw Visual Sensor-Input Held-Out Capture Result

## 1. Frozen conclusion

```text
RAW_VISUAL_SENSOR_INPUT_HELD_OUT_RIGID_PASS
```

The pre-registered held-out episode `rigid_body_motion seed1` passes the new raw visual sensor-input contract from clean commit `0c3cad49b38b318d3f434a2c8c1a839f96198a81`.

The historical debug-pairing contract remains FAIL on this same Bag and is not rewritten.

## 2. Episode provenance

```text
output = results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
scenario = rigid_body_motion
seed = 1
environment = marine
tracking_mode = PREDICTION_INFORMED_REFERENCE_MPC
gnss_profile = ideal
rendezvous_altitude = 7.0 m
velocity_ff_gain = 0.25
prediction_reference_lookahead = 0.45 s
record_camera_debug = true
fixed_lag control authority = false
git_commit = 0c3cad49b38b318d3f434a2c8c1a839f96198a81
git_dirty = false
```

Bag database SHA256:

```text
b5b4520d0659da26bb6aa9f4e83360f086b65195bab9d4d1661f6ae508ee9320
```

## 3. Episode-level runtime gates

The runner-generated episode manifest records:

```text
success = true
evaluation_passed = true
Safety = PASS
Planar Board = PASS
dynamic GT false-open = PASS
online open transition count = 0
false-open transition count = 0
```

The evaluation/new-contract evidence confirms:

```text
descent_state = 0
contact = 0
NAV_LAND = 0
disarm = 0
```

Thus the capture remained inside the authorized safe-altitude boundary.

## 4. Frozen new-contract measurements

```text
raw image count = 982
raw image effective rate = 26.95054945 Hz
raw image invalid/backward/duplicate stamps = 0 / 0 / 0

camera_info count = 979
camera_info effective rate = 26.89473105 Hz
camera_info invalid/backward/duplicate stamps = 0 / 0 / 0

image -> camera_info paired = 982 / 982
image -> camera_info coverage = 100%
vehicle_odometry count = 3207

detector_config.yaml = present/non-empty
controller_config.yaml = present/non-empty
```

Optional derived diagnostics, not gates:

```text
/aruco/debug_image = 496
/aruco/pose = 273
```

New validator result:

```text
exit = 0
conclusion = RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS
```

## 5. Historical contract remains failed

The unchanged historical validator on the same held-out Bag reports:

```text
image -> camera_info coverage = 100%
image -> debug coverage = 88.0855397%
debug pairing gate = FAIL (<95%)
exit = 2
conclusion = RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL
```

This is expected under the separately scoped sensor-input semantics and is preserved as a historical failure.

## 6. Runner aggregate exit interpretation

`run_deck_motion_shadow_experiments.py` returned process exit code `1` because its matrix-level aggregate gate requires observed multi-marker counts `{2,3,4}` across the requested matrix, while this deliberately single held-out episode observed only `{2,4}`.

This aggregate gate is not part of the pre-registered raw-sensor-input contract. The same runner records the episode itself as `success=true`, Safety/Planar/GT-false-open/evaluation PASS. No rerun was performed and no seed/threshold/controller parameter was changed to remove the aggregate result.

## 7. Cross-scenario evidence status

The two pre-registered independent evidence episodes now both pass the same frozen new contract:

```text
DESIGN:   combined seed1          = RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS
HELD-OUT: rigid_body_motion seed1 = RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS
```

Both retain their old debug-pairing contract failures.

Therefore the raw sensor/runtime/config evidence prerequisite for a future image-space multi-frame ArUco corner/pose-twist estimator is closed.

## 8. Next authorization

The next allowed stage is to save, before coding:

```text
image-space multi-frame ArUco corner/pose-twist estimator plan
+ exact theory/reference
+ build/validation instructions
```

Only after those documents are frozen may the estimator be implemented and evaluated first offline on the existing design/held-out raw-image Bags. No new SITL, production source switch, Landing Window change, dynamic descent/contact, `NAV_LAND`, or automatic Disarm is authorized by this result.
