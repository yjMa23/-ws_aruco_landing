# Raw Visual Sensor-Input Contract Implementation Result

## 1. Frozen conclusion

```text
RAW_VISUAL_SENSOR_INPUT_CONTRACT_IMPLEMENTED_AND_DESIGN_PASS
```

The new contract is implemented under a new script/conclusion namespace. The historical raw-visual evidence validator and its `debug pairing >=95%` gate were not modified.

## 2. Added artifacts

```text
docs/plans/RAW_VISUAL_SENSOR_INPUT_CONTRACT.md
docs/reference/RAW_VISUAL_SENSOR_INPUT_CONTRACT.md
docs/guides/RAW_VISUAL_SENSOR_INPUT_CONTRACT_BUILD.md
scripts/validate_raw_visual_sensor_input_contract.py
src/aruco_precision_landing_cpp/test/test_raw_visual_sensor_input_contract.py
```

CTest registration was added without changing production detector/controller behavior.

## 3. Frozen gates

The new episode-level validator requires:

```text
raw image valid monotonic header sequence
raw image effective rate >= 20 Hz
camera_info valid monotonic header sequence
image<->camera_info coverage >= 99% within 0.05 s
vehicle_odometry present
detector_config.yaml non-empty
controller_config.yaml non-empty
manifest git_dirty=false
Safety PASS
Planar PASS
dynamic GT false-open PASS
descent/contact/NAV_LAND/disarm counts all zero
```

`/aruco/debug_image` and `/aruco/pose` counts are reported as optional diagnostics only and are not pass/fail gates.

## 4. Regression

Targeted pure regression:

```text
test_raw_visual_sensor_input_contract.py = 13/13 PASS
test_raw_visual_evidence_capture.py      = 12/12 PASS
```

Full workspace gate:

```text
colcon build = PASS
colcon test  = PASS
516 tests, 0 errors, 0 failures, 0 skipped
git diff --check = PASS
```

## 5. Combined design evidence

Design episode:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
source capture commit = 4904237a2d6fc91a4ed8532cb268ae8230d81ba0
manifest git_dirty    = false
```

Existing lower-level evidence:

```text
raw image              = 1426
camera_info            = 1426
vehicle_odometry       = 4679
optional debug image   = 694
optional /aruco/pose   = 484
raw image rate         = 30.3036747 Hz
image->camera_info     = 100%
Safety                 = PASS
Planar                 = PASS
GT false-open          = PASS
descent/contact/NAV_LAND/disarm = 0/0/0/0
```

Dual-contract result on the exact same Bag:

```text
historical validator exit = 2
historical conclusion     = RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL
debug pairing             = 86.465638% < 95%

new validator exit        = 0
new conclusion            = RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS
```

Therefore the new design PASS does not retrofit or erase the old failure. It answers a narrower semantic question: whether irreducible sensor/runtime/config evidence is sufficient for future offline reconstruction.

## 6. Ground Truth boundary

The new validator does not deserialize Ground Truth topics or use them to create/fill raw sensor evidence. It reads only the episode's already-produced boolean Safety/Planar/GT-false-open provenance gates. Ground Truth remains scoring-only.

## 7. Next authorization

After this implementation/design result is committed on a clean checkpoint, run exactly one held-out capture:

```text
rigid_body_motion seed1
marine
PREDICTION_INFORMED_REFERENCE_MPC
safe altitude
record_camera_debug=true
```

Validate it with the unchanged frozen new contract. If it fails, stop without rerun, extra seeds or threshold tuning. Image-space multi-frame ArUco corner/pose-twist estimator implementation remains unauthorized until both combined design and rigid held-out evidence pass.
