# Raw Visual Sensor-Input Contract — Build & Validation

## 1. Files

This stage adds a new validator without changing the historical raw-visual evidence validator:

```text
scripts/validate_raw_visual_sensor_input_contract.py
src/aruco_precision_landing_cpp/test/test_raw_visual_sensor_input_contract.py
```

The old file must remain unchanged:

```text
scripts/validate_raw_visual_evidence_capture.py
```

## 2. Validator CLI

Input is an episode directory, not only the bag directory:

```bash
python3 scripts/validate_raw_visual_sensor_input_contract.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

The validator reads:

```text
<episode>/bag
<episode>/manifest.json
<episode>/evaluation.json
<episode>/detector_config.yaml
<episode>/controller_config.yaml
```

It prints JSON and exits `0` on `RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS`, otherwise exits `2`.

## 3. Output contract

Report at least:

```text
schema_version
episode
bag
ground_truth_usage
raw image sequence diagnostics
camera_info sequence diagnostics
image->camera_info pairing diagnostics
vehicle_odometry count
optional /aruco/debug_image count
optional /aruco/pose count
config snapshot presence/non-empty status
manifest provenance gates
existing Safety/Planar/GT false-open gates
no-descent/contact/NAV_LAND/disarm gates
all frozen thresholds
conclusion
```

`ground_truth_usage` must be `none` for contract construction.

## 4. Implementation constraints

Prefer importing the existing ROS-free helpers:

```text
stamp_sequence_diagnostics
nearest_pairing_diagnostics
```

from `validate_raw_visual_evidence_capture.py` so the timestamp semantics remain identical. Do not modify the old constants, pass/fail names, debug gate, or CLI.

The new bag reader may inspect topic availability/counts and deserialize only raw image/camera_info header stamps. It must not read Ground Truth topics.

The episode-level classifier should be a pure function to support regression tests without ROS.

## 5. Regression cases

The new test file must cover at least:

1. complete sensor/runtime/config/safety evidence -> PASS;
2. debug diagnostics absent -> still PASS;
3. debug count/coverage low -> still PASS;
4. raw image sequence failure -> FAIL;
5. raw image rate below 20 Hz -> FAIL;
6. camera_info sequence or pairing below 99% -> FAIL;
7. vehicle_odometry absent -> FAIL;
8. detector config missing/empty -> FAIL;
9. controller config missing/empty -> FAIL;
10. `git_dirty=true` -> FAIL;
11. Safety/Planar/GT false-open failure -> FAIL;
12. any descent/contact/NAV_LAND/disarm count nonzero -> FAIL.

## 6. Design validation

After implementation/tests, run both contracts on the existing combined episode:

```bash
python3 scripts/validate_raw_visual_evidence_capture.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1/bag

python3 scripts/validate_raw_visual_sensor_input_contract.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Required interpretation:

```text
old contract = FAIL because debug pairing < 95%
new contract = PASS if all frozen sensor/runtime/config/safety gates pass
```

Save the new result under `docs/results/` or another repository-tracked result summary; never overwrite the old failure result.

## 7. Build and test

Minimum targeted checks:

```bash
python3 -m unittest \
  src/aruco_precision_landing_cpp/test/test_raw_visual_sensor_input_contract.py

git diff --check
```

Then run the package/workspace regression available in the current environment. Preferred full gate remains:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

If an environment dependency is unavailable, report it explicitly rather than claiming a full regression pass.

## 8. Commit and held-out capture

After code, tests, design validation and documentation synchronization:

```bash
git diff --check
git status --short
git commit ...
```

Only from that clean commit may the separate held-out `rigid_body_motion seed1` capture be launched. If its new-contract result fails, stop immediately without rerun or threshold tuning.
