# Runtime Attitude Source Recording Contract and Design Capture — Build & Validation

## 1. Implementation scope

After this plan/reference/build checkpoint is committed, modify only:

```text
scripts/start_sitl.sh
relevant regression tests for recorder/dry-run contract
```

Add to the static rosbag topic list:

```text
/fmu/out/vehicle_attitude
/fmu/out/sensor_combined
```

Do not modify the production C++ controller/node subscriptions, estimator, launch parameters, YAML, PX4 DDS publication config or control logic.

## 2. Static regression requirements

Add/extend tests to assert:

1. `/fmu/out/vehicle_odometry` remains recorded;
2. `/fmu/out/vehicle_attitude` is recorded;
3. `/fmu/out/sensor_combined` is recorded;
4. `/fmu/out/vehicle_angular_velocity` is not required by this capture contract;
5. `--record-camera-debug` still adds raw image/camera_info/debug image;
6. existing marine safe-altitude dry-run succeeds for combined seed1 runtime settings;
7. recorder change does not add a production `VehicleAttitude`/`SensorCombined` subscription in `aruco_precision_landing_cpp`;
8. relative/final descent/contact remain disabled in the capture command;
9. `NAV_LAND` and automatic Disarm remain absent/disabled.

## 3. Implementation validation

Before the formal capture:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
python3 <targeted recorder tests>
git diff --check
```

Then run the experiment runner in dry-run mode with the exact future capture settings:

```bash
python3 scripts/run_deck_motion_shadow_experiments.py \
  --output results/runtime_attitude_source_capture_20260902 \
  --environment marine \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --gnss-profile ideal \
  --record-camera-debug \
  --velocity-ff-gain 0.25 \
  --prediction-reference-lookahead 0.45 \
  --scenarios combined \
  --seeds 1 \
  --record-duration 30 \
  --dry-run
```

The generated command must not enable fixed-lag shadow/control authority, descent or terminal contact.

## 4. Pre-capture commit

The recorder implementation, tests and synchronized docs must be committed before any formal Bag is generated.

Formal capture must start from:

```text
git status --short = empty
```

and use:

```text
--require-clean-git
```

## 5. Formal capture command

```bash
python3 scripts/run_deck_motion_shadow_experiments.py \
  --output results/runtime_attitude_source_capture_20260902 \
  --environment marine \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --gnss-profile ideal \
  --record-camera-debug \
  --require-clean-git \
  --velocity-ff-gain 0.25 \
  --prediction-reference-lookahead 0.45 \
  --scenarios combined \
  --seeds 1 \
  --record-duration 30
```

Do not rerun with a different seed, duration, threshold or controller parameter if the episode fails a mandatory gate.

## 6. Post-capture validation

Run the existing raw sensor-input validator on the episode and require PASS.

Then run:

```bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/audit_runtime_historical_relative_attitude_sources.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Require:

```text
conclusion = RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ORIENTATION_SOURCE_AVAILABLE_FOR_QUALIFICATION
```

VehicleAttitude gates:

```text
count > 0
timestamp coverage >= 0.99
monotonic violation = 0
finite payload = 100%
valid quaternion = 100%
rate >= 20 Hz
frame semantics explicit
```

SensorCombined diagnostics are reported but are not a mandatory source-selection gate if VehicleAttitude passes.

## 7. Episode safety validation

Reuse the runner's existing evaluation outputs and document:

```text
episode success/evaluation
Safety Gate
Planar Gate
GT false-open gate
no descent/contact
NAV_LAND count
automatic Disarm count
raw image rate
image-camera_info pairing
manifest commit
git_dirty
```

If the runner's matrix-level aggregate returns nonzero solely because a single requested episode does not cover matrix-wide marker-count diversity, preserve that fact separately and use the episode-level frozen gates for the capture classification; do not rerun to manufacture aggregate diversity.

## 8. Result and documentation synchronization

After validation write a result page and update:

```text
docs/reference/SYSTEM_OVERVIEW.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/results/DATA_PROVENANCE.md
docs/guides/OPERATIONS.md
docs/README.md
README.md
src/aruco_precision_landing_cpp/README.md
```

## 9. Final repository validation

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
export RELATIVE_MPC_PREFIX="$HOME/.local/p8b-mpc/osqp-1.0.0-osqpeigen-0.11.2"
export CMAKE_PREFIX_PATH="$RELATIVE_MPC_PREFIX${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$RELATIVE_MPC_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

Commit the completed capture stage before implementing any VehicleAttitude accuracy qualification.
