# Runtime Attitude Source Recording Contract Implementation Result

## 1. Status

The recorder-only implementation required by the clean design-capture plan is complete and validated. Formal SITL capture has **not** yet been generated at this checkpoint.

Implemented rosbag additions:

```text
/fmu/out/vehicle_attitude
/fmu/out/sensor_combined
```

Existing:

```text
/fmu/out/vehicle_odometry
```

remains unchanged.

## 2. Isolation

The change is limited to the static `bag_topics` list in `scripts/start_sitl.sh`.

No production C++ subscription, estimator input, controller input, launch parameter, YAML configuration, PX4 DDS publication setting, Landing Window path, state-machine transition or setpoint generation path was modified.

`VehicleAngularVelocity` is deliberately not required because the current local PX4 DDS export config has that topic commented out, while `VehicleAttitude` and `SensorCombined` are exported.

## 3. Targeted regression

```text
runtime attitude source recording contract tests = 8/8 PASS
```

The regression verifies:

```text
VehicleOdometry still recorded
VehicleAttitude recorded
SensorCombined recorded
VehicleAngularVelocity not required
camera-debug append contract preserved
combined/marine capture command is safe-altitude only
no new production VehicleAttitude/SensorCombined subscription
no NAV_LAND/Disarm recorder behavior
```

## 4. Exact capture dry-run

The pre-registered dry-run command generated exactly one episode:

```text
scenario      = combined
seed          = 1
environment   = marine
tracking      = PREDICTION_INFORMED_REFERENCE_MPC
gnss profile  = ideal
camera debug  = enabled
velocity FF   = 0.25
lookahead     = 0.45 s
bag output    = results/runtime_attitude_source_capture_20260902/combined_s1/bag
```

The generated `start_sitl.sh` command contains no fixed-lag shadow/control-authority enable flag, no relative/final descent flag, and no terminal-contact flag.

The dry-run reports `git_dirty=true` as expected because it was intentionally executed before the implementation checkpoint commit. Formal capture is forbidden until this implementation/docs state is committed and the workspace is clean.

## 5. Full workspace validation

```text
colcon build                       PASS
colcon test-result                 529 tests, 0 errors, 0 failures, 0 skipped
git diff --check                   PASS
```

## 6. Next action

Commit this recorder implementation and synchronized documentation. Only from the resulting clean commit may the one pre-registered `combined seed1` formal capture run with `--require-clean-git`.

The capture must then pass the existing raw sensor-input/Safety/Planar/GT-false-open gates and the new VehicleAttitude causal-eligibility gate before any attitude-source accuracy qualification is implemented.
