# Simulator GT Velocity Top-Level Model Resolution Repair

## Conclusion

```text
SIMULATOR_GT_VELOCITY_TOP_LEVEL_MODEL_RESOLUTION_REPAIR_READY_FOR_CLEAN_CAPTURE_PLAN
```

The zero-sample root cause identified in `SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_PUBLISHER_DIAGNOSIS.md` has been repaired at the project startup boundary without modifying the external PX4 checkout.

## Change

`scripts/start_sitl.sh` now preserves the upstream model root loaded by PX4 `gz_env.sh`:

```text
px4_gz_models_upstream="$PX4_GZ_MODELS"
```

Normal/default startup continues to use that upstream root unchanged.

Only when:

```text
--record-uav-gt-velocity
```

is enabled, the script now:

1. validates the installed project `models_gt_velocity/x500_mono_cam_down/model.sdf`;
2. keeps the upstream PX4 model tree in `GZ_SIM_RESOURCE_PATH` for nested `x500` resolution;
3. keeps the project camera model tree ahead of the upstream tree for the existing close-range `model://mono_cam` resolution;
4. prepends `models_gt_velocity` to the Gazebo resource path;
5. exports:

```text
PX4_GZ_MODELS="$gt_velocity_models_dir"
```

Therefore PX4 standalone's explicit top-level URI:

```text
file://${PX4_GZ_MODELS}/${MODEL_NAME}/model.sdf
```

resolves the project-owned `x500_mono_cam_down` overlay only for the GT-velocity capture opt-in path.

## Test-first evidence

The existing GT-velocity capture contract test was extended before the implementation to require:

- preserved upstream `PX4_GZ_MODELS` root;
- default resource path built from that upstream root;
- close-range camera resource path still retaining the project camera directory plus upstream PX4 models;
- opt-in `PX4_GZ_MODELS="$gt_velocity_models_dir"` override.

Before the startup fix:

```text
9 tests
1 failure
```

The single failure was the newly added model-resolution assertion.

After the startup fix:

```text
simulator GT velocity capture contract     9/9 PASS
runtime attitude recorder contract         8/8 PASS
experiment/runner regression              55/55 PASS
bash -n scripts/start_sitl.sh              PASS
```

The marine `combined seed1` safe-altitude dry-run with the frozen strongest tracker and both camera-debug/native-GT recording flags also passed with:

```text
tracking_mode=PREDICTION_INFORMED_REFERENCE_MPC
prediction_informed_reference_lookahead_s=0.45
fixed_lag_innovation_mpc_control_authority_enabled=false
relative_descent_enabled=false
final_descent_enabled=false
terminal_contact_stabilization_enabled=false
```

## Full regression

Fresh workspace validation after the implementation:

```text
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

Result:

```text
3 packages finished
552 tests
0 errors
0 failures
0 skipped
```

## Safety and scope

This stage:

- generated no new formal Bag;
- did not access reserved rigid held-out data;
- did not modify external PX4 source;
- did not add any production subscription to `/simulation/uav/ground_truth_odometry`;
- did not change the 100 Hz publisher contract, frame semantics, 30 ms derivative span, or any frozen accuracy/coverage gate;
- did not enable fixed-lag control authority, relative/final descent, contact, `NAV_LAND`, or automatic Disarm.

## Remaining uncertainty

This static/runtime-free checkpoint proves the top-level PX4 model-resolution path now points to the project overlay under the opt-in flag. It does **not** yet prove that Gazebo successfully instantiates the OdometryPublisher or that the resulting topic has valid samples/frame/twist semantics.

The next stage must first commit a clean capture qualification plan. Only then may one new safe-altitude `combined seed1` capture be executed to validate source existence and the already frozen numerical contract.
