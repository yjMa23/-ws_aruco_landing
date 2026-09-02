# Explicit Simulator Ground-Truth Velocity Capture Implementation Checkpoint

## Conclusion

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_IMPLEMENTATION_READY_FOR_DESIGN_CAPTURE
```

This checkpoint implements the frozen native Gazebo Ground-Truth odometry capture contract but does not yet contain a new SITL capture or velocity-quality conclusion.

## Implemented changes

- Added a project-owned opt-in `x500_mono_cam_down` Gazebo model overlay under `moving_deck_sim/models_gt_velocity`.
- The overlay preserves the PX4 x500 + downward monocular camera composition and adds only Gazebo Sim 8 `gz::sim::systems::OdometryPublisher`:
  - `dimensions=3`
  - `odom_frame=world`
  - `robot_base_frame=x500_mono_cam_down_0/base_link`
  - `odom_publish_frequency=100 Hz`
  - `odom_topic=/simulation/uav/ground_truth_odometry`
  - `gaussian_noise=0`
- `moving_deck_sim` now installs the overlay directory.
- `scripts/start_sitl.sh` adds explicit default-off `--record-uav-gt-velocity`:
  - prepends the overlay search path only when enabled;
  - starts a one-way Gazebo-to-ROS `gz.msgs.Odometry -> nav_msgs/msg/Odometry` bridge only when enabled;
  - records `/simulation/uav/ground_truth_odometry` only when enabled.
- `scripts/run_deck_motion_shadow_experiments.py` only passes through the opt-in flag and records `record_uav_gt_velocity` in the episode/aggregate manifest.
- Added `scripts/validate_simulator_gt_velocity_capture.py` with frozen structural, frame/time, central-derivative, visual-origin coverage, chronological-block and safety gates.
- Production landing C++ has no subscription to the new Ground-Truth topic.

## Test-first evidence

The new regression was created before implementation and initially failed with:

```text
ModuleNotFoundError: No module named 'validate_simulator_gt_velocity_capture'
```

After implementation:

```text
simulator GT velocity capture contract regression = 8/8 PASS
existing runtime-attitude recorder regression      = 8/8 PASS
bash -n start_sitl.sh                               = PASS
Python compile                                      = PASS
git diff --check                                    = PASS
```

## Full workspace validation

Fresh validation after CTest registration:

```text
552 tests, 0 errors, 0 failures, 0 skipped
```

The installed overlay was verified at:

```text
install/moving_deck_sim/share/moving_deck_sim/models_gt_velocity/x500_mono_cam_down/model.sdf
```

## Safe-altitude dry-run

The opt-in dry-run retained:

```text
environment=marine
scenario=combined
rendezvous_altitude_m=7.0
tracking_mode=PREDICTION_INFORMED_REFERENCE_MPC
fixed_lag_innovation_mpc_shadow_enabled=false
fixed_lag_innovation_mpc_control_authority_enabled=false
relative_descent_enabled=false
final_descent_enabled=false
terminal_contact_stabilization_enabled=false
```

The matrix-runner default dry-run contains no `--record-uav-gt-velocity`; the flag appears only in the explicit opt-in command.

## Remaining work

This checkpoint authorizes exactly one new clean-commit, safe-altitude `combined seed1` design capture with raw camera debug and native GT odometry enabled. The capture must be validated against the pre-registered contract before any VehicleOdometry/VLP runtime-source scoring.

Reserved rigid held-out, dynamic descent/contact, `NAV_LAND`, automatic Disarm, and production Ground-Truth use remain prohibited.