# Explicit Simulator Ground-Truth Velocity Capture Implementation + Qualification Plan

## Goal

Implement the already frozen native Gazebo Ground-Truth odometry capture contract, validate it statically and in regression, then generate exactly one safe-altitude `combined seed1` design capture and qualify the GT velocity evidence channel.

No runtime-source accuracy scoring or rigid held-out access is authorized in this stage.

## Frozen architecture source

Implement exactly the theory/build checkpoint committed in `ea52d3c`:

```text
Gazebo Sim 8 gz::sim::systems::OdometryPublisher
project-owned opt-in x500_mono_cam_down overlay
3D, 100 Hz, world/base-link frames, gaussian_noise=0
ros_gz_bridge -> nav_msgs/msg/Odometry
offline-only evidence topic
```

## Allowed implementation changes

Only changes needed for this capture contract:

1. project-owned GT-velocity model overlay and package installation;
2. `scripts/start_sitl.sh` opt-in flag, model-search path, one-way odometry bridge and rosbag topic;
3. `scripts/run_deck_motion_shadow_experiments.py` pass-through of the same opt-in flag plus one manifest field, solely so the formal capture preserves the existing clean-commit provenance contract;
4. offline GT-velocity capture validator;
5. deterministic regression + CTest registration;
6. result/docs/README synchronization.

Production landing node/controller/config/topic subscriptions must remain unchanged.

## Exact opt-in interface

Add:

```text
--record-uav-gt-velocity
```

Default: `false`.

When enabled:

- prepend the installed GT-velocity model overlay directory to `GZ_SIM_RESOURCE_PATH`;
- start Gazebo->ROS bridge for native UAV odometry;
- record ROS topic `/simulation/uav/ground_truth_odometry`;
- keep all normal safe-altitude controller gates unchanged.

When disabled, startup/model/topic behavior must remain unchanged.

The matrix runner may expose one matching opt-in argument. It must only append `--record-uav-gt-velocity` to `start_sitl.sh` and persist the boolean in the episode manifest; it must not change scenario, seed, controller tuning, safety flags, thresholds, or evaluation logic.

## Overlay contract

Overlay model name remains `x500_mono_cam_down` so PX4 airframe 4014 resolves it normally. Preserve the current PX4 base model + mono camera composition exactly; add only the native OdometryPublisher:

```text
dimensions=3
odom_frame=world
robot_base_frame=x500_mono_cam_down_0/base_link
odom_publish_frequency=100
odom_topic=/simulation/uav/ground_truth_odometry
gaussian_noise=0
```

The Gazebo and ROS topic may intentionally share the same path because the bridge is one-way Gazebo->ROS. No production node may subscribe to this path.

## Test-first sequence

Before implementation exists, add deterministic tests that require:

- overlay model files exist and preserve camera composition;
- exact plugin name/config is present;
- default start path does not prepend overlay and does not bridge/record GT velocity;
- opt-in path does prepend overlay and does bridge/record `/simulation/uav/ground_truth_odometry`;
- validator frame/time/finite/rate/central-derivative/coverage/stop-rule helpers behave at exact gate boundaries;
- invalid/nonfinite/frame mismatch fails closed.

Run the new test once and record the expected initial failure before adding implementation.

## Static/runtime-free qualification before SITL

Require:

```text
new regression PASS
existing start_sitl / recorder contract regressions PASS
shell syntax PASS
GT topic absent from production source subscriptions
GT topic present only in capture/validator paths
dry-run combined seed1 command retains safe-altitude/no-descent/no-contact
full colcon build/test PASS
```

If any fail, do not run SITL capture.

## Design capture

After a clean implementation commit and clean workspace, run exactly one new capture:

```text
environment = marine
scenario = combined
seed = 1
safe altitude only
record-camera-debug = true
record-uav-gt-velocity = true
```

Reuse the current strongest safe-altitude production configuration used by the existing runtime-attitude `combined_s1` evidence. Do not enable fixed-lag control authority, descent, final descent, contact, NAV_LAND, or auto Disarm.

Capture must be generated from a clean commit and manifest must report `git_dirty=false`.

## Frozen GT contract qualification

Mandatory gates inherited unchanged from theory/build:

```text
finite GT pose/twist                       = 100%
source rate                                >= 50 Hz
sample period P95                          <= 25 ms
visual-origin latest-prior GT coverage     >= 99%
visual-origin bracketing GT coverage       >= 99%
frame/time semantic validator              PASS
linear derivative agreement RMSE/P95       <= 0.05/0.10 m/s
angular derivative agreement RMSE/P95      <= 0.05/0.10 rad/s
5 chronological blocks                     = 5/5
worst-block linear RMSE                     <= 0.08 m/s
Safety / Planar / GT false-open             PASS
NAV_LAND / automatic Disarm                 0 / 0
descent/contact                             disabled
```

Central derivative validation uses immediate lower/upper GT odometry neighbors with total span `<=30 ms`.

No gain/bias/lag/smoothing/frame retuning after seeing the capture.

## Conclusions

Any mandatory failure:

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_NOT_SUPPORTED
```

All mandatory gates pass:

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING
```

A PASS still does not authorize VehicleOdometry/VLP scoring in this stage. That requires a new committed plan.

## Closeout

Write exact result/provenance, sync `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README, run fresh full regression, commit, verify clean.

Reserved rigid held-out remains unaccessed throughout.