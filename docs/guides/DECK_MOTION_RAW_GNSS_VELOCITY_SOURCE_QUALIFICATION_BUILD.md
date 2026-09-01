# DeckMotion Raw GNSS Velocity Source Qualification Build & Validation

## 1. Scope

This stage is offline-only. It reads the existing two design bags and does not change runtime behavior.

Inputs:

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

Required topics include:

```text
/deck/gps/velocity
/simulation/deck/ground_truth
```

plus the existing formal replay/control-authority topics already consumed by the DeckMotion diagnosis stack.

## 2. Implementation files

Add:

```text
scripts/diagnose_deck_motion_raw_gnss_velocity_source.py
src/aruco_precision_landing_cpp/test/test_deck_motion_raw_gnss_velocity_source.py
```

Register the Python regression test in:

```text
src/aruco_precision_landing_cpp/CMakeLists.txt
```

No C++ production estimator file is modified.

## 3. Reused modules

Reuse, do not duplicate:

- production replay/provenance from `diagnose_deck_motion_singer_acceleration_model.py`;
- constant-acceleration replay and scoring helpers from `diagnose_deck_motion_ideal_relative_position_information.py`;
- velocity-observation Joseph update semantics from `diagnose_deck_motion_ideal_deck_velocity_observation_information.py`;
- physical deck truth loader from `dynamic_physical_truth.py`;
- frozen full-future INNER/shared-feasibility helpers from the readiness diagnosis stack.

## 4. New raw-GNSS loader

Load `/deck/gps/velocity` directly from rosbag.

For each record preserve:

```text
bag_time_s
header_sample_time_s
north_mps = twist.linear.y
east_mps  = twist.linear.x
identity/index
```

Use formal estimator-input provenance to freeze the wall→ROS mapping:

```text
offset_i = estimator_input.bag_time_s - estimator_input.callback_receipt_time_s
offset = median(offset_i)
gnss_release_ros_time = gnss.bag_time_s - offset
```

Require offset span `<=0.01 s`; the already-audited two bags are about `3.72/3.99 ms`.

Validation:

- all finite;
- monotonically nondecreasing bag-time order;
- header stamp preserved separately;
- wall→ROS offset span gate;
- ENU->NED mapping tested.

## 5. Source diagnostics

For every raw GNSS record:

1. interpolate physical deck truth at GNSS header/sample time;
2. compute horizontal vector error;
3. compute release latency = receipt - header.

At every accepted formal visual INPUT:

1. pair replay INPUT order with formal estimator-input provenance;
2. select latest GNSS with `gnss.bag_time <= visual_input.bag_time`;
3. report sample age and mapped release age;
4. reject any future-bag-time selection;
5. count repeated reuse of the same GNSS record.

## 6. G0 replay

Start from exact production CA replay.

For each accepted visual INPUT:

1. process position update exactly as production status dictates;
2. select latest causally received GNSS record;
3. if no source, skip velocity update;
4. if source identity equals last-used identity, do not update again;
5. otherwise apply 2D deck-velocity Joseph update with fixed `sigma_v=0.10 m/s`;
6. record candidate source at each PREDICT origin.

No extrapolation, filtering, alpha fusion, delay compensation or per-scenario parameter exists.

## 7. Unit tests

At minimum verify:

- ENU `[E,N]` maps to NED `[N,E]`;
- causal selector never returns a future receipt;
- causal selector returns newest available record;
- same raw GNSS record is updated at most once;
- unavailable source leaves posterior unchanged after position update;
- rejected position input does not create a velocity update;
- velocity Joseph update touches N/E velocity through the correct H matrix;
- fixed sigma is exactly `0.10 m/s`;
- classification: supported/value-insufficient/timing-insufficient/mixed/provenance-failure.

Run directly:

```bash
/usr/bin/python3 src/aruco_precision_landing_cpp/test/test_deck_motion_raw_gnss_velocity_source.py
```

## 8. Formal diagnosis command

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
/usr/bin/python3 scripts/diagnose_deck_motion_raw_gnss_velocity_source.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

The scorer must emit JSON and a deterministic conclusion token.

## 9. Formal gates

Provenance:

```text
strict replay 622/622 each
K0 RMSE 0.3971665641 / 0.3723672141
K0 shared 10 / 15
ideal-V0 RMSE/lag/shared exact within frozen tolerance
```

Raw source context:

```text
RMSE <= 0.15 m/s
P95 <= 0.25 m/s
formal availability >= 95%
future receipt count = 0
```

G0 material recovery:

```text
availability >= 95%
future usage = 0
acceleration RMSE <= 0.60 * K0
best lag <= 0.15 s
shared >= 20 / 30
```

Both episodes must pass for runtime-shadow promotion.

## 10. Full regression and closeout

After result documentation is synchronized:

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

Then update root/package README, docs index, OPERATIONS, SYSTEM_OVERVIEW, DATA_PROVENANCE and NEXT_DEVELOPMENT_PLAN, run `git diff --check`, and commit a clean checkpoint.
