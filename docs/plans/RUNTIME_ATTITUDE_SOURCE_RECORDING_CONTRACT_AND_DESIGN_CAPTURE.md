# Runtime Attitude Source Recording Contract and Clean Design Capture Plan

## 1. Goal

Extend the existing safe-altitude rosbag recorder with the minimum independent PX4 rotational source needed to test the frozen historical-relative-attitude hypothesis, then generate one clean `combined seed1` raw-visual design capture without changing production estimator/controller behavior.

This stage follows:

```text
VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT
RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ALTERNATE_SOURCE_NOT_RECORDED
```

It is a recording/evidence stage only. It does not qualify or switch a runtime attitude source.

## 2. Frozen source priority

The locally installed PX4 DDS export contract currently shows:

```text
VehicleAttitude       exported
SensorCombined        exported
VehicleAngularVelocity commented/not exported
VehicleOdometry       exported
```

Therefore the recorder extension is frozen as:

```text
mandatory primary source:
  /fmu/out/vehicle_attitude

mandatory diagnostic lower-level source:
  /fmu/out/sensor_combined

not required in this capture:
  /fmu/out/vehicle_angular_velocity
```

`VehicleAttitude` is the primary future candidate because it provides a direct timestamped FRD-body-to-NED quaternion and avoids another angular-rate integration model. `SensorCombined` is recorded only as a diagnostic backup; it may not be selected post hoc over `VehicleAttitude` in the next qualification without a separately committed plan.

## 3. Allowed code change

Modify only the static rosbag topic list in:

```text
scripts/start_sitl.sh
```

Add exactly:

```text
/fmu/out/vehicle_attitude
/fmu/out/sensor_combined
```

Do not add a production ROS subscription, controller input, estimator input, YAML parameter or state-machine dependency.

All existing Bag topics must remain present, especially:

```text
/fmu/out/vehicle_odometry
raw camera image
camera_info
ArUco diagnostics
Safety/Planar/GT evaluation topics
```

when `--record-camera-debug` is enabled.

## 4. Static/dry-run validation before capture

Before generating new data, verify:

```text
start_sitl recorder list contains VehicleOdometry + VehicleAttitude + SensorCombined
VehicleAngularVelocity is not accidentally required
run_deck_motion_shadow_experiments --dry-run still succeeds
safe-altitude marine interlocks remain unchanged
relative/final descent remain disabled
NAV_LAND / automatic Disarm remain disabled
```

Add regression coverage proving that the recorder extension is acquisition-only.

## 5. Clean-commit capture

Only after implementation/tests/docs are committed and `git status` is clean, run exactly one design episode:

```text
environment                  = marine
scenario                     = combined
seed                         = 1
gnss_profile                 = ideal
tracking_mode                = PREDICTION_INFORMED_REFERENCE_MPC
rendezvous altitude          = 7.0 m
velocity feedforward gain    = 0.25
prediction lookahead         = 0.45 s
fixed-lag MPC shadow         = disabled
fixed-lag control authority  = disabled
record_camera_debug          = true
record duration              = 30 s
relative/final descent       = disabled
terminal contact             = disabled
NAV_LAND / automatic Disarm  = forbidden
```

Frozen output root:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Use `scripts/run_deck_motion_shadow_experiments.py --require-clean-git` so manifest commit/dirty provenance remains authoritative.

Do not rerun seed1 with changed thresholds or duration to rescue a failed source gate.

## 6. Existing capture gates that must remain PASS

Per episode require:

```text
runner episode success
Safety Gate = PASS
Planar Board Gate = PASS
dynamic GT false-open gate = PASS
new raw sensor-input contract = PASS
manifest git_dirty = false
no relative/final descent
no touchdown/contact
NAV_LAND count = 0
automatic Disarm count = 0
raw image >= 20 Hz
image->camera_info coverage >= 99% within 0.05 s
```

The legacy debug-image pairing gate remains diagnostic/legacy and must not be rewritten as the new raw-sensor-input contract.

## 7. New VehicleAttitude recording gate

On the new Bag, the primary source must satisfy all:

```text
message count > 0
valid timestamp_sample coverage >= 0.99
sample-time monotonicity violations = 0
finite quaternion coverage = 1.00
valid nonzero quaternion coverage = 1.00
source rate >= 20 Hz
quat reset-counter distribution reported
frame semantics = FRD body -> NED earth frame
```

Use the existing inventory-audit evaluator to verify the new Bag and require classification:

```text
RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ORIENTATION_SOURCE_AVAILABLE_FOR_QUALIFICATION
```

## 8. SensorCombined diagnostic gate

Also report:

```text
message count
valid timestamp coverage
rate
finite gyro coverage
gyro clipping distribution
gyro calibration-count distribution
```

SensorCombined absence or ineligibility does not override a passing VehicleAttitude primary gate. It is diagnostic only for this stage.

## 9. Frozen classification

Apply in order:

```text
recorder/static/dry-run regression failure
-> RUNTIME_ATTITUDE_SOURCE_RECORDING_CONTRACT_IMPLEMENTATION_FAILED

capture Safety/Planar/raw-input/no-descent provenance failure
-> RUNTIME_ATTITUDE_SOURCE_DESIGN_CAPTURE_BASELINE_GATE_FAILED

VehicleAttitude missing or causal-eligibility gate failed
-> RUNTIME_ATTITUDE_SOURCE_DESIGN_CAPTURE_PRIMARY_SOURCE_FAILED

all baseline + VehicleAttitude gates pass
-> RUNTIME_VEHICLE_ATTITUDE_SOURCE_CAPTURE_READY_FOR_DESIGN_QUALIFICATION
```

No source accuracy/GT relative-rotation score is performed in this stage.

## 10. Safety and leakage boundary

Forbidden:

- production `VehicleAttitude` subscription;
- attitude source switch;
- GT runtime correction;
- held-out rigid capture/access;
- timing/gain/bias/horizon tuning;
- Landing Window/state-machine changes;
- future horizontal twist production use;
- sequence-controller authority;
- dynamic relative/final descent or contact;
- `NAV_LAND`;
- automatic Disarm.

## 11. Stage completion

Before implementation, commit this plan with matching reference/build documentation.

After the single clean `combined_s1` capture:

1. freeze exactly one classification;
2. record generation commit/dirty state, Bag location and relevant hashes where practical;
3. synchronize result/provenance/system/operations/README/next-plan docs;
4. run full workspace build/test and `git diff --check`;
5. commit the completed capture stage before any VehicleAttitude source-quality implementation.
