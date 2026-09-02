# Runtime Attitude Source Clean Safe-Altitude Design Capture Result

## 1. Frozen conclusion

The pre-registered capture stage freezes:

```text
RUNTIME_VEHICLE_ATTITUDE_SOURCE_CAPTURE_READY_FOR_DESIGN_QUALIFICATION
```

A new clean-commit `combined seed1` safe-altitude Bag now records the independent PX4 `VehicleAttitude` source required by the historical-relative-attitude hypothesis, while preserving the existing raw sensor-input and safety contracts.

## 2. Generation provenance

Recorder implementation commit used for generation:

```text
b4925f15bad82f5a3b5e2c5e2316deaeff08339c
```

Manifest:

```text
git_dirty = false
```

Frozen episode:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Hashes:

```text
bag_0.db3  = a866567257e3cb71779a2d909a9c73a8569c1e96e5508e156989d4fbdf460141
manifest   = c19164f34916b6605221019ee8870b3a7e8de7c81eba4db2a12ea199826fb835
```

No rigid held-out episode was captured or accessed.

## 3. Frozen runtime settings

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
relative/final descent       = disabled
terminal contact             = disabled
NAV_LAND                     = 0
automatic Disarm             = 0
```

## 4. Episode-level baseline gates

The requested episode completed successfully:

```text
episode success                         = true
evaluation_passed                       = true
Safety Gate                             = PASS
Planar Board Gate                       = PASS
dynamic GT false-open gate              = PASS
online Landing Window open transitions = 0
false-open transitions                  = 0
```

The runner process returned exit code `1` only because the deliberately single requested episode observed multi-marker counts `{2,4}` rather than the matrix-level aggregate diversity `{2,3,4}`. The episode-level safety/Planar/GT-false-open gates all passed. Per the pre-registered rule, the episode was not rerun to manufacture matrix-wide marker diversity.

## 5. Raw sensor-input contract

`scripts/validate_raw_visual_sensor_input_contract.py` returned:

```text
RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS
```

Key metrics:

```text
raw images                         = 1430
raw image effective rate          = 30.3037 Hz
camera_info                        = 1430
camera_info effective rate        = 30.3011 Hz
image -> camera_info pairing       = 1430/1430 = 100%
max pairing |dt|                   = 0.032 s
VehicleOdometry                    = 4693
manifest git_dirty                 = false
descent_state/contact              = 0 / 0
NAV_LAND / Disarm                  = 0 / 0
```

The optional debug-image stream contained `730` frames and remains non-mandatory under the newer raw sensor-input contract.

## 6. VehicleAttitude primary source gate

The rotational inventory evaluator returned:

```text
RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ORIENTATION_SOURCE_AVAILABLE_FOR_QUALIFICATION
```

VehicleAttitude diagnostics:

```text
topic                              = /fmu/out/vehicle_attitude
message type                       = px4_msgs/msg/VehicleAttitude
message count                      = 2346
valid timestamp_sample             = 2346 / 2346 = 100%
nonpositive timestamp              = 0
sample-time monotonic violations   = 0
sample period P50/P95              = 0.020 / 0.020 s
approximate rate                   = 50 Hz
nonfinite quaternion               = 0
invalid/nonzero quaternion         = 0
valid quaternion coverage          = 100%
quat reset-counter distribution    = {1: 2346}
frame semantics                    = FRD body -> NED earth frame
```

Every pre-registered VehicleAttitude causal-eligibility gate passed.

## 7. SensorCombined diagnostic source

SensorCombined was also successfully recorded:

```text
topic                              = /fmu/out/sensor_combined
message count                      = 11731
valid timestamps                   = 100%
sample-time monotonic violations   = 0
sample period P50/P95              = 0.004 / 0.004 s
approximate rate                   = 250 Hz
nonfinite gyro payload             = 0
gyro clipping distribution         = {0: 11731}
gyro calibration-count distribution= {1: 11731}
```

SensorCombined is diagnostic only in this stage and is not promoted over the pre-registered VehicleAttitude primary source.

## 8. Interpretation

The evidence blocker identified by `RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ALTERNATE_SOURCE_NOT_RECORDED` is now closed for the design cohort. A direct timestamped attitude stream is available at 50 Hz with clean quaternion/reset semantics, sufficient for a separately planned offline source-quality test against the already-frozen H1 historical-relative-rotation metric.

This result does **not** establish that VehicleAttitude is more accurate than the production VehicleOdometry attitude history. That physical qualification remains the next stage.

## 9. Regression validation

After result/document synchronization:

```text
colcon build                       PASS
colcon test-result                 529 tests, 0 errors, 0 failures, 0 skipped
git diff --check                   PASS
```

The capture data itself was not regenerated during this regression.

## 10. Safety boundary

The capture added recording only. Production controller subscriptions, estimator inputs, Landing Window/state machine, setpoint generation and descent/contact logic remain unchanged.

Rigid held-out access, production source switching, future horizontal twist production use, dynamic descent/contact, `NAV_LAND`, and automatic Disarm remain unauthorized.
