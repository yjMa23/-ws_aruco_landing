# Simulator GT Velocity Clean Capture Re-Qualification

## Conclusion

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING
```

The repaired PX4 top-level model-resolution path successfully instantiated the project-owned simulator GT odometry publisher. The new clean safe-altitude `marine/combined/seed1` capture contains nonzero `/simulation/uav/ground_truth_odometry` samples and passes every frozen source/frame/time/central-derivative/safety gate.

This conclusion authorizes only a separately planned offline runtime-source scoring stage. It does not authorize production GT use, rigid held-out access, Landing Window changes, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.

## Frozen provenance

Plan commit:

```text
5bc2d893546bc0ad721d69422e3787dadc43885c
```

Capture:

```text
output root = /tmp/simulator_gt_velocity_capture_requalification_20260903
episode     = combined_s1
git commit  = 5bc2d893546bc0ad721d69422e3787dadc43885c
git dirty   = false
environment = marine
scenario    = combined
seed        = 1
tracking    = PREDICTION_INFORMED_REFERENCE_MPC
gnss        = ideal
velocity ff = 0.25
lookahead   = 0.45 s
record camera debug    = true
record UAV GT velocity = true
record duration        = 30 s
fixed-lag control authority = false
```

The episode command used the same safe-altitude `7.0 m` rendezvous path and did not enable relative descent, final descent, contact, `NAV_LAND`, or automatic Disarm.

The single-episode matrix runner returned exit code `1` only because the aggregate Planar Board matrix marker-count gate expects `{2,3,4}` while this one episode observed `{2,4}`. The episode itself reported:

```text
success=true
safety_passed=true
planar_board_passed=true
dynamic_landing_window_truth_gate_passed=true
evaluation_passed=true
```

This known single-episode aggregate condition is not part of the native GT capture contract and was not used to rescue or alter any GT gate.

## Source existence

`ros2 bag info` on the new Bag:

```text
/simulation/uav/ground_truth_odometry : Count 3959
/simulation/uav/ground_truth_pose     : Count 2376
/fmu/out/vehicle_odometry             : Count 4739
```

The previous zero-sample failure is therefore closed at the source-existence level.

## Frozen validator result

The unchanged validator was executed as planned:

```bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/validate_simulator_gt_velocity_capture.py \
  /tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

### Source / timing

```text
raw count                    = 3959
finite ratio                 = 1.0
frame exact                  = true
timestamp strictly monotonic = true
source rate                  = 83.333333 Hz
period P50/P95/max           = 12/12/12 ms
```

### Visual-origin coverage

```text
image count                  = 1440
latest-prior coverage        = 99.9306%
bracketing coverage          = 99.9306%
latest age P95/max           = 8/8 ms
bracket span P95/max         = 12/12 ms
```

### Twist semantics / derivative agreement

The validator selected:

```text
selected twist frame = body
semantic pass        = true
world hypothesis     = false
body hypothesis      = true
```

Body-frame agreement against the frozen central pose derivative:

```text
linear RMSE/P95  = 0.0323389 / 0.0546852 m/s
angular RMSE/P95 = 0.0415058 / 0.0786458 rad/s
```

Central derivative support:

```text
count             = 3957
span P50/P95/max  = 24/24/24 ms
```

Chronological linear RMSE blocks:

```text
block 0 = 0.0136208 m/s
block 1 = 0.0376464 m/s
block 2 = 0.0355729 m/s
block 3 = 0.0357401 m/s
block 4 = 0.0329255 m/s
worst   = 0.0376464 m/s
```

### Safety

```text
Safety Gate                     = PASS
Planar Board Gate                = PASS
GT false-open gate               = PASS
NAV_LAND count                   = 0
Disarm count                     = 0
relative/final descent authority = disabled
```

## Mandatory gates

Every frozen mandatory validator gate passed:

```text
finite                     PASS
nondegenerate linear       PASS
nondegenerate angular      PASS
source rate                PASS
period P95                 PASS
latest coverage            PASS
bracket coverage           PASS
semantic                   PASS
linear RMSE                PASS
linear P95                 PASS
angular RMSE               PASS
angular P95                PASS
5-block count              PASS
worst-block linear RMSE    PASS
safety                     PASS
```

No 100 Hz publisher parameter, frame string, 30 ms derivative span, accuracy threshold, coverage threshold, seed, scenario, tracking parameter, or safety gate was changed after the run.

## Safety / scope

This stage:

- used exactly one new safe-altitude `combined seed1` capture;
- stored the Bag outside `/home` to avoid the previous ENOSPC failure;
- did not access reserved `rigid_body_motion` held-out data;
- did not perform VehicleOdometry or VehicleLocalPosition runtime-source accuracy scoring;
- did not modify production code/config or subscribe production nodes to simulator GT;
- did not enable Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.

## Next step

The next highest-value task is a separately planned **runtime camera linear-velocity source scoring** stage using this now-qualified simulator-native GT source as offline reference. It should score the already recorded runtime candidates without changing production control or opening rigid held-out data, and must be committed as a new plan before execution.
