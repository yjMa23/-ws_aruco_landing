# Runtime Camera-Motion Compensation Consistency Diagnosis Plan

## 1. Goal

Determine whether the remaining raw-image deck-velocity error floor is materially caused by the runtime PX4 UAV/camera pose path used to compensate camera motion at image sample time.

This stage is diagnosis-only. It does not modify the production detector, estimator, controller, Landing Window, state machine, descent/contact logic, PX4 command path, `NAV_LAND`, or Disarm.

## 2. Frozen evidence

Design episode only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

The reserved rigid held-out episode must not be opened in this diagnosis.

No new SITL run, seed, sensor profile, threshold, or controller configuration is allowed.

## 3. Why this diagnosis is next

The frozen evidence now separates two effects:

```text
constant-twist endpoint-time semantics -> proven and corrected by CA model
practical endpoint-velocity precision  -> still fails on real runtime inputs
```

The CA joint image-space candidate removed the previous `W/2` lag (`best lag=0`) but still produced endpoint-velocity RMSE/P95 `0.176/0.287` to `0.180/0.295 m/s`.

Earlier oracle decomposition also showed:

```text
real corners + GT camera motion              = 0.03959 / 0.06006 m/s
ideal corners + recorded PX4 camera motion   = 0.22198 / 0.25446 m/s
```

Therefore the next admissible question is whether recorded runtime camera motion is wrong because of timestamp/sample-time alignment, odometry interpolation, body pose quality, or frame/extrinsic propagation.

## 4. Frozen runtime path under diagnosis

The existing runtime-observable path is:

```text
PX4 VehicleOdometry timestamp_sample
+ odometry timing provenance mapping
-> controller/ROS sample time
-> linear position interpolation + quaternion SLERP
-> T_N_B(t)
-> configured T_B_C
-> T_N_C(t)
```

The diagnosis must reuse the production-recorded mapping and the same saved camera extrinsic.

## 5. Frozen timing-offset grid

Evaluate exactly:

```text
delta_t in {-0.100,-0.075,-0.050,-0.025,0.000,+0.025,+0.050,+0.075,+0.100} s
```

For diagnostic variant `delta_t`, recorded odometry is queried at:

```text
t_query = t_image + delta_t
```

while GT UAV/camera pose remains scored at the physical image time `t_image`.

No other offset may be tried in this stage.

## 6. Frozen metrics

At each eligible image time, report recorded-vs-GT:

```text
body position error norm
body orientation geodesic error
camera position error norm
camera orientation geodesic error
```

For the fixed motion window:

```text
H = 0.20 s
```

compare recorded and GT camera relative motion from `t-H` to `t`:

```text
horizontal relative-displacement error
3-D relative-displacement error
relative-rotation increment error
horizontal motion-equivalent velocity error = horizontal displacement error / H
```

Report count/coverage, RMSE/P50/P95/max as applicable.

## 7. Frozen timing classification

Primary timing metric:

```text
horizontal camera motion-equivalent velocity RMSE over H=0.20 s
```

Let `E0` be zero-offset RMSE and `Ebest` the minimum over the frozen offset grid.

Classify:

```text
TIMING_OFFSET_MATERIAL
if best |delta_t| >= 0.025 s
and Ebest <= 0.10 m/s
and Ebest/E0 <= 0.70

TIMING_OFFSET_PARTIAL
if best |delta_t| >= 0.025 s
and Ebest/E0 <= 0.70
but Ebest > 0.10 m/s

TIMING_NOT_DOMINANT
otherwise
```

Exact ties choose the smaller absolute offset, then the negative offset.

This classification is diagnostic-only and cannot be applied to production timing without a separate qualification.

## 8. Component interpretation

At zero offset and at the selected diagnostic offset, report body-vs-camera metrics together.

Interpretation rules:

- large body translation-motion error implies PX4/local-position or timing input contribution;
- large body orientation-motion error implies attitude/timing contribution;
- body motion acceptable but camera motion materially worse implies body-to-camera propagation/extrinsic-frame coupling needs dedicated audit;
- camera motion acceptable while deck velocity remains poor implies camera-motion compensation is not sufficient to explain the source-quality failure.

No component-specific correction is authorized by this stage.

## 9. Anti-leakage and causality

GT UAV/camera pose is offline oracle/scoring only.

Forbidden:

- GT entering production or candidate source generation;
- held-out access;
- hidden offset search;
- changing camera extrinsic/config;
- replacing timestamp mapping;
- runtime source switching;
- Landing Window/state-machine changes;
- future horizontal twist production use;
- dynamic descent/contact;
- `NAV_LAND` or automatic Disarm.

## 10. Stage completion

Before implementation, commit this plan plus exact theory/reference and build/validation document.

After diagnosis:

- freeze one machine-readable classification;
- synchronize `SYSTEM_OVERVIEW`, `DATA_PROVENANCE`, `OPERATIONS`, root/package README, docs index and `NEXT_DEVELOPMENT_PLAN`;
- run full workspace regression;
- commit the completed stage.

Only a material, runtime-observable timing/pose-path finding may justify a later separately planned held-out qualification.
