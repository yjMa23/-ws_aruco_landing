# SensorCombined Native-Time Gyro Historical-Relative-Attitude Qualification Plan

## 1. Goal

Test whether the recorded high-rate `SensorCombined.gyro_rad` can recover materially better trailing-window historical relative camera attitude when its interval semantics are preserved entirely in PX4 native sample time.

This stage follows the frozen time diagnosis:

```text
SENSOR_COMBINED_GYRO_ANCHOR_MAPPING_DISCONTINUITY_DOMINANT_NATIVE_QUERY_SUPPORTED
```

which established:

```text
image-query -> PX4 native mapping coverage = 100%
native continuous window coverage          = 977/981 = 99.5923%
anchor-jump attribution of mapped gaps      = 99.9555%
```

This stage is source-quality only. It does not run the CA endpoint solver or access rigid held-out data.

## 2. Frozen evidence

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

No new SITL, rigid held-out access, source tuning, timing-offset search or production source switch is allowed.

## 3. Frozen baseline

Reuse the complete production P0 runtime camera history from the frozen velocity-assisted `W=0.15 s` source family.

For scoring, restrict P0 and candidate to the exact common runtime cohort where the native gyro interval contract is valid. No candidate-specific deletion after Ground Truth scoring is allowed.

## 4. Candidate G2

For each P0 runtime window:

1. preserve the production current camera attitude exactly;
2. convert every historical/current frame query time to PX4 native timestamp using the latest causal timing anchor in mapped-time order;
3. use only recorded native SensorCombined gyro intervals:

```text
interval_i = [timestamp_i - gyro_integral_dt_i, timestamp_i]
omega_i    = gyro_rad_i
```

4. integrate body attitude backward entirely in PX4 native time with:

```text
R_NB(t_start)
= R_NB(t_end)
  Π_reverse Exp(-omega_i * delta_t_i)
```

using the recorded interval average for any partial interval overlap;
5. transform body attitude to camera attitude with the frozen camera extrinsic;
6. preserve camera position, raw image corners and camera-relative PnP initialization.

The single genuine native 4 ms gap remains a hard gap. Any window crossing it is rejected; no interpolation or tolerance expansion is allowed.

## 5. Generation order

Before any physical Ground Truth loader is called:

```text
A. generate complete P0 runtime windows
B. load timing anchors and native SensorCombined intervals
C. map all frame queries to PX4 native time
D. construct complete P0/G2 common runtime family
E. freeze rejected-window reasons/counts
```

Only then may physical UAV Ground Truth be loaded for offline source scoring.

## 6. Frozen runtime gates

Require:

```text
P0 runtime windows > 0
query mapping availability >= 99%
G2 runtime window coverage >= 99%
gyro timestamp validity = 100%
finite gyro coverage = 100%
gyro clipping = 0
invalid gyro_integral_dt = 0
calibration change rejected windows = 0
current camera-attitude anchor mismatch <= 1e-7 rad
camera-position mutation count = 0
raw-pixel mutation count = 0
camera-relative PnP-init mutation count = 0
```

## 7. Frozen physical source metric

After the complete common runtime family exists, load physical UAV Ground Truth and compare historical-to-current camera relative rotation:

```text
DeltaR_i,k = R_NC(t_i)^T R_NC(t_k)
```

For P0 and G2 report pooled and oldest-frame geodesic errors.

G2 source PASS requires all:

```text
common GT support = 100%
G2 pooled RMSE <= 0.75 * P0 pooled RMSE
G2 pooled P95 <= P0 pooled P95
G2 oldest-frame RMSE <= 0.75 * P0 oldest-frame RMSE
```

No absolute angle threshold is introduced.

## 8. Frozen classification

```text
runtime provenance/coverage/invariant failure
-> SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH

runtime gates PASS but physical source gate FAIL
-> SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED

runtime + physical source gates PASS
-> SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_FOR_CA_QUALIFICATION
```

## 9. Consequence rules

If source PASS, the next stage may separately pre-register the frozen velocity-assisted `W=0.15 s` CA endpoint qualification using the exact G2 runtime source. No CA result may be computed in this stage.

If source FAIL, the SensorCombined route closes on this capture. Do not tune timing, gap tolerance, gyro gain/bias, smoothing or blend with VehicleAttitude/VehicleOdometry. The next direction becomes `VehicleAngularVelocity` DDS export/capture or a broader attitude-estimator architecture audit.

## 10. Required diagnostics

Report at minimum:

```text
raw SensorCombined/timing-anchor provenance
P0 runtime windows
mapped query count/coverage
G2 accepted/rejected windows and reasons
native gap crossing count
calibration-change count
current-anchor mismatch
non-attitude mutation counts
P0/G2 pooled relative-rotation RMSE/P50/P95/max
P0/G2 oldest-frame RMSE/P50/P95/max
G2/P0 RMSE ratios
all gate booleans
CA accessed=false
held_out_accessed=false
one frozen conclusion
```

## 11. Forbidden rescue operations

Do not:

- alter the 2 us numerical interval tolerance;
- interpolate through the genuine native 4 ms gap;
- search a free timing offset;
- fit gyro scale/bias;
- smooth/filter gyro values;
- blend gyro with VehicleAttitude or VehicleOdometry;
- change camera extrinsics;
- change the P0/CA window;
- read rigid held-out;
- modify production subscriptions/source selection.

## 12. Safety boundary

Landing Window/state machine, future horizontal twist, sequence-controller authority, relative/final descent, touchdown/contact, `NAV_LAND` and automatic Disarm remain unauthorized.

## 13. Stage completion

Before implementation, commit this plan with matching theory/reference and build/validation documentation.

After exactly one design execution, freeze one classification, synchronize all result/fact/plan docs, run targeted + full workspace regression, and commit the completed stage.
