# VehicleAngularVelocity Historical Relative-Attitude Source Qualification Theory

## 1. Research question

The current velocity-assisted CA diagnosis has isolated trailing-window historical camera-relative attitude as a dominant error mechanism. Direct `VehicleAttitude` history did not materially improve that history, and native-time `SensorCombined` gyro integration improved it by only about 14%, below the frozen 25% material threshold.

The final existing PX4 topic candidate is `VehicleAngularVelocity`, whose source audit established a distinct numerical path:

```text
sensor_gyro / sensor_gyro_fifo
→ causal notch / low-pass filtering
→ calibration / board rotation
→ estimator gyro-bias subtraction
→ VehicleAngularVelocity.xyz
```

This stage asks one narrow question:

> Does that bias-corrected filtered high-rate body-rate stream reconstruct short historical relative camera attitude materially better than the production VehicleOdometry attitude history on the same design data?

It does not ask whether the source should be used in production or whether it improves the CA endpoint estimator.

## 2. Coordinate contract

PX4 `VehicleAngularVelocity.xyz` is defined in the FRD body frame:

```text
omega_B = [p, q, r]^T  [rad/s]
```

The camera optical frame and body FRD frame retain the existing fixed calibrated extrinsic:

```text
R_BC = body-FRD <- camera-optical rotation
```

If `R_NB(t)` rotates body FRD vectors into local NED, then:

```text
R_NC(t) = R_NB(t) R_BC
```

The candidate changes only the **historical relative body/camera rotation**. It must preserve:

- the production current camera attitude endpoint;
- camera position history;
- raw image/corner measurements;
- camera-relative PnP initialization.

This isolates the rotational history source from all non-attitude channels.

## 3. Time domains

`VehicleAngularVelocity.timestamp_sample` is a PX4 native sample timestamp. Image frames live in the project ROS/image-time coordinate. The already-qualified timing relation uses a latest-prior `VehicleOdometry` anchor:

```text
anchor j = (tau_j, t_j)
```

where `tau_j` is PX4 sample time and `t_j` is the corresponding mapped project time.

For an image query `t_q`, select the latest anchor satisfying:

```text
t_j <= t_q
```

and map causally:

```text
tau_q = tau_j + (t_q - t_j)
```

No future anchor participates. No free clock offset, clock-rate fit or lag search is permitted.

This preserves the time semantics already accepted by the SensorCombined native-time diagnosis while avoiding independent high-rate endpoint warping into ROS time.

## 4. Rate-sample semantics

Unlike `SensorCombined.gyro_rad`, `VehicleAngularVelocity.xyz` has no `gyro_integral_dt` field and is not treated as an interval-average measurement. It is a timestamped body-rate sample.

The frozen causal reconstruction uses latest-prior zero-order hold:

```text
omega(t) = omega_k,
for tau_k <= t < tau_{k+1}
```

This choice has three properties important to the experiment:

1. it uses no sample after the current query;
2. it introduces no smoothing or fitted model;
3. it preserves the actual bias-corrected filtered values produced by PX4.

Trapezoidal interpolation is deliberately not used because interpolation near a query endpoint can require a future sample and would add a new temporal model not present in the source contract.

## 5. SO(3) backward reconstruction

Body angular velocity follows the right-invariant kinematic relation:

```text
dR_NB/dt = R_NB [omega_B]_x
```

For a constant body rate over a short segment `Delta t`:

```text
R_NB(t + Delta t)
= R_NB(t) Exp(omega_B Delta t)
```

Therefore backward propagation is:

```text
R_NB(t)
= R_NB(t + Delta t) Exp(-omega_B Delta t)
```

For multiple ZOH segments between an earlier query `t_i` and current query `t_n`, process segments from newest to oldest:

```text
R_NB(t_i)
= R_NB(t_n)
  Exp(-omega_{m} Delta t_m)
  ...
  Exp(-omega_i Delta t_i)
```

The multiplication order matters because rotations do not commute. Existing rate-history tests already establish reverse chronological right multiplication for body-fixed rates; the new evaluator must preserve that convention.

The camera history follows directly:

```text
R_NC(t_i) = R_NB(t_i) R_BC
```

while `R_NC(t_n)` remains the production current endpoint exactly.

## 6. Continuous-support rule

A query interval is accepted only if:

```text
latest-prior rate sample exists at interval start
all required rate samples are finite
native sample times are strictly nondecreasing
no internal positive sample gap > 0.020 s
```

The `20 ms` limit is a pre-registered acquisition-integrity boundary, not a fitted physical-error threshold. It ensures that a nominally high-rate source is not silently extrapolated across missing data.

At capture level, require:

```text
source rate >= 100 Hz
sample period P95 <= 10 ms
sample period max <= 20 ms
```

This distinguishes the intended high-rate candidate from a sparse transport stream.

## 7. Production baseline

The baseline remains the production P0 camera attitude history constructed from recorded `VehicleOdometry` at image sample times. The candidate does not replace the current endpoint orientation; it only reconstructs earlier relative rotations from the same current anchor.

Use the same frozen historical window:

```text
W = 0.15 s
```

This is the exact source-comparison horizon used by the preceding VehicleAttitude and SensorCombined qualifications. Changing it would make the material gate non-comparable.

## 8. Runtime-first construction

To prevent Ground Truth leakage into candidate selection:

1. build all eligible P0 windows from runtime-observable data;
2. map all required image queries into PX4 native time;
3. build candidate rate-supported windows and freeze all rejection reasons;
4. form the common cohort;
5. only then load physical Ground Truth for scoring.

Ground Truth is never used to choose a time offset, integration rule, gain, bias or sample subset.

## 9. Physical metric

For historical query `t_i` and current query `t_n`, define the source relative rotation:

```text
Delta R_src(i,n) = R_src(t_n)^T R_src(t_i)
```

and the Ground Truth relative rotation:

```text
Delta R_gt(i,n) = R_gt(t_n)^T R_gt(t_i)
```

The geodesic SO(3) error is:

```text
e_R(i,n)
= || Log(Delta R_gt(i,n)^T Delta R_src(i,n)) ||_2
```

Report pooled historical-frame and oldest-frame distributions:

```text
mean
RMSE
P50
P95
max
```

The oldest-frame metric directly tests the full `W=0.15 s` historical span most relevant to the CA fit.

## 10. Material-improvement gate

The frozen source gate remains:

```text
candidate pooled RMSE <= 0.75 * P0 pooled RMSE
candidate pooled P95  <= P0 pooled P95
candidate oldest RMSE <= 0.75 * P0 oldest RMSE
```

A 25% RMSE reduction is intentionally demanding because every new source adds timing, transport and implementation complexity. Small improvements like the SensorCombined 14% reduction are informative diagnostics but insufficient for promotion into a downstream CA qualification.

## 11. Why PX4 filter/bias tuning is forbidden

`VehicleAngularVelocity` is being tested as an existing runtime source, not as a newly tuned estimator. Changing:

- IMU gyro cutoff;
- notch parameters;
- estimator bias behavior;
- gyro gain;
- time offset;
- integration smoothing;

would add degrees of freedom after observing design data and destroy the source-comparison interpretation.

The source must be evaluated exactly as generated by the current PX4 configuration.

## 12. Interpretation

### Source supported

If all provenance and material gates pass, the result only means that `VehicleAngularVelocity` historical relative rotation is worth a later, separately planned CA endpoint qualification.

### Source not supported

If provenance is valid but material gates fail, stop enumerating existing PX4 rotational topics. The appropriate next research step is an explicit higher-level historical attitude estimator / visual-inertial relative-rotation architecture rather than another topic or post-hoc gyro tuning.

### Provenance mismatch

If the rate stream cannot be mapped or continuously integrated under the frozen causal contract, no physical accuracy claim is allowed.

## 13. Safety meaning

The source is acquired and scored offline only. It does not enter the production estimator, controller, Landing Window, descent reference or contact logic. Dynamic descent/contact, `NAV_LAND` and automatic Disarm remain forbidden.
