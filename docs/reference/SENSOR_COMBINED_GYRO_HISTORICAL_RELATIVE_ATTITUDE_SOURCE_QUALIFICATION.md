# SensorCombined Gyro Historical-Relative-Attitude Source Qualification Theory

## 1. Causal question

The historical-relative-attitude oracle H1 is sufficient to recover the frozen velocity-assisted CA endpoint source, but neither production `VehicleOdometry.q` nor direct `VehicleAttitude.q` provides the required improvement. The new capture also contains a 250 Hz `SensorCombined.gyro_rad` stream that is physically distinct from those attitude-message histories.

This stage asks whether direct high-rate body angular-rate integration can recover a materially better **relative** attitude trajectory before any image-space CA solve is considered.

## 2. SensorCombined semantics

PX4 `SensorCombined` reports:

```text
timestamp          gyro sample timestamp [us]
gyro_rad           average angular rate in FRD body XYZ axes [rad/s]
gyro_integral_dt   averaging period [us]
gyro_clipping      per-axis clipping bitmask
gyro_calibration_count calibration-change counter
```

The angular rate is body-fixed. For body-to-NED rotation `R_NB`, continuous kinematics are:

```text
dR_NB/dt = R_NB [omega_B]x.
```

For a constant average body rate over a short interval `dt`:

```text
R_NB(t+dt) = R_NB(t) Exp(omega_B dt).
```

Therefore the exact frozen backward step is:

```text
R_NB(t) = R_NB(t+dt) Exp(-omega_B dt).
```

The multiplication is on the right because the angular velocity is expressed in the rotating body FRD frame.

## 3. Why the current production anchor is preserved

The previous C1/H1 decomposition proved that current absolute attitude correction is not the material mechanism. The source under test is only the trailing relative rotation.

For each current image origin `t_k`, start from the production current camera rotation `R_NC,k^P` and frozen camera extrinsic `R_BC`:

```text
R_NB,k = R_NC,k^P R_BC^T.
```

Backward gyro integration produces historical `R_NB,i`; converting back to camera rotation gives:

```text
R_NC,i^G1 = R_NB,i R_BC.
```

At `t_k`, G1 is exactly P0 by construction.

## 4. Causal clock mapping

SensorCombined timestamps use the same PX4 microsecond clock domain as VehicleOdometry. Existing accepted odometry-timing provenance maps that domain into ROS/image sample time.

For SensorCombined sample timestamp `t_g`, use the latest already-observed mapping `(t_m,s_m)` satisfying `t_m <= t_g`:

```text
s_g = s_m + (t_g - t_m) 1e-6.
```

This is a causal clock-domain conversion. No future timing sample, fitted lag, clock-scale fit or GT timing correction is allowed.

## 5. Interval support model

A SensorCombined sample is not treated as an instantaneous point rate. Its `gyro_rad` is the average over the preceding `gyro_integral_dt` interval:

```text
I_j = [s_j-dt_j, s_j]
dt_j = gyro_integral_dt_j * 1e-6.
```

For an arbitrary integration interval `[a,b]`, partition it at all relevant gyro interval boundaries. Every subinterval must be fully supported by one recorded gyro interval. Partial use of the first/last interval is valid because the recorded value is the frozen average for that interval.

If there is uncovered time, clipping, invalid duration, or a calibration-counter change, fail the origin instead of interpolating through the gap.

## 6. Relative-attitude metric

For historical time `t_i` and current time `t_k`:

```text
DeltaR_i,k = R_NC(t_i)^T R_NC(t_k).
```

Physical GT defines the target relative rotation. Error is SO(3) geodesic angle:

```text
e = acos((trace(DeltaR_est^T DeltaR_gt)-1)/2).
```

Both pooled historical frames and the oldest frame in each trailing window are reported because the oldest frame carries the largest integration interval and is most sensitive to drift.

## 7. Why no bias correction is fitted

A fitted gyro bias on the same design Bag could trivially turn this into a GT-assisted calibration problem and erase the intended runtime-observable test. The captured `SensorCombined` values are used exactly as recorded.

A source-quality failure therefore means the directly available gyro stream, under its documented semantics, is not sufficient without a separate estimator/calibration architecture.

## 8. Material gate

The source must improve both pooled and oldest-frame RMSE by at least 25%:

```text
RMSE_G1 / RMSE_P0 <= 0.75.
```

P95 must not worsen. This is deliberately the same source gate used for the failed VehicleOdometry-angular-rate and VehicleAttitude routes, preventing threshold relaxation after seeing a new source.

## 9. Scope of a PASS

A PASS means only that the high-rate gyro trajectory is physically promising enough to justify a separately pre-registered CA endpoint qualification. It does not authorize CA execution in this stage, production subscription/source switching, held-out access or dynamic descent.

## 10. Scope of a FAIL

If G1 fails the frozen source gate, the already-recorded direct attitude and gyro source families are exhausted under no-retuning rules. Continuing would require new information, such as enabling PX4 `VehicleAngularVelocity` DDS export, or a separately justified attitude-estimation architecture. Same-Bag gain/bias/timing/filter search is explicitly excluded.
