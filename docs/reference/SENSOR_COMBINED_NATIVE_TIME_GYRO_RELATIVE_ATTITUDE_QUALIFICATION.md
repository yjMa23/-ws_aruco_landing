# SensorCombined Native-Time Gyro Historical-Relative-Attitude Qualification Theory

## 1. Problem definition

The prior time-only diagnosis established that high-rate SensorCombined gyro intervals are structurally usable when the integration remains in PX4 native sample time and image queries are mapped into that domain. The remaining question is physical: does the resulting historical relative camera attitude become materially closer to physical truth than the production P0 camera-attitude history?

This stage evaluates exactly that question and nothing downstream.

## 2. Coordinate convention

SensorCombined reports:

```text
gyro_rad = average angular rate about body FRD XYZ axes [rad/s]
```

Project attitude convention is:

```text
R_NB : body FRD -> local NED
R_BC : camera optical -> body FRD
R_NC = R_NB R_BC
```

The production current camera rotation in each P0 window is retained as the endpoint anchor:

```text
R_NC,k^G2 = R_NC,k^P0
R_NB,k^G2 = R_NC,k^P0 R_BC^T
```

## 3. Native query mapping

Each image/frame query time `t_q` is converted into PX4 sample time using only the latest timing anchor with mapped time not later than the query:

```text
(tau_a, t_a),  t_a <= t_q

tau_q = tau_a + (t_q - t_a)
```

where both times are expressed in consistent seconds (or equivalently microseconds). No future timing anchor and no free offset are permitted.

## 4. Gyro interval semantics

For SensorCombined sample `i`:

```text
end_i   = timestamp_i
start_i = timestamp_i - gyro_integral_dt_i
omega_i = gyro_rad_i
```

`omega_i` is the average body angular rate over that exact preceding interval. If a query boundary lies inside an interval, the same interval-average angular rate is used only over the overlapping subinterval.

A missing native interval remains missing. The single 4 ms gap identified by the time diagnosis must not be interpolated or bridged.

## 5. Backward attitude propagation

For body-fixed angular velocity and body-to-world rotation `R_NB`, forward propagation over a short interval is right-multiplicative:

```text
R_NB(t + dt) = R_NB(t) Exp(omega_B dt)
```

Therefore backward propagation from a known endpoint is:

```text
R_NB(t) = R_NB(t + dt) Exp(-omega_B dt)
```

For multiple native gyro intervals the increments are applied in reverse chronological order:

```text
R_NB(t_i)
= R_NB(t_k)
  Exp(-omega_n dt_n)
  ...
  Exp(-omega_i dt_i)
```

with right multiplication at every step.

## 6. Why the endpoint anchor remains production

The preceding H1/C1 oracle decomposition froze:

```text
VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT
```

and showed that correcting historical relative rotation while retaining the production current absolute attitude was sufficient for endpoint recovery. Therefore the runtime candidate should not alter the current anchor; doing so would confound the source-quality test.

## 7. Physical relative-attitude metric

For historical frame `i` and current frame `k`:

```text
DeltaR_i,k = R_NC(t_i)^T R_NC(t_k)
```

Compare estimated and physical Ground-Truth relative rotation via the SO(3) geodesic:

```text
e_i,k = acos((trace(DeltaR_est^T DeltaR_gt) - 1)/2)
```

Score both:

```text
all historical frames pooled
oldest frame of each trailing window
```

The oldest-frame metric directly tests the full approximately 0.15 s relative-rotation baseline.

## 8. Material gate rationale

The existing pre-registered runtime source gate requires a large enough improvement to justify a new source architecture:

```text
RMSE_candidate <= 0.75 * RMSE_P0
P95_candidate <= P95_P0
```

The same gate is retained. A tiny improvement such as the VehicleAttitude `~0.999×` ratio is insufficient even if statistically non-worse.

## 9. PnP/non-attitude isolation

Changing only camera orientation would otherwise rotate the NED representation of the existing PnP initialization. The existing `replace_camera_pose()` transport must preserve the camera-relative PnP seed while changing `R_NC`.

The candidate must leave exactly unchanged:

```text
camera position
raw corner pixels
camera-relative PnP initialization
current camera attitude anchor
```

## 10. Ground Truth boundary

All P0/G2 runtime histories and rejection reasons are finalized before any physical Ground Truth is loaded. Ground Truth is used only afterward to score the already-frozen relative-attitude histories.

Ground Truth never enters runtime candidate generation, ROS topics or production source selection.

## 11. Failure interpretation

If G2 fails the physical gate, the result is strong: the time-domain issue has been fixed structurally, yet raw high-rate gyro integration still does not recover enough historical relative-attitude accuracy. In that case this SensorCombined route closes without tuning gain/bias/filtering on the same design Bag.

If G2 passes, that only authorizes a separately planned CA endpoint qualification. It does not authorize production use.

## 12. Safety boundary

This stage is offline and source-only. It cannot authorize Landing Window changes, dynamic descent/contact, `NAV_LAND`, automatic Disarm or any production SensorCombined subscriber.