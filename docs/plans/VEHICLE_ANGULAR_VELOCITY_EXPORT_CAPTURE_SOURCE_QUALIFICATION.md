# VehicleAngularVelocity Minimal Export, Clean Capture and Source Qualification Plan

## 1. Goal

Use the provenance-qualified PX4 `VehicleAngularVelocity` path as the **last pre-registered runtime rotational-source candidate** for the current historical-relative-attitude diagnosis.

This stage follows the frozen conclusions:

```text
VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT
VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED
SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED
VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_SUPPORTED_FOR_EXPORT_CAPTURE_PLAN
```

The stage has three ordered checkpoints:

```text
A. minimal DDS export + recorder contract implementation
B. one clean combined seed1 safe-altitude capture
C. source-only historical-relative-attitude qualification
```

No checkpoint may be skipped. The candidate is not allowed into the CA endpoint solver unless checkpoint C passes all frozen source gates.

## 2. Multi-repository evidence boundary

PX4 source checkout:

```text
/home/j/PX4-Autopilot
```

Baseline repository:

```text
/home/j/ws_aruco_landing
```

PX4 audited base commit:

```text
6f5be87b4cb764d7d2d7956ac4d052e4e4e94fa2
```

The PX4 checkout already contains four unrelated dirty submodule entries. They must remain byte/status-equivalent before and after the minimal DDS change; the only tracked PX4 superproject file allowed to change is:

```text
src/modules/uxrce_dds_client/dds_topics.yaml
```

The baseline implementation checkpoint may modify only recorder/test/documentation files needed to acquire and validate the new topic. No production estimator/controller subscription is allowed.

## 3. Checkpoint A: minimal export and recorder implementation

### 3.1 PX4 DDS change

Uncomment exactly the existing output declaration:

```text
/fmu/out/vehicle_angular_velocity
px4_msgs::msg::VehicleAngularVelocity
```

Do not change message definitions, module parameters, sensor filters, estimator bias logic, publication rate, uORB implementation or any other DDS topic.

Build the PX4 SITL target used by this project after the change. The build must prove that the generated uXRCE-DDS bridge accepts the topic with the currently available `px4_msgs` message set.

### 3.2 Baseline recorder change

Add exactly:

```text
/fmu/out/vehicle_angular_velocity
```

to the static rosbag topic list in `scripts/start_sitl.sh`.

Existing rotational evidence topics must remain:

```text
/fmu/out/vehicle_odometry
/fmu/out/vehicle_attitude
/fmu/out/sensor_combined
```

No production node may subscribe to `VehicleAngularVelocity` in this checkpoint.

### 3.3 Implementation checkpoint commits

Before any new capture:

1. commit the single PX4 DDS export change in `/home/j/PX4-Autopilot`;
2. commit the baseline recorder/test/document changes in `/home/j/ws_aruco_landing`;
3. require the baseline repository to be clean;
4. record the PX4 commit plus the unchanged pre-existing dirty-submodule status.

The capture must not be generated from uncommitted baseline code.

## 4. Checkpoint A gates

Static and dry-run tests must prove:

```text
uXRCE-DDS config exports VehicleAngularVelocity
PX4 SITL build succeeds
baseline recorder includes VehicleAngularVelocity
VehicleOdometry/VehicleAttitude/SensorCombined remain recorded
no production VehicleAngularVelocity subscription exists
safe-altitude combined dry-run remains valid
relative descent disabled
final descent disabled
terminal contact disabled
NAV_LAND disabled
automatic Disarm disabled
```

Failure classification:

```text
VEHICLE_ANGULAR_VELOCITY_EXPORT_RECORDER_IMPLEMENTATION_FAILED
```

If this occurs, do not capture.

## 5. Checkpoint B: one clean design capture

Run exactly one pre-registered episode:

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
results/vehicle_angular_velocity_source_capture_20260902/combined_s1
```

Use the existing marine shadow runner with `--require-clean-git`. Do not rerun seed1 to rescue source quality or change thresholds after seeing the capture.

## 6. Existing episode gates

Before the new source is inspected, require all existing baseline gates:

```text
runner episode success
Safety Gate = PASS
Planar Board Gate = PASS
dynamic GT false-open gate = PASS
raw sensor-input contract = PASS
manifest git_dirty = false
raw image >= 20 Hz
image->camera_info coverage >= 99% within 0.05 s
no relative/final descent
no touchdown/contact
NAV_LAND count = 0
automatic Disarm count = 0
```

The matrix runner may still report a top-level marker-count diversity failure for a single episode; as in the previous design capture, that does not override an episode-level source contract when all frozen episode hard gates pass. The exact top-level exit status must still be preserved.

Baseline capture failure classification:

```text
VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_BASELINE_GATE_FAILED
```

If this occurs, no source physical score is allowed.

## 7. VehicleAngularVelocity acquisition contract

On the new bag, `/fmu/out/vehicle_angular_velocity` must satisfy:

```text
message count > 0
valid timestamp_sample coverage = 1.00
sample timestamp monotonic violations = 0
finite xyz coverage = 1.00
source frame = FRD body
source unit = rad/s
source rate >= 100 Hz
sample-period P95 <= 0.010 s
sample-period max <= 0.020 s
```

The rate/period gates are source-integrity gates, not physical-accuracy tuning. A body-rate source slower than this is not promoted as the intended high-rate historical-rotation candidate.

Also record:

```text
message count
P50/P95/max sample period
approximate rate
finite xyz_derivative coverage
DDS receive-time vs timestamp_sample age distribution when available
```

Source contract failure classification:

```text
VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_SOURCE_CONTRACT_FAILED
```

## 8. Frozen time mapping

Each image-time query `t_q` is mapped into PX4 native sample time using the already-qualified causal latest-prior `VehicleOdometry` timing anchor:

```text
anchor j: (tau_j, t_j), with t_j <= t_q and j latest prior

tau_q = tau_j + (t_q - t_j)
```

No free time offset, affine-rate fit, future anchor, lag search or capture-specific synchronization parameter is allowed.

The mapping coverage over all required frame queries must be `100%` on the common source cohort.

## 9. Frozen rate integration model

`VehicleAngularVelocity.xyz` is a bias-corrected body-FRD angular-rate **sample**, not an interval-average field with `gyro_integral_dt`. Therefore use causal latest-prior zero-order hold in PX4 native time.

For consecutive rate samples `(tau_k, omega_k)`, define:

```text
omega(t) = omega_k,  tau_k <= t < tau_{k+1}
```

A query interval is valid only if:

- a latest-prior sample exists at the interval start;
- no internal sample gap exceeds `0.020 s`;
- all samples are finite;
- all query times are monotonic.

For a current camera rotation `R_c(t_n)`, reconstruct earlier rotations by reverse chronological right multiplication:

```text
R_c(t_i)
= R_c(t_n)
  * Π_reverse Exp(-omega_body,k * Delta t_k)
```

with the existing fixed camera/body extrinsic applied exactly as in the previous rate-source qualification. The current camera-attitude endpoint anchor must remain bit/numerically identical to P0.

No trapezoidal smoothing, gyro gain, bias refit, filter reconfiguration or blending is allowed.

## 10. Frozen physical source cohort

Use exactly the production P0 runtime family with:

```text
W = 0.15 s
```

from the new `combined_s1` capture.

Construct all P0 windows first, then the VehicleAngularVelocity candidate using only runtime-observable data. Ground Truth may be loaded **only after** the common runtime cohort and all rejection reasons are frozen.

Physical GT is used only for offline historical-relative-rotation scoring.

Rigid held-out data is forbidden at this stage.

## 11. Frozen source-quality gates

On the P0/candidate common cohort require all:

```text
candidate runtime-window coverage >= 0.99
frame-query native-time mapping = 1.00
GT common support = 1.00
current-anchor mismatch <= 1e-9 rad
camera-position mutation count = 0
raw-pixel mutation count = 0
camera-relative PnP-init mutation count = 0
candidate pooled relative-rotation RMSE <= 0.75 * P0 pooled RMSE
candidate pooled P95 <= P0 pooled P95
candidate oldest-frame RMSE <= 0.75 * P0 oldest-frame RMSE
```

The `<=0.75×` threshold is unchanged from VehicleAttitude and SensorCombined source qualifications. It must not be relaxed after seeing the result.

## 12. Source classification

Apply in order:

```text
baseline episode gate failure
-> VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_BASELINE_GATE_FAILED

VehicleAngularVelocity acquisition/time contract failure
-> VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_SOURCE_CONTRACT_FAILED

runtime construction/provenance cannot satisfy the frozen causal contract
-> VEHICLE_ANGULAR_VELOCITY_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH

all provenance gates pass but physical material gates fail
-> VEHICLE_ANGULAR_VELOCITY_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED

all provenance + physical material gates pass
-> VEHICLE_ANGULAR_VELOCITY_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_FOR_CA_QUALIFICATION
```

Only the final label may authorize a **new separate CA endpoint qualification plan**.

## 13. Stop rule

This is the last pre-registered enumeration of an existing PX4 rotational topic for the current diagnosis.

If the result is not:

```text
VEHICLE_ANGULAR_VELOCITY_RELATIVE_ATTITUDE_SOURCE_SUPPORTED_FOR_CA_QUALIFICATION
```

then stop runtime-topic source fishing. The next task must move to a higher-level attitude-estimator architecture / visual-inertial relative-rotation design with a new theory document.

Do not try another PX4 topic, change the gyro filter, tune bias/gain/timing, change `W`, change seed, or inspect rigid held-out data to rescue this branch.

## 14. Safety boundary

Forbidden throughout this stage:

- Ground Truth in runtime/control;
- rigid held-out access;
- production `VehicleAngularVelocity` subscription or source switch;
- CA endpoint solve before source PASS;
- Landing Window/state-machine changes;
- future horizontal twist production use;
- sequence-controller authority changes;
- relative/final dynamic descent;
- touchdown/contact;
- `NAV_LAND`;
- automatic Disarm.

## 15. Stage completion and commit order

Before implementation, commit this plan together with matching theory/reference and build/validation documents.

Then:

1. implement and validate the minimal PX4 DDS export; commit the PX4 change;
2. implement and validate the baseline recorder contract/tests/docs; commit the baseline checkpoint;
3. from that clean baseline commit, run the one pre-registered capture;
4. implement/run the source-only evaluator exactly once against the new design capture;
5. freeze one conclusion and synchronize system/provenance/operations/README/next-plan docs;
6. run targeted regression, full workspace build/test and `git diff --check`;
7. commit the completed capture/qualification result before any CA or architecture stage.
