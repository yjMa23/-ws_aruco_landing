# VehicleAngularVelocity Upstream Provenance / Information-Independence Audit Theory

## 1. Problem definition

The current dynamic-attitude diagnosis has already shown that historical relative camera attitude is the dominant residual channel for the frozen velocity-assisted CA endpoint estimator. Two runtime alternatives have then been evaluated:

```text
VehicleAttitude historical orientation
SensorCombined native-time gyro integration
```

Neither passed the frozen material-improvement gate. Before spending another capture/qualification cycle on `VehicleAngularVelocity`, the project must determine whether that topic contains genuinely different rotational information or is only another representation of information already evaluated through `VehicleOdometry.angular_velocity` or `SensorCombined.gyro_rad`.

This is an information-provenance question, not an accuracy question.

## 2. Source-information graph

Represent a runtime rotational signal as a directed graph:

```text
raw sensor sample
-> calibration / correction
-> sensor selection
-> bias correction
-> filtering / integration
-> frame conversion
-> timestamp/sample-time assignment
-> published message
```

Two topics are information-equivalent for this project if one is produced from the other, or both are produced from the same upstream state, using only deterministic copying/formatting operations that do not add a distinct runtime state or correction relevant to historical relative rotation.

A topic is information-independent enough to justify a new qualification only when the traced graph contains at least one materially distinct runtime state/transformation.

## 3. Why message names are insufficient

PX4 uORB names describe interfaces, not guaranteed information content. A message named `VehicleAngularVelocity` may be:

- a filtered, selected and bias-corrected estimate;
- a direct republish of a selected gyro;
- a value also copied into `VehicleOdometry.angular_velocity`;
- or one branch among multiple publishers.

Therefore independence must be established from publisher/subscriber assignments and actual transforms in the checked-out source, not from message definitions alone.

## 4. Bias correction as independent information

Let raw or calibrated body rate be:

```text
omega_m = omega_true + b + n
```

where `b` is gyro bias and `n` is noise.

If a published source applies a runtime bias estimate:

```text
omega_corr = omega_m - b_hat
```

and `b_hat` comes from estimator state not already included in the evaluated alternative, then `omega_corr` contains distinct runtime information. That is enough to justify a later source-quality qualification, even before physical accuracy is known.

By contrast, subtracting a static calibration constant already applied upstream to both signals does not by itself establish independence.

## 5. Filtering as independent information

For a causal filter with internal state `x_f`:

```text
x_f[k+1] = f(x_f[k], omega[k])
y[k]     = g(x_f[k], omega[k])
```

`y[k]` is not a simple pointwise copy of `omega[k]`; it encodes historical information through filter state. If `VehicleAngularVelocity` uses such a filter and the evaluated `SensorCombined.gyro_rad` path does not, this is a distinct information path.

However, filtering is not automatically better. This audit only establishes whether the path is different enough to deserve a later frozen physical qualification.

## 6. Timestamp semantics as information provenance

Historical relative attitude depends on integrating angular rate over the exact interval between image-time queries. Therefore timestamp semantics are part of the signal contract.

Relevant distinctions include:

```text
publish time vs sample time
single sample vs averaged/integrated interval endpoint
source-native timestamp vs estimator timestamp
latency-compensated or delayed timestamp
```

A different timestamp field or assignment counts as meaningful only when source tracing proves that it corresponds to a different sampling/estimation event. Renaming the same timestamp does not create independence.

## 7. Relation to VehicleOdometry.angular_velocity

The project already uses/evaluates `VehicleOdometry` rotational history as the production source family. If source tracing shows:

```text
VehicleOdometry.angular_velocity = VehicleAngularVelocity.xyz
```

or both are copied from the exact same upstream corrected/filtered state at equivalent sample times, then `VehicleAngularVelocity` provides no new rotational information for the current diagnosis.

A higher publication rate alone is insufficient if it is merely a denser publication of the same held state. The upstream update cadence and timestamp semantics must be traced.

## 8. Relation to SensorCombined.gyro_rad

`SensorCombined.gyro_rad` was already tested using its native PX4 interval semantics. A new `VehicleAngularVelocity` qualification is justified only if the latter differs from that path in an explicit runtime mechanism such as:

- bias estimation/correction;
- filter state;
- sensor selection/correction after `SensorCombined` generation;
- estimator feedback;
- materially different sample timestamp semantics.

If it is simply the same gyro stream reformatted, a new capture would repeat the same information search with another topic name and is therefore not justified.

## 9. DDS export feasibility

Information independence and ROS 2 availability are separate gates.

The audit must first decide:

```text
independent_information = true/false
```

Then, only if true, inspect current DDS configuration for whether `VehicleAngularVelocity` can be made available by one minimal explicit export entry in the existing topic configuration.

No configuration is changed in this stage. This separation prevents source-quality research decisions from being mixed with transport plumbing.

## 10. Evidence standard

Every important claim must be backed by concrete code evidence:

```text
repository HEAD
file path
line/function or symbol
assignment/subscription/publisher relation
```

The audit may use source search and static tracing. It must not rely on runtime values, Ground Truth, a new SITL capture, or undocumented assumptions about PX4 internals.

## 11. Classification semantics

### Provenance unresolved

Use when the current checkout contains multiple plausible publishers/paths and the active one cannot be determined from source/configuration without runtime evidence not authorized by this stage.

### No new rotational information

Use when `VehicleAngularVelocity` is traced to an already evaluated source family with no distinct bias/filter/timestamp/runtime state relevant to historical relative rotation.

### Independent source, export blocked

Use when distinct information exists but current architecture cannot expose it through the existing minimal DDS topic-export mechanism without broader PX4 changes.

### Independent source supported for export/capture plan

Use when distinct information exists and a later isolated plan can expose/record it with one minimal explicit DDS export/recorder change.

None of these labels state physical accuracy.

## 12. Safety meaning

This audit cannot change flight behavior because it is read-only with respect to PX4 and does not change any production source, estimator, controller, Landing Window, descent state, contact behavior, `NAV_LAND`, or Disarm path.
