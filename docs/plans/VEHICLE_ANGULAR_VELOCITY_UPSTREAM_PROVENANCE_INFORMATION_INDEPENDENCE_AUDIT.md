# VehicleAngularVelocity Upstream Provenance / Information-Independence Audit Plan

## 1. Goal

Determine, from the local PX4 source tree only, whether `VehicleAngularVelocity` is a materially independent runtime rotational source that is worth exporting and capturing for a later historical-relative-attitude qualification.

This stage follows the frozen conclusions:

```text
VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT
VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED
SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH
SENSOR_COMBINED_GYRO_ANCHOR_MAPPING_DISCONTINUITY_DOMINANT_NATIVE_QUERY_SUPPORTED
SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED
```

The audit must answer whether `VehicleAngularVelocity` introduces new numerical information, especially bias correction, filtering, source selection, timestamp semantics, or estimator feedback, relative to the already evaluated:

```text
VehicleOdometry.angular_velocity
SensorCombined.gyro_rad
```

This stage is source/interface provenance only. It does not enable a new DDS topic, capture a new Bag, score physical accuracy, or change production code.

## 2. Read-only evidence boundary

Primary source checkout:

```text
/home/j/PX4-Autopilot
```

Read only the current checked-out PX4 source/configuration needed to reconstruct:

- `VehicleAngularVelocity` publisher(s), subscribers and transformations;
- `VehicleOdometry.angular_velocity` assignment path;
- `SensorCombined.gyro_rad` generation and semantics;
- gyro bias/calibration/filtering inputs participating in the above paths;
- current `dds_topics.yaml` export status for `VehicleAngularVelocity`.

The baseline repository may only gain offline audit documentation/result/test artifacts. Do not modify `/home/j/PX4-Autopilot`.

Forbidden evidence:

- Ground Truth;
- frozen rigid held-out episode;
- a new SITL run;
- a new rosbag capture;
- post-hoc numeric fitting.

## 3. Questions that must be traced to code

### 3.1 VehicleAngularVelocity generation

Trace the complete upstream chain from raw/subscribed gyro data to the published `vehicle_angular_velocity` uORB message.

Record:

```text
publisher source file/function
input subscriptions
selected sensor/sample source
bias subtraction source, if any
calibration/correction path, if any
filtering path and filter state, if any
coning/integration handling, if any
output timestamp source
output timestamp_sample source, if present
declared frame/units
```

Do not infer these properties from message names alone.

### 3.2 VehicleOdometry.angular_velocity generation

Locate every assignment that can populate `vehicle_odometry.angular_velocity` on the path relevant to the current PX4 configuration.

Record:

```text
publisher source file/function
input/source used for angular velocity
whether estimator gyro bias is applied
whether the field is copied from VehicleAngularVelocity
whether it is reconstructed independently
output timestamp/sample-time semantics
frame/units
```

If multiple publishers exist, list them and identify the path used by the currently configured estimator/module stack when this can be proven from source/configuration. Otherwise freeze the ambiguity rather than choosing one.

### 3.3 SensorCombined.gyro_rad relation

Trace the generation of `SensorCombined.gyro_rad` and compare it to the upstream data entering `VehicleAngularVelocity`.

Record whether `VehicleAngularVelocity` differs by any of:

```text
sensor selection
calibration
thermal correction
bias correction
filtering
sample aggregation/integration
sample timestamp semantics
frame transformation
```

### 3.4 DDS export status

Inspect the checked-in PX4 ROS 2 DDS topic configuration and report:

```text
VehicleAngularVelocity exported now? yes/no
VehicleOdometry exported now? yes/no
SensorCombined exported now? yes/no
message direction
minimal configuration file that would need a future change, if any
```

Do not edit the configuration in this stage.

## 4. Information-independence rule

`VehicleAngularVelocity` counts as an independent candidate only if source tracing proves that its numerical generation contains at least one meaningful runtime transformation not already present in both evaluated alternatives, such as:

- bias correction driven by an estimator/runtime bias state;
- a distinct calibrated/selected gyro stream;
- a distinct filter whose state changes the historical rate information;
- timestamp/sample semantics materially different from the already evaluated stream;
- another explicitly traced runtime correction that changes the rotational information content.

A mere rename, topic republish, direct copy, frame-preserving copy, or deterministic formatting conversion does **not** count as information independence.

Being higher rate by itself does not count if it is only a resampled/copy-equivalent representation of an already evaluated source.

## 5. Frozen classifications

Apply in order:

```text
source/dataflow cannot be reconstructed unambiguously from current checkout
-> VEHICLE_ANGULAR_VELOCITY_UPSTREAM_PROVENANCE_UNRESOLVED

VehicleAngularVelocity is direct/equivalent/near-equivalent republish of an evaluated source and adds no traced runtime information
-> VEHICLE_ANGULAR_VELOCITY_NO_NEW_ROTATIONAL_INFORMATION

VehicleAngularVelocity adds independent runtime information, but current DDS path cannot be opened by one minimal explicit topic-export change
-> VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_EXPORT_BLOCKED

VehicleAngularVelocity adds independent runtime information and current DDS configuration can expose it with one minimal explicit export change
-> VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_SUPPORTED_FOR_EXPORT_CAPTURE_PLAN
```

No physical-accuracy conclusion is allowed in this audit.

## 6. Promotion rule

Only the final classification:

```text
VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_SUPPORTED_FOR_EXPORT_CAPTURE_PLAN
```

may authorize a **new, separate plan** for:

1. minimal DDS export change;
2. recorder contract update;
3. clean design capture;
4. source-only physical qualification with pre-registered gates.

All other classifications close the `VehicleAngularVelocity` enumeration route. The next task then moves to a higher-level attitude-estimator architecture / visual-inertial relative-rotation design, without further source-topic fishing.

## 7. Required machine-readable audit output

Produce one JSON artifact containing at least:

```text
px4_repo
px4_head
px4_branch
dataflow evidence entries with file/line/function
VehicleAngularVelocity publisher inputs/transforms/timestamps
VehicleOdometry.angular_velocity source chain
SensorCombined.gyro_rad source chain
bias/calibration/filter relations
DDS export entries
information_independence verdict
export feasibility verdict
ground_truth_accessed=false
held_out_accessed=false
px4_modified=false
new_capture_run=false
frozen conclusion
```

Every important verdict must reference concrete source locations recorded in the artifact.

## 8. Safety boundary

Forbidden:

- modifying `/home/j/PX4-Autopilot`;
- adding/enabling a DDS export topic;
- changing the baseline recorder;
- new SITL or rosbag capture;
- Ground Truth access/scoring;
- rigid held-out access;
- gyro gain/bias/timing fitting;
- production estimator/source changes;
- Landing Window/state-machine changes;
- future horizontal twist production use;
- dynamic descent/contact;
- `NAV_LAND`;
- automatic Disarm.

## 9. Stage completion

Before audit implementation, commit this plan together with matching theory/reference and build/validation documentation.

Then perform exactly one read-only source audit against the current `/home/j/PX4-Autopilot` checkout. On completion:

1. freeze one classification;
2. add the machine-readable audit result and a human-readable result document;
3. synchronize `SYSTEM_OVERVIEW`, `NEXT_DEVELOPMENT_PLAN`, `DATA_PROVENANCE`, operations and relevant README indexes;
4. run targeted regression, full workspace build/test and `git diff --check`;
5. commit the completed audit stage before starting any export/capture or architecture redesign stage.
