# VehicleAngularVelocity Clean Capture Storage-Recovery Plan

## 1. Trigger

The first execution of the pre-registered `combined seed1` capture from clean baseline commit `fc077bbbe83861d187931a666b97daa44049e451` did not complete because the host `/home` filesystem reached ENOSPC during rosbag SQLite writing.

Frozen evidence:

```text
runner episode success = false
failure = SITL exited with status 1
run.log root cause = rosbag2_storage_plugins::SqliteException: SQLite error (13): database or disk is full
/home free space at diagnosis = 2.7 MB
partial failed output size = 5.1 GB
```

No source-quality gate, physical relative-attitude score, CA solve or held-out access occurred.

## 2. Recovery boundary

This is infrastructure recovery only. Do not change:

```text
scenario = combined
seed = 1
environment = marine
tracking mode = PREDICTION_INFORMED_REFERENCE_MPC
gnss profile = ideal
rendezvous altitude = 7.0 m
velocity FF gain = 0.25
prediction lookahead = 0.45 s
record duration = 30 s
camera debug = enabled
fixed-lag authority = disabled
relative/final descent = disabled
contact = disabled
all source acquisition/physical gates
```

The failed partial Bag is not a design sample and must not be scored.

## 3. Storage remediation

Preserve the failure as a compact tracked result document, then remove only the failed ignored partial output directory:

```text
results/vehicle_angular_velocity_source_capture_20260902
```

Do not delete any previous frozen dataset.

Because `/tmp` is on a different filesystem with sufficient free space, the infrastructure retry will write directly to:

```text
/tmp/vehicle_angular_velocity_source_capture_20260902
```

The workspace interface used for this project does not expose a supported symlink-creation operation, so the retry path itself is the only pre-registered infrastructure difference from the original command. All experiment arguments remain unchanged. The failed project's logical directory is retained only as compact failure evidence after its unscorable partial SQLite payload is zeroed; it must never be used by the evaluator.

The completed retry's manifest, evaluator output and final result document must record the `/tmp` physical evidence path and the original failed logical path explicitly. This storage-path change is not a source/model degree of freedom.

## 4. Retry rule

Exactly one infrastructure retry is authorized after storage remediation because the first attempt failed before episode completion for external ENOSPC, not because a source or safety gate was observed.

The retry command must be byte-for-byte equivalent in experiment arguments to the pre-registered command. No further retry is authorized by this plan if the second attempt completes and fails a source/safety gate.

## 5. Acceptance

Before retry:

```text
baseline git status clean
PX4 acquisition commit remains 2ba5840a19ab00f92ce66ee5c09060745d3c6725
retry output path is exactly /tmp/vehicle_angular_velocity_source_capture_20260902
/tmp free space >= 20 GB
failed partial project directory contains only compact failure evidence and is never scored
```

After retry, continue the original `VEHICLE_ANGULAR_VELOCITY_EXPORT_CAPTURE_SOURCE_QUALIFICATION` plan unchanged.
