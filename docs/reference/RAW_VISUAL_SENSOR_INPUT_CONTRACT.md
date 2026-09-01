# Raw Visual Sensor-Input Contract Theory

## 1. Problem definition

A future offline image-space multi-frame ArUco estimator must be reproducible from evidence that is causally available to the real system. The evidence contract therefore distinguishes irreducible sensor/runtime/config inputs from downstream diagnostics.

The target reconstruction chain is:

```text
raw image + camera intrinsics/distortion
+ detector / Planar Board configuration
-> marker corners / pose in camera_optical

camera-frame estimate
+ camera-to-body extrinsic
+ PX4 vehicle odometry at image sample time
-> local-NED relative state / multi-frame derivative candidate
```

Ground Truth is excluded from this reconstruction chain and may only be used later for offline scoring.

## 2. Evidence classes

The frozen semantics are:

```text
RAW_SENSOR_INPUT_REQUIRED
  raw camera image
  camera_info

STATIC_CONFIG_REQUIRED
  detector dictionary / marker sizes / offsets / Planar Board geometry
  camera-to-body extrinsic and controller-side frame configuration

RUNTIME_STATE_INPUT_REQUIRED
  PX4 vehicle odometry / local-frame state

DERIVED_DIAGNOSTIC_OPTIONAL
  /aruco/debug_image
  /aruco/pose
  marker id / visibility / pose source / board marker count / reprojection RMSE

GROUND_TRUTH_SCORING_ONLY
  simulation deck/UAV Ground Truth
```

A derived diagnostic is not promoted to a mandatory gate if it can be deterministically recomputed from lower-level recorded inputs plus static configuration.

## 3. Time semantics

The sensor portion of the contract uses message header stamps, not rosbag record time, for camera sample timing.

For raw image sample `i`:

```text
t_i = image.header.stamp
```

The nearest camera-info sample is:

```text
j* = argmin_j |t_info,j - t_i|
```

A pair is covered when:

```text
|t_info,j* - t_i| <= 0.05 s
```

Coverage is:

```text
camera_info_coverage = paired_images / raw_image_count
```

and must satisfy:

```text
camera_info_coverage >= 0.99
```

The `0.05 s` tolerance is a capture-completeness threshold only; it is not permission for a later estimator to ignore sample-time interpolation.

## 4. Monotonicity and rate

Raw image and camera_info header sequences must contain only finite, positive timestamps and no backward step.

For raw image:

```text
effective_rate = (N - 1) / (t_last - t_first)
```

with frozen minimum:

```text
effective_rate >= 20 Hz
```

Duplicate timestamps are reported; backward timestamps fail the contract.

## 5. Runtime-state sufficiency

PX4 `/fmu/out/vehicle_odometry` must be present with at least one record. The contract does not claim that every image already has a precomputed image-time odometry interpolation. It only requires the underlying causal runtime state stream to be preserved so that later reconstruction can perform the same sample-time interpolation explicitly.

The contract does not use deck Ground Truth to fill missing odometry.

## 6. Configuration provenance

Each episode must preserve non-empty:

```text
detector_config.yaml
controller_config.yaml
```

The detector snapshot carries dictionary, marker calibration and Planar Board geometry. The controller snapshot carries camera-to-body extrinsics and frame/control configuration needed to interpret reconstructed camera observations.

The episode manifest must state:

```text
git_dirty = false
```

so a held-out capture can be traced to a clean source checkpoint.

## 7. Safety/provenance gate

This contract is only authorized for safe-altitude evidence. It therefore requires the episode's already-generated independent results to show:

```text
Safety Gate = PASS
Planar Gate = PASS
dynamic GT false-open gate = PASS
```

and the evaluation must show zero:

```text
descent_state
contact
NAV_LAND
disarm
```

These conditions prevent a raw-data collection step from silently changing descent/contact authorization.

## 8. Optional diagnostics

When present, `/aruco/debug_image` and `/aruco/pose` counts may be reported for observability and comparison with the historical capture contract. They do not participate in the new pass/fail decision.

Therefore an episode can simultaneously have:

```text
old RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL
new RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS
```

without contradiction, because the two contracts answer different questions.

## 9. Safety boundary and failure behavior

Any missing mandatory stream/file, dirty manifest, failed Safety/Planar/GT false-open gate, nonzero descent/contact/NAV_LAND/disarm count, nonfinite/backward camera timestamp, insufficient image rate, or insufficient image-camera_info pairing causes:

```text
RAW_VISUAL_SENSOR_INPUT_CONTRACT_FAIL
```

The validator must not repair evidence, infer missing streams from Ground Truth, tune thresholds, or modify production code.
