# Raw Visual Evidence Semantics Audit Result

## 1. Frozen conclusion

```text
RAW_VISUAL_SENSOR_INPUT_SUFFICIENT_WITHOUT_DEBUG_OUTPUT
```

This conclusion defines the information semantics for a **future, separately named raw-sensor-input contract**. It does not change the historical result:

```text
RAW_VISUAL_SAFE_ALTITUDE_CAPTURE_DEBUG_PAIRING_GATE_FAILED
```

The old capture remains a failure under its original `debug pairing >=95%` gate.

## 2. Evidence classification

| Evidence | Classification | Reason |
|---|---|---|
| raw camera image | `RAW_SENSOR_INPUT_REQUIRED` | Contains the pixels from which marker corners/pose/flow must be recomputed. |
| camera_info | `RAW_SENSOR_INPUT_REQUIRED` | Provides per-capture intrinsics/distortion needed for image-space geometry and PnP. |
| detector config / dictionary / marker sizes / Planar Board geometry | `STATIC_CONFIG_REQUIRED` | Required to reproduce ArUco detection, marker interpretation and board pose geometry. |
| camera-to-body extrinsic | `STATIC_CONFIG_REQUIRED` | Required to transform camera-frame pose/twist into the UAV body/local chain. |
| PX4 vehicle odometry / local-frame state | `RUNTIME_STATE_INPUT_REQUIRED` | Required to transform image-sample-time camera/body estimates into local NED and compensate UAV motion. |
| `/aruco/debug_image` | `DERIVED_DIAGNOSTIC_OPTIONAL` | Produced after image conversion, detection, selection, pose processing and drawing; contains no independent sensor information. |
| `/aruco/pose`, id/visible, pose_source, board count, reprojection RMSE | `DERIVED_DIAGNOSTIC_OPTIONAL` | Recomputable from raw image + camera_info + detector/board config; useful for regression comparison only. |
| simulation deck/UAV Ground Truth | `GROUND_TRUTH_SCORING_ONLY` | Forbidden from candidate generation/runtime estimator input. |

## 3. Code semantics

`aruco_detector_node.cpp::handleImage()` receives the raw image and synchronized camera_info, then performs:

```text
cv_bridge conversion
-> grayscale
-> cv::aruco::detectMarkers
-> marker selection / board counting
-> camera-info validation
-> PnP / planar-board pose estimation
-> diagnostics / axis drawing
-> publish /aruco/pose and /aruco/debug_image
```

`publishDebugImage()` is called only after the detector callback has processed the frame. Therefore debug image is a downstream visualization of already-recorded sensor input, not an upstream measurement required to reproduce detection.

The observed failed capture is consistent with that dataflow:

```text
raw image       1426 frames, 30.3037 Hz
camera_info     1426 frames, 30.3037 Hz
debug image      694 frames, 14.7887 Hz
```

The lower debug rate is detector processing/callback throughput evidence. It does not reduce the information content of the 30 Hz raw camera stream.

## 4. Static/runtime provenance availability

For:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

repository audit confirms:

```text
episode detector_config.yaml == repo aruco_detector_marine.yaml
controller_config.yaml       == repo px4_aruco_landing.yaml
```

The saved detector config contains:

- `DICT_4X4_50`;
- marker IDs/lengths/offsets;
- full 4-marker planar-board geometry;
- detector synchronization settings.

The saved controller config contains camera-to-body extrinsics:

```text
translation_frd_m = [0.0, 0.0, 0.14]
rotation_wxyz     = [0.70710678, 0.0, 0.0, 0.70710678]
```

The Bag contains:

```text
raw image               1426
camera_info             1426
/fmu/out/vehicle_odometry 4679
/aruco/pose              484       diagnostic only
/aruco/debug_image       694       diagnostic only
```

Thus the lower-level inputs needed to recompute image-space marker evidence and transform it to local NED are present.

## 5. Anti-retrofit interpretation

The semantic result is architecture-based, not a numerical threshold rescue:

- no `95%` threshold was changed;
- no new SITL was run;
- rigid data was not inspected because it does not exist;
- the old combined capture is still `FAIL` under the old contract;
- debug throughput was not optimized after the failure.

A new contract may therefore be defined around **raw sensor input sufficiency** rather than debug-output coverage. It must use a new conclusion name/script and preserve the old contract result.

## 6. Next allowed stage

Before running rigid, save a new raw-sensor-input contract plan/reference/build. The new contract may require, at minimum:

```text
raw image present and >=20 Hz
raw image header monotonic
camera_info present
image<->camera_info coverage >=99% within 0.05 s
saved detector/controller config snapshots
vehicle_odometry present for sample-time frame transformation
manifest git_dirty=false
Safety/Planar/GT false-open PASS
no descent/contact/NAV_LAND/Disarm
```

`/aruco/debug_image` and `/aruco/pose` may be scored as diagnostics but must not be mandatory sensor-evidence gates.

The previously failed combined Bag may be retained as **design evidence** for the new semantics, but it cannot be relabeled as having passed the old contract. A later rigid capture must be independently generated from a clean commit before image-space visual-twist algorithm development proceeds.
