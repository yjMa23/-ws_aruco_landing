# Raw Visual Evidence Semantics Audit Plan

## 1. Goal

Determine the minimum evidence required to reproduce a future offline image-space multi-frame ArUco pose/twist estimator without Ground Truth or derived detector outputs.

This audit is triggered by the frozen failure:

```text
RAW_VISUAL_SAFE_ALTITUDE_CAPTURE_DEBUG_PAIRING_GATE_FAILED
```

The old capture contract and its `debug pairing >=95%` failure remain historical facts and must not be rewritten.

## 2. Questions

For each candidate evidence item, classify it as one of:

```text
RAW_SENSOR_INPUT_REQUIRED
RUNTIME_STATE_INPUT_REQUIRED
STATIC_CONFIG_REQUIRED
DERIVED_DIAGNOSTIC_OPTIONAL
GROUND_TRUTH_SCORING_ONLY
```

Audit at least:

- raw camera image;
- camera_info;
- `/aruco/debug_image`;
- `/aruco/pose`, marker id/visibility, board marker count, reprojection RMSE;
- detector config and Planar Board calibration;
- UAV odometry / local-frame state needed to transform camera-frame estimates to local NED;
- camera-to-body extrinsics;
- simulation Ground Truth.

## 3. Evidence sources

Use only repository code/config/docs and the already-generated failed combined capture:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

No new SITL and no rigid capture in this audit.

## 4. Decision rule

A datum is required for the future raw-input contract only if the target offline estimator cannot be deterministically recomputed without it from lower-level recorded inputs plus static configuration.

In particular, a visualization/debug output that is deterministically derived from the raw image and camera calibration must not be promoted to a sensor-input requirement merely because it is convenient for inspection.

Conversely, if a derived output contains information that cannot be reconstructed from the saved raw inputs/configuration, it remains required.

## 5. Anti-retrofit rule

The audit may define a **new semantically scoped raw-input sufficiency contract** for future work, but:

- it must not change or delete the old `debug pairing >=95%` result;
- it must not claim the failed combined capture passed the old contract;
- it must not tune numeric thresholds using rigid data;
- `rigid_body_motion seed1` remains unrun until the audit result and any new contract are documented and committed.

## 6. Exit

If raw image + camera_info + static detector/board configuration + causal UAV/local-frame state are sufficient, freeze that architecture fact and define debug/pose diagnostics as optional derived evidence for the next raw-input contract.

If debug output is genuinely non-reconstructible and required, freeze that result and next diagnose detector processing throughput before any rerun.
