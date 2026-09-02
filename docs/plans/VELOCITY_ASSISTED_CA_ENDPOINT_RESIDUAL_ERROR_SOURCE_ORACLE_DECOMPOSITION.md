# Velocity-Assisted CA Endpoint Residual Error-Source Oracle Decomposition Plan

## 1. Goal

Explain why the frozen velocity-assisted camera-history motion layer passes its source-quality gate while the same history still produces poor constant-acceleration image-space endpoint velocity.

This is an offline design-only oracle diagnosis. It must separate the remaining error into three candidate contributors:

1. camera attitude/history;
2. raw image/corner observations;
3. PnP/current-pose initialization used by the joint solver.

It must also include a full physical oracle sanity branch so a negative result is not misclassified when the remaining problem is actually the CA solver/model itself.

## 2. Frozen evidence boundary

Use only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Do not open:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL run, no extra seed, no parameter search, and no production change are allowed.

## 3. Frozen predecessor provenance

The immediately preceding qualification froze:

```text
VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_DESIGN_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED
```

with:

```text
motion H = 0.20 s
assisted motion RMSE/P95 = 0.0814194 / 0.1304948 m/s
motion ratio = 0.702126
```

but:

```text
CA W=0.15 s RMSE/P95 = 0.1678360 / 0.2832221 m/s
CA W=0.20 s RMSE/P95 = 0.1725429 / 0.2910025 m/s
```

Because `W=0.15 s` was already the lower-error frozen design branch, this diagnosis fixes:

```text
W = 0.15 s
```

before any new oracle score is read. `W=0.20 s` is not evaluated in this stage.

## 4. Frozen runtime baseline B0

B0 must exactly reuse the prior runtime-observable source:

- same raw detected Planar Board corners;
- same image-time cohort;
- same production endpoint body/camera position anchor;
- historical body translation reconstructed from mapped NED `VehicleOdometry.velocity` using the already-frozen piecewise-linear integral;
- production body/camera attitude history;
- frozen camera extrinsic;
- preserved camera-relative PnP initialization;
- unchanged constant-acceleration joint image-space solver.

B0 candidate generation takes no Ground Truth argument.

B0 must reproduce the predecessor `W=0.15 s` endpoint-velocity RMSE within:

```text
abs(R_B0 - 0.1678360101727201) <= 0.0005 m/s
```

otherwise the diagnosis is invalid.

## 5. Frozen oracle branches

Ground Truth may be loaded only after the complete B0 runtime candidate family has been generated.

All oracle branches use the same eligible image origins, same `W=0.15 s`, same raw frame timestamps, same velocity-assisted translation reconstruction, same parameter bounds, same linear loss, and same optimizer settings.

### A1 — GT camera-attitude-only

Keep B0 camera positions and raw corner pixels. Replace only each solver camera rotation with the physical GT camera rotation at the same image timestamp.

When camera rotation is replaced, preserve the original B0 camera-relative PnP initialization. Do not replace deck pose initialization with GT.

Question:

```text
Is production camera attitude/history alone sufficient to explain the residual endpoint error?
```

### I1 — ideal-corners-only

Keep the complete B0 solver camera pose and B0 pose initialization. Replace only measured corner pixels with ideal projections generated from physical GT deck pose + physical GT camera pose at the same timestamp.

Question:

```text
Are raw image/corner observations alone sufficient to explain the residual endpoint error?
```

### P1 — GT pose-initialization-only

Keep B0 camera poses and raw corner pixels. Replace only the joint solver pose seed:

```text
init_position_ned
init_rotation_ned_deck
```

with the physical GT deck pose at that frame timestamp.

Question:

```text
Is the current PnP/global pose initialization the dominant residual mechanism?
```

### S0 — full physical sanity oracle

Use:

- ideal corner pixels from GT physical camera/deck geometry;
- GT physical camera position and attitude as solver camera pose;
- GT deck pose as solver initialization;
- unchanged CA joint image-space model/optimizer.

S0 tests whether the frozen CA solver/model can recover a high-quality endpoint state when the three diagnosed input/error channels are ideal.

## 6. Common cohort

B0 is generated first for every frozen design origin that has sufficient history.

After B0 generation, build A1/I1/P1/S0 only on origins where all required GT camera/deck poses exist for every frame in the causal window and ideal projection remains physically valid.

Use one common oracle cohort across A1/I1/P1/S0. B0 must also be rescored on this common cohort for branch comparison; additionally retain the full B0 provenance-reproduction score.

Missing GT/ideal projection support must reduce the common-cohort count and be reported. Do not silently substitute another timestamp.

## 7. Frozen source-quality gate

Every branch is scored using the already-frozen CA endpoint gate:

```text
coverage >= 0.90
nonfinite = 0
horizontal endpoint velocity RMSE <= 0.10 m/s
horizontal endpoint velocity P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

No oracle-specific relaxed gate is allowed.

## 8. Frozen classification

First require:

```text
B0 provenance reproduction PASS
```

If not:

```text
VELOCITY_ASSISTED_CA_ENDPOINT_ORACLE_BASELINE_PROVENANCE_MISMATCH
```

Then require S0 to pass the frozen source-quality gate. If S0 fails:

```text
VELOCITY_ASSISTED_CA_ENDPOINT_ORACLE_MODEL_OR_SOLVER_LIMITED
```

If S0 passes, inspect A1/I1/P1 source-quality PASS flags:

```text
A1 only PASS -> VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT
I1 only PASS -> VELOCITY_ASSISTED_CA_ENDPOINT_IMAGE_CORNER_OBSERVATION_DOMINANT
P1 only PASS -> VELOCITY_ASSISTED_CA_ENDPOINT_PNP_INITIALIZATION_DOMINANT
2 or 3 individual branches PASS -> VELOCITY_ASSISTED_CA_ENDPOINT_MULTIPLE_SINGLE_COMPONENT_RECOVERIES
none PASS -> VELOCITY_ASSISTED_CA_ENDPOINT_MIXED_OR_INTERACTION_LIMITED
```

No pairwise oracle branch may be added after observing these results. If `MIXED_OR_INTERACTION_LIMITED` is frozen, pairwise interaction diagnosis requires a later separate plan.

## 9. Required diagnostics

For B0/A1/I1/P1/S0 report:

```text
candidate count
eligible/common origin count
coverage
window-insufficient count
oracle-support missing count
solver failure count
nonfinite count
horizontal endpoint-velocity RMSE/P50/P95/max
N/E signed error summaries
best lag and lag-grid RMSE
reprojection RMSE/P95
horizontal/3-D acceleration summaries
solver nfev summary
source-quality gate fields
```

Also report the branch RMSE ratio relative to common-cohort B0.

## 10. Leakage and safety boundary

GT is oracle/scoring-only and must never enter production.

Forbidden:

- rigid held-out access;
- runtime source switch;
- GT-derived gain/bias/scale/filter;
- changing `W` or adding another window;
- changing loss, regularization, parameter bounds, optimizer tolerances, or max iterations;
- corner smoothing/refinement changes;
- camera extrinsic changes;
- Landing Window changes;
- future horizontal twist production use;
- sequence-controller shadow;
- dynamic descent/contact;
- `NAV_LAND`;
- automatic Disarm.

## 11. Stage completion

Before implementation, commit this plan with matching reference/theory and build/validation documentation.

After one frozen design execution:

1. freeze exactly one classification;
2. synchronize result/provenance/system/operations/README/next-plan docs;
3. run full workspace build/test and `git diff --check`;
4. commit the completed diagnosis stage.
