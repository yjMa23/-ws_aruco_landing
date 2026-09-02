# Velocity-Assisted CA Attitude Anchor/History Oracle Decomposition Plan

## 1. Goal

Resolve the remaining causal ambiguity after the two frozen conclusions:

```text
VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT
VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SOURCE_NOT_SUPPORTED
```

The first result proved that replacing the complete camera-attitude history with physical Ground Truth is sufficient to recover the frozen velocity-assisted constant-acceleration endpoint source. The second result proved that preserving the current production attitude while reconstructing historical attitude from recorded PX4 body angular rate does not recover that benefit.

This stage therefore isolates whether the A1 recovery is driven by:

1. current absolute camera-attitude anchor;
2. historical relative camera rotation;
3. either component independently;
4. or an interaction requiring both.

This is a design-only Ground-Truth offline oracle decomposition. It does not qualify any runtime source or authorize held-out access.

## 2. Frozen evidence boundary

Read only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Do not open:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No new SITL run, seed change, timing search, attitude bias/gain fit, camera-extrinsic change, CA window/loss/bounds/tolerance change, or production source switch is allowed.

## 3. Frozen baseline

Reuse exactly the predecessor runtime source:

```text
velocity-assisted historical camera translation
+ production camera attitude/history
+ raw Planar Board corners
+ preserved camera-relative PnP initialization
+ W = 0.15 s
+ frozen CA solver
```

Call this branch `B0`.

B0 must reproduce:

```text
horizontal endpoint velocity RMSE = 0.1678360101727201 m/s
```

within:

```text
5e-4 m/s
```

The previously frozen full-attitude oracle `A1` is a mandatory positive control and must reproduce:

```text
horizontal endpoint velocity RMSE = 0.08669969093019887 m/s
horizontal endpoint velocity P95  = 0.147286425730337 m/s
```

within `5e-4 m/s` RMSE tolerance and pass the unchanged endpoint source-quality gate.

## 4. Oracle branches

All branches preserve B0 camera position, raw pixels and camera-relative PnP initialization. Only camera rotation changes.

Let:

```text
R_i^P = production camera->NED rotation at historical frame t_i
R_k^P = production camera->NED rotation at current origin t_k
R_i^G = physical GT camera->NED rotation at historical frame t_i
R_k^G = physical GT camera->NED rotation at current origin t_k
```

### B0 — production attitude/history

```text
R_i^B0 = R_i^P
```

### H1 — perfect historical relative attitude, production current anchor

Keep the current production camera attitude exactly, while importing only the GT historical-to-current relative rotation:

```text
R_i^H1 = R_k^P (R_k^G)^T R_i^G
```

Therefore:

```text
R_k^H1 = R_k^P
(R_i^H1)^T R_k^H1 = (R_i^G)^T R_k^G
```

H1 isolates historical relative-motion quality while holding the current absolute production anchor fixed.

### C1 — perfect current absolute anchor, production relative history

Apply one constant world-side correction to the entire production history so that the current frame equals physical GT while preserving production historical relative rotations:

```text
Q_k = R_k^G (R_k^P)^T
R_i^C1 = Q_k R_i^P
```

Therefore:

```text
R_k^C1 = R_k^G
(R_i^C1)^T R_k^C1 = (R_i^P)^T R_k^P
```

C1 isolates current absolute-attitude anchor quality while preserving production relative history exactly.

### A1 — full physical GT attitude/history

```text
R_i^A1 = R_i^G
```

A1 remains the positive control and is not redefined.

## 5. Runtime/GT generation order

Before any Ground Truth loader is called:

1. generate the complete frozen B0 runtime window family;
2. solve/score B0 provenance;
3. only if B0 provenance passes, load physical UAV Ground Truth;
4. build H1/C1/A1 on the same complete common B0 cohort;
5. solve each branch with the unchanged frozen CA solver.

No GT quantity may affect B0 candidate generation.

## 6. Branch-invariant sanity gates

Use the same common cohort for B0/H1/C1/A1.

Require:

```text
common origin count = 980
GT support missing origin count = 0
H1 current-anchor mismatch vs B0 <= 1e-7 rad
H1 historical relative-rotation mismatch vs GT <= 1e-7 rad
C1 current-anchor mismatch vs GT <= 1e-7 rad
C1 historical relative-rotation mismatch vs B0 <= 1e-7 rad
A1 camera-rotation mismatch vs GT <= 1e-7 rad
camera-position mutation count = 0
raw-pixel mutation count = 0
camera-relative PnP-init mutation count = 0
```

Any invariant failure stops classification as an implementation/provenance mismatch.

## 7. Frozen endpoint gate

For H1/C1/A1 use the unchanged source-quality gate:

```text
coverage >= 0.90
nonfinite = 0
horizontal endpoint velocity RMSE <= 0.10 m/s
horizontal endpoint velocity P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

No additional branch-specific threshold is introduced.

## 8. Frozen classification

Apply in order:

```text
B0 provenance mismatch
-> VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_HISTORY_ORACLE_BASELINE_PROVENANCE_MISMATCH

branch invariant/common-cohort mismatch
-> VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_HISTORY_ORACLE_CONSTRUCTION_MISMATCH

A1 positive-control reproduction/gate failure
-> VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_HISTORY_ORACLE_POSITIVE_CONTROL_MISMATCH

H1 PASS, C1 FAIL
-> VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT

H1 FAIL, C1 PASS
-> VELOCITY_ASSISTED_CA_CURRENT_ATTITUDE_ANCHOR_DOMINANT

H1 PASS, C1 PASS
-> VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_AND_HISTORY_BOTH_SINGLE_COMPONENT_RECOVERIES

H1 FAIL, C1 FAIL, A1 PASS
-> VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_HISTORY_INTERACTION_REQUIRED
```

This classification is causal localization only. No branch may be promoted to production from this stage.

## 9. Required diagnostics

Report at minimum:

```text
B0 runtime/common-cohort counts
GT support missing counts
all branch invariant errors/counts
B0/H1/C1/A1 candidate counts and coverage
horizontal endpoint velocity RMSE/P50/P95/max
N/E signed endpoint errors
best lag and lag-grid RMSE
reprojection RMSE/P95
horizontal/3D acceleration summaries
solver nfev summaries
B0/A1 reproduction checks
all source-quality gate booleans
held_out_accessed=false
one frozen conclusion string
```

## 10. Safety and leakage boundary

Forbidden:

- rigid held-out access;
- Ground Truth in runtime/production code;
- attitude bias/gain fitting;
- timing-offset search;
- angular-rate retuning;
- camera extrinsic change;
- CA window/loss/bounds/tolerance/regularization changes;
- production orientation/source switch;
- Landing Window/state-machine changes;
- future horizontal twist production use;
- sequence-controller authority;
- dynamic relative/final descent or contact;
- `NAV_LAND`;
- automatic Disarm.

## 11. Stage completion

Before implementation, commit this plan with matching theory/reference and build/validation documentation.

After exactly one frozen `combined_s1` execution:

1. freeze exactly one pre-registered classification;
2. synchronize result/provenance/system/operations/README/next-plan docs;
3. run targeted regression, full workspace build/test and `git diff --check`;
4. commit the completed decomposition stage.
