# Velocity-Assisted CA Endpoint Residual Error-Source Oracle Decomposition Result

## 1. Frozen conclusion

This diagnosis freezes:

```text
VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT
```

The frozen velocity-assisted translation baseline reproduced exactly. The full physical oracle proved that the unchanged constant-acceleration joint image-space solver/model has ample endpoint-velocity headroom. Among the three single-channel oracle replacements, only GT camera attitude/history passed the unchanged source-quality gate. Ideal corner replacement did not materially recover endpoint velocity, and GT pose initialization alone was strongly destabilizing under the recorded camera path.

Therefore the next authorized research direction is a separately pre-registered **runtime-observable camera-attitude/history source diagnosis/qualification**. This result does not authorize any Ground Truth use, production attitude-source switch, Landing Window change, future horizontal-twist production use, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.

## 2. Provenance

Plan/reference/build checkpoint:

```text
b14dc3e plan velocity assisted CA endpoint oracle decomposition
```

Frozen design evidence only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

No held-out dataset was opened. No new SITL run was performed.

The B0 runtime family was generated and solved before Ground Truth was loaded. B0 used only:

- raw detected Planar Board corners;
- production image-time cohort;
- production endpoint body/camera position anchor;
- mapped NED `VehicleOdometry.velocity` integrated backward with the frozen piecewise-linear rule;
- production body/camera attitude history;
- frozen camera extrinsic;
- preserved camera-relative PnP initialization;
- unchanged constant-acceleration joint image-space solver.

GT entered only afterwards for offline scoring and the pre-registered A1/I1/P1/S0 oracle substitutions.

## 3. Regression and execution integrity

Before evidence execution, the new evaluator regression covered B0 GT isolation, exact branch replacement semantics, common-cohort support, source-quality gate boundaries, classification, solver/model sanity and held-out exclusion.

Targeted regression after the solver-scheduling optimization:

```text
14 tests, PASS
git diff --check = PASS
```

The first fully serial formal attempt exceeded the 300 s execution-tool limit. The evaluator was then changed only at the scheduling layer to solve independent origins with a process pool. A dedicated regression confirmed serial and parallel per-origin CA estimates and `nfev` are identical. No solver state, loss, bounds, tolerances, window, data, branch, gate or classification rule changed.

Fresh full-workspace regression after implementation:

```text
525 tests, 0 errors, 0 failures, 0 skipped
```

## 4. Frozen B0 provenance reproduction

Frozen parameters:

```text
motion history H = 0.20 s
CA window W      = 0.15 s
eligible origins = 984
runtime windows  = 980
window insufficient = 4
camera trajectory unavailable = 0
solver failures = 0
nonfinite = 0
```

B0 reproduced the predecessor result exactly:

```text
horizontal endpoint-velocity RMSE = 0.16783601017272010 m/s
horizontal endpoint-velocity P95  = 0.28322212455667706 m/s
best lag                           = 0.00 s
reprojection P95                   = 0.61087568971172460 px
```

Hence:

```text
b0_provenance_reproduction_pass = true
```

The full/common oracle cohort was identical:

```text
runtime window count               = 980
common origin count                = 980
oracle-support missing origins     = 0
oracle-support missing frames      = 0
ideal projection failures          = 0
```

## 5. Frozen branch results

All branches used the same `980` common origins and the unchanged frozen gate:

```text
coverage >= 0.90
nonfinite = 0
horizontal endpoint velocity RMSE <= 0.10 m/s
horizontal endpoint velocity P95 <= 0.20 m/s
best lag <= 0.05 s
reprojection P95 <= 2.0 px
```

### B0 — runtime baseline

```text
RMSE = 0.1678360102 m/s
P95  = 0.2832221246 m/s
best lag = 0.00 s
reprojection P95 = 0.6108756897 px
PASS = false
```

### A1 — GT camera-attitude/history only

B0 camera positions, raw corners and camera-relative PnP initialization were preserved. Only the solver camera rotation history was replaced with physical GT camera attitude at the same image timestamps.

```text
candidate count = 980 / 980
coverage = 100%
solver failure = 0
RMSE = 0.08669969093 m/s
P95  = 0.14728642573 m/s
best lag = 0.00 s
reprojection P95 = 0.61317404786 px
RMSE / B0 = 0.5165738320
PASS = true
```

Signed endpoint errors also contracted materially:

```text
North RMSE = 0.06299227827 m/s
East  RMSE = 0.05957188334 m/s
```

### I1 — ideal corner observations only

B0 solver camera pose and B0 PnP initialization were preserved. Only measured Board corner pixels were replaced by ideal GT-consistent projections.

```text
candidate count = 980 / 980
coverage = 100%
solver failure = 0
RMSE = 0.16660792543 m/s
P95  = 0.28138266296 m/s
best lag = 0.00 s
reprojection P95 = 0.08460855112 px
RMSE / B0 = 0.9926828293
PASS = false
```

Ideal pixels greatly reduced reprojection residual but essentially did not reduce endpoint-velocity error. Raw corner/image noise is therefore not sufficient to explain the remaining residual.

### P1 — GT pose initialization only

B0 camera poses and raw corners were preserved. Only the deck-pose initialization was replaced by physical GT deck pose.

```text
candidate count = 512 / 980
coverage = 52.2449%
solver failure = 468
RMSE = 2.6939652541 m/s
P95  = 3.3865670609 m/s
best lag = 0.00 s
reprojection P95 = 1357.0823346 px
RMSE / B0 = 16.05117550
PASS = false
```

This branch is not a recovery mechanism and provides no authorization to replace or retune the current PnP initialization path.

### S0 — full physical solver/model sanity oracle

Physical GT camera pose, ideal GT-consistent corners and physical GT deck initialization were supplied while leaving the CA solver/model unchanged.

```text
candidate count = 980 / 980
coverage = 100%
solver failure = 0
RMSE = 0.01317561055 m/s
P95  = 0.02109715587 m/s
best lag = 0.00 s
reprojection P95 = 0.00210984689 px
RMSE / B0 = 0.07850288229
PASS = true
```

This confirms the frozen CA model/solver can recover a high-quality endpoint state when its physical input channels are consistent. The residual is therefore not classified as model/solver limited.

## 6. Interpretation

The single-component sufficiency table is:

```text
A1 camera attitude/history   PASS
I1 ideal corners             FAIL
P1 GT pose initialization    FAIL
S0 full physical sanity      PASS
```

so the only pre-registered valid classification is:

```text
VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT
```

This result is stronger than the earlier camera-motion diagnosis that showed only a small relative-rotation increment error: the CA image-space derivative is sensitive to the full historical camera orientation entering the reprojection geometry, not merely to the scalar short-window rotation-increment metric previously reported. The next stage must therefore investigate a runtime-observable attitude-history source directly rather than retuning image corners, CA window/loss, PnP initialization or the solver.

The highest-value next hypothesis is to test whether recorded PX4 rotational-rate information can reconstruct historical body/camera attitude more consistently when anchored at the current production orientation, analogous to the already-supported velocity-assisted translation path. That hypothesis must be independently pre-registered and validated on design data before any held-out access or production source change.

## 7. Safety boundary

This diagnosis does **not** authorize:

- GT camera attitude in runtime;
- production camera-attitude/history source switching;
- angular-rate gain/bias fitting from GT;
- new CA estimator injection;
- future horizontal twist production use;
- Landing Window threshold changes;
- sequence-controller shadow;
- dynamic descent/contact;
- `NAV_LAND`;
- automatic Disarm.

The existing dynamic-readiness and landing safety thresholds remain frozen.
