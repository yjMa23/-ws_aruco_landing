# Instantaneous Physical-Camera-Twist Visual Interaction Decomposition

## Conclusion

```text
INSTANTANEOUS_MEASURED_VISUAL_FLOW_ERROR_DOMINANT
```

The full physical positive control passes, and replacing only the measured visual-flow endpoint pair with physical same-corner flow while keeping runtime current Board geometry produces a large, gate-clearing recovery. Replacing only current Board geometry does not recover and instead worsens the result.

Therefore the remaining instantaneous first-order visual deck-velocity error is dominated by the measured/hybrid visual-flow endpoint construction, not by camera-twist accuracy or current Board geometry.

## Frozen provenance

Plan:

```text
6c1b11e plan physical camera visual interaction decomposition
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag was generated. Reserved `rigid_body_motion` was not accessed.

## Test-first implementation

The initial test failed because the new diagnostic module did not exist. The first implementation then exposed a pure import error (`normalized_projection` imported from the wrong helper module); that was corrected without changing any branch/gate.

Final targeted regression:

```text
physical-camera visual interaction tests  4/4 PASS
camera-twist interaction predecessor      4/4 PASS
sample-time predecessor                   3/3 PASS
```

The tests freeze:

- exact flow-only / geometry-only / both branch input isolation;
- physical current Board geometry construction;
- custom-geometry solve actually receiving the supplied geometry;
- FG0 positive-control precedence in classification.

Only one offline diagnostic and CTest registration were added.

## B0/C0 provenance

B0 replay:

```text
count                       = 982/982
max measurement-time error  = 0 s
max velocity error          = 0 m/s
aggregate RMSE/P95/lag diff = 0/0/0
```

Committed C0 replay:

```text
candidate/reference count = 982/982
max time mismatch         = 0 s
max velocity mismatch     = 0 m/s
aggregate committed metric check = PASS
```

Committed C0:

```text
RMSE             = 0.1282414 m/s
P95              = 0.2023114 m/s
best lag         = 0 s
worst-block RMSE = 0.1454354 m/s
```

Thus the visual branches are evaluated from an exact coherent-camera-twist predecessor.

## Physical visual support

```text
native-GT frame validation = PASS
C0 coverage                = 100%
F0 coverage                = 100%
G0 coverage                = 100%
FG0 coverage               = 100%
missing GT / geometry / projection = 0
branch solve failures      = 0 for all branches
```

## Branch definitions and results

### C0 — physical camera twist + measured flow + runtime current geometry

```text
RMSE             = 0.1282414 m/s
P95              = 0.2023114 m/s
best lag         = 0 s
worst-block RMSE = 0.1454354 m/s
```

### F0 — physical camera twist + physical same-corner flow + runtime current geometry

Only the normalized previous/current same-corner visual-flow endpoints are replaced. Runtime current PnP geometry remains unchanged.

```text
RMSE             = 0.0732238 m/s
P95              = 0.1208305 m/s
best lag         = 0 s
worst-block RMSE = 0.0878696 m/s
F0/C0 ratio      = 0.570984
C0-F0 decrease   = 0.0550176 m/s
```

Frozen absolute gates:

```text
RMSE <=0.10             PASS
P95 <=0.20              PASS
abs(best lag)<=0.05     PASS
5/5 blocks              PASS
worst-block<=0.12       PASS
```

Frozen material recovery:

```text
ratio <=0.80            PASS
absolute decrease>=0.02 PASS
```

F0 is a strong recovery.

### G0 — physical camera twist + measured flow + physical current geometry

Only current Board geometry is replaced; measured flow remains.

```text
RMSE             = 0.1465398 m/s
P95              = 0.2265655 m/s
best lag         = -0.05 s
worst-block RMSE = 0.1582645 m/s
G0/C0 ratio      = 1.142687
C0-G0 decrease   = -0.0182984 m/s
```

Absolute quality: FAIL. Material recovery: FAIL.

Physical current geometry therefore does not rescue the measured-flow branch.

### FG0 — physical camera twist + physical flow + physical geometry

This is the mandatory full-physical positive control.

```text
RMSE             = 0.0594269 m/s
P95              = 0.1054082 m/s
best lag         = 0 s
worst-block RMSE = 0.0681718 m/s
FG0/C0 ratio     = 0.463398
C0-FG0 decrease  = 0.0688146 m/s
```

All absolute gates: PASS.

Material recovery: PASS.

Therefore the first-order image-motion formulation itself has adequate headroom when supplied coherent physical inputs. The earlier all-ideal failure from the legacy sparse-pose oracle is superseded for this qualified native-GT capture by this full-coverage positive control.

## Classification

Frozen recovery flags:

```text
F0  = true
G0  = false
FG0 = true
```

FG0 positive-control sanity is PASS, so the pre-registered precedence selects:

```text
INSTANTANEOUS_MEASURED_VISUAL_FLOW_ERROR_DOMINANT
```

## Interpretation

The causal chain is now substantially narrower:

1. simulator native GT source is valid and full-coverage;
2. VehicleOdometry/VLP body-linear quality alone does not explain the visual-source error;
3. camera linear/angular/attitude substitutions do not materially recover the estimator;
4. physical current Board geometry alone does not recover it;
5. physical same-corner visual flow with unchanged runtime geometry does recover strongly;
6. full physical flow+geometry positive control also passes strongly.

The next highest-value task is therefore **visual-flow endpoint decomposition**, not another camera-motion or geometry source. The instantaneous formulation currently mixes a tracked previous-frame endpoint with a current endpoint derived from runtime current Board/PnP geometry. A new frozen diagnosis should independently substitute the previous and current normalized-flow endpoints under the same C0 camera twist/runtime geometry to determine which endpoint creates the material error.

This diagnosis should use branches such as:

```text
C0  measured previous + runtime current endpoint
P0  physical previous + runtime current endpoint
Q0  measured previous + physical current endpoint
F0  physical previous + physical current endpoint
```

Only after that endpoint diagnosis should a runtime visual-flow architecture be proposed.

## Safety boundary

This stage:

- did not access held-out data;
- did not generate a new Bag;
- did not modify production perception/estimation/control;
- did not change KLT/PnP/rank/condition parameters;
- did not tune gain, bias, lag or smoothing;
- did not enable Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
