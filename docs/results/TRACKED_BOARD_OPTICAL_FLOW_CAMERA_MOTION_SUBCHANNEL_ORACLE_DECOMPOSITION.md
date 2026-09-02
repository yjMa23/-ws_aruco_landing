# Tracked Board Optical-Flow Camera-Motion Subchannel Oracle Decomposition

## Conclusion

```text
TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_INTERACTION_DOMINANT
```

The previous full-camera oracle showed that physical camera motion can recover the tracked Board optical-flow velocity source. This stage decomposed that camera-motion benefit into translation and attitude/relative-rotation subchannels using only relative frame-pair quantities, avoiding any Gazebo/PX4 absolute local-origin mixing.

Neither subchannel alone passes the pre-registered material-recovery gate. The full C0 camera-motion replacement remains strongly positive, so the frozen conclusion is that the dominant recoverable error is an interaction between translation and attitude/relative-rotation camera-motion errors rather than a single isolated subchannel.

## Provenance

Plan commit:

```text
683a8c4 plan tracked optical flow camera subchannel diagnosis
```

Only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

was read. Reserved rigid held-out was not accessed. Ground Truth was used offline only after the B0 runtime cohort was frozen.

The committed B0/C0 scalar reference was reproduced exactly within `1e-9`:

```text
B0 origin count                  = 983
B0 RMSE/P95                     = 0.17232922190618263 / 0.2999514589865171 m/s
B0 best lag                     = +0.10 s
C0 RMSE/P95                     = 0.036963604962928914 / 0.052177306415565644 m/s
C0 best lag                     = 0.00 s
B0 measurement-time mismatch    = 0.0 s
B0 velocity mismatch            = 0.0 m/s
```

The first subchannel invocation briefly returned the provenance-mismatch classification because the new wrapper incorrectly expected `score_branch()` to populate `material_recovery_pass`. B0/C0 values themselves were already exact. The control-flow bug was fixed by evaluating the already-frozen C0 material gate explicitly; no Bag, branch definition, threshold, or physical score changed.

## Relative-only subchannel construction

### CT0 — physical camera translation displacement only

Physical GT camera translation enters only as the frame-pair displacement:

```text
dp_GT = p_camera_GT(current) - p_camera_GT(previous)
```

It is re-anchored to the B0 runtime current camera position:

```text
p_current_CT0  = p_current_B0
p_previous_CT0 = p_current_B0 - dp_GT
```

B0 runtime previous/current camera rotations are retained.

### CR0 — physical camera relative rotation only

Physical GT attitude enters only as relative rotation:

```text
R_rel_GT = R_prev_GT^T R_current_GT
```

with the B0 runtime current attitude retained as the anchor:

```text
R_current_CR0  = R_current_B0
R_previous_CR0 = R_current_B0 R_rel_GT^T
```

B0 runtime camera positions are retained.

Thus neither CT0 nor CR0 depends on an absolute alignment between the Gazebo and PX4 local-NED origins.

## Frozen scores

| Branch | RMSE (m/s) | P95 (m/s) | RMSE/B0 | best lag (s) | worst block RMSE (m/s) | recovery toward C0 | Material gate |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | --- |
| B0 | 0.172329 | 0.299951 | 1.0000 | +0.10 | 0.185425 | 0 | baseline |
| CT0 | 0.121012 | 0.195992 | 0.702217 | 0.00 | 0.132997 | 0.37910 | FAIL |
| CR0 | 0.128911 | 0.223509 | 0.748050 | +0.10 | 0.171126 | 0.32075 | FAIL |
| C0 | 0.036964 | 0.052177 | 0.214494 | 0.00 | 0.052569 | 1.0 | full-camera PASS |

All branches retained:

```text
candidate count                  = 983
coverage vs B0                   = 100%
construction failures            = 0
oracle support failures          = 0
```

## Gate interpretation

The material gate is frozen as:

```text
coverage vs B0 >= 99%
RMSE/B0 <= 0.70
P95 <= B0 P95
abs(best lag) <= 0.05 s
worst block RMSE <= 0.12 m/s
```

CT0 is close in pooled RMSE but still fails objectively:

```text
RMSE/B0        = 0.702217 > 0.70
worst block    = 0.132997 > 0.12 m/s
```

CR0 fails more clearly:

```text
RMSE/B0        = 0.748050 > 0.70
best lag       = +0.10 s > 0.05 s
worst block    = 0.171126 > 0.12 m/s
```

Therefore neither translation-only nor attitude-only correction is authorized as the next production architecture.

Since the committed full C0 branch still passes strongly, strict classification gives:

```text
TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_INTERACTION_DOMINANT
```

## Implication

The next admissible architecture should not simply replace one camera-motion component with another source. It must evaluate a coherent runtime camera relative-motion source that supplies translation and rotation together over the image frame pair.

The highest-value existing runtime-observable candidate is to avoid finite differencing two mapped VehicleOdometry poses and instead reconstruct the frame-pair camera relative transform from PX4 motion quantities recorded at higher rate, using the translational velocity and angular-rate information consistently over the same interval. This direction is materially distinct from the closed position-difference camera-motion path and directly targets the interaction identified here.

Before implementation, a new theory/build stage must freeze the exact SE(3) integration convention, timestamp basis, interpolation/integration support, source topics/fields, causality, failure rules, and offline design gates.

## Regression

```text
targeted subchannel regression        = 5/5 PASS
predecessor oracle regression         = 6/6 PASS
tracked-velocity regression           = 12/12 PASS
fresh full workspace regression       = 544 tests, 0 errors, 0 failures, 0 skipped
git diff --check                      = PASS
```

## Safety boundary

No capability is unlocked:

```text
production source switch          = forbidden
Ground Truth runtime use          = forbidden
new SITL / seed                    = forbidden
Landing Window change              = forbidden
dynamic descent/contact            = disabled
NAV_LAND                           = forbidden
automatic Disarm                   = forbidden
```
