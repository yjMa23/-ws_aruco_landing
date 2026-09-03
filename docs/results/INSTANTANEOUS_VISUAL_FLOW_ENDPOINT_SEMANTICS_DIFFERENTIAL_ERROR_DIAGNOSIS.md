# Instantaneous Visual-Flow Endpoint Semantics and Differential-Error Diagnosis

## Conclusion

```text
INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_ERROR_CONFIRMED
```

The runtime instantaneous visual-flow source already uses a coherent measured KLT endpoint pair. The previous endpoint is exactly the previous ArUco detector seed carried into KLT, and the runtime current normalized endpoint is numerically identical to the undistorted current KLT observation. The earlier P0/Q0 single-endpoint substitutions therefore mixed measured and physical absolute projection anchors and are not valid independent causal probes of previous-vs-current endpoint quality.

The solver depends on the endpoint pair through the differential quantity

```text
q_dot = (q_current - q_previous) / dt
```

and the formal anchor-invariance experiment confirms this exactly: when the physical differential flow is injected while retaining either measured absolute anchor, the recovered deck velocity reproduces the full-physical F0 branch to numerical precision.

The remaining visual term is therefore the **measured-vs-physical differential-flow error**, not an independently bad absolute previous or current endpoint.

## Frozen provenance

Plan-only checkpoint:

```text
4ae3c8f plan visual flow differential error diagnosis
```

Design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag was generated. Reserved `rigid_body_motion` was not accessed.

## Test-first implementation

The first test invocation intentionally failed before implementation with:

```text
ModuleNotFoundError: diagnose_instantaneous_visual_flow_endpoint_semantics_differential_error
```

After implementation, targeted regression passed:

```text
endpoint semantics + differential diagnosis  4/4 PASS
previous endpoint decomposition              2/2 PASS
physical-camera visual interaction           4/4 PASS
tracked-board optical-flow predecessor      12/12 PASS
```

Fresh workspace verification after documentation synchronization:

```text
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON  PASS
colcon test + colcon test-result --verbose                                   558 tests, 0 errors, 0 failures, 0 skipped
git diff --check                                                              PASS
```

Only one offline diagnostic, one Python unit test file and one CTest registration were added. Production perception, estimation and control were not modified.

## Runtime endpoint semantics

For every accepted origin/track the diagnostic reconstructs:

```text
measured_previous = undistort(previous KLT pixel, previous camera info)
measured_current  = undistort(current KLT pixel, current camera info)
runtime_previous  = origin.b0_previous_normalized
runtime_current   = normalized_projection(origin.current_points_camera)
```

Formal result:

```text
origins                         = 982
previous endpoint pairs         = 15536
current endpoint pairs          = 15536
missing undistort               = 0

previous max normalized diff    = 0
previous RMS normalized diff    = 0
current max normalized diff     = 1.1443916996e-16
current RMS normalized diff     = 1.3977604155e-17
```

Frozen semantic tolerance:

```text
max difference <= 1e-12
```

Result: PASS.

This establishes that the runtime C0 flow pair is already:

```text
previous ArUco subpixel detector seed
→ KLT tracked current observation
```

The current PnP Board pose is used only to lift the current measured KLT ray onto the metric Board plane for the twist Jacobian/current geometry. Re-projecting that lifted point returns the same measured current KLT normalized ray to machine precision.

## C0/F0 provenance replay

C0:

```text
candidate count          = 982
max time mismatch        = 0 s
max velocity mismatch    = 3.0973e-14 m/s
metric replay            = PASS
RMSE                     = 0.1282414207 m/s
P95                      = 0.2023113677 m/s
best lag                 = 0 s
worst-block RMSE         = 0.1454353859 m/s
```

F0:

```text
candidate count          = 982
max time mismatch        = 0 s
max velocity mismatch    = 0 m/s
metric replay            = PASS
positive control         = PASS
RMSE                     = 0.0732238204 m/s
P95                      = 0.1208305396 m/s
best lag                 = 0 s
worst-block RMSE         = 0.0878695659 m/s
```

C0/F0 therefore preserve the committed predecessor numerical result.

## Support

```text
native-GT frame validation = PASS
C0 coverage                = 100%
F0 coverage                = 100%
Acur coverage              = 100%
Aprev coverage             = 100%
missing image receipt      = 0
missing runtime motion     = 0
missing native GT          = 0
missing deck GT            = 0
measured endpoint failure  = 0
physical geometry failure  = 0
physical projection fail   = 0
branch solve failures      = 0 for all four branches
```

## Endpoint error structure

Define

```text
e_prev = measured_previous - physical_previous
e_cur  = measured_current  - physical_current

dq_measured = measured_current - measured_previous
dq_physical = physical_current - physical_previous

dq_error = dq_measured - dq_physical
         = e_cur - e_prev

common_mode = 0.5 * (e_prev + e_cur)
```

### Normalized-coordinate magnitude

```text
previous absolute endpoint error:
RMS/P95/max = 0.0139351 / 0.0243150 / 0.0517511

current absolute endpoint error:
RMS/P95/max = 0.0138929 / 0.0242229 / 0.0520737

common-mode endpoint error:
RMS/P95/max = 0.0139063 / 0.0242311 / 0.0517039

differential-flow error:
RMS/P95/max = 0.000925935 / 0.001431833 / 0.002597673

differential/common RMS ratio = 0.0665837
```

### Pixel-equivalent magnitude

```text
previous absolute endpoint error:
RMS/P95/max = 7.52409 / 13.12858 / 27.94228 px

current absolute endpoint error:
RMS/P95/max = 7.50128 / 13.07881 / 28.11648 px

common-mode endpoint error:
RMS/P95/max = 7.50853 / 13.08325 / 27.91683 px

differential-flow error:
RMS/P95/max = 0.499946 / 0.773099 / 1.402578 px
```

The measured and physical absolute projections differ substantially because they are expressed using different runtime/physical camera-deck states, but the offset is overwhelmingly common-mode across the adjacent frame pair.

Endpoint-error directional agreement:

```text
cosine similarity mean = 0.993640
median                 = 0.999127
P95                    = 0.999993
```

Endpoint error magnitude is also nearly preserved on average:

```text
current/previous magnitude ratio mean   = 1.00586
median                                  = 0.99653
P95                                     = 1.14573
```

This quantitatively explains why mixing one physical endpoint with one measured endpoint creates the approximately `0.9–1.0 m/s` P0/Q0 blow-up: the mixed pair converts a large common-mode absolute offset into a false frame-to-frame differential.

## Anchor-invariance branches

### Acur — physical differential anchored at measured current

```text
current  = measured_current
previous = measured_current - dq_physical
```

Result against F0:

```text
candidate count                = 982
max time mismatch              = 0 s
max velocity mismatch          = 1.0330e-14 m/s
aggregate RMSE mismatch        = 4.16e-17 m/s
aggregate P95 mismatch         = 1.35e-15 m/s
best-lag mismatch              = 0 s

RMSE/P95/worst = 0.0732238204 / 0.1208305396 / 0.0878695659 m/s
absolute quality = PASS
material recovery = PASS
```

### Aprev — physical differential anchored at measured previous

```text
previous = measured_previous
current  = measured_previous + dq_physical
```

Result against F0:

```text
candidate count                = 982
max time mismatch              = 0 s
max velocity mismatch          = 5.0417e-15 m/s
aggregate RMSE/P95/lag mismatch= 0 / 0 / 0

RMSE/P95/worst = 0.0732238204 / 0.1208305396 / 0.0878695659 m/s
absolute quality = PASS
material recovery = PASS
```

Anchor-invariance gate: PASS.

The absolute endpoint anchor is therefore irrelevant to this frozen solver at numerical precision. Only the differential flow enters the solved velocity.

## Interpretation of the predecessor P0/Q0 result

The predecessor numerical result remains valid:

```text
P0 only physical previous = very large error
Q0 only physical current  = very large error
F0 both physical          = strong recovery
```

But its semantic interpretation is refined by this stage. P0/Q0 do **not** demonstrate that the previous and current endpoints must be treated as two independently faulty source channels. They demonstrate that a measured absolute endpoint cannot be mixed with a physical absolute endpoint when the two coordinate realizations carry a roughly `7.5 px RMS` common-mode projection offset.

The valid causal quantity is the two-frame differential:

```text
dq_measured vs dq_physical
```

and this differential error is approximately `0.50 px RMS / 0.77 px P95` on the qualified design episode.

## Next development direction

The next highest-value diagnosis is to isolate the runtime-admissible source of this measured differential error. The raw-image pipeline already provides two distinct current-frame observations for the same calibrated marker/corner identities:

```text
1. KLT current observation propagated from the previous detector seed;
2. current-frame ArUco detector/subpixel corner observation used to build the current Board pose.
```

The next stage should therefore compare a same-corner **detector-to-detector differential flow** against the existing detector-seed-to-KLT flow under the same frozen coherent physical C0 camera twist/runtime current geometry. This can determine whether KLT propagation is the dominant runtime-admissible contributor before proposing any production source architecture.

No KLT/ArUco threshold or refinement parameter may be tuned in that diagnosis.

## Safety boundary

This stage:

- did not access held-out data;
- did not generate a new Bag;
- did not modify production perception/estimation/control;
- did not change KLT/PnP/ArUco/rank/condition parameters;
- did not tune gain, bias, lag or smoothing;
- did not enable Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.
