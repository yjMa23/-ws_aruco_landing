# Constant-Twist Endpoint-Time Semantics Diagnosis Plan

## 1. Goal

Test the specific hypothesis raised by the failed O3 oracle sanity gate:

```text
frozen trailing window W = 0.20 s
O3 ideal-image + GT-camera best lag = 0.10 s = W/2
```

The hypothesis is that the joint constant-twist least-squares state is primarily a **window-average / midpoint velocity**, even though the output is labeled at the newest image time. If true, an acceleration-aware endpoint model has a justified structural role.

This stage is GT-only model-semantics diagnosis. It does not implement a runtime candidate.

## 2. Frozen data

Read only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Do not read rigid held-out, do not run new SITL, and do not change the prior O3 window or solver settings.

## 3. Frozen O3 candidate

Reconstruct exactly the previous O3 path:

```text
ideal GT-consistent Board corners
+ GT UAV/camera trajectory
+ joint constant-SE(3)-twist solver
+ W = 0.20 s
```

The reproduced current-time RMSE/P95 and best lag must match the frozen O3 result within `5e-4 m/s` and `0.01 s`.

## 4. Three velocity semantics references

For every valid O3 candidate at newest frame time `t`:

### C0 — current physical velocity

```text
v_current = v_GT(t)
```

This is the existing score and must reproduce approximately `0.03904 m/s` RMSE.

### M0 — temporal midpoint velocity

```text
v_mid = v_GT(t - W/2)
```

with frozen `W/2 = 0.10 s`.

### A0 — true trailing-window average velocity

Use GT deck positions:

```text
v_avg = [p_GT(t) - p_GT(t-W)] / W
```

This is the exact average translational velocity over the frozen window.

Report horizontal vector RMSE/P95 of the O3 joint velocity against C0/M0/A0.

## 5. Constant-acceleration endpoint model-class oracle

Without using image optimization, use the same causal raw-image timestamps inside each `[t-W,t]` window and fit each GT deck position axis with:

```text
p(tau) = p0 + v_end * tau + 0.5 * a * tau^2
where tau = sample_time - t <= 0
```

Minimum evidence is inherited from the joint solver (`>=3 frames`, span `>=0.06 s`). The fitted endpoint derivative `v_end` is scored against `v_GT(t)`.

This is only a model-class upper bound; it cannot enter production.

## 6. Frozen support gates

Midpoint/average semantics are supported only if:

```text
min(RMSE_M0, RMSE_A0) <= 0.02 m/s
min(RMSE_M0, RMSE_A0) <= 0.50 * RMSE_C0
P95 of the better midpoint/average reference <= 0.04 m/s
```

Constant-acceleration endpoint headroom is supported only if:

```text
coverage >= 95%
endpoint RMSE <= 0.02 m/s
endpoint P95 <= 0.04 m/s
```

## 7. Frozen conclusions

If both gates pass:

```text
CONSTANT_TWIST_MIDPOINT_SEMANTICS_AND_CA_ENDPOINT_HEADROOM_SUPPORTED
```

If only midpoint/average semantics pass:

```text
CONSTANT_TWIST_MIDPOINT_SEMANTICS_SUPPORTED_CA_ENDPOINT_HEADROOM_NOT_ESTABLISHED
```

If midpoint/average semantics fail:

```text
CONSTANT_TWIST_ENDPOINT_TIME_HYPOTHESIS_NOT_SUPPORTED
```

If O3 reproduction fails, freeze:

```text
CONSTANT_TWIST_ENDPOINT_TIME_DIAGNOSIS_PROVENANCE_MISMATCH
```

## 8. Authorization boundary

A positive result only authorizes a separately documented **constant-acceleration joint image-space endpoint-velocity** offline candidate. It does not authorize source switching, CA filter injection, Landing Window changes, control authority, descent or contact.
