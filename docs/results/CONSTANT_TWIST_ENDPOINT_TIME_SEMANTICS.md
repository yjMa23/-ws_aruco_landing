# Constant-Twist Endpoint-Time Semantics Diagnosis Result

## 1. Frozen conclusion

```text
CONSTANT_TWIST_MIDPOINT_SEMANTICS_AND_CA_ENDPOINT_HEADROOM_SUPPORTED
```

The previous O3 ideal-image + GT-camera mismatch is explained by output-time semantics: the frozen `W=0.20 s` joint constant-twist estimate is almost exactly a trailing-window average velocity, not a newest-frame instantaneous velocity. A causal quadratic/constant-acceleration endpoint model has sufficient model-class headroom to justify a separately planned image-space endpoint-velocity candidate.

## 2. Provenance

Plan-only checkpoint:

```text
59c6680 plan constant twist endpoint time diagnosis
```

Only:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

was read. Rigid held-out was not accessed.

Targeted regression before formal diagnosis:

```text
10/10 PASS
git diff --check = PASS
```

## 3. O3 reproduction

The prior O3 result reproduced exactly:

```text
candidate count = 982 / 984 eligible
coverage = 99.7967%
solver failure = 0
current-time RMSE = 0.0390366 m/s
current-time P95 = 0.0572264 m/s
best lag = 0.10 s
```

Provenance reproduction gate passed.

## 4. Constant-twist time semantics

Frozen window:

```text
W = 0.20 s
W/2 = 0.10 s
```

O3 velocity scored against three physical references:

| Reference | Horizontal RMSE (m/s) | P95 (m/s) |
| --- | ---: | ---: |
| Current GT `v(t)` | 0.039037 | 0.057226 |
| Midpoint GT `v(t-0.10)` | 0.014014 | 0.022183 |
| Exact trailing average `[p(t)-p(t-W)]/W` | **0.001832** | **0.001541** |

The average-velocity RMSE is only `4.69%` of the current-time RMSE and is far inside the pre-registered `0.02/0.04 m/s` gate. The midpoint reference also passes. Therefore the constant-twist semantic gate passes.

The very small average-reference error demonstrates that the nonlinear image-space solver itself is correctly estimating the motion represented by its model; the earlier O3 numerical-sanity failure came from labeling a trailing-window average as endpoint velocity.

## 5. Constant-acceleration endpoint model-class upper bound

Using the same causal raw-image timestamps and fitting GT deck positions with:

```text
p(tau) = p0 + v_end tau + 0.5 a tau^2
```

produced:

```text
sample count = 982
coverage = 99.7967%
fit failures = 0
endpoint current-velocity RMSE = 0.0132196 m/s
endpoint current-velocity P95 = 0.0211403 m/s
```

This passes the frozen headroom gates:

```text
coverage >= 95%
RMSE <= 0.02 m/s
P95 <= 0.04 m/s
```

## 6. Implication

The first joint image-space implementation used a constant-twist state over a trailing window and therefore could not represent endpoint acceleration. Its `0.10 s` O3 lag was not a transport/sensor latency; it was a model-time semantic consequence of `W=0.20 s`.

The next authorized architecture is therefore a **constant-acceleration joint image-space endpoint-velocity candidate**. It must estimate endpoint pose/velocity plus translational acceleration directly from real raw corners and recorded runtime camera motion, with all extra degrees of freedom and regularization frozen before held-out use.

The earlier O1/O2 directional evidence still indicates that recorded PX4 camera-motion compensation is likely a major practical limitation, so the new candidate must not be promoted merely because its ideal/GT model class is better. It still has to pass the same real-image design/held-out source-quality gates.

## 7. Safety boundary

This positive diagnosis changes no production source. Ground Truth remains offline-only. No Landing Window, MPC, state-machine, descent/contact, `NAV_LAND` or Disarm authorization changes.
