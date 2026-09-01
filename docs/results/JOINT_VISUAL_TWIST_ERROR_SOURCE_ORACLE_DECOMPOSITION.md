# Joint Visual-Twist Error-Source Oracle Decomposition Result

## 1. Frozen conclusion

```text
JOINT_VISUAL_TWIST_ORACLE_DECOMPOSITION_MODEL_INCONSISTENT
```

The pre-registered O3 ideal numerical/model sanity gate failed. Therefore the planned O1/O2 four-way sensor-layer classification is not authorized, even though O1 and O2 provide strong directional evidence.

## 2. Provenance

Plan-only checkpoint:

```text
26a6c05 plan joint visual twist oracle decomposition
```

Only design evidence was read:

```text
results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

Rigid held-out was not referenced or accessed by the CLI.

Targeted regression before formal execution:

```text
12/12 PASS
git diff --check = PASS
```

## 3. Common cohort

```text
loaded runtime-observable origins = 984
common B0/O1/O2/O3 origins = 984
missing GT pose = 0
ideal projection failure = 0
window = 0.20 s
```

B0 exactly reproduced the previous joint-image-space design result:

```text
RMSE = 0.1515702236 m/s
P95  = 0.2452821228 m/s
best lag = 0.00 s
reproduction gate = PASS
```

## 4. Oracle variants

| Variant | Observation | Camera motion | RMSE (m/s) | P95 (m/s) | Best lag | Coverage | Result |
| --- | --- | --- | ---: | ---: | ---: | ---: | --- |
| B0 | real raw corners | recorded PX4 mapped-time | 0.15157 | 0.24528 | 0.00 s | 99.80% | runtime baseline FAIL |
| O1 | real raw corners | GT UAV/camera | 0.03959 | 0.06006 | 0.10 s | 99.80% | source-quality PASS |
| O2 | ideal GT-consistent corners | recorded PX4 mapped-time | 0.22198 | 0.25446 | 0.00 s | 98.88% | source-quality FAIL |
| O3 | ideal GT-consistent corners | GT UAV/camera | 0.03904 | 0.05723 | 0.10 s | 99.80% | source-quality PASS, numerical-sanity FAIL |

RMSE ratios relative to B0:

```text
O1/B0 = 0.26119
O2/B0 = 1.46454
O3/B0 = 0.25755
```

O2 also had 9 joint-solver failures and a few large ideal/PX4 inconsistency residuals; nevertheless its reprojection P95 remained only `0.376 px` and coverage remained `98.88%`.

## 5. Why the formal classification stopped

The O3 numerical sanity gate was frozen before implementation as:

```text
coverage >= 90%
nonfinite = 0
RMSE <= 0.02 m/s
P95 <= 0.04 m/s
best lag <= 0.05 s
```

Actual O3:

```text
coverage = 99.80%
nonfinite = 0
RMSE = 0.03904 m/s   FAIL
P95 = 0.05723 m/s    FAIL
best lag = 0.10 s    FAIL
```

Therefore the decomposition must stop at `MODEL_INCONSISTENT`; the planned truth table cannot formally label the sensor layer yet.

## 6. Important directional evidence

Although it cannot override the frozen classification, the contrast is large:

- replacing only recorded PX4 camera motion with GT camera motion while retaining the real image corners reduces RMSE by about `74%` (`0.15157 -> 0.03959 m/s`);
- using perfect image corners while retaining recorded PX4 camera motion does not improve the source and instead yields `0.22198 m/s` RMSE;
- O1 and O3 are nearly identical (`0.03959` vs `0.03904 m/s`).

This strongly suggests that the recorded sample-time UAV/camera-motion compensation is a major contributor, but the result cannot yet be promoted to the formal `UAV_CAMERA_MOTION_DOMINANT` conclusion because O3 exposed a separate model-time inconsistency.

## 7. Likely model-time issue to diagnose next

Both O1 and O3 select:

```text
best lag = 0.10 s
```

with the frozen trailing window:

```text
W = 0.20 s
```

The exact `W/2` relation is consistent with a constant-twist least-squares model returning a window-average velocity centered near the temporal midpoint while the candidate is labeled/scored at the newest frame time. On an accelerating/oscillatory deck this creates a systematic endpoint-time semantics error even with ideal corners and ideal camera motion.

This is a hypothesis only. The next stage must pre-register and test the constant-twist endpoint-time / midpoint-average semantics using GT-only oracle evidence before changing the runtime estimator model.

## 8. Safety boundary

No oracle value entered production. No detector, estimator, MPC, Landing Window, state machine, descent/contact, `NAV_LAND` or Disarm behavior changed. Dynamic descent/contact remains forbidden.
